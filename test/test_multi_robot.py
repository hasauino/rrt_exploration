"""Two fake robots with separate maps explore two rooms. Nothing merges their maps."""

import os
import sys
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
import launch_testing.asserts
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
import yaml

sys.path.insert(0, os.path.dirname(__file__))
from fake_team import FakeTeam  # noqa: E402, I100

STRATEGY = os.environ.get('STRATEGY', 'market')
ROBOTS = {'robot_1': (2.0, 2.0), 'robot_2': (3.0, 5.0)}


def generate_test_description():
    """Start the multi-robot launch file. The origin of each map is the robot's start."""
    share = get_package_share_directory('rrt_exploration')
    with open(os.path.join(share, 'config', 'exploration.yaml')) as file:
        params = yaml.safe_load(file)
    params['assigner']['ros__parameters']['strategy'] = STRATEGY
    params_file = os.path.join(
        os.environ.get('TMPDIR', '/tmp'), f'test_multi_robot_{STRATEGY}.yaml')
    with open(params_file, 'w') as file:
        yaml.safe_dump(params, file)
    map_poses = ', '.join(f'{name}: [{x}, {y}, 0.0]' for name, (x, y) in ROBOTS.items())
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'multi_robot.launch.py')),
            launch_arguments={'params_file': params_file,
                              'robots': ','.join(ROBOTS),
                              'map_poses': '{' + map_poses + '}'}.items()),
        ReadyToTest(),
    ])


class TestMultiRobot(unittest.TestCase):
    """The robots must share the work and explore everything."""

    def test_exploration(self):
        """Run the whole exploration."""
        rclpy.init()
        team = FakeTeam(ROBOTS)
        complete = []
        team.create_subscription(
            Bool, 'exploration_complete', lambda msg: complete.append(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        try:
            deadline = time.time() + 60.0
            while time.time() < deadline and not (complete and complete[-1]):
                time.sleep(0.2)
            self.assertTrue(complete and complete[-1], f'only explored {team.explored():.0%}')
            self.assertGreater(team.explored(), 0.95)
            for robot in team.robots:
                self.assertGreater(len(robot.goals), 0, f'{robot.name} did nothing')
                # Together they explored everything, but none of them had to do it alone
                self.assertLess((robot.seen & (team.world == 0)).sum(), (team.world == 0).sum())
        finally:
            team.stop()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The nodes must not crash."""

    def test_exit_codes(self, proc_info):
        """Check the exit codes."""
        launch_testing.asserts.assertExitCodes(proc_info)
