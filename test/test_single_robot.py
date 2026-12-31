"""One fake robot explores two rooms, after it is told to start."""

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
from std_srvs.srv import SetBool
import yaml

sys.path.insert(0, os.path.dirname(__file__))
from fake_team import FakeTeam  # noqa: E402, I100

STRATEGY = os.environ.get('STRATEGY', 'market')
DETECTORS = 'rrt' if STRATEGY == 'route' else 'opencv'  # Each one has to work alone


def generate_test_description():
    """Start the single robot launch file, without autostart."""
    share = get_package_share_directory('rrt_exploration')
    with open(os.path.join(share, 'config', 'exploration.yaml')) as file:
        params = yaml.safe_load(file)
    params['assigner']['ros__parameters'].update(
        {'autostart': False, 'completion_delay': 3.0, 'strategy': STRATEGY})
    params_file = os.path.join(
        os.environ.get('TMPDIR', '/tmp'), f'test_single_robot_{STRATEGY}.yaml')
    with open(params_file, 'w') as file:
        yaml.safe_dump(params, file)
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'single_robot.launch.py')),
            launch_arguments={'params_file': params_file, 'detectors': DETECTORS}.items()),
        ReadyToTest(),
    ])


class TestSingleRobot(unittest.TestCase):
    """The robot must wait, explore everything and then say so."""

    def test_exploration(self):
        """Run the whole exploration."""
        rclpy.init()
        team = FakeTeam({'': (2.0, 2.0)})
        robot = team.robots[0]
        complete = []
        team.create_subscription(
            Bool, 'exploration_complete', lambda msg: complete.append(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        enable = team.create_client(SetBool, 'assigner/enable')
        try:
            self.assertTrue(enable.wait_for_service(20.0))
            time.sleep(3.0)
            self.assertEqual(robot.goals, [], 'it started without being told to')

            enable.call(SetBool.Request(data=True))
            deadline = time.time() + 50.0
            while time.time() < deadline and not (complete and complete[-1]):
                time.sleep(0.2)
            self.assertTrue(complete and complete[-1], f'only explored {team.explored():.0%}')
            self.assertFalse(complete[0])
            self.assertGreater(team.explored(), 0.95)
            self.assertEqual(robot.goals_outside_map, 0)
        finally:
            team.stop()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The nodes must not crash."""

    def test_exit_codes(self, proc_info):
        """Check the exit codes."""
        launch_testing.asserts.assertExitCodes(proc_info)
