"""Explore with several robots that already have SLAM and Nav2 running in their namespaces."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import yaml


def launch_nodes(context):
    """Publish where the robots' maps are and load the nodes into a container."""
    robots = LaunchConfiguration('robots').perform(context).split(',')
    map_poses = yaml.safe_load(LaunchConfiguration('map_poses').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    detectors = LaunchConfiguration('detectors').perform(context).split(',')
    with open(LaunchConfiguration('params_file').perform(context)) as file:
        params = yaml.safe_load(file)
    unknown = set(map_poses) - set(robots)
    if unknown:
        raise RuntimeError(f"map_poses has robots that are not in robots: {', '.join(unknown)}")

    def component(plugin, node_type, name=None, extra=None, remappings=None):
        return ComposableNode(
            package='rrt_exploration',
            plugin=f'rrt_exploration::{plugin}',
            name=name or node_type,
            parameters=[
                params[node_type]['ros__parameters'],
                {'use_sim_time': use_sim_time, 'global_frame': 'world', **(extra or {})}],
            remappings=remappings,
            extra_arguments=[{'use_intra_process_comms': True}],
        )

    actions = []
    for robot in robots:
        x, y, yaw = map_poses.get(robot, (0.0, 0.0, 0.0))
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{robot}_map_pose',
            arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                       '--frame-id', 'world', '--child-frame-id', f'{robot}/map'],
        ))

    team = {'robot_names': robots}
    nodes = [component('Filter', 'filter', extra=team),
             component('Assigner', 'assigner', extra=team)]
    # These work on one map: with shared SLAM, the one of any robot covers what all of them saw.
    global_map = {'remappings': [('map', f'{robots[0]}/map')]}
    global_frame = {'frame': f'{robots[0]}/map'}
    if 'rrt' in detectors:
        nodes.append(component(
            'GlobalRrtDetector', 'global_rrt_detector', extra={**team, **global_frame},
            **global_map))
        nodes += [
            component('LocalRrtDetector', 'local_rrt_detector', name=f'{robot}_local_rrt_detector',
                      extra={'robot_name': robot})
            for robot in robots]
    if 'opencv' in detectors:
        nodes.append(component(
            'OpencvDetector', 'opencv_detector', extra=global_frame, **global_map))
    actions.append(ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container',
        arguments=['--isolated'],
        name='rrt_exploration_container',
        namespace='',
        composable_node_descriptions=nodes,
        output='screen',
    ))
    return actions


def generate_launch_description():
    """Declare the launch arguments and start the nodes."""
    params_file = os.path.join(
        get_package_share_directory('rrt_exploration'), 'config', 'exploration.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'robots', default_value='robot_1,robot_2',
            description='Namespaces of the robots'),
        DeclareLaunchArgument(
            'map_poses', default_value='{}',
            description='Origin of each map in the world, if they are not the same: '
                        '"{robot_2: [x, y, yaw]}". Not needed with shared SLAM'),
        DeclareLaunchArgument(
            'detectors', default_value='rrt',
            description='What finds the frontiers: rrt, or opencv to compare with it'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the simulation clock'),
        DeclareLaunchArgument(
            'params_file', default_value=params_file,
            description='Parameters of the nodes'),
        OpaqueFunction(function=launch_nodes),
    ])
