"""Explore with one robot that already has SLAM and Nav2 running."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import yaml


def launch_nodes(context):
    """Load the nodes into a container."""
    namespace = LaunchConfiguration('namespace').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    detectors = LaunchConfiguration('detectors').perform(context).split(',')
    with open(LaunchConfiguration('params_file').perform(context)) as file:
        params = yaml.safe_load(file)

    def component(plugin, name):
        return ComposableNode(
            package='rrt_exploration',
            plugin=f'rrt_exploration::{plugin}',
            name=name,
            namespace=namespace,
            parameters=[params[name]['ros__parameters'], {'use_sim_time': use_sim_time}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            extra_arguments=[{'use_intra_process_comms': True}],
        )

    nodes = [component('Filter', 'filter'), component('Assigner', 'assigner')]
    if 'rrt' in detectors:
        nodes += [
            component('GlobalRrtDetector', 'global_rrt_detector'),
            component('LocalRrtDetector', 'local_rrt_detector'),
        ]
    if 'opencv' in detectors:
        nodes.append(component('OpencvDetector', 'opencv_detector'))
    return [ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container',
        arguments=['--isolated'],
        name='rrt_exploration_container',
        namespace=namespace,
        composable_node_descriptions=nodes,
        output='screen',
    )]


def generate_launch_description():
    """Declare the launch arguments and start the nodes."""
    params_file = os.path.join(
        get_package_share_directory('rrt_exploration'), 'config', 'exploration.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Namespace of the robot, if its topics and transforms are in one'),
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
