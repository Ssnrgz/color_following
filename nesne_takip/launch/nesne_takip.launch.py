"""Start vision_node and controller_node with config/nesne_takip.yaml."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('nesne_takip'), 'config', 'nesne_takip.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    tuning_gui = ParameterValue(LaunchConfiguration('tuning_gui'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('tuning_gui', default_value='false',
                              description='Open the HSV trackbar window (desktop only)'),
        Node(package='nesne_takip', executable='tespit_ayar', name='vision_node',
             parameters=[config, {'use_sim_time': use_sim_time, 'tuning_gui': tuning_gui}],
             output='screen'),
        Node(package='nesne_takip', executable='control', name='controller_node',
             parameters=[config, {'use_sim_time': use_sim_time}], output='screen'),
    ])
