#!/usr/bin/python3

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

import os


def generate_launch_description():
    share_dir = get_package_share_directory('can_control')
    parameter_file = LaunchConfiguration('params_file')

    params_declare = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(share_dir, 'params', 'cfg.yaml'),
        description='Path to the ROS2 parameters file to use.',
    )

    can_control_node = Node(
        package='can_control',
        executable='can_control_node',
        name='can_control_node',
        output='screen',
        parameters=[parameter_file],
    )

    return LaunchDescription([
        params_declare,
        can_control_node,
    ])
