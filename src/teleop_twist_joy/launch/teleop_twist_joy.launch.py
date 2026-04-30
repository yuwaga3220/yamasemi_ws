#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    joy_dev = LaunchConfiguration('joy_dev')
    joy_vel = LaunchConfiguration('joy_vel')

    teleop_config = os.path.join(
        get_package_share_directory('teleop_twist_joy'),
        'config',
        'joypad.config.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'joy_dev',
            default_value='0',
            description='Joystick device id'
        ),
        DeclareLaunchArgument(
            'joy_vel',
            default_value='cmd_vel',
            description='Output topic name for Twist'
        ),

        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'device_id': joy_dev,
                'deadzone': 0.3,
                'autorepeat_rate': 20.0,
            }],
        ),

        Node(
            package='teleop_twist_joy',
            executable='teleop_twist_joy.py',
            name='teleop_twist_joy_node',
            output='screen',
            parameters=[teleop_config],
            remappings=[
                ('cmd_vel', joy_vel),
            ],
        ),
    ])
