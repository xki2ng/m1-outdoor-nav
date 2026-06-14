#!/usr/bin/env python3
"""
M1 SDK Bridge Launch File
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='m1_sdk_bridge_py',
            executable='m1_sdk_bridge',
            name='m1_sdk_bridge',
            output='screen',
            parameters=[{
                'robot_ip': '192.168.168.168',
                'robot_port': '8081',
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'publish_tf': True,
                'cmd_vel_timeout': 0.5,
                'speed_scale': 0.8,
            }],
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
