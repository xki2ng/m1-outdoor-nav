#!/usr/bin/env python3
"""
M1 SDK Controller Launch File

启动SDK控制节点，接管机器人所有控制
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 参数
    config_file = LaunchConfiguration('config_file')
    
    declare_config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('m1_sdk_controller'),
            'config',
            'm1_sdk_controller.yaml'
        ]),
        description='SDK控制器配置文件路径'
    )
    
    # SDK控制节点
    sdk_controller_node = Node(
        package='m1_sdk_controller',
        executable='m1_sdk_node',
        name='m1_sdk_controller',
        output='screen',
        parameters=[config_file],
        respawn=True,
        respawn_delay=2.0,
    )
    
    return LaunchDescription([
        declare_config_arg,
        sdk_controller_node,
    ])
