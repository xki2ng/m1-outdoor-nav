#!/usr/bin/env python3
"""
Dual Lidar Fusion Launch File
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
            FindPackageShare('dual_lidar_fusion'),
            'config',
            'dual_lidar_fusion.yaml'
        ]),
        description='双雷达融合配置文件'
    )
    
    # 双雷达融合节点
    fusion_node = Node(
        package='dual_lidar_fusion',
        executable='dual_lidar_fusion_node',
        name='dual_lidar_fusion',
        output='screen',
        parameters=[config_file],
    )
    
    return LaunchDescription([
        declare_config_arg,
        fusion_node,
    ])
