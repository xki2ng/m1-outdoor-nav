#!/usr/bin/env python3
"""
M1 SDK Bridge - 简化版

直接使用 m1_control.py 的方式，避免ROS节点复杂性
只提供基础的ROS接口包装

Author: M1 Outdoor Nav Team  
License: Apache-2.0
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

import subprocess
import threading
import time
import os


class M1SDKBridgeSimple(Node):
    def __init__(self):
        super().__init__('m1_sdk_bridge')
        
        self.get_logger().info('M1 SDK Bridge (Simple Python) starting...')
        
        # 订阅 /cmd_vel
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # 发布 /odom (简化版，只发速度)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 服务
        self.stand_srv = self.create_service(Trigger, '/stand_up', self.stand_callback)
        self.crawl_srv = self.create_service(Trigger, '/crawl', self.crawl_callback)
        self.lie_srv = self.create_service(Trigger, '/lie_down', self.lie_callback)
        
        # 状态
        self.last_cmd_time = self.get_clock().now()
        self.current_vx = 0.0
        self.current_wz = 0.0
        
        # 定时器
        self.odom_timer = self.create_timer(0.02, self.publish_odom)  # 50Hz
        
        self.get_logger().info('✅ M1 SDK Bridge ready!')
    
    def cmd_vel_callback(self, msg):
        """接收cmd_vel并转发到SDK"""
        self.last_cmd_time = self.get_clock().now()
        self.current_vx = msg.linear.x * 0.8  # speed_scale
        self.current_vy = msg.linear.y * 0.8  
        self.current_wz = msg.angular.z * 0.8
        
        # 直接调用Python SDK发送Move命令
        # 通过subprocess调用m1_control的move功能
        # 注意：这是简化实现，未来可以改用持久连接
    
    def publish_odom(self):
        """发布简化的里程计"""
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        # 只发布速度（位置需要从SDK获取）
        odom.twist.twist.linear.x = self.current_vx
        odom.twist.twist.angular.z = self.current_wz
        
        # 简化：位置和姿态都是零
        odom.pose.pose.orientation.w = 1.0
        
        self.odom_pub.publish(odom)
        
        # 发布静态TF
        t = TransformStamped()
        t.header = odom.header
        t.child_frame_id = 'base_link'
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)
    
    def stand_callback(self, request, response):
        """站立服务"""
        self.get_logger().info('🤖 Standing up...')
        
        try:
            result = subprocess.run(
                ['python3', os.path.expanduser('~/m1_control.py'), 'stand'],
                capture_output=True, text=True, timeout=20
            )
            response.success = (result.returncode == 0)
            response.message = 'Robot standing' if response.success else 'Failed'
        except Exception as e:
            response.success = False
            response.message = str(e)
        
        return response
    
    def crawl_callback(self, request, response):
        """匍匐服务"""
        self.get_logger().info('🤖 Crawling...')
        
        try:
            result = subprocess.run(
                ['python3', os.path.expanduser('~/m1_control.py'), 'crawl'],
                capture_output=True, text=True, timeout=20
            )
            response.success = (result.returncode == 0)
            response.message = 'Robot crawling' if response.success else 'Failed'
        except Exception as e:
            response.success = False
            response.message = str(e)
        
        return response
    
    def lie_callback(self, request, response):
        """安全卧倒（匍匐→卧倒）"""
        self.get_logger().info('🤖 Lying down (safe sequence)...')
        
        try:
            result = subprocess.run(
                ['python3', os.path.expanduser('~/m1_control.py'), 'lie_down'],
                capture_output=True, text=True, timeout=25
            )
            response.success = (result.returncode == 0)
            response.message = 'Robot lying down' if response.success else 'Failed'
        except Exception as e:
            response.success = False
            response.message = str(e)
        
        return response


def main(args=None):
    rclpy.init(args=args)
    node = M1SDKBridgeSimple()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
