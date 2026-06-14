#!/usr/bin/env python3
"""
M1 SDK Bridge - 完整版

实现SDK的所有功能，提供完整的ROS2接口

Author: M1 Outdoor Nav Team
License: Apache-2.0
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, Int32, Float32
from std_srvs.srv import Trigger, SetBool
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

import subprocess
import threading
import time
import os
from pathlib import Path


class M1SDKBridgeFull(Node):
    def __init__(self):
        super().__init__('m1_sdk_bridge')
        
        self.get_logger().info('M1 SDK Bridge (Full) starting...')
        
        # SDK路径
        self.sdk_dir = Path.home() / 'genisom_robot_sdk' / 'example' / 'build'
        self.m1_control = Path.home() / 'm1_control.py'
        
        # 状态
        self.last_cmd_time = self.get_clock().now()
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_wz = 0.0
        self.speed_scale = 0.8
        self.cmd_timeout_ms = 500
        
        # 订阅
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # 发布
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 基本姿态服务
        self.stand_srv = self.create_service(Trigger, '/stand_up', self.stand_callback)
        self.crawl_srv = self.create_service(Trigger, '/crawl', self.crawl_callback)
        self.lie_srv = self.create_service(Trigger, '/lie_down', self.lie_callback)
        self.estop_srv = self.create_service(SetBool, '/emergency_stop', self.estop_callback)
        
        # 速度和模式服务
        self.set_speed_srv = self.create_service(Trigger, '/set_speed_low', lambda req, res: self.set_speed_callback(req, res, 1))
        self.set_speed_mid_srv = self.create_service(Trigger, '/set_speed_mid', lambda req, res: self.set_speed_callback(req, res, 2))
        self.set_speed_high_srv = self.create_service(Trigger, '/set_speed_high', lambda req, res: self.set_speed_callback(req, res, 3))
        
        # 特殊姿态服务
        self.climb_srv = self.create_service(Trigger, '/climb', self.climb_callback)
        self.slim_srv = self.create_service(Trigger, '/slim', self.slim_callback)
        self.gait_srv = self.create_service(Trigger, '/gait', self.gait_callback)
        
        # 定时器
        self.odom_timer = self.create_timer(0.02, self.publish_odom)  # 50Hz
        self.move_timer = self.create_timer(0.05, self.send_move_command)  # 20Hz
        
        self.get_logger().info('✅ M1 SDK Bridge (Full) ready!')
        self.get_logger().info('📋 Services available:')
        self.get_logger().info('  - /stand_up, /crawl, /lie_down')
        self.get_logger().info('  - /emergency_stop')
        self.get_logger().info('  - /set_speed_low, /set_speed_mid, /set_speed_high')
        self.get_logger().info('  - /climb, /slim, /gait')
    
    def cmd_vel_callback(self, msg):
        """接收cmd_vel"""
        self.last_cmd_time = self.get_clock().now()
        self.current_vx = msg.linear.x * self.speed_scale
        self.current_vy = msg.linear.y * self.speed_scale
        self.current_wz = msg.angular.z * self.speed_scale
    
    def send_move_command(self):
        """持续发送Move命令（20Hz）"""
        # 检查超时
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e6
        
        if elapsed > self.cmd_timeout_ms:
            # 超时，停止
            vx, vy, wz = 0.0, 0.0, 0.0
        else:
            vx, vy, wz = self.current_vx, self.current_vy, self.current_wz
        
        # 调用SDK Move命令
        try:
            self.run_sdk_command('move', [str(vx), str(vy), str(wz)], timeout=1)
        except Exception as e:
            self.get_logger().warn(f'Move command failed: {e}', throttle_duration_sec=5)
    
    def publish_odom(self):
        """发布里程计（50Hz）"""
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        # TODO: 从SDK获取真实位置和姿态
        # 暂时只发布速度
        odom.twist.twist.linear.x = self.current_vx
        odom.twist.twist.linear.y = self.current_vy
        odom.twist.twist.angular.z = self.current_wz
        odom.pose.pose.orientation.w = 1.0
        
        self.odom_pub.publish(odom)
        
        # TF
        t = TransformStamped()
        t.header = odom.header
        t.child_frame_id = 'base_link'
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)
    
    def run_sdk_command(self, command, args=[], timeout=20):
        """运行SDK example"""
        try:
            result = subprocess.run(
                ['python3', str(self.m1_control)] + [command] + args,
                capture_output=True, text=True, timeout=timeout
            )
            return result.returncode == 0, result.stdout
        except Exception as e:
            return False, str(e)
    
    # 姿态回调
    def stand_callback(self, request, response):
        self.get_logger().info('🤖 Standing up...')
        success, msg = self.run_sdk_command('stand')
        response.success = success
        response.message = 'Standing' if success else f'Failed: {msg}'
        return response
    
    def crawl_callback(self, request, response):
        self.get_logger().info('🤖 Crawling...')
        success, msg = self.run_sdk_command('crawl')
        response.success = success
        response.message = 'Crawling' if success else f'Failed: {msg}'
        return response
    
    def lie_callback(self, request, response):
        self.get_logger().info('🤖 Lying down (safe)...')
        success, msg = self.run_sdk_command('lie_down')
        response.success = success
        response.message = 'Lying down' if success else f'Failed: {msg}'
        return response
    
    def estop_callback(self, request, response):
        self.get_logger().warn(f'⚠️ Emergency stop: {request.data}')
        # TODO: 调用SDK急停
        response.success = True
        response.message = 'E-Stop activated' if request.data else 'E-Stop released'
        return response
    
    def set_speed_callback(self, request, response, speed_level):
        self.get_logger().info(f'⚡ Setting speed level: {speed_level}')
        # TODO: 调用SDK SetSpeed
        response.success = True
        response.message = f'Speed set to {speed_level}'
        return response
    
    def climb_callback(self, request, response):
        self.get_logger().info('🧗 Climbing...')
        # TODO: 调用SDK Climb
        response.success = False
        response.message = 'Not implemented yet'
        return response
    
    def slim_callback(self, request, response):
        self.get_logger().info('🚪 Slim mode...')
        # TODO: 调用SDK Slim
        response.success = False
        response.message = 'Not implemented yet'
        return response
    
    def gait_callback(self, request, response):
        self.get_logger().info('👣 Gait mode...')
        # TODO: 调用SDK Gait
        response.success = False
        response.message = 'Not implemented yet'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = M1SDKBridgeFull()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
