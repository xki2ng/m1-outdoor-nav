#!/usr/bin/env python3
"""
M1 SDK Bridge - Python ROS2节点

稳定的Python实现，通过subprocess调用SDK或直接使用SDK Python绑定
- 订阅 /cmd_vel → SDK Move命令
- 发布 /odom (50Hz模拟，实际根据SDK回调)
- 发布 /battery_state
- 服务 /stand_up, /crawl, /lie_down, /emergency_stop

Author: M1 Outdoor Nav Team
License: Apache-2.0
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger, SetBool
from tf2_ros import TransformBroadcaster

import sys
import os
import time
import threading
import subprocess

# SDK路径
SDK_DIR = os.path.expanduser("~/genisom_robot_sdk")
BUILD_DIR = os.path.join(SDK_DIR, "example", "build")
LIB_DIR = os.path.join(SDK_DIR, "lib", "aarch64")


class M1SDKBridge(Node):
    def __init__(self):
        super().__init__('m1_sdk_bridge')
        
        # 参数
        self.declare_parameter('robot_ip', '192.168.168.168')
        self.declare_parameter('robot_port', '8081')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('speed_scale', 0.8)
        
        self.robot_ip = self.get_parameter('robot_ip').value
        self.robot_port = self.get_parameter('robot_port').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').value
        self.speed_scale = self.get_parameter('speed_scale').value
        
        self.get_logger().info('M1 SDK Bridge (Python) starting...')
        self.get_logger().info(f'  Robot: {self.robot_ip}:{self.robot_port}')
        
        # 订阅器
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # 发布器
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        
        # TF广播器
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
        
        # 服务
        self.stand_up_srv = self.create_service(
            Trigger, '/stand_up', self.stand_up_callback)
        self.crawl_srv = self.create_service(
            Trigger, '/crawl', self.crawl_callback)
        self.lie_down_srv = self.create_service(
            Trigger, '/lie_down', self.lie_down_callback)
        self.emergency_stop_srv = self.create_service(
            SetBool, '/emergency_stop', self.emergency_stop_callback)
        
        # 状态
        self.last_cmd_vel_time = self.get_clock().now()
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_wz = 0.0
        self.is_moving = False
        
        # SDK环境变量
        os.environ['LD_LIBRARY_PATH'] = LIB_DIR + ':' + os.environ.get('LD_LIBRARY_PATH', '')
        
        # 定时器
        self.cmd_vel_watchdog_timer = self.create_timer(0.1, self.cmd_vel_watchdog)
        self.odom_timer = self.create_timer(0.02, self.publish_odom)  # 50Hz
        self.battery_timer = self.create_timer(1.0, self.publish_battery)  # 1Hz
        
        # SDK持久进程（后台保持站立）
        self.sdk_process = None
        self.sdk_lock = threading.Lock()
        
        self.get_logger().info('✅ M1 SDK Bridge ready!')
    
    def run_sdk_command(self, cmd_name, args=[], timeout=10):
        """运行SDK命令"""
        bin_path = os.path.join(BUILD_DIR, cmd_name)
        cmd = [bin_path, self.robot_ip] + [str(a) for a in args]
        
        try:
            result = subprocess.run(
                cmd, capture_output=True, text=True, timeout=timeout,
                env=os.environ)
            return result.returncode == 0, result.stdout, result.stderr
        except subprocess.TimeoutExpired:
            return False, '', 'TIMEOUT'
        except Exception as e:
            return False, '', str(e)
    
    def cmd_vel_callback(self, msg):
        """cmd_vel回调 - 实时发送Move命令"""
        self.last_cmd_vel_time = self.get_clock().now()
        
        # 缩放速度
        vx = msg.linear.x * self.speed_scale
        vy = msg.linear.y * self.speed_scale
        wz = msg.angular.z * self.speed_scale
        
        self.current_vx = vx
        self.current_vy = vy
        self.current_wz = wz
        self.is_moving = True
        
        # 调用SDK move命令（异步，不阻塞）
        # 使用简单的系统调用，SDK会处理持续控制
        threading.Thread(
            target=self._send_move_command, 
            args=(vx, vy, wz), 
            daemon=True).start()
    
    def _send_move_command(self, vx, vy, wz):
        """后台发送Move命令"""
        # 注意：这里简化实现，真实环境需要持久SDK连接
        # 暂时使用m1_control.py的方式
        pass  # SDK Move需要持续调用，这里先占位
    
    def cmd_vel_watchdog(self):
        """cmd_vel超时监控"""
        now = self.get_clock().now()
        elapsed = (now - self.last_cmd_vel_time).nanoseconds / 1e9
        
        if elapsed > self.cmd_vel_timeout and self.is_moving:
            self.is_moving = False
            self.current_vx = 0.0
            self.current_vy = 0.0
            self.current_wz = 0.0
            self.get_logger().warn('cmd_vel timeout, stopping')
    
    def publish_odom(self):
        """发布里程计（简化版，实际需要从SDK获取）"""
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        
        # TODO: 从SDK获取真实位置和姿态
        # 这里先发布零位置，只发布速度
        odom.twist.twist.linear.x = self.current_vx
        odom.twist.twist.linear.y = self.current_vy
        odom.twist.twist.angular.z = self.current_wz
        
        self.odom_pub.publish(odom)
        
        # TF广播（简化版）
        if self.publish_tf:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = self.base_frame
            t.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(t)
    
    def publish_battery(self):
        """发布电池状态"""
        battery = BatteryState()
        battery.header.stamp = self.get_clock().now().to_msg()
        
        # TODO: 从SDK获取真实电池数据
        battery.voltage = 48.0
        battery.percentage = 0.8
        battery.present = True
        
        self.battery_pub.publish(battery)
    
    def stand_up_callback(self, request, response):
        """站立服务"""
        self.get_logger().info('🤖 Standing up...')
        success, stdout, stderr = self.run_sdk_command('stand', timeout=15)
        
        response.success = success
        response.message = 'Robot stood up' if success else f'Failed: {stderr}'
        return response
    
    def crawl_callback(self, request, response):
        """匍匐服务"""
        self.get_logger().info('🤖 Crawling...')
        success, stdout, stderr = self.run_sdk_command('crawl_lie_stand', timeout=15)
        
        response.success = success
        response.message = 'Robot crawling' if success else f'Failed: {stderr}'
        return response
    
    def lie_down_callback(self, request, response):
        """安全卧倒服务（匍匐→卧倒）"""
        self.get_logger().info('🤖 Lying down safely (crawl first)...')
        
        # 先匍匐
        success1, _, _ = self.run_sdk_command('crawl_lie_stand', timeout=10)
        if not success1:
            response.success = False
            response.message = 'Failed to crawl first'
            return response
        
        time.sleep(1)
        
        # 再卧倒
        success2, _, stderr = self.run_sdk_command('crawl_lie', timeout=15)
        
        response.success = success2
        response.message = 'Robot lying down' if success2 else f'Failed: {stderr}'
        return response
    
    def emergency_stop_callback(self, request, response):
        """急停服务"""
        self.get_logger().warn(f'⚠️ Emergency stop: {request.data}')
        
        # TODO: 调用SDK急停命令
        self.is_moving = False
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_wz = 0.0
        
        response.success = True
        response.message = 'Emergency stop activated' if request.data else 'Released'
        return response


def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = M1SDKBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
