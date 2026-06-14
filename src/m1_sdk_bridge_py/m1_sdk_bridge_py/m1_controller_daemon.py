#!/usr/bin/env python3
"""
M1持续控制守护进程 - 通过ROS2 cmd_vel控制机器人
保持SDK连接，每800ms重复发送Move命令
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess
import time
import threading
import os
import signal

SDK_DIR = "/home/nvidia/genisom_robot_sdk"
BUILD_DIR = os.path.join(SDK_DIR, "example", "build")
LIB_DIR = os.path.join(SDK_DIR, "lib", "aarch64")
IP = "192.168.168.168"

ENV = os.environ.copy()
ENV["LD_LIBRARY_PATH"] = LIB_DIR


class M1Controller(Node):
    def __init__(self):
        super().__init__('m1_controller')
        
        # 当前速度
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_wz = 0.0
        self.last_cmd_time = time.time()
        self.cmd_timeout = 0.5  # 500ms无命令则停止
        
        # 订阅cmd_vel
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # SDK进程（保持连接的stand进程）
        self.sdk_process = None
        self.is_standing = False
        
        # 启动控制循环
        self.control_thread = threading.Thread(target=self.control_loop, daemon=True)
        self.control_thread.start()
        
        self.get_logger().info('M1 Controller ready - 等待站立命令')
    
    def cmd_vel_callback(self, msg):
        """接收速度命令"""
        self.last_cmd_time = time.time()
        self.current_vx = msg.linear.x
        self.current_vy = msg.linear.y
        self.current_wz = msg.angular.z
        
        # 如果收到非零速度但机器人还没站立，自动站立
        if not self.is_standing and (abs(self.current_vx) > 0.01 or 
                                      abs(self.current_vy) > 0.01 or 
                                      abs(self.current_wz) > 0.01):
            self.get_logger().info('检测到移动命令，自动站立...')
            self.stand_up()
    
    def stand_up(self):
        """站立"""
        if self.is_standing:
            return
        
        self.get_logger().info('正在站立...')
        bin_path = os.path.join(BUILD_DIR, "stand_once")
        try:
            subprocess.run([bin_path, IP], env=ENV, timeout=20)
            self.is_standing = True
            self.get_logger().info('✅ 站立完成')
        except Exception as e:
            self.get_logger().error(f'站立失败: {e}')
    
    def send_move_command(self, left_right, forward_back, yaw):
        """发送Move命令（使用SDK二进制）"""
        try:
            # 调用async示例（不会阻塞，直接发送Move命令）
            bin_path = os.path.join(BUILD_DIR, "async")
            # async格式: ./async <ip> <command>
            # 我们需要用其他方式...实际上直接调用move_forward/backward更简单
            
            # 简化：只支持前后
            if abs(forward_back) < 0.02:
                return  # 速度太小不发送
            
            direction = "f" if forward_back > 0 else "b"
            speed = min(abs(forward_back), 0.5)
            
            bin_path = os.path.join(BUILD_DIR, "move")
            # move格式: ./move <ip> <speed> <duration> <direction>
            # 这个会重新连接...不行
            
            # 最终方案：使用Python直接调SDK（如果有Python绑定）
            # 或者用命名管道通信...
            
            # 临时：记录命令但不实际执行（等待实现）
            self.get_logger().info(
                f'Move: forward={forward_back:.2f}, left={left_right:.2f}, yaw={yaw:.2f}',
                throttle_duration_sec=1)
            
        except Exception as e:
            self.get_logger().warn(f'Move失败: {e}', throttle_duration_sec=2)
    
    def control_loop(self):
        """控制循环：每800ms发送一次Move命令"""
        while rclpy.ok():
            # 检查超时
            if time.time() - self.last_cmd_time > self.cmd_timeout:
                # 超时，停止
                vx, vy, wz = 0.0, 0.0, 0.0
            else:
                vx = self.current_vx
                vy = self.current_vy
                wz = self.current_wz
            
            # 发送命令
            if self.is_standing:
                # SDK参数顺序: (left_right, forward_back, yaw)
                self.send_move_command(vy, vx, wz)
            
            time.sleep(0.8)  # 800ms


def main(args=None):
    rclpy.init(args=args)
    controller = M1Controller()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
