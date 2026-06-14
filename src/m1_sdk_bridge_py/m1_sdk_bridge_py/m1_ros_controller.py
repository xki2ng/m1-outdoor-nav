#!/usr/bin/env python3
"""
M1 ROS2控制器 - 通过m1_control_daemon守护进程控制机器人
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
import subprocess
import threading
import time

class M1ROSController(Node):
    def __init__(self):
        super().__init__('m1_ros_controller')
        
        # 当前速度
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_wz = 0.0
        self.last_cmd_time = time.time()
        self.cmd_timeout = 0.5  # 500ms超时
        
        # 启动守护进程
        self.daemon_process = subprocess.Popen(
            ['/home/nvidia/genisom_robot_sdk/example/build/m1_control_daemon', '192.168.168.168'],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env={'LD_LIBRARY_PATH': '/home/nvidia/genisom_robot_sdk/lib/aarch64'}
        )
        
        # 等待守护进程启动
        time.sleep(3)
        self.get_logger().info('守护进程已启动')
        
        # 订阅cmd_vel
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # 服务
        self.stand_srv = self.create_service(Trigger, '/stand_up', self.stand_callback)
        self.crawl_srv = self.create_service(Trigger, '/crawl', self.crawl_callback)
        self.lie_down_srv = self.create_service(Trigger, '/lie_down', self.lie_down_callback)
        self.stop_srv = self.create_service(Trigger, '/stop_robot', self.stop_callback)
        self.emergency_srv = self.create_service(Trigger, '/emergency_stop', self.emergency_callback)
        self.speed_low_srv = self.create_service(Trigger, '/set_speed_low', self.speed_low_callback)
        self.speed_mid_srv = self.create_service(Trigger, '/set_speed_mid', self.speed_mid_callback)
        self.speed_high_srv = self.create_service(Trigger, '/set_speed_high', self.speed_high_callback)
        
        # 定时器：每500ms发送一次速度命令
        self.timer = self.create_timer(0.5, self.send_velocity_command)
        
        # 启动输出读取线程
        self.output_thread = threading.Thread(target=self.read_daemon_output, daemon=True)
        self.output_thread.start()
        
        self.get_logger().info('M1 ROS Controller ready!')
    
    def cmd_vel_callback(self, msg):
        """接收速度命令"""
        self.last_cmd_time = time.time()
        self.current_vx = msg.linear.x
        self.current_vy = msg.linear.y
        self.current_wz = msg.angular.z
    
    def send_velocity_command(self):
        """定时发送速度命令到守护进程"""
        # 检查超时
        if time.time() - self.last_cmd_time > self.cmd_timeout:
            vx, vy, wz = 0.0, 0.0, 0.0
        else:
            vx = self.current_vx
            vy = self.current_vy
            wz = self.current_wz
        
        # 发送到守护进程
        try:
            cmd = f"{vx} {vy} {wz}\n"
            self.daemon_process.stdin.write(cmd)
            self.daemon_process.stdin.flush()
            
            if abs(vx) > 0.01 or abs(vy) > 0.01 or abs(wz) > 0.01:
                self.get_logger().info(
                    f'发送: vx={vx:.2f} vy={vy:.2f} wz={wz:.2f}',
                    throttle_duration_sec=2)
        except Exception as e:
            self.get_logger().error(f'发送失败: {e}')
    
    def stand_callback(self, request, response):
        """站立服务"""
        try:
            self.daemon_process.stdin.write("stand\n")
            self.daemon_process.stdin.flush()
            response.success = True
            response.message = '站立命令已发送'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def crawl_callback(self, request, response):
        """匍匐服务"""
        try:
            self.daemon_process.stdin.write("crawl\n")
            self.daemon_process.stdin.flush()
            response.success = True
            response.message = '匍匐命令已发送'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def lie_down_callback(self, request, response):
        """卧倒服务"""
        try:
            self.daemon_process.stdin.write("lie\n")
            self.daemon_process.stdin.flush()
            response.success = True
            response.message = '卧倒命令已发送'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def stop_callback(self, request, response):
        """停止服务"""
        try:
            self.daemon_process.stdin.write("stop\n")
            self.daemon_process.stdin.flush()
            self.current_vx = 0.0
            self.current_vy = 0.0
            self.current_wz = 0.0
            response.success = True
            response.message = '停止命令已发送'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def emergency_callback(self, request, response):
        """急停服务"""
        try:
            self.daemon_process.stdin.write("stop\n")
            self.daemon_process.stdin.flush()
            self.current_vx = 0.0
            self.current_vy = 0.0
            self.current_wz = 0.0
            response.success = True
            response.message = '急停命令已发送'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def speed_low_callback(self, request, response):
        """低速档位"""
        try:
            self.daemon_process.stdin.write("speed 1\n")
            self.daemon_process.stdin.flush()
            response.success = True
            response.message = 'SDK速度档位: 1档(慢速)'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def speed_mid_callback(self, request, response):
        """中速档位"""
        try:
            self.daemon_process.stdin.write("speed 2\n")
            self.daemon_process.stdin.flush()
            response.success = True
            response.message = 'SDK速度档位: 2档(中速)'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def speed_high_callback(self, request, response):
        """高速档位"""
        try:
            self.daemon_process.stdin.write("speed 3\n")
            self.daemon_process.stdin.flush()
            response.success = True
            response.message = 'SDK速度档位: 3档(高速)'
        except Exception as e:
            response.success = False
            response.message = f'失败: {e}'
        return response
    
    def read_daemon_output(self):
        """读取守护进程输出"""
        while True:
            line = self.daemon_process.stdout.readline()
            if not line:
                break
            self.get_logger().info(f'[Daemon] {line.strip()}')
    
    def cleanup(self):
        """清理"""
        if self.daemon_process:
            try:
                self.daemon_process.stdin.write("quit\n")
                self.daemon_process.stdin.flush()
                self.daemon_process.wait(timeout=3)
            except:
                self.daemon_process.kill()


def main(args=None):
    rclpy.init(args=args)
    controller = M1ROSController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.cleanup()
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
