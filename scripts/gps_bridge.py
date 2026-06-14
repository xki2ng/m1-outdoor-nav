#!/usr/bin/env python3.10
"""GPS Bridge: robot GPSD → ROS2 /gps/fix"""
import subprocess, json, time, os, signal, sys, threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped

SSH_CMD = "echo '?WATCH={\"enable\":true,\"json\":true};' | nc localhost 2947"

class GpsBridge(Node):
    def __init__(self):
        super().__init__('gps_bridge')
        self.pub_fix = self.create_publisher(NavSatFix, '/gps/fix', 10)
        self.pub_vel = self.create_publisher(TwistStamped, '/gps/vel', 10)
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        print('[GPS] 线程启动', file=sys.stderr, flush=True)
        while self.running and rclpy.ok():
            try:
                proc = subprocess.Popen(
                    ['sshpass', '-p', 'bot', 'ssh',
                     '-o', 'StrictHostKeyChecking=no',
                     '-o', 'ServerAliveInterval=10',
                     '-o', 'ConnectTimeout=8',
                     'robot@192.168.168.168', SSH_CMD],
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True, preexec_fn=os.setsid
                )
                print('[GPS] 已连接 GPSD', file=sys.stderr, flush=True)
                for line in proc.stdout:
                    if not self.running: break
                    line = line.strip()
                    if not line: continue
                    try: data = json.loads(line)
                    except: continue
                    if data.get('class') == 'TPV' and data.get('mode', 0) >= 2:
                        print(f'[GPS] TPV lat={data.get("lat")} lon={data.get("lon")} mode={data.get("mode")}', file=sys.stderr, flush=True)
                        self._publish(data)
                err = proc.stderr.read()
                if err: print(f'[GPS] SSH stderr: {err[:200]}', file=sys.stderr, flush=True)
                try: os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                except: pass
                print('[GPS] 断开，3秒后重连', file=sys.stderr, flush=True)
            except Exception as e:
                print(f'[GPS] 异常: {e}', file=sys.stderr, flush=True)
            time.sleep(3)

    def _publish(self, data):
        now = self.get_clock().now().to_msg()
        fix = NavSatFix()
        fix.header.stamp = now
        fix.header.frame_id = 'gps_link'
        fix.latitude = data.get('lat', float('nan'))
        fix.longitude = data.get('lon', float('nan'))
        fix.altitude = data.get('alt', float('nan'))
        fix.status.status = 0 if data.get('mode', 0) >= 3 else -1
        fix.status.service = 1
        eph = data.get('eph', 1.0)
        epv = data.get('epv', eph)
        for i in (0, 4, 8):
            fix.position_covariance[i] = (epv if i == 8 else eph) ** 2
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.pub_fix.publish(fix)
        vel = TwistStamped()
        vel.header.stamp = now
        vel.header.frame_id = 'gps_link'
        vel.twist.linear.x = data.get('speed', 0.0) or 0.0
        track = data.get('track', 0.0) or 0.0
        vel.twist.angular.z = track * 0.0174533
        self.pub_vel.publish(vel)

    def destroy_node(self):
        self.running = False
        super().destroy_node()

def main():
    rclpy.init()
    node = GpsBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
