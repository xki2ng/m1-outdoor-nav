#!/usr/bin/env python3
"""Run on NX: subscribe /rtk_pvh, send lat/lon as JSON over TCP to Jetson."""
import json, socket, time, threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from robots_dog_msgs.msg import UniRtkPvh

JETSON_IP = "192.168.168.50"
JETSON_PORT = 9999


class RtkTcpBridge(Node):
    def __init__(self):
        super().__init__("rtk_tcp_bridge")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub = self.create_subscription(
            UniRtkPvh, "/rtk_pvh", self.cb, qos
        )
        self.latest = None
        self.sock = None
        self._connect()
        self.timer = self.create_timer(0.5, self.send_loop)  # 2 Hz

    def _connect(self):
        while True:
            try:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.connect((JETSON_IP, JETSON_PORT))
                self.get_logger().info(f"✅ 已连接 Jetson {JETSON_IP}:{JETSON_PORT}")
                return
            except Exception:
                self.sock = None
                time.sleep(3)

    def cb(self, msg: UniRtkPvh):
        self.latest = msg

    def send_loop(self):
        if self.latest is None:
            return
        try:
            bn = self.latest.bestnav
            data = {
                "lat": bn.latitude_deg,
                "lon": bn.longitude_deg,
                "alt": bn.altitude_m,
                "pos_type": int(bn.pos_type),
                "status": int(bn.p_sol_status),
                "heading": self.latest.heading.heading_deg,
                "svs": int(bn.svs_num),
                "sol_age": bn.sol_age_s,
            }
            line = json.dumps(data) + "\n"
            self.sock.sendall(line.encode())
        except (BrokenPipeError, ConnectionResetError, OSError):
            self.get_logger().warn("TCP 断连，重连中…")
            self._connect()


def main():
    rclpy.init()
    node = RtkTcpBridge()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
