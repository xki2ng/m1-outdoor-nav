#!/usr/bin/env python3.10
"""Zenoh→ROS2 bridge: LiDAR-native → ROS via R_y(+90°)."""
import time
import zenoh
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Imu
from sensor_msgs_py import point_cloud2 as pc2
import numpy as np

ZENOH_ROUTER = "tcp/192.168.144.144:7447"
ZENOH_DOMAIN = "66"

# LiDAR: X=left, Y=up, Z=forward  →  ROS: X=forward, Y=left, Z=up
# R: (x,y,z)_L → (z, x, y)_R
def _rot_imu(msg: Imu) -> Imu:
    ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z
    msg.linear_acceleration.x =  az   # forward
    msg.linear_acceleration.y =  ax   # left
    msg.linear_acceleration.z =  ay   # up (gravity → +Z)

    wx, wy, wz = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z
    msg.angular_velocity.x =  wz
    msg.angular_velocity.y =  wx
    msg.angular_velocity.z =  wy
    return msg


def _rot_pc(msg: PointCloud2) -> PointCloud2:
    pts = pc2.read_points_numpy(msg)
    if len(pts) == 0:
        return msg
    xl, yl, zl = pts['x'].copy(), pts['y'].copy(), pts['z'].copy()
    pts['x'] = zl    # ROS x = LiDAR z (fwd)
    pts['y'] = xl    # ROS y = LiDAR x (left)
    pts['z'] = yl    # ROS z = LiDAR y (up)
    return pc2.create_cloud(msg.header, msg.fields, pts)


class ZenohLidarBridge(Node):
    def __init__(self):
        super().__init__("zenoh_lidar_bridge")
        self._lidar_pub = self.create_publisher(PointCloud2, "/livox/lidar", 10)
        self._imu_pub = self.create_publisher(Imu, "/livox/imu", 10)

        config = zenoh.Config()
        config.insert_json5("connect/endpoints", f'["{ZENOH_ROUTER}"]')
        config.insert_json5("scouting/multicast/enabled", "false")
        self._zenoh = zenoh.open(config)
        self._zenoh.declare_subscriber(f"{ZENOH_DOMAIN}/front_lidar/**", self._on_data)
        self.get_logger().info(f"🟢 Zenoh bridge → LiDAR→ROS R_y+90°")

        self._pc_count = 0
        self._imu_count = 0
        self._last_log = time.time()

    def _on_data(self, sample):
        key = str(sample.key_expr)
        payload = sample.payload.to_bytes()
        if "PointCloud2" in key:
            try:
                msg = deserialize_message(payload, PointCloud2)
                self._lidar_pub.publish(_rot_pc(msg))
                self._pc_count += 1
            except Exception as e:
                self.get_logger().error(f"PC rot error: {e}", throttle_duration_sec=10)
        elif "Imu" in key:
            try:
                msg = deserialize_message(payload, Imu)
                self._imu_pub.publish(_rot_imu(msg))
                self._imu_count += 1
            except Exception as e:
                self.get_logger().error(f"IMU rot error: {e}", throttle_duration_sec=10)
        if time.time() - self._last_log > 5.0:
            self.get_logger().info(f"📡 PC:{self._pc_count} IMU:{self._imu_count} in 5s")
            self._pc_count = 0
            self._imu_count = 0
            self._last_log = time.time()


def main():
    rclpy.init()
    node = ZenohLidarBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
