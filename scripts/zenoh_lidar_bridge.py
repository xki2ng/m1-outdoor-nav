#!/usr/bin/env python3.10
"""Zenoh→ROS2 bridge: IMU rescale + voxel downsample."""

import struct
import time
import zenoh
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Imu

ZENOH_ROUTER = "tcp/192.168.144.144:7447"
ZENOH_DOMAIN = "66"
VOXEL_LEAF = 0.10  # meters (0.1m for more matching points)


def _field_offset(fields, name):
    for f in fields:
        if f.name == name:
            return f.offset
    return None


def downsample_voxel(msg: PointCloud2, leaf: float) -> PointCloud2:
    """Spatial-hash voxel downsample: keep 1 point per voxel, preserve all fields."""
    step = msg.point_step
    data = msg.data
    n = len(data) // step  # total points (handles both organized and unorganized)
    if n == 0:
        return msg

    ox = _field_offset(msg.fields, 'x')
    oy = _field_offset(msg.fields, 'y')
    oz = _field_offset(msg.fields, 'z')
    if ox is None or oy is None or oz is None:
        return msg

    voxel = {}
    kept = []
    for i in range(n):
        base = i * step
        x = struct.unpack_from('f', data, base + ox)[0]
        y = struct.unpack_from('f', data, base + oy)[0]
        z = struct.unpack_from('f', data, base + oz)[0]
        # Skip NaN/inf points (can happen at scan boundaries)
        if x != x or y != y or z != z:
            continue
        k = (int(x / leaf), int(y / leaf), int(z / leaf))
        if k not in voxel:
            voxel[k] = True
            kept.append(i)

    out = PointCloud2()
    out.header = msg.header
    out.height = 1
    out.width = len(kept)
    out.fields = msg.fields
    out.is_bigendian = msg.is_bigendian
    out.point_step = step
    out.row_step = len(kept) * step
    out.is_dense = msg.is_dense
    out.data = b''.join(data[i * step:(i + 1) * step] for i in kept)
    return out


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
        self.get_logger().info(f"Zenoh bridge voxel={VOXEL_LEAF}m -> /livox/lidar + /livox/imu")

        self._pc_count = 0
        self._pc_raw = 0
        self._imu_count = 0
        self._last_log = time.time()

    def _on_data(self, sample):
        key = str(sample.key_expr)
        payload = sample.payload.to_bytes()
        if "PointCloud2" in key:
            try:
                msg = deserialize_message(payload, PointCloud2)
                self._pc_raw += msg.width * max(msg.height, 1)
                msg = downsample_voxel(msg, VOXEL_LEAF)
                self._lidar_pub.publish(msg)
                self._pc_count += 1
            except Exception as e:
                self.get_logger().error(f"PC error: {e}", throttle_duration_sec=10)
        elif "Imu" in key:
            try:
                msg = deserialize_message(payload, Imu)
                G_TO_MS2 = 9.80665
                ax = msg.linear_acceleration.x * G_TO_MS2
                ay = msg.linear_acceleration.y * G_TO_MS2
                az = msg.linear_acceleration.z * G_TO_MS2
                # R_x(90°): rotate IMU so gravity (native Y) → body Z
                msg.linear_acceleration.x = ax       # X stays X
                msg.linear_acceleration.y = -az      # -Z → Y
                msg.linear_acceleration.z = ay       # Y → Z
                gx = msg.angular_velocity.x
                gy = msg.angular_velocity.y
                gz = msg.angular_velocity.z
                msg.angular_velocity.x = gx          # X stays X
                msg.angular_velocity.y = -gz         # -Z → Y
                msg.angular_velocity.z = gy          # Y → Z
                for i in range(9):
                    msg.linear_acceleration_covariance[i] *= (G_TO_MS2 ** 2)
                self._imu_pub.publish(msg)
                self._imu_count += 1
            except Exception as e:
                self.get_logger().error(f"IMU error: {e}", throttle_duration_sec=10)
        if time.time() - self._last_log > 5.0:
            avg_raw = self._pc_raw // max(self._pc_count, 1)
            self.get_logger().info(
                f"PC:{self._pc_count} (~{avg_raw} pts downsampled) IMU:{self._imu_count} in 5s")
            self._pc_count = 0
            self._pc_raw = 0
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
