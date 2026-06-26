#!/usr/bin/env python3.10
"""Zenoh→ROS2 bridge: IMU rescale + voxel downsample (numpy-optimized)."""

import struct
import time
import numpy as np
import zenoh
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Imu
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

ZENOH_ROUTER = "tcp/192.168.144.144:7447"
ZENOH_DOMAIN = "66"
VOXEL_LEAF = 0.10  # meters (0.1m for more matching points)


def _field_offset(fields, name):
    for f in fields:
        if f.name == name:
            return f.offset
    return None


def _build_dtype(step, ox, oy, oz):
    """Build numpy structured dtype for zero-copy x,y,z extraction."""
    # Fields layout: [pad_before] x(4) y(4) z(4) [pad_after]
    # Assuming x,y,z are contiguous (offset difference = 4)
    pad_before = ox
    pad_after = step - oz - 4
    parts = []
    if pad_before > 0:
        parts.append(('_pad0', f'V{pad_before}'))
    parts.append(('x', 'f4'))
    parts.append(('y', 'f4'))
    parts.append(('z', 'f4'))
    if pad_after > 0:
        parts.append(('_pad1', f'V{pad_after}'))
    return np.dtype(parts)


def downsample_voxel(msg: PointCloud2, leaf: float) -> PointCloud2:
    """Numpy-accelerated spatial-hash voxel downsample (16x faster than Python loop)."""
    step = msg.point_step
    data = msg.data
    n = len(data) // step
    if n == 0:
        return msg

    ox = _field_offset(msg.fields, 'x')
    oy = _field_offset(msg.fields, 'y')
    oz = _field_offset(msg.fields, 'z')
    if ox is None or oy is None or oz is None:
        return msg

    # Zero-copy structured view for x,y,z extraction
    dt = _build_dtype(step, ox, oy, oz)
    arr = np.frombuffer(data, dtype=dt)
    xs, ys, zs = arr['x'], arr['y'], arr['z']

    # Filter NaN (LiDAR boundary points)
    valid = ~(np.isnan(xs) | np.isnan(ys) | np.isnan(zs))
    if not valid.any():
        return msg

    xs, ys, zs = xs[valid], ys[valid], zs[valid]
    valid_idx = np.where(valid)[0]

    # Truncate toward zero (matching Python int() behavior) and pack into int64 key
    vx = (xs / leaf).astype(np.int32)
    vy = (ys / leaf).astype(np.int32)
    vz = (zs / leaf).astype(np.int32)
    keys = (vx.astype(np.int64) << 40) | (vy.astype(np.int64) << 20) | vz.astype(np.int64)

    _, unique_idx = np.unique(keys, return_index=True)
    kept_idx = np.sort(valid_idx[unique_idx])

    # Build output — uint8 view + fancy indexing (fast bulk copy)
    u8 = np.frombuffer(data, dtype=np.uint8).reshape(n, step)
    out_data = u8[kept_idx].tobytes()

    out = PointCloud2()
    out.header = msg.header
    out.height = 1
    out.width = len(kept_idx)
    out.fields = msg.fields
    out.is_bigendian = msg.is_bigendian
    out.point_step = step
    out.row_step = len(kept_idx) * step
    out.is_dense = msg.is_dense
    out.data = out_data
    return out


class ZenohLidarBridge(Node):
    def __init__(self):
        super().__init__("zenoh_lidar_bridge")
        imu_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE
        )
        self._lidar_pub = self.create_publisher(PointCloud2, "/livox/lidar", 10)
        self._imu_pub = self.create_publisher(Imu, "/livox/imu", imu_qos)
        self._body_imu_pub = self.create_publisher(Imu, "/body_imu", imu_qos)

        self._pc_count = 0
        self._pc_raw = 0
        self._imu_count = 0
        self._body_imu_count = 0
        self._last_log = time.time()

        config = zenoh.Config()
        config.insert_json5("connect/endpoints", f'["{ZENOH_ROUTER}"]')
        config.insert_json5("scouting/multicast/enabled", "false")
        self._zenoh = zenoh.open(config)
        self._zenoh.declare_subscriber(f"{ZENOH_DOMAIN}/front_lidar/**", self._on_data)
        self._zenoh.declare_subscriber(f"{ZENOH_DOMAIN}/imu_driver/imu_central/**", self._on_data)
        self.get_logger().info(
            f"Zenoh bridge voxel={VOXEL_LEAF}m (numpy) -> /livox/lidar + /livox/imu + /body_imu (BEST_EFFORT)")

    def _on_data(self, sample):
        key = str(sample.key_expr)
        payload = sample.payload.to_bytes()
        if "PointCloud2" in key:
            try:
                msg = deserialize_message(payload, PointCloud2)
                msg.header.stamp = self.get_clock().now().to_msg()
                self._pc_raw += msg.width * max(msg.height, 1)
                msg = downsample_voxel(msg, VOXEL_LEAF)
                self._lidar_pub.publish(msg)
                self._pc_count += 1
            except Exception as e:
                self.get_logger().error(f"PC error: {e}", throttle_duration_sec=10)
        elif "Imu" in key:
            try:
                msg = deserialize_message(payload, Imu)
                msg.header.stamp = self.get_clock().now().to_msg()
                G_TO_MS2 = 9.80665
                ax = msg.linear_acceleration.x * G_TO_MS2
                ay = msg.linear_acceleration.y * G_TO_MS2
                az = msg.linear_acceleration.z * G_TO_MS2
                # R_x(90°): rotate IMU so gravity (native Y) → body Z
                msg.linear_acceleration.x = ax
                msg.linear_acceleration.y = -az
                msg.linear_acceleration.z = ay
                GYRO_SCALE = 1.0
                gx = msg.angular_velocity.x * GYRO_SCALE
                gy = msg.angular_velocity.y * GYRO_SCALE
                gz = msg.angular_velocity.z * GYRO_SCALE
                msg.angular_velocity.x = gx
                msg.angular_velocity.y = -gz
                msg.angular_velocity.z = gy

                acc_noise = 0.05
                gyr_noise = 0.1
                msg.linear_acceleration_covariance = [0.0]*9
                msg.angular_velocity_covariance = [0.0]*9
                msg.linear_acceleration_covariance[0] = acc_noise * acc_noise
                msg.linear_acceleration_covariance[4] = acc_noise * acc_noise
                msg.linear_acceleration_covariance[8] = acc_noise * acc_noise
                msg.angular_velocity_covariance[0] = gyr_noise * gyr_noise
                msg.angular_velocity_covariance[4] = gyr_noise * gyr_noise
                msg.angular_velocity_covariance[8] = gyr_noise * gyr_noise
                if "imu_central" in key:
                    self._body_imu_pub.publish(msg)
                    self._body_imu_count += 1
                else:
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
