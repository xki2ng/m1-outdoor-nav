#!/usr/bin/env python3
"""Publish static TFs: imu_link→body and body→rslidar_head."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
import math

def main():
    rclpy.init()
    node = Node('m1_static_tfs')
    broadcaster = StaticTransformBroadcaster(node)

    tfs = []

    # imu_link → body (Airy96 IMU mount offset)
    t = TransformStamped()
    t.header.stamp = node.get_clock().now().to_msg()
    t.header.frame_id = 'imu_link'
    t.child_frame_id = 'body'
    t.transform.translation.x = -0.404
    t.transform.translation.y = 0.0
    t.transform.translation.z = 0.038
    t.transform.rotation.x = 0.0
    t.transform.rotation.y = 0.0
    t.transform.rotation.z = 0.0
    t.transform.rotation.w = 1.0
    tfs.append(t)

    # body → rslidar_head (LiDAR head orientation R_y(90°))
    t = TransformStamped()
    t.header.stamp = node.get_clock().now().to_msg()
    t.header.frame_id = 'body'
    t.child_frame_id = 'rslidar_head'
    t.transform.translation.x = 0.0
    t.transform.translation.y = 0.0
    t.transform.translation.z = 0.0
    t.transform.rotation.x = 0.0
    t.transform.rotation.y = -0.7071  # sin(-90°/2) Cartographer: inverse of FAST-LIO extrinsic_R
    t.transform.rotation.z = 0.0
    t.transform.rotation.w = 0.7071   # cos(-90°/2)
    tfs.append(t)

    broadcaster.sendTransform(tfs)
    node.get_logger().info('Static TFs published: imu_link→body, body→rslidar_head')

    rclpy.spin(node)

if __name__ == '__main__':
    main()
