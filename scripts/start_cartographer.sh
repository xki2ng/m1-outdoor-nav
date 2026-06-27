#!/bin/bash
# M1 Cartographer 3D SLAM — 启动脚本
# 用法: bash start_cartographer.sh

set -e

# === 环境 ===
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/nvidia/.ros/cyclonedds.xml
export ROS_DOMAIN_ID=66

CONFIG_DIR=/home/nvidia/m1_outdoor_nav/config

echo "=== 1. Terminating old instances ==="
pkill -9 -f cartographer_node 2>/dev/null || true
pkill -9 -f static_transform_publisher 2>/dev/null || true
sleep 2

echo "=== 2. Static TFs ==="
# map→odom (identity initially)
ros2 run tf2_ros static_transform_publisher \
  0 0 0  0 0 0 1  map odom &
# imu_link→body (IMU mount offset to body center)
ros2 run tf2_ros static_transform_publisher \
  0 0 0  0 0 0 1  imu_link body &
# body→rslidar_head (LiDAR orientation R_y(+90°) — from FAST-LIO config)
ros2 run tf2_ros static_transform_publisher \
  0 0 0  0 0.7071 0 0.7071  body rslidar_head &
sleep 1

echo "=== 3. Cartographer Node ==="
ros2 run cartographer_ros cartographer_node \
  --ros-args \
  -p configuration_directory:=$CONFIG_DIR \
  -p configuration_basename:=m1_airy96_3d.lua \
  -r points2:=/livox/lidar \
  -r imu:=/livox/imu \
  2>&1 | tee /tmp/cartographer.log &

sleep 3

echo "=== 4. Occupancy Grid Node (3D→2D for nav) ==="
ros2 run cartographer_ros cartographer_occupancy_grid_node \
  --ros-args \
  -r map:=/cartographer_map \
  -p resolution:=0.05 \
  2>&1 >> /tmp/cartographer.log &

sleep 2

echo "=== 5. Verify ==="
echo "checking topics..."
ros2 topic list | grep -E "submap|cartographer|tracked_pose" || echo "(topics may need a moment)"

echo ""
echo "=== Cartographer 3D SLAM started ==="
echo "  Config: $CONFIG_DIR/m1_airy96_3d.lua"
echo "  Log:    /tmp/cartographer.log"
echo "  Map:    /cartographer_map"
echo "  Pose:   /tracked_pose"
echo ""
echo "Verify with: tail -f /tmp/cartographer.log"
