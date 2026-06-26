#!/bin/bash
# M1 FAST-LIO 一键部署脚本
# 启动: Zenoh雷达桥接 + FAST-LIO + Foxglove bridge + 静态TF

set -e

LOG_DIR=/tmp/fastlio_deploy
mkdir -p "$LOG_DIR"

echo "========================================="
echo "  M1 FAST-LIO 一键部署"
echo "  $(date)"
echo "========================================="

# 1. Kill 旧进程
echo "[1/5] 清理旧进程..."
pkill -f zenoh_lidar_bridge.py 2>/dev/null || true
pkill -f fastlio_mapping 2>/dev/null || true
pkill -f foxglove_bridge 2>/dev/null || true
pkill -f "static_transform_publisher.*rslidar_head" 2>/dev/null || true
pkill -f "static_transform_publisher.*base_link" 2>/dev/null || true
sleep 2
echo "      已清理"

# 2. 静态 TF
echo "[2/5] 启动静态 TF..."
source /opt/ros/humble/setup.bash

# body → rslidar_head: identity (LiDAR+IMU co-located, extrinsic_R handles rotation)
ros2 run tf2_ros static_transform_publisher \
    0 0 0  0 0 0 1  body rslidar_head \
    &> "$LOG_DIR/tf_rslidar.log" &

# body → base_link: 雷达后方40cm, 无旋转
ros2 run tf2_ros static_transform_publisher \
    -0.4043 0 0.0377  0 0 0 1  body base_link \
    &> "$LOG_DIR/tf_baselink.log" &

sleep 1
echo "      body→rslidar_head: identity ✓"
echo "      body→base_link: (-0.4043, 0, 0.0377) ✓"

# 3. Zenoh 雷达桥接
echo "[3/5] 启动 Zenoh 雷达桥接..."
export LD_LIBRARY_PATH=/opt/ros/humble/lib:$LD_LIBRARY_PATH
nohup python3.10 /home/nvidia/m1_outdoor_nav/scripts/zenoh_lidar_bridge.py \
    &> "$LOG_DIR/zenoh_bridge.log" &
sleep 3
echo "      Zenoh → /livox/lidar + /livox/imu ✓"

# 4. FAST-LIO
echo "[4/5] 启动 FAST-LIO..."
source /home/nvidia/m1_ws/install/setup.bash
nohup ros2 run fast_lio fastlio_mapping \
    --ros-args --params-file /home/nvidia/m1_ws/install/fast_lio/share/fast_lio/config/m1_airy96.yaml \
    &> "$LOG_DIR/fastlio.log" &
sleep 5
echo "      FAST-LIO 启动中... (等待 IMU 初始化)"

# 5. Foxglove bridge
echo "[5/5] 启动 Foxglove bridge (端口 8765)..."
nohup ros2 run foxglove_bridge foxglove_bridge \
    --ros-args -p port:=8765 \
    &> "$LOG_DIR/foxglove.log" &
sleep 2

echo ""
echo "========================================="
echo "  部署完成 ✓"
echo "========================================="
echo "  Foxglove:   ws://$(hostname -I | awk '{print $1}'):8765"
echo "  Display frame: camera_init"
echo "  日志目录:    $LOG_DIR"
echo ""
echo "  检查状态:"
echo "    ros2 topic hz /livox/lidar"
echo "    ros2 topic echo /Odometry --once"
echo "========================================="
