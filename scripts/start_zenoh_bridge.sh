#!/bin/bash
# M1 户外导航 - 传感器数据桥接启动脚本
# 将 Airy96 LiDAR + IMU 从机器人 Zenoh 桥接到 ROS2 CycloneDDS

set -e

echo "=== M1 Navigation Sensor Bridge ==="

# 1. 添加路由到机器人 Zenoh 子网
echo "[1/3] 添加路由 192.168.144.0/24 via 192.168.168.168..."
sudo ip route add 192.168.144.0/24 via 192.168.168.168 2>/dev/null || echo "  路由已存在"

# 验证机器人连通
echo "[2/3] 验证连接..."
if ping -c 1 -W 2 192.168.144.144 &>/dev/null; then
    echo "  ✅ Zenoh Router 可达"
else
    echo "  ❌ 无法连接 192.168.144.144，检查机器人是否通电"
    exit 1
fi

# 3. 启动 zenoh-bridge-dds
echo "[3/3] 启动 Zenoh → DDS 桥接..."
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0

ros2 run zenoh_bridge_dds zenoh_bridge_dds \
    --connect tcp/192.168.144.144:7447 \
    --domain 0 &

BRIDGE_PID=$!
echo "  Bridge PID: $BRIDGE_PID"

sleep 3

# 验证 ROS2 话题
echo ""
echo "=== 检查话题 ==="
ros2 topic list 2>/dev/null | grep -E "rslidar|imu" || echo "  等待话题出现..."

echo ""
echo "=== Bridge 运行中，Ctrl+C 停止 ==="
trap "kill $BRIDGE_PID 2>/dev/null; echo '已停止'" EXIT
wait $BRIDGE_PID
