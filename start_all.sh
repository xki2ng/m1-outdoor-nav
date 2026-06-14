#!/bin/bash
# M1 完整启动脚本：rosbridge + controller
set -e

export PATH=/usr/bin:$PATH
source /opt/ros/humble/setup.bash
source ~/m1_outdoor_nav/install/setup.bash
export LD_LIBRARY_PATH=/home/nvidia/genisom_robot_sdk/lib/aarch64:$LD_LIBRARY_PATH

echo "=== 清理旧进程 ==="
pkill -f rosbridge_websocket 2>/dev/null || true
pkill -f m1_full_controller 2>/dev/null || true
pkill -f rosapi_node 2>/dev/null || true
sleep 2

echo "=== 启动 rosbridge ==="
ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
ROSBRIDGE_PID=$!
sleep 3

echo "=== 启动 M1 controller ==="
ros2 run m1_sdk_controller m1_full_controller &
CONTROLLER_PID=$!
sleep 5

echo "=== 等待就绪 ==="
sleep 3

echo "=== 启用传感器 ==="
ros2 service call /set_lux_config std_srvs/srv/SetBool "{data: true}" 2>&1
ros2 service call /set_mc_config std_srvs/srv/SetBool "{data: true}" 2>&1
ros2 service call /set_joint_state_config std_srvs/srv/SetBool "{data: true}" 2>&1

echo "=== 验证 ==="
ros2 topic list | grep -E "lux|mc|joint"

echo ""
echo "✅ 全部就绪: rosbridge(ws://localhost:9090), controller, 传感器已启用"
echo "   rosbridge PID: $ROSBRIDGE_PID"
echo "   controller PID: $CONTROLLER_PID"
echo ""
echo "打开 WebUI: file:///home/nvidia/m1_outdoor_nav/webui/index.html"

wait
