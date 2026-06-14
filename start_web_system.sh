#!/bin/bash
# M1 Web控制系统 - 完整启动脚本

set -e

echo "🚀 M1 Web控制系统启动中..."
echo ""

# 检查网络
if ! ping -c 1 192.168.168.168 &>/dev/null; then
    echo "❌ 机器人不在线！检查网线连接"
    exit 1
fi

echo "✅ 机器人在线"

# 检查rosbridge
if ! ros2 pkg list 2>/dev/null | grep -q rosbridge; then
    echo "❌ rosbridge未安装！请先运行: bash ~/m1_outdoor_nav/install_rosbridge.sh"
    exit 1
fi

echo "✅ rosbridge已安装"
echo ""

# 终端1: SDK Bridge
echo "启动 SDK Bridge..."
gnome-terminal --title="SDK Bridge" -- bash -c "
    cd ~/m1_outdoor_nav && source install/setup.bash
    echo '🤖 SDK Bridge启动中...'
    ros2 run m1_sdk_bridge_py m1_sdk_full
    exec bash
" &

sleep 3

# 终端2: Zenoh雷达桥接
echo "启动 Zenoh雷达桥接..."
gnome-terminal --title="Zenoh Bridge" -- bash -c "
    cd ~/ros2_ws && source install/setup.bash
    echo '📡 Zenoh桥接启动中...'
    /usr/bin/python3.10 src/m1_nvblox_bridge/scripts/zenoh_lidar_bridge.py
    exec bash
" &

sleep 2

# 终端3: 雷达TF
echo "启动 雷达TF..."
gnome-terminal --title="TF Publishers" -- bash -c "
    cd ~/m1_outdoor_nav && source install/setup.bash
    echo '🎯 TF发布启动中...'
    ros2 run tf2_ros static_transform_publisher 0.4043 0 -0.0377 0 1.5708 0 base_link front_lidar_link &
    ros2 run tf2_ros static_transform_publisher -0.4043 0 -0.0377 0 1.5708 3.1416 base_link rear_lidar_link &
    echo '✅ TF发布已启动'
    exec bash
" &

sleep 2

# 终端4: FAST-LIO
echo "启动 FAST-LIO..."
gnome-terminal --title="FAST-LIO" -- bash -c "
    cd ~/ros2_ws && source install/setup.bash
    echo '🗺️  FAST-LIO启动中...'
    ros2 launch fast_lio mapping.launch.py config_file:=\$(pwd)/src/fast_lio/config/m1_front_airy96.yaml
    exec bash
" &

sleep 5

# 终端5: rosbridge
echo "启动 rosbridge_server..."
gnome-terminal --title="rosbridge" -- bash -c "
    source /opt/ros/humble/setup.bash
    echo '🌐 rosbridge启动中...'
    ros2 launch rosbridge_server rosbridge_websocket_launch.xml
    exec bash
" &

sleep 2

# 终端6: foxglove
echo "启动 foxglove_bridge..."
gnome-terminal --title="foxglove" -- bash -c "
    source /opt/ros/humble/setup.bash
    echo '🦊 Foxglove桥接启动中...'
    ros2 launch foxglove_bridge foxglove_bridge_launch.xml
    exec bash
" &

sleep 2

echo ""
echo "✅ 所有组件已启动！"
echo ""
echo "📊 系统状态："
echo "  ✅ SDK Bridge          - 机器人控制"
echo "  ✅ Zenoh Bridge        - 雷达数据"
echo "  ✅ TF Publishers       - 坐标变换"
echo "  ✅ FAST-LIO            - 定位建图"
echo "  ✅ rosbridge_server    - Web控制接口"
echo "  ✅ foxglove_bridge     - 3D可视化接口"
echo ""
echo "🌐 访问地址："
echo "  • rosbridge:  ws://192.168.168.50:9090"
echo "  • foxglove:   ws://192.168.168.50:8765"
echo ""
echo "🎮 快速测试（命令行）："
echo "  ros2 topic pub --once /cmd_vel geometry_msgs/Twist \"{linear: {x: 0.2}}\""
echo "  ros2 service call /stand_up std_srvs/srv/Trigger"
echo ""
echo "🦊 Foxglove Studio（推荐）："
echo "  1. 打开: https://studio.foxglove.dev"
echo "  2. 连接: ws://192.168.168.50:9090"
echo "  3. 添加3D面板查看点云地图"
echo "  4. 发布/cmd_vel进行遥控"
echo ""
echo "📝 查看运行状态："
echo "  ros2 node list"
echo "  ros2 topic list"
echo "  ros2 topic hz /Odometry"
echo ""
