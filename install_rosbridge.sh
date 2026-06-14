#!/bin/bash
# 安装rosbridge和foxglove

echo "📦 安装ROS Web桥接组件..."
echo ""

sudo apt update
sudo apt install -y ros-humble-rosbridge-server ros-humble-foxglove-bridge

echo ""
echo "✅ 安装完成！"
echo ""
echo "验证安装："
ros2 pkg list | grep -E "rosbridge|foxglove"
