#!/bin/bash
# 紧急停止脚本 - 随时可用

echo "🚨 发送急停命令..."

cd ~/m1_outdoor_nav
source install/setup.bash 2>/dev/null

ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"

echo "✅ 急停已激活"
echo ""
echo "要解除急停，运行："
echo "  ros2 service call /emergency_stop std_srvs/srv/SetBool \"{data: false}\""
