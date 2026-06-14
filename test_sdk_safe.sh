#!/bin/bash
# M1 SDK控制器 - 安全测试脚本
# 只测试连接、站立和数据发布，不移动机器人

set -e

cd ~/m1_outdoor_nav
source install/setup.bash

echo "=================================="
echo "  M1 SDK控制器 - 安全测试"
echo "=================================="
echo ""
echo "⚠️  本测试不会移动机器人"
echo "⚠️  只测试连接、站立和数据发布"
echo ""
read -p "按Enter继续..."

echo ""
echo "1️⃣  启动SDK控制器节点..."
echo "   (将在后台运行，10秒后自动检查)"
echo ""

# 后台启动节点
ros2 launch m1_sdk_controller m1_sdk_controller.launch.py &
CONTROLLER_PID=$!

echo "   节点PID: $CONTROLLER_PID"
echo "   等待初始化..."
sleep 10

echo ""
echo "2️⃣  检查节点是否运行..."
if ps -p $CONTROLLER_PID > /dev/null; then
    echo "   ✅ 节点运行中"
else
    echo "   ❌ 节点启动失败"
    exit 1
fi

echo ""
echo "3️⃣  检查topic发布..."

# 检查odom
echo -n "   /odom: "
timeout 3 ros2 topic hz /odom --once 2>/dev/null && echo "✅" || echo "❌ 未发布"

# 检查battery
echo -n "   /battery_state: "
timeout 3 ros2 topic hz /battery_state --once 2>/dev/null && echo "✅" || echo "❌ 未发布"

echo ""
echo "4️⃣  查看里程计数据 (5秒)..."
timeout 5 ros2 topic echo /odom --once 2>/dev/null | head -20 || echo "   ⚠️  无数据"

echo ""
echo "5️⃣  查看电池状态 (5秒)..."
timeout 5 ros2 topic echo /battery_state --once 2>/dev/null || echo "   ⚠️  无数据"

echo ""
echo "=================================="
echo "  测试完成"
echo "=================================="
echo ""
echo "选项："
echo "  1) 让机器人站立 (安全)"
echo "  2) 停止测试"
echo ""
read -p "选择 [1/2]: " choice

if [ "$choice" = "1" ]; then
    echo ""
    echo "🤖 调用站立服务..."
    ros2 service call /stand_up std_srvs/srv/Trigger
    
    echo ""
    echo "✅ 站立命令已发送"
    echo "   观察机器人是否站起"
    echo ""
    read -p "按Enter继续..."
fi

echo ""
echo "🛑 停止SDK控制器..."
kill $CONTROLLER_PID 2>/dev/null || true
wait $CONTROLLER_PID 2>/dev/null || true

echo "✅ 测试结束"
