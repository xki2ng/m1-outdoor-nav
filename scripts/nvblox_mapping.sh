#!/bin/bash
# nvblox mapping control: on/off/reset
set -e
source /opt/ros/humble/setup.bash

case "${1:-}" in
  on)
    ros2 param set /laser_mapping publish.map_en true
    ros2 param set /laser_mapping publish.scan_publish_en true
    ros2 param set /laser_mapping publish.dense_publish_en true
    ros2 param set /laser_mapping publish.scan_bodyframe_pub_en true
    echo "nvblox mapping: ON"
    ;;
  off)
    ros2 param set /laser_mapping publish.map_en false
    ros2 param set /laser_mapping publish.scan_publish_en false
    ros2 param set /laser_mapping publish.dense_publish_en false
    ros2 param set /laser_mapping publish.scan_bodyframe_pub_en false
    echo "nvblox mapping: OFF (frozen)"
    ;;
  reset)
    echo "Killing nvblox..."
    pkill -f nvblox_fastlio_node 2>/dev/null
    sleep 1
    echo "Restarting nvblox..."
    source /home/nvidia/m1_ws/install/setup.bash
    nohup ros2 run nvblox_fastlio_bridge nvblox_fastlio_node \
      --ros-args --params-file /home/nvidia/m1_ws/src/nvblox_fastlio_bridge/config/m1_airy96_nvblox.yaml \
      > /tmp/nvblox.log 2>&1 &
    sleep 2
    ros2 param set /laser_mapping publish.map_en true
    ros2 param set /laser_mapping publish.scan_publish_en true
    ros2 param set /laser_mapping publish.dense_publish_en true
    ros2 param set /laser_mapping publish.scan_bodyframe_pub_en true
    echo "nvblox mapping: RESET (TSDF cleared, started fresh)"
    ;;
  *)
    echo "Usage: nvblox_mapping {on|off|reset}"
    exit 1
    ;;
esac
