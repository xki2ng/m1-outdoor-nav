#!/bin/bash
# Mapping start/stop control
# Usage: mapping_control [on|off]

if [ "$1" = "off" ]; then
    ros2 param set /laser_mapping publish.map_en false
    ros2 param set /laser_mapping publish.scan_publish_en false
    ros2 param set /laser_mapping publish.dense_publish_en false
    ros2 param set /laser_mapping publish.scan_bodyframe_pub_en false
    echo "建图已暂停（/Laser_map + /cloud_registered 停止发布）"
elif [ "$1" = "on" ]; then
    ros2 param set /laser_mapping publish.map_en true
    ros2 param set /laser_mapping publish.scan_publish_en true
    ros2 param set /laser_mapping publish.dense_publish_en true
    ros2 param set /laser_mapping publish.scan_bodyframe_pub_en true
    echo "建图已继续"
else
    echo "Usage: mapping_control on|off"
    exit 1
fi
