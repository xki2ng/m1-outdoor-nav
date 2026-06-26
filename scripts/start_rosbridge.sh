#!/bin/bash
# Rosbridge launcher — uses standard ROS2 setup + project messages
# Force system Python 3.10, unset any stale DDS config
export PATH=/usr/bin:/opt/ros/humble/bin
unset CYCLONEDDS_URI
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=66

source /opt/ros/humble/setup.bash
source /home/nvidia/m1_outdoor_nav/install/setup.bash

# Use env to pass all env vars explicitly to the background process
nohup env ROS_DOMAIN_ID=66 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 \
    PATH=/usr/bin:/opt/ros/humble/bin \
    ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
    > /tmp/rosbridge.log 2>&1 &
echo $!
disown
