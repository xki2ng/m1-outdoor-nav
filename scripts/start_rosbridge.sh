#!/bin/bash
# Rosbridge launcher — uses standard ROS2 setup + project messages
# Force system Python 3.10 to avoid Hermes venv contamination
export PATH=/usr/bin:$PATH
source /opt/ros/humble/setup.bash
source /home/nvidia/m1_outdoor_nav/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
nohup ros2 launch rosbridge_server rosbridge_websocket_launch.xml > /tmp/rosbridge.log 2>&1 &
echo $!
disown
