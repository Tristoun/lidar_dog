#!/usr/bin/env zsh
# Usage (même terminal que foxglove / perception) :
#   source ~/Documents/ECE/lidar_dog/ros2_ws/setup.zsh
#
# Puis :
#   ros2 launch go2_perception perception.launch.py
#   ros2 run foxglove_bridge foxglove_bridge

WS="/home/tristan/Documents/ECE/lidar_dog/ros2_ws"

source /opt/ros/jazzy/setup.zsh
source "$WS/install/setup.zsh"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
# Host wifi = .74 (PAS .234 = autre projet cdr2027 / wifi_bridge.xml)
export CYCLONEDDS_URI=file:///home/tristan/pfe_ws/scripts/cyclonedds_wifi_host.xml

echo "lidar_dog ready · domain=$ROS_DOMAIN_ID · rmw=$RMW_IMPLEMENTATION"
echo "  CYCLONEDDS_URI=$CYCLONEDDS_URI"
echo "  ws=$WS"
