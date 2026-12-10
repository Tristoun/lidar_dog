# source from ros2_ws
_ROOT="${0:A:h}"
source /opt/ros/jazzy/setup.zsh
source "${_ROOT}/install/setup.zsh"
export LIDAR_DOG_WS="${_ROOT}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ -f "${_ROOT}/cyclonedds_wifi_host.xml" ]]; then
  export CYCLONEDDS_URI="file://${_ROOT}/cyclonedds_wifi_host.xml"
fi
echo "[ros2_ws] ready LIDAR_DOG_WS=${LIDAR_DOG_WS}"
