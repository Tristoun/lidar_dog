# Go2 host workspace (lidar_dog)
#   source /path/to/lidar_dog/setup.bash
#   ros2 launch go2_perception perception.launch.py

_LIDAR_DOG_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_LIDAR_DOG_WS="${_LIDAR_DOG_ROOT}/ros2_ws"

_ROS_DISTRO="${ROS_DISTRO:-jazzy}"
if [[ -f "/opt/ros/${_ROS_DISTRO}/setup.bash" ]]; then
  # shellcheck disable=SC1090
  source "/opt/ros/${_ROS_DISTRO}/setup.bash"
else
  echo "[lidar_dog] ERREUR: /opt/ros/${_ROS_DISTRO}/setup.bash introuvable" >&2
  return 1 2>/dev/null || exit 1
fi

if [[ ! -f "${_LIDAR_DOG_WS}/install/setup.bash" ]]; then
  echo "[lidar_dog] ERREUR: ${_LIDAR_DOG_WS}/install/setup.bash manquant — colcon build d'abord" >&2
  return 1 2>/dev/null || exit 1
fi
# shellcheck disable=SC1090
source "${_LIDAR_DOG_WS}/install/setup.bash"

export LIDAR_DOG_WS="${_LIDAR_DOG_WS}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ -f "${_LIDAR_DOG_WS}/cyclonedds_wifi_host.xml" ]]; then
  export CYCLONEDDS_URI="file://${_LIDAR_DOG_WS}/cyclonedds_wifi_host.xml"
fi

echo "[lidar_dog] ros=${ROS_DISTRO} · LIDAR_DOG_WS=${LIDAR_DOG_WS} · CYCLONEDDS_URI=${CYCLONEDDS_URI:-}"
