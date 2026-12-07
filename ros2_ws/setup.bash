#!/usr/bin/env bash
# Portable — chemins relatifs à ros2_ws.
# Défaut ROS 2 = Foxy (override : ROS_DISTRO=jazzy source setup.bash)
#
#   source <repo>/ros2_ws/setup.bash
#
# IP : éditer cyclonedds_wifi_host.xml + ROBOT_IP (voir README).

_this="${BASH_SOURCE[0]}"
_resolved="$(readlink -f "$_this" 2>/dev/null || echo "$_this")"
WS="$(cd "$(dirname "$_resolved")" && pwd)"

if [[ ! -f "$WS/cyclonedds_wifi_host.xml" ]]; then
  echo "ERREUR: cyclonedds_wifi_host.xml introuvable dans $WS" >&2
  return 1 2>/dev/null || exit 1
fi
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "ERREUR: build manquant — cd $WS && colcon build --packages-select go2_perception --symlink-install" >&2
  return 1 2>/dev/null || exit 1
fi

export LIDAR_DOG_WS="$WS"
: "${ROS_DISTRO:=foxy}"

if [[ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  echo "ERREUR: /opt/ros/$ROS_DISTRO introuvable (installe ROS 2 $ROS_DISTRO)" >&2
  return 1 2>/dev/null || exit 1
fi
source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$WS/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="file://$WS/cyclonedds_wifi_host.xml"

echo "lidar_dog ready · ros=$ROS_DISTRO · domain=$ROS_DOMAIN_ID · rmw=$RMW_IMPLEMENTATION"
echo "  LIDAR_DOG_WS=$LIDAR_DOG_WS"
echo "  CYCLONEDDS_URI=$CYCLONEDDS_URI"
