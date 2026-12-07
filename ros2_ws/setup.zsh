#!/usr/bin/env zsh
# Portable — aucun chemin absolu machine-spécifique.
#   source <repo>/setup.zsh          # symlink → ros2_ws/setup.zsh
#   source <repo>/ros2_ws/setup.zsh
#
# Puis :
#   ros2 launch go2_perception perception.launch.py
#   ros2 run foxglove_bridge foxglove_bridge
#
# IP PC / Jetson : éditer ros2_ws/cyclonedds_wifi_host.xml (voir README).

if [[ -n "${ZSH_VERSION:-}" ]]; then
  _this="${(%):-%N}"
  WS="$(cd "$(dirname "${_this:A}")" && pwd)"
else
  _this="${BASH_SOURCE[0]}"
  _resolved="$(readlink -f "$_this" 2>/dev/null || echo "$_this")"
  WS="$(cd "$(dirname "$_resolved")" && pwd)"
fi

if [[ ! -f "$WS/cyclonedds_wifi_host.xml" ]]; then
  echo "ERREUR: cyclonedds_wifi_host.xml introuvable dans $WS" >&2
  return 1 2>/dev/null || exit 1
fi
if [[ ! -f "$WS/install/setup.zsh" ]]; then
  echo "ERREUR: build manquant — cd $WS && colcon build --packages-select go2_perception --symlink-install" >&2
  return 1 2>/dev/null || exit 1
fi

export LIDAR_DOG_WS="$WS"

source /opt/ros/jazzy/setup.zsh
source "$WS/install/setup.zsh"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="file://$WS/cyclonedds_wifi_host.xml"

echo "lidar_dog ready · domain=$ROS_DOMAIN_ID · rmw=$RMW_IMPLEMENTATION"
echo "  LIDAR_DOG_WS=$LIDAR_DOG_WS"
echo "  CYCLONEDDS_URI=$CYCLONEDDS_URI"
