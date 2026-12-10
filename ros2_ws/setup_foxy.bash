#!/usr/bin/env bash
# Portable — chemins relatifs à ros2_ws.
# Défaut ROS 2 = Jazzy (override : ROS_DISTRO=foxy source setup.bash)
#
#   source <repo>/ros2_ws/setup.bash
#   source <repo>/setup.bash
#
# Force CYCLONEDDS_URI vers cyclonedds_wifi_host.xml (ignore cdr2027 / autre projet).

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
: "${ROS_DISTRO:=jazzy}"

if [[ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  echo "ERREUR: /opt/ros/$ROS_DISTRO introuvable (installe ROS 2 $ROS_DISTRO)" >&2
  return 1 2>/dev/null || exit 1
fi
source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$WS/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="file://$WS/cyclonedds_wifi_host.xml"

_host_ip="$(
  ip -4 -o addr show scope global 2>/dev/null \
    | awk '/192\.168\.23\./ {print $4; exit}' \
    | cut -d/ -f1
)"
if [[ -n "${_host_ip}" ]]; then
  _xml="$WS/cyclonedds_wifi_host.xml"
  _cur="$(sed -n 's/.*NetworkInterface address=\"\([^\"]*\)\".*/\1/p' "$_xml" | head -1)"
  if [[ -n "${_cur}" && "${_cur}" != "${_host_ip}" ]]; then
    sed -i "s/NetworkInterface address=\"${_cur}\"/NetworkInterface address=\"${_host_ip}\"/" "$_xml"
    echo "cyclonedds: NetworkInterface ${_cur} → ${_host_ip}"
  fi
else
  echo "WARN: pas d'IP 10.31.59.x / 192.168.23.x — vérifie le WiFi / cyclonedds_wifi_host.xml" >&2
fi

_peer="$(sed -n 's/.*Peer address=\"\([^\"]*\)\".*/\1/p' "$WS/cyclonedds_wifi_host.xml" | head -1)"
_iface="$(sed -n 's/.*NetworkInterface address=\"\([^\"]*\)\".*/\1/p' "$WS/cyclonedds_wifi_host.xml" | head -1)"

echo "lidar_dog ready · ros=$ROS_DISTRO · domain=$ROS_DOMAIN_ID · rmw=$RMW_IMPLEMENTATION"
echo "  LIDAR_DOG_WS=$LIDAR_DOG_WS"
echo "  CYCLONEDDS_URI=$CYCLONEDDS_URI"
echo "  host=${_iface:-?} → robot=${_peer:-?}"

unset _this _resolved _host_ip _xml _cur _peer _iface
