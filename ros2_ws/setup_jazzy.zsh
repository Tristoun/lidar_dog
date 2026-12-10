#!/usr/bin/env zsh
# Portable — chemins relatifs à ros2_ws.
# Défaut ROS 2 = Jazzy (override : ROS_DISTRO=foxy source setup.zsh)
#
#   source <repo>/setup.zsh
#   source <repo>/ros2_ws/setup.zsh
#
# Force CYCLONEDDS_URI vers cyclonedds_wifi_host.xml (ignore cdr2027 / autre projet).
# Met à jour NetworkInterface address = IP wifi 192.168.23.x du PC si dispo.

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
if [[ ! -f "$WS/install/setup.zsh" && ! -f "$WS/install/setup.bash" ]]; then
  echo "ERREUR: build manquant — cd $WS && colcon build --packages-select go2_perception --symlink-install" >&2
  return 1 2>/dev/null || exit 1
fi

export LIDAR_DOG_WS="$WS"
# Host PC lab = Jazzy ; Jetson = Foxy
: "${ROS_DISTRO:=jazzy}"

if [[ -f "/opt/ros/$ROS_DISTRO/setup.zsh" ]]; then
  source "/opt/ros/$ROS_DISTRO/setup.zsh"
elif [[ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  source "/opt/ros/$ROS_DISTRO/setup.bash"
else
  echo "ERREUR: /opt/ros/$ROS_DISTRO introuvable (installe ROS 2 $ROS_DISTRO)" >&2
  return 1 2>/dev/null || exit 1
fi

# install/setup.* selon shell
if [[ -n "${ZSH_VERSION:-}" && -f "$WS/install/setup.zsh" ]]; then
  source "$WS/install/setup.zsh"
else
  source "$WS/install/setup.bash"
fi

# --- DDS : écrase un CYCLONEDDS_URI d'un autre workspace (ex. cdr2027 .234) ---
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="file://$WS/cyclonedds_wifi_host.xml"

# Aligne NetworkInterface address sur l'IP wifi locale 192.168.23.x
_host_ip="$(
  ip -4 -o addr show scope global 2>/dev/null \
    | awk '/10\.31\.59\./ {print $4; exit}' \
    | cut -d/ -f1
)"
if [[ -z "${_host_ip}" ]]; then
  _host_ip="$(
    ip -4 -o addr show scope global 2>/dev/null \
      | awk '/192\.168\.23\./ {print $4; exit}' \
      | cut -d/ -f1
  )"
fi
if [[ -n "${_host_ip}" ]]; then
  _xml="$WS/cyclonedds_wifi_host.xml"
  _cur="$(sed -n 's/.*NetworkInterface address=\"\([^\"]*\)\".*/\1/p' "$_xml" | head -1)"
  if [[ -n "${_cur}" && "${_cur}" != "${_host_ip}" ]]; then
    sed -i "s/NetworkInterface address=\"${_cur}\"/NetworkInterface address=\"${_host_ip}\"/" "$_xml"
    echo "cyclonedds: NetworkInterface ${_cur} → ${_host_ip}"
  fi
else
  echo "WARN: pas d'IP wifi 10.31.59.x / 192.168.23.x — vérifie cyclonedds_wifi_host.xml" >&2
fi

_peer="$(sed -n 's/.*Peer address=\"\([^\"]*\)\".*/\1/p' "$WS/cyclonedds_wifi_host.xml" | head -1)"
_iface="$(sed -n 's/.*NetworkInterface address=\"\([^\"]*\)\".*/\1/p' "$WS/cyclonedds_wifi_host.xml" | head -1)"

echo "lidar_dog ready · ros=$ROS_DISTRO · domain=$ROS_DOMAIN_ID · rmw=$RMW_IMPLEMENTATION"
echo "  LIDAR_DOG_WS=$LIDAR_DOG_WS"
echo "  CYCLONEDDS_URI=$CYCLONEDDS_URI"
echo "  host=${_iface:-?} → robot=${_peer:-?}"

unset _this _resolved _host_ip _xml _cur _peer _iface
