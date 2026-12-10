#!/usr/bin/env bash
# Propage PC_IP / ROBOT_IP dans lidar_dog (perception, cyclone, GUI défaut).
#
# Usage:
#   source n/a — exécuter:
#   ./ros2_ws/scripts/apply_network.sh
#   PC_IP=10.42.0.42 ROBOT_IP=10.42.0.1 ./ros2_ws/scripts/apply_network.sh
#   ./ros2_ws/scripts/apply_network.sh --from-hotspot
set -euo pipefail

WS="$(cd "$(dirname "$0")/.." && pwd)"
REPO="$(cd "$WS/.." && pwd)"
ENV_FILE="${NETWORK_ENV:-$WS/config/network.env}"

if [[ ! -f "$ENV_FILE" ]]; then
  echo "ERREUR: $ENV_FILE introuvable" >&2
  exit 1
fi

_OV_PC="${PC_IP-}"
_OV_ROBOT="${ROBOT_IP-}"
_HAD_PC=0
_HAD_ROBOT=0
[[ -n "${PC_IP+x}" ]] && _HAD_PC=1
[[ -n "${ROBOT_IP+x}" ]] && _HAD_ROBOT=1

set -a
# shellcheck disable=SC1090
source "$ENV_FILE"
set +a

FROM_HOTSPOT=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --from-hotspot) FROM_HOTSPOT=1; shift ;;
    --pc=*) PC_IP="${1#*=}"; _HAD_PC=1; _OV_PC="$PC_IP"; shift ;;
    --robot=*) ROBOT_IP="${1#*=}"; _HAD_ROBOT=1; _OV_ROBOT="$ROBOT_IP"; shift ;;
    *) echo "option inconnue: $1" >&2; exit 1 ;;
  esac
done

if [[ "$_HAD_PC" -eq 1 && -n "${_OV_PC}" ]]; then
  PC_IP="$_OV_PC"
fi
if [[ "$_HAD_ROBOT" -eq 1 && -n "${_OV_ROBOT}" ]]; then
  ROBOT_IP="$_OV_ROBOT"
fi

if [[ "$FROM_HOTSPOT" -eq 1 ]]; then
  if [[ "$_HAD_ROBOT" -eq 0 ]]; then
    ROBOT_IP="${HOTSPOT_ROBOT_IP:-10.42.0.1}"
  fi
  _local="$(ip -4 -o addr show scope global 2>/dev/null | awk '/10\.42\.0\./ {print $4; exit}' | cut -d/ -f1 || true)"
  if [[ "$_HAD_PC" -eq 0 && -n "${_local:-}" ]]; then
    PC_IP="$_local"
  elif [[ "$_HAD_PC" -eq 0 && -z "${PC_IP:-}" ]]; then
    PC_IP="$(ip -4 -o addr show scope global 2>/dev/null | awk '/10\.31\.59\./ {print $4; exit} /192\.168\.23\./ {print $4; exit}' | cut -d/ -f1 || true)"
  fi
fi

# Auto PC_IP depuis l'interface locale si encore vide
if [[ -z "${PC_IP:-}" ]]; then
  PC_IP="$(ip -4 -o addr show scope global 2>/dev/null | awk '/10\.31\.59\./ {print $4; exit} /10\.42\.0\./ {print $4; exit}' | cut -d/ -f1 || true)"
fi

: "${PC_IP:?PC_IP manquant}"
: "${ROBOT_IP:?ROBOT_IP manquant}"

if [[ "$PC_IP" == *XX* || "$PC_IP" == *xx* || "$ROBOT_IP" == *XX* || "$ROBOT_IP" == *xx* ]]; then
  echo "ERREUR: IP placeholder invalide (ex. 10.42.0.XX)." >&2
  echo "  Exemple: PC_IP=10.42.0.199 ROBOT_IP=10.42.0.1 $0" >&2
  exit 1
fi
if ! [[ "$PC_IP" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ && "$ROBOT_IP" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
  echo "ERREUR: PC_IP/ROBOT_IP doivent être des IPv4 (reçu PC=$PC_IP ROBOT=$ROBOT_IP)" >&2
  exit 1
fi

echo "[apply_network/pc] PC_IP=$PC_IP  ROBOT_IP=$ROBOT_IP"

_tmp="$(mktemp)"
awk -v pc="$PC_IP" -v rob="$ROBOT_IP" '
  /^PC_IP=/ { print "PC_IP=" pc; next }
  /^ROBOT_IP=/ { print "ROBOT_IP=" rob; next }
  { print }
' "$ENV_FILE" > "$_tmp"
mv "$_tmp" "$ENV_FILE"

# perception launch
if [[ -f "$WS/src/go2_perception/launch/perception.launch.py" ]]; then
  sed -i -E "s/(ROBOT_IP[[:space:]]*=[[:space:]]*[\"'])([^\"]+)([\"'])/\1${ROBOT_IP}\3/" \
    "$WS/src/go2_perception/launch/perception.launch.py"
  echo "  perception.launch.py"
fi

# node defaults
for f in \
  "$WS/src/go2_perception/go2_perception/pick_trigger.py" \
  "$WS/src/go2_perception/go2_perception/cmd_vel_udp.py"
do
  [[ -f "$f" ]] || continue
  sed -i -E "s/(robot_ip[\"'],[[:space:]]*[\"'])([^\"']+)([\"'])/\1${ROBOT_IP}\3/g" "$f"
  echo "  $(basename "$f")"
done

# cyclone
if [[ -f "$WS/cyclonedds_wifi_host.xml" ]]; then
  sed -i -E \
    -e "s/(NetworkInterface address=\")([^\"]+)(\")/\1${PC_IP}\3/g" \
    -e "s/(Peer address=\")([^\"]+)(\")/\1${ROBOT_IP}\3/g" \
    "$WS/cyclonedds_wifi_host.xml"
  echo "  cyclonedds_wifi_host.xml"
fi

# GUI défaut path host
if [[ -f "$REPO/MainWindow.cpp" ]]; then
  sed -i -E "s/(m_robotHostEdit = new QLineEdit\(QStringLiteral\(\")([0-9.]+)(\"\))/\1${ROBOT_IP}\3/" \
    "$REPO/MainWindow.cpp"
  echo "  MainWindow.cpp (rebuild lidar_viewer)"
fi

echo "[apply_network/pc] OK"
echo "  Relance perception + rebuild/relance lidar_viewer si besoin"
echo "  PC_IP=$PC_IP  ROBOT_IP=$ROBOT_IP"
