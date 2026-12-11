# Host ROS 2 — `go2_perception`

Stack **PC** du projet [lidar_dog](https://github.com/Tristoun/lidar_dog) : réception vision/obstacles, tracking, décision de pick, journal CSV.

> Doc globale (architecture, ports UDP, Jetson, limites) :  
> **[`../KIT_TRANSMISSION.md`](../KIT_TRANSMISSION.md)**

---

## Rôle de ce workspace

| Sur le PC (ici) | Sur le Jetson (hors ce repo) |
|-----------------|------------------------------|
| `perception_node` — mode **edge** : preview JPEG + détections UDP | `edge_vision` — YOLO TensorRT imgsz 960 |
| `pick_trigger` — suivi 3 s, validate, auto-pick, verify, CSV, blacklist | `approach_pick` + `d1_sequence_v2` — exécution |
| `obstacles_udp` / `cmd_vel_udp` | `obstacle_node`, `path_follower` |

**ROS 2 Jazzy** sur le PC. Le robot est en **Foxy** → pas de topics ROS transverses ; tout passe en UDP.

YOLO **n’est plus** lancé sur le PC par défaut (`edge_mode:=True`).

---

## IP à configurer (hotspot nominal)

Réseau démo : hotspot Jetson **`go2_wifi`**.

| Fichier | Champ | Valeur type |
|---------|--------|-------------|
| `cyclonedds_wifi_host.xml` | `NetworkInterface address` | IP Wi‑Fi du **PC** (ex. `10.42.0.199`) |
| idem | `Peer address` | Jetson `10.42.0.1` |
| `src/go2_perception/launch/perception.launch.py` | `ROBOT_IP` | `10.42.0.1` |
| Jetson `robot.launch.py` | `pc_ip` / `status_host` / `gui_host` | IP du PC |

```bash
ip -4 addr
ping 10.42.0.1
```

Sans ces IP alignées : pas d’odom GUI, pick soft-lock, ou verify qui ne répond jamais.

---

## Première install (PC)

```bash
git clone https://github.com/Tristoun/lidar_dog.git
cd lidar_dog/ros2_ws
```

### Prérequis

Ubuntu + **ROS 2 Jazzy** :

```bash
sudo apt update
sudo apt install ros-jazzy-desktop \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-vision-msgs ros-jazzy-tf2-ros \
  python3-colcon-common-extensions python3-pip python3-venv
sudo apt install ros-jazzy-foxglove-bridge || true
```

### Venv Python

Même en mode edge, le package importe OpenCV / numpy (et Ultralytics si tu réactives YOLO local) :

```bash
cd ros2_ws
python3 -m venv .venv_perception
source .venv_perception/bin/activate
pip install -U pip opencv-python-headless numpy
# optionnel (YOLO host) : pip install ultralytics
deactivate
```

Puis éditer les IP (tableau ci-dessus).

### Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
# activer le venv si tes shebangs / PYTHONPATH le requièrent
colcon build --packages-select go2_perception --symlink-install
```

---

## Chaque session

Depuis la **racine** du dépôt (pas seulement `ros2_ws`) :

```bash
cd /chemin/vers/lidar_dog
source setup.zsh          # ou setup.bash
# attendu : ros=jazzy · LIDAR_DOG_WS=…/ros2_ws · CYCLONEDDS_URI=…cyclonedds_wifi_host.xml

ros2 launch go2_perception perception.launch.py
```

Ordre démo complet :

1. Chien ON · `ping 10.42.0.1`
2. Jetson : `ros2 launch go2_bringup robot.launch.py`
3. PC : `source setup.zsh` → launch perception ci-dessus
4. GUI `lidar_viewer` (racine du repo) — zone + path + Connected / ESTOP

Collectes : `../collections.csv` + onglet **Collectes** de la GUI.

### Foxglove (optionnel)

Autre terminal, **même** `source setup.zsh` :

```bash
ros2 launch go2_perception perception.launch.py enable_foxglove:=true
# ou : ros2 run foxglove_bridge foxglove_bridge
```

Topics utiles côté host : `/go2/camera/image/compressed`, `/go2/memory_markers`, `/go2/obstacle_markers`, …

### Pick manuel (debug)

En usage normal le pick est **automatique** après validate ≥ 3 s. Forcer :

```bash
ros2 topic pub --once /go2/pick_sequence std_msgs/msg/Bool "{data: true}"
ros2 topic echo /go2/pick_status
```

Annuler : `{data: false}`.

---

## Package — modules principaux

| Module | Rôle |
|--------|------|
| `perception_node.py` | Edge : UDP preview `:5007` + dets `:5016` → topics ROS |
| `pick_trigger.py` | Tracker 3 s, stop-to-validate, UDP pick `:5010`, verify, CSV, blacklist |
| `detection_tracker.py` | Association détections ↔ tracks (odom) |
| `collection_logger.py` | Append `collections.csv` + payload GUI |
| `obstacles_udp.py` | Obstacles Jetson `:5012` → `/go2/obstacle_*` |
| `cmd_vel_udp.py` | Miroir cmd_vel / teleop vers Jetson `:5015` |
| `udp_jpeg.py` | Réassemblage JPEG chunked + magic détections |

Launch : `src/go2_perception/launch/perception.launch.py`  
(`edge_mode:=True`, `ROBOT_IP=10.42.0.1` par défaut).

---

## Jetson (rappel)

Ce dépôt ne contient pas `pfe_ws`. Sur le robot :

```bash
source ~/pfe_ws/scripts/env_foxy.sh
source ~/pfe_ws/install/setup.bash
ros2 launch go2_bringup robot.launch.py
```

Si l’IP PC change : mettre à jour `pc_ip` / `status_host` / `gui_host` dans `robot.launch.py` (et rebuild / symlink si besoin).

---

## Dépannage rapide

| Symptôme | Piste |
|----------|--------|
| GUI jamais *Connected* | Pas d’odom/obstacles UDP → Jetson launch ? IP `gui_host` / firewall ? |
| Pas de détections | `edge_vision` + engine TRT sur Jetson ; PC en `edge_mode` |
| Pick démarre puis soft-lock | IP `ROBOT_IP` / `status_host` ; ports `:5010`/`:5011` |
| `PackageNotFoundError: go2_perception` | `colcon build` + `source setup.zsh` depuis la racine `lidar_dog` |

Plus de détail : [`KIT_TRANSMISSION.md`](../KIT_TRANSMISSION.md).
