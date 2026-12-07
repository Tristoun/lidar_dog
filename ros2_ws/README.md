# Go2 host — perception + pick (ROS 2 Jazzy)

Repo : https://github.com/Tristoun/lidar_dog.git

Scripts **portables** (chemins relatifs à `ros2_ws`). Les **IP sont hardcodées** : à adapter sur chaque machine.

---

## ⚠️ IP à changer (obligatoire si ce n’est pas le lab actuel)

| Où | Quoi | Défaut actuel |
|----|------|----------------|
| `ros2_ws/cyclonedds_wifi_host.xml` | `NetworkInterface address` = **IP wifi du PC** | `192.168.23.74` |
| idem | `Peer address` = **IP Jetson** | `192.168.23.251` |
| `perception.launch.py` → `ROBOT_IP` | Jetson (UDP pick) | `192.168.23.251` |
| **Côté robot** `go2_bringup/.../robot.launch.py` | `pc_ip` + `status_host` = IP du PC | `192.168.23.74` |

Vérifier l’IP PC : `ip -4 addr` · ping Jetson : `ping 192.168.23.251`

---

## Ports UDP

| Flux | Port | Sens |
|------|------|------|
| Color JPEG | 5007 | Jetson → PC |
| Depth colormap | 5008 | Jetson → PC |
| Depth raw + intrinsics | 5009 | Jetson → PC |
| Pick command | 5010 | PC → Jetson |
| Pick status | 5011 | Jetson → PC |

---

## PC — 1ʳᵉ install

```bash
git clone https://github.com/Tristoun/lidar_dog.git
cd lidar_dog/ros2_ws
```

### Prérequis
- Ubuntu + ROS 2 **Jazzy**
```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-foxglove-bridge \
  ros-jazzy-vision-msgs ros-jazzy-tf2-ros
```
- Même Wi‑Fi que le chien (`192.168.23.0/24` en lab)

### Éditer les IP
1. `cyclonedds_wifi_host.xml` → ton IP PC + IP Jetson  
2. `src/go2_perception/launch/perception.launch.py` → `ROBOT_IP` si besoin

### Venv YOLO
```bash
cd ros2_ws
python3 -m venv .venv_perception
source .venv_perception/bin/activate
pip install -U pip ultralytics opencv-python-headless numpy
deactivate
```

### Build
```bash
cd ros2_ws
source /opt/ros/jazzy/setup.zsh
colcon build --packages-select go2_perception --symlink-install
```

---

## PC — lancer (chaque fois)

```bash
cd /chemin/vers/lidar_dog
source setup.zsh          # ou : source ros2_ws/setup.zsh
# attendu :
#   LIDAR_DOG_WS=…/ros2_ws
#   CYCLONEDDS_URI=file://…/ros2_ws/cyclonedds_wifi_host.xml

ros2 launch go2_perception perception.launch.py

# autre terminal (même source setup.zsh) :
ros2 run foxglove_bridge foxglove_bridge
```

Foxglove : Fixed Frame = `base_link` · markers `/go2/memory_markers`.

### Trigger pick
Track validé ≥ 3 s (vert) :
```bash
ros2 topic pub --once /go2/pick_sequence std_msgs/msg/Bool "{data: true}"
ros2 topic echo /go2/pick_status
```
Annuler : `{data: false}`.

---

## Jetson (Unitree)

Si le PC reste en **`192.168.23.74`** → rien à changer :
```bash
source /opt/ros/foxy/setup.bash
source ~/pfe_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=$HOME/cyclonedds_ws/cyclonedds.xml
export LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib:$LD_LIBRARY_PATH

ros2 launch go2_bringup robot.launch.py
```

Si **autre PC / autre IP** : dans `robot.launch.py` mets `pc_ip` et `status_host` = IP du nouveau PC, puis :
```bash
cd ~/pfe_ws && colcon build --packages-select go2_bringup --symlink-install
```

---

## Ordre
1. Chien allumé · `ping <JETSON_IP>`
2. Jetson : `robot.launch.py`
3. PC : `source setup.zsh` → perception → Foxglove
4. Image OK → `pick_sequence`

**Piège** : lancer sans `setup.zsh` → mauvais Cyclone / domain.
