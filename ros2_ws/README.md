# Go2 host — perception + pick (ROS 2 **Foxy**)

Repo : https://github.com/Tristoun/lidar_dog.git

Côté PC : **Foxy** (défaut). Chemins portables sous `ros2_ws`.  
Override si besoin : `ROS_DISTRO=jazzy source setup.zsh`.

---

## ⚠️ IP à changer

| Où | Champ | Défaut lab |
|----|--------|------------|
| `ros2_ws/cyclonedds_wifi_host.xml` | `NetworkInterface address` = **IP wifi PC** | `192.168.23.74` |
| idem | `Peer address` = **IP Jetson** | `192.168.23.251` |
| `src/go2_perception/launch/perception.launch.py` → `ROBOT_IP` | Jetson | `192.168.23.251` |
| Jetson `go2_bringup/.../robot.launch.py` | `pc_ip` + `status_host` = IP PC | `192.168.23.74` |

```bash
ip -4 addr
ping 192.168.23.251
```

---

## PC — 1ʳᵉ install (Foxy)

```bash
git clone https://github.com/Tristoun/lidar_dog.git
cd lidar_dog/ros2_ws
```

### Prérequis (Ubuntu 20.04 + Foxy)
```bash
sudo apt update
sudo apt install ros-foxy-desktop \
  ros-foxy-rmw-cyclonedds-cpp \
  ros-foxy-vision-msgs ros-foxy-tf2-ros \
  python3-colcon-common-extensions python3-pip python3-venv
# Foxglove (si dispo sur ta distro) :
sudo apt install ros-foxy-foxglove-bridge || true
```

### Éditer les IP
1. `cyclonedds_wifi_host.xml` → ton IP PC + IP Jetson  
2. `ROBOT_IP` dans `perception.launch.py` si besoin

### Venv YOLO
```bash
cd ros2_ws
python3 -m venv .venv_perception
source .venv_perception/bin/activate
pip install -U pip "ultralytics" opencv-python-headless numpy
deactivate
```

### Build
```bash
cd ros2_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select go2_perception --symlink-install
```

---

## PC — utilisation (chaque session)

```bash
cd /chemin/vers/lidar_dog
source setup.bash          # bash (Foxy)
# ou : source setup.zsh    # zsh
# attendu : ros=foxy · LIDAR_DOG_WS=…/ros2_ws · CYCLONEDDS_URI=file://…/cyclonedds_wifi_host.xml

ros2 launch go2_perception perception.launch.py
```

Foxglove (autre terminal, **même** `source setup.bash`) :
```bash
ros2 run foxglove_bridge foxglove_bridge
# Fixed Frame = base_link
# /go2/memory_markers · /go2/camera/image/compressed
# /go2/obstacle_markers · /go2/front_corridor_markers
# /go2/front_blocked · /go2/front_clearance   (UDP :5012 depuis Jetson)
```

### Trigger pick
Track validé ≥ 3 s (marker vert) :
```bash
ros2 topic pub --once /go2/pick_sequence std_msgs/msg/Bool "{data: true}"
ros2 topic echo /go2/pick_status
```
Annuler : `{data: false}`.

---

## Jetson (rappel)

PC en `.74` → OK tel quel :
```bash
ros2 launch go2_bringup robot.launch.py
```
Autre IP PC → changer `pc_ip` / `status_host`, rebuild `go2_bringup`.

---

## Ordre
1. Chien ON · `ping <JETSON>`
2. Jetson : `robot.launch.py`
3. PC : `source setup.bash` → perception → Foxglove
4. `pick_sequence`
