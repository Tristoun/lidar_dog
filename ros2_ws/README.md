# Go2 host ROS 2 (Jazzy) — perception + pick trigger

UDP depuis le Jetson (`go2_camera_bridge`) → topics ROS + YOLO + **localisation 3D** + trigger d’approche.

| Flux | UDP | Topic |
|------|-----|--------|
| Color JPEG | `:5007` G2JP | `/go2/camera/image/compressed` |
| Depth colormap | `:5008` G2DP | `/go2/camera/depth_color/compressed` |
| Depth raw z16 zlib | `:5009` G2DZ | (interne → deproject) |
| Intrinsics | `:5009` G2IN | `/go2/camera/camera_info` |
| Pick command → robot | `:5010` | `/go2/pick_sequence` (Bool) |
| Pick status ← robot | `:5011` | `/go2/pick_status` |

Détections :
- `/go2/detections` — JSON 2D (+ `position` xyz si depth OK)
- `/go2/detections_3d` — `vision_msgs/Detection3DArray`
- `/go2/detection_markers` — MarkerArray (Foxglove / RViz)

## Build / launch (PC)

```bash
source ~/Documents/ECE/lidar_dog/setup.zsh
cd ~/Documents/ECE/lidar_dog/ros2_ws
colcon build --packages-select go2_perception
source install/setup.zsh   # ou re-source setup.zsh
ros2 launch go2_perception perception.launch.py
# toggles : enable_cam_tf / enable_perception / enable_pick_trigger / enable_foxglove
#   ros2 launch go2_perception perception.launch.py enable_foxglove:=true
```

## Tracks + déclencher approche + séquence D1 v2

Un objet n’est **validé** qu’après **≥ 3 s** de vue continue (`/go2/tracked_objects`).
Les tracks confirmés restent en mémoire (~60 s) même hors FOV (odom robot via UDP).
L’association tolère un changement de profondeur (robot qui avance) : matching par
direction caméra / distance odom.

```bash
ros2 topic echo /go2/tracked_objects
# Foxglove / RViz — Fixed Frame = base_link :
#   /go2/memory_markers  (vert=validé visible, orange=mémoire hors FOV, bleu=en cours)
ros2 topic pub --once /go2/pick_sequence std_msgs/msg/Bool "{data: true}"
```

Annuler : `{data: false}` · suivi : `ros2 topic echo /go2/pick_status`

## Robot (Jetson)

```bash
source ~/pfe_ws/install/setup.bash
# caméra
ros2 launch go2_camera_bridge camera.launch.py
# bras
ros2 launch d1_arm d1.launch.py
# approche + séquence (ne pas lancer path_follower en même temps)
ros2 launch go2_pick pick.launch.py
```
