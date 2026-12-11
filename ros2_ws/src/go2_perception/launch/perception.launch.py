"""Host PC — perception / pick / TF / foxglove.

Chemins relatifs à ros2_ws (portable sur tout PC).
IP hardcodées à adapter — voir commentaires + README.

  source …/lidar_dog/setup.zsh   # ou ros2_ws/setup.zsh
  ros2 launch go2_perception perception.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------------------------------------------------------------------------
# Flags (True/False) — aussi surchargeables en CLI :
#   enable_cam_tf / enable_perception / enable_pick_trigger /
#   enable_obstacles / enable_foxglove
# ---------------------------------------------------------------------------
ENABLE_CAM_TF = "true"
ENABLE_PERCEPTION = "true"
ENABLE_PICK_TRIGGER = "true"
ENABLE_OBSTACLES = "true"   # UDP :5012 → /go2/obstacle_* + front_*
ENABLE_CMD_VEL = "true"     # UDP :5014 → /cmd_vel
ENABLE_FOXGLOVE = "false"
# ---------------------------------------------------------------------------
# IP (à changer si besoin) — aussi dans cyclonedds_wifi_host.xml + robot Jetson
ROBOT_IP = "10.42.0.1"  # Jetson hotspot go2_wifi
# ---------------------------------------------------------------------------


def _ros2_ws_root():
    """ros2_ws : LIDAR_DOG_WS (setup.zsh) ou relatif au fichier launch."""
    env = os.environ.get("LIDAR_DOG_WS")
    if env and os.path.isfile(os.path.join(env, "cyclonedds_wifi_host.xml")):
        return os.path.abspath(env)
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.abspath(os.path.join(here, "..", "..", "..")),  # src/.../launch
        os.path.abspath(os.path.join(here, "..", "..", "..", "..", "..")),  # install
    ]
    for cand in candidates:
        if os.path.isfile(os.path.join(cand, "cyclonedds_wifi_host.xml")):
            return cand
    return candidates[0]


_WS = _ros2_ws_root()
# Toujours le XML lidar_dog — ignore un CYCLONEDDS_URI d'un autre projet
# (ex. cdr2027 wifi_bridge.xml → 192.168.23.234 inexistant ici).
_CYCLONE = "file://" + os.path.join(_WS, "cyclonedds_wifi_host.xml")
_VENV = os.path.join(_WS, ".venv_perception")
_VENV_PY = os.path.join(_VENV, "bin", "python")
if not os.path.isfile(_VENV_PY):
    _VENV_PY = "python3"


def generate_launch_description():
    share = get_package_share_directory("go2_perception")
    model = os.path.join(share, "models", "taco_yolov8s.pt")
    path = os.path.join(_VENV, "bin") + ":" + os.environ.get("PATH", "")

    enable_cam_tf = LaunchConfiguration("enable_cam_tf")
    enable_perception = LaunchConfiguration("enable_perception")
    enable_pick_trigger = LaunchConfiguration("enable_pick_trigger")
    enable_obstacles = LaunchConfiguration("enable_obstacles")
    enable_cmd_vel = LaunchConfiguration("enable_cmd_vel")
    enable_foxglove = LaunchConfiguration("enable_foxglove")

    return LaunchDescription([
        DeclareLaunchArgument("enable_cam_tf", default_value=ENABLE_CAM_TF),
        DeclareLaunchArgument("enable_perception", default_value=ENABLE_PERCEPTION),
        DeclareLaunchArgument(
            "enable_pick_trigger", default_value=ENABLE_PICK_TRIGGER
        ),
        DeclareLaunchArgument("enable_obstacles", default_value=ENABLE_OBSTACLES),
        DeclareLaunchArgument("enable_cmd_vel", default_value=ENABLE_CMD_VEL),
        DeclareLaunchArgument("enable_foxglove", default_value=ENABLE_FOXGLOVE),

        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("CYCLONEDDS_URI", _CYCLONE),
        SetEnvironmentVariable("PATH", path),

        Node(
            condition=IfCondition(enable_cam_tf),
            package="tf2_ros",
            executable="static_transform_publisher",
            name="go2_front_camera_tf",
            arguments=[
                "--x", "0.30",
                "--y", "0.0",
                "--z", "0.08",
                "--roll", "-1.5708",
                "--pitch", "0.0",
                "--yaw", "-1.5708",
                "--frame-id", "base_link",
                "--child-frame-id", "camera_color_optical_frame",
            ],
        ),
        Node(
            condition=IfCondition(enable_perception),
            package="go2_perception",
            executable="perception",
            name="go2_perception",
            output="screen",
            prefix=f"{_VENV_PY} -u",
            parameters=[{
                "udp_port": 5007,
                "depth_udp_port": 5008,
                "depth_raw_port": 5009,
                "dets_udp_port": 5016,
                "enable_depth": False,
                "enable_raw_depth": False,
                # Jetson YOLO@960 → G2DT JSON; PC republish only
                "edge_mode": True,
                "enable_yolo": False,
                "model_path": model,
                "imgsz": 960,
                "conf": 0.25,
                "publish_annotated": True,
                "min_depth": 0.25, # both cams (color and depth) dont see before ~50cm in real life
                "max_depth": 8.0,
                "depth_margin": 0.15, # fraction of the bbox size
                "frame_id": "camera_color_optical_frame",
                "marker_scale": 0.12,
            }],
        ),
        Node(
            condition=IfCondition(enable_pick_trigger),
            package="go2_perception",
            executable="pick_trigger",
            name="go2_pick_trigger",
            output="screen",
            parameters=[{
                "robot_ip": ROBOT_IP,
                "robot_udp_port": 5010,
                "status_udp_port": 5011,
                "gui_ip": "127.0.0.1",
                "gui_udp_port": 5013,
                # Repo root (parent of ros2_ws) — visible pour le GUI lidar_viewer
                "collections_csv": os.path.join(
                    os.path.dirname(_WS), "collections.csv"
                ),
                "geo_origin_lat": 48.8566,
                "geo_origin_lon": 2.3522,
                "min_conf": 0.25,
                "confirm_sec": 3.0,
                "coast_sec": 60.0,
                # Dès détection → stop robot → confirmer → pick (sinon reprise)
                "stop_to_validate": True,
                "require_patrol": True,
                # Mémoire pendant la patrouille → fire auto quand proche
                "auto_trigger": True,
                "auto_trigger_dist": 1.0,
                "auto_trigger_min_dist": 0.10,
                # Après grab+recul : re-détecte (disparu=OK, sinon retry≤2 puis blacklist)
                "verify_enable": True,
                "verify_settle_sec": 1.5,
                "verify_window_sec": 2.5,
                "verify_match_dist": 0.90,
                "max_pick_attempts": 2,
                "verify_timeout_sec": 12.0,
                "failed_match_dist": 0.80,
            }],
        ),
        # Jetson go2_obstacles → UDP :5012 (évite DDS Foxy↔Jazzy)
        Node(
            condition=IfCondition(enable_obstacles),
            package="go2_perception",
            executable="obstacles_udp",
            name="go2_obstacles_udp",
            output="screen",
            parameters=[{
                "udp_port": 5012,
                "frame_id": "base_link",
            }],
        ),
        # Feedback robot → /go2/cmd_vel ; teleop /cmd_vel → Jetson :5015
        Node(
            condition=IfCondition(enable_cmd_vel),
            package="go2_perception",
            executable="cmd_vel_udp",
            name="go2_cmd_vel_udp",
            output="screen",
            parameters=[{
                "udp_port": 5014,
                "cmd_vel_topic": "/go2/cmd_vel",
                "robot_ip": ROBOT_IP,
                "teleop_udp_port": 5015,
                "forward_teleop": True,
            }],
        ),
        Node(
            condition=IfCondition(enable_foxglove),
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
        ),
    ])
