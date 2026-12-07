"""Host PC — perception / pick / TF / foxglove.

Active ou coupe chaque nœud en changeant les flags ENABLE_* ci-dessous
(True/False), ou en ligne de commande :

  ros2 launch go2_perception perception.launch.py enable_yolo_node:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------------------------------------------------------------------------
# Flags (édite ici / commente mentalement) — surchargés par les args launch
# ---------------------------------------------------------------------------
ENABLE_CAM_TF = "true"          # TF base_link → camera_color_optical_frame
ENABLE_PERCEPTION = "true"      # UDP JPEG + YOLO + Detection3D
ENABLE_PICK_TRIGGER = "true"    # tracks + /go2/pick_sequence + /go2/arm_reset
ENABLE_FOXGLOVE = "false"       # foxglove_bridge (optionnel)
# ---------------------------------------------------------------------------

_CYCLONE = "file:///home/tristan/pfe_ws/scripts/cyclonedds_wifi_host.xml"
_VENV = "/home/tristan/Documents/ECE/lidar_dog/ros2_ws/.venv_perception"
_VENV_PY = os.path.join(_VENV, "bin", "python")


def generate_launch_description():
    share = get_package_share_directory("go2_perception")
    model = os.path.join(share, "models", "taco_yolov8s.pt")
    path = os.path.join(_VENV, "bin") + ":" + os.environ.get("PATH", "")

    enable_cam_tf = LaunchConfiguration("enable_cam_tf")
    enable_perception = LaunchConfiguration("enable_perception")
    enable_pick_trigger = LaunchConfiguration("enable_pick_trigger")
    enable_foxglove = LaunchConfiguration("enable_foxglove")

    return LaunchDescription([
        DeclareLaunchArgument("enable_cam_tf", default_value=ENABLE_CAM_TF),
        DeclareLaunchArgument("enable_perception", default_value=ENABLE_PERCEPTION),
        DeclareLaunchArgument(
            "enable_pick_trigger", default_value=ENABLE_PICK_TRIGGER
        ),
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
                "enable_depth": True,
                "enable_raw_depth": True,
                "enable_yolo": True,
                "model_path": model,
                "imgsz": 640,
                "conf": 0.35,
                "publish_annotated": True,
                "min_depth": 0.15,
                "max_depth": 4.0,
                "depth_margin": 0.15,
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
                "robot_ip": "192.168.23.251",
                "robot_udp_port": 5010,
                "status_udp_port": 5011,
                "min_conf": 0.35,
                "confirm_sec": 3.0,
                "coast_sec": 60.0,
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
