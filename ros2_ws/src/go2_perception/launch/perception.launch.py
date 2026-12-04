"""Host PC: UDP JPEG/depth from Go2 → ROS topics + YOLO + Detection3D markers."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

# Override shell CYCLONEDDS_URI (cdr2027 = .234 dans wifi_bridge.xml ; Go2 = .74).
_CYCLONE = "file:///home/tristan/pfe_ws/scripts/cyclonedds_wifi_host.xml"

# Isolated YOLO/OpenCV stack (avoids apt cv2 vs user NumPy 2 conflict).
_VENV = "/home/tristan/Documents/ECE/lidar_dog/ros2_ws/.venv_perception"
_VENV_PY = os.path.join(_VENV, "bin", "python")


def generate_launch_description():
    share = get_package_share_directory("go2_perception")
    model = os.path.join(share, "models", "taco_yolov8s.pt")
    path = os.path.join(_VENV, "bin") + ":" + os.environ.get("PATH", "")

    # Caméra avant Go2 → optical frame (Z avant, X droite, Y bas).
    # Approx à mesurer/calibrer ; pour de la précision map/bras → URDF ou TF mesuré.
    cam_tf = Node(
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
    )

    return LaunchDescription([
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("CYCLONEDDS_URI", _CYCLONE),
        SetEnvironmentVariable("PATH", path),
        cam_tf,
        Node(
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
    ])
