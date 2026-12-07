#!/usr/bin/env python3
"""UDP obstacles from Jetson (Foxy) → ROS topics on host (localhost / Foxglove).

Listens :5012 JSON {type:obstacles, ...} and republishes:
  /go2/obstacles
  /go2/obstacle_markers
  /go2/front_blocked
  /go2/front_clearance
  /go2/front_corridor_markers
"""
from __future__ import annotations

import json
import socket
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import Bool, Float32, Header
from visualization_msgs.msg import Marker, MarkerArray


class ObstaclesUdp(Node):
    def __init__(self):
        super().__init__("go2_obstacles_udp")
        p = self.declare_parameter
        self.listen_port = int(p("udp_port", 5012).value)
        self.frame_default = str(p("frame_id", "base_link").value)

        self.pub_poses = self.create_publisher(PoseArray, "/go2/obstacles", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/go2/obstacle_markers", 10)
        self.pub_blocked = self.create_publisher(Bool, "/go2/front_blocked", 10)
        self.pub_clear = self.create_publisher(Float32, "/go2/front_clearance", 10)

        self._stop = False
        self._thread = threading.Thread(target=self._udp_loop, name="obstacles_udp")
        self._thread.daemon = True
        self._thread.start()
        self.get_logger().info(
            "écoute UDP obstacles 0.0.0.0:%d → /go2/obstacle_* + front_*"
            % self.listen_port
        )

    def _bind(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.listen_port))
        sock.settimeout(0.5)
        return sock

    def _udp_loop(self):
        try:
            sock = self._bind()
        except OSError as exc:
            self.get_logger().error("bind UDP :%d : %s" % (self.listen_port, exc))
            return
        while not self._stop:
            try:
                data, _addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                continue
            if msg.get("type") != "obstacles":
                continue
            self._publish(msg)
        try:
            sock.close()
        except OSError:
            pass

    def _publish(self, msg: dict):
        frame = str(msg.get("frame_id") or self.frame_default)
        header = Header()
        header.stamp.sec = int(msg.get("stamp_sec", 0))
        header.stamp.nanosec = int(msg.get("stamp_nanosec", 0))
        header.frame_id = frame

        obstacles = msg.get("obstacles") or []
        grid = float(msg.get("grid_res", 0.20))
        blocked = bool(msg.get("front_blocked", False))
        clearance = float(msg.get("front_clearance", 1.5))

        pa = PoseArray()
        pa.header = header
        for o in obstacles:
            pose = Pose()
            pose.position.x = float(o.get("x", 0.0))
            pose.position.y = float(o.get("y", 0.0))
            pose.position.z = float(o.get("z", 0.0))
            pose.orientation.w = 1.0
            pa.poses.append(pose)
        self.pub_poses.publish(pa)

        marr = MarkerArray()
        clear = Marker()
        clear.header = header
        clear.ns = "go2_obstacles"
        clear.id = 0
        clear.action = Marker.DELETEALL
        marr.markers.append(clear)
        for i, o in enumerate(obstacles):
            m = Marker()
            m.header = header
            m.ns = "go2_obstacles"
            m.id = i + 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(o.get("x", 0.0))
            m.pose.position.y = float(o.get("y", 0.0))
            m.pose.position.z = float(max(0.05, float(o.get("z", 0.0))))
            m.pose.orientation.w = 1.0
            m.scale.x = grid
            m.scale.y = grid
            m.scale.z = 0.25
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.45, 0.05, 0.85
            m.lifetime.sec = 0
            m.lifetime.nanosec = 400000000
            marr.markers.append(m)
        self.pub_markers.publish(marr)

        self.pub_blocked.publish(Bool(data=blocked))
        self.pub_clear.publish(Float32(data=clearance))


def main(args=None):
    rclpy.init(args=args)
    node = ObstaclesUdp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop = True
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
