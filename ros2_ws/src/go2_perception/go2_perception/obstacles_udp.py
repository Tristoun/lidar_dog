#!/usr/bin/env python3
"""UDP obstacles from Jetson (Foxy) → ROS topics on host (localhost / Foxglove).

Listens :5012 JSON and republishes:
  type=obstacles → /go2/obstacles, /go2/obstacle_markers, front_*
  type=lidar_pick → /go2/lidar_pick_markers (+ pose)
"""
from __future__ import annotations

import json
import socket
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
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
        self.pub_pick_pose = self.create_publisher(
            PoseStamped, "/go2/lidar_pick_target", 10
        )
        self.pub_pick_markers = self.create_publisher(
            MarkerArray, "/go2/lidar_pick_markers", 10
        )

        self._stop = False
        self._thread = threading.Thread(target=self._udp_loop, name="obstacles_udp")
        self._thread.daemon = True
        self._thread.start()
        self.get_logger().info(
            "écoute UDP :%d → obstacles + lidar_pick markers"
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
            typ = str(msg.get("type") or "")
            if typ == "obstacles":
                self._publish(msg)
            elif typ in ("lidar_pick", "pick_cluster"):
                self._publish_pick(msg)
        try:
            sock.close()
        except OSError:
            pass

    def _publish_pick(self, msg: dict):
        frame = str(msg.get("frame_id") or self.frame_default)
        header = Header()
        header.stamp.sec = int(msg.get("stamp_sec", 0))
        header.stamp.nanosec = int(msg.get("stamp_nanosec", 0))
        if header.stamp.sec == 0 and header.stamp.nanosec == 0:
            header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame

        marr = MarkerArray()
        clear = Marker()
        clear.header = header
        clear.ns = "go2_lidar_pick"
        clear.id = 0
        clear.action = Marker.DELETEALL
        marr.markers.append(clear)

        # Prior caméra (jaune) si présent
        if "prior_x" in msg and "prior_y" in msg:
            px = float(msg["prior_x"])
            py = float(msg["prior_y"])
            prior = Marker()
            prior.header = header
            prior.ns = "go2_lidar_pick"
            prior.id = 10
            prior.type = Marker.SPHERE
            prior.action = Marker.ADD
            prior.pose.position.x = px
            prior.pose.position.y = py
            prior.pose.position.z = 0.12
            prior.pose.orientation.w = 1.0
            prior.scale.x = prior.scale.y = prior.scale.z = 0.12
            prior.color.r, prior.color.g, prior.color.b, prior.color.a = (
                1.0,
                0.9,
                0.1,
                0.7,
            )
            prior.lifetime.sec = 8
            marr.markers.append(prior)

        found = bool(msg.get("found", False))
        if found:
            x = float(msg.get("x", 0.0))
            y = float(msg.get("y", 0.0))
            z = float(msg.get("z", 0.0))
            n = int(msg.get("n", 0))

            ps = PoseStamped()
            ps.header = header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = z
            ps.pose.orientation.w = 1.0
            self.pub_pick_pose.publish(ps)

            sphere = Marker()
            sphere.header = header
            sphere.ns = "go2_lidar_pick"
            sphere.id = 1
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = x
            sphere.pose.position.y = y
            sphere.pose.position.z = max(0.05, z)
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.16
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = (
                0.05,
                0.95,
                1.0,
                0.95,
            )
            sphere.lifetime.sec = 8
            marr.markers.append(sphere)

            text = Marker()
            text.header = header
            text.ns = "go2_lidar_pick"
            text.id = 2
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = x
            text.pose.position.y = y
            text.pose.position.z = max(0.05, z) + 0.14
            text.pose.orientation.w = 1.0
            text.scale.z = 0.08
            text.color.r = text.color.g = text.color.b = 1.0
            text.color.a = 1.0
            text.text = "lidar pick n=%d" % n
            text.lifetime.sec = 8
            marr.markers.append(text)

        self.pub_pick_markers.publish(marr)
        self.get_logger().info(
            "lidar_pick found=%s" % found
            + (
                " xyz=(%.2f,%.2f,%.2f)"
                % (float(msg.get("x", 0)), float(msg.get("y", 0)), float(msg.get("z", 0)))
                if found
                else ""
            )
        )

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
