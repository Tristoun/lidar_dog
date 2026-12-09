#!/usr/bin/env python3
"""Bidirectional cmd_vel bridge (Jazzy host ↔ Foxy Jetson).

Robot → PC (feedback / Foxglove):
  UDP :5014  {"type":"cmd_vel","vx":..,"vy":..,"vz":..}  →  /go2/cmd_vel

PC teleop_keyboard → Robot:
  /cmd_vel  →  UDP :5015  {"type":"cmd_vel","vx":..,"vy":..,"vz":..}

Ne republie PAS sur /cmd_vel (sinon écrase teleop_keyboard).
"""
from __future__ import annotations

import json
import socket
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CmdVelUdp(Node):
    def __init__(self):
        super().__init__("go2_cmd_vel_udp")
        p = self.declare_parameter
        self.listen_port = int(p("udp_port", 5014).value)
        self.feedback_topic = str(p("cmd_vel_topic", "/go2/cmd_vel").value)
        self.robot_ip = str(p("robot_ip", "192.168.23.251").value)
        self.teleop_udp_port = int(p("teleop_udp_port", 5015).value)
        self.forward_teleop = bool(p("forward_teleop", True).value)

        self.pub = self.create_publisher(Twist, self.feedback_topic, 10)
        self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if self.forward_teleop:
            self.create_subscription(Twist, "/cmd_vel", self.on_teleop, 10)

        self._stop = False
        self._thread = threading.Thread(target=self._udp_loop, name="cmd_vel_udp")
        self._thread.daemon = True
        self._thread.start()
        self.get_logger().info(
            "UDP :%d → %s · teleop /cmd_vel → %s:%d"
            % (
                self.listen_port,
                self.feedback_topic,
                self.robot_ip,
                self.teleop_udp_port,
            )
        )

    def on_teleop(self, msg: Twist):
        if not self.forward_teleop:
            return
        payload = {
            "type": "cmd_vel",
            "vx": float(msg.linear.x),
            "vy": float(msg.linear.y),
            "vz": float(msg.angular.z),
        }
        try:
            raw = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode(
                "utf-8"
            )
            self._tx.sendto(raw, (self.robot_ip, self.teleop_udp_port))
        except (OSError, ValueError):
            pass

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
                data, _addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                continue
            if msg.get("type") != "cmd_vel":
                continue
            tw = Twist()
            tw.linear.x = float(msg.get("vx", 0.0))
            tw.linear.y = float(msg.get("vy", 0.0))
            tw.angular.z = float(msg.get("vz", 0.0))
            self.pub.publish(tw)
        try:
            sock.close()
        except OSError:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelUdp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop = True
        try:
            node._tx.close()
        except OSError:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
