#!/usr/bin/env python3
"""PC trigger + mémoire de tracks.

- Associe les détections 3D (bearing / odom) → validation après 3 s de vue.
- Garde les objets confirmés même hors FOV (approche).
- /go2/pick_sequence Bool → UDP pick au Jetson (pose à jour via odom).
"""
import json
import math
import socket
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from go2_perception.detection_tracker import (
    DetectionTracker,
    odom_to_base,
    optical_to_base,
)


class PickTrigger(Node):
    def __init__(self):
        super().__init__("go2_pick_trigger")
        p = self.declare_parameter
        self.robot_ip = str(p("robot_ip", "192.168.23.251").value)
        self.robot_port = int(p("robot_udp_port", 5010).value)
        self.status_port = int(p("status_udp_port", 5011).value)
        self.min_conf = float(p("min_conf", 0.35).value)
        self.confirm_sec = float(p("confirm_sec", 3.0).value)
        self.coast_sec = float(p("coast_sec", 60.0).value)
        self.prefer_label = str(p("prefer_label", "").value).strip().lower()
        self.allow_unconfirmed = bool(p("allow_unconfirmed", False).value)
        self.marker_scale = float(p("memory_marker_scale", 0.14).value)
        self.marker_frame = str(p("memory_marker_frame", "base_link").value)
        # Pendant la patrouille : mémoire puis déclenchement auto à proximité
        self.auto_trigger = bool(p("auto_trigger", True).value)
        # Fire dès qu'un track mémorisé est à ≤1 m (base_link)
        self.auto_trigger_dist = float(p("auto_trigger_dist", 1.0).value)
        self.auto_trigger_min_dist = float(p("auto_trigger_min_dist", 0.10).value)

        self.tracker = DetectionTracker(
            confirm_sec=self.confirm_sec,
            coast_sec=self.coast_sec,
            min_conf=self.min_conf,
        )
        self._pick_busy = False
        self._sent_track_ids = set()
        self._last_wait_log = 0.0

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._status_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._status_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self._status_sock.bind(("0.0.0.0", self.status_port))
            self._status_sock.settimeout(0.0)
        except OSError as exc:
            self.get_logger().warn("status UDP bind :%d : %s" % (self.status_port, exc))
            self._status_sock = None

        self.status_pub = self.create_publisher(String, "/go2/pick_status", 10)
        self.tracks_pub = self.create_publisher(String, "/go2/tracked_objects", 10)
        self.memory_marker_pub = self.create_publisher(
            MarkerArray, "/go2/memory_markers", 10
        )
        self.create_subscription(String, "/go2/detections", self.on_det, 10)
        self.create_subscription(Bool, "/go2/pick_sequence", self.on_trigger, 10)
        self.create_subscription(Bool, "/go2/arm_reset", self.on_arm_reset, 10)
        self.create_timer(0.1, self._poll_status)
        self.create_timer(0.1, self._publish_tracks)
        self.create_timer(0.2, self._maybe_auto_trigger)

        self.get_logger().info(
            "trigger /go2/pick_sequence → UDP %s:%d · /go2/arm_reset → home · "
            "confirm≥%.1fs · auto_trigger=%s dist≤%.2fm · memory → /go2/memory_markers"
            % (
                self.robot_ip,
                self.robot_port,
                self.confirm_sec,
                self.auto_trigger,
                self.auto_trigger_dist,
            )
        )

    def on_det(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        dets = data.get("detections") or []
        before = {t.track_id: t.confirmed for t in self.tracker.tracks.values()}
        self.tracker.update(dets)
        for tr in self.tracker.tracks.values():
            if tr.confirmed and not before.get(tr.track_id, False):
                self.get_logger().info(
                    "VALIDÉ track=%d %s conf=%.2f (%.1fs)"
                    % (tr.track_id, tr.label, tr.conf, tr.age())
                )
                self.status_pub.publish(
                    String(data="validated id=%d %s" % (tr.track_id, tr.label))
                )

    def on_arm_reset(self, msg):
        if not msg.data:
            return
        self._send({"type": "arm_reset"})
        self.get_logger().info("arm_reset → home envoyé")
        self.status_pub.publish(String(data="arm_reset_sent"))

    def _track_base_xy(self, track):
        """(bx, by, dist) en base_link si possible."""
        if track.frame == "odom" and self.tracker.robot_pose is not None:
            ox, oy, oyaw = self.tracker.robot_pose
            bx, by, _bz = odom_to_base(track.x, track.y, track.z, ox, oy, oyaw)
            return bx, by, math.hypot(bx, by)
        if track.frame == "camera":
            bx, by, _bz = optical_to_base(track.x, track.y, track.z)
            return bx, by, math.hypot(bx, by)
        return track.x, track.y, math.hypot(track.x, track.y)

    def _fire_pick(self, track, reason="manual"):
        payload = self.tracker.pick_payload(track)
        self._send(payload)
        self._pick_busy = True
        self._sent_track_ids.add(int(track.track_id))
        _bx, _by, dist = self._track_base_xy(track)
        self.get_logger().info(
            "pick[%s] track=%d %s frame=%s xyz=(%.2f,%.2f,%.2f) dist=%.2f visible=%s"
            % (
                reason,
                track.track_id,
                track.label,
                payload.get("frame_id"),
                payload["x"],
                payload["y"],
                payload["z"],
                dist,
                track.visible,
            )
        )
        self.status_pub.publish(
            String(
                data="sent id=%d %s dist=%.2f %s"
                % (track.track_id, track.label, dist, reason)
            )
        )

    def _maybe_auto_trigger(self):
        if not self.auto_trigger or self._pick_busy:
            return
        # Tous les tracks confirmés en mémoire (pas seulement le "best")
        cands = [t for t in self.tracker.tracks.values() if t.confirmed]
        if not cands:
            return
        best = None
        best_dist = 1e9
        for tr in cands:
            if int(tr.track_id) in self._sent_track_ids:
                continue
            _bx, _by, dist = self._track_base_xy(tr)
            if dist < best_dist:
                best_dist = dist
                best = tr
        if best is None:
            return
        now = time.monotonic()
        if best_dist > self.auto_trigger_dist:
            if now - self._last_wait_log >= 2.0:
                self._last_wait_log = now
                self.get_logger().info(
                    "mémoire track=%d dist=%.2fm frame=%s odom=%s — attend ≤%.2fm"
                    % (
                        best.track_id,
                        best_dist,
                        best.frame,
                        self.tracker.robot_pose is not None,
                        self.auto_trigger_dist,
                    )
                )
                self.status_pub.publish(
                    String(
                        data="wait_near id=%d dist=%.2f need<=%.2f odom=%s"
                        % (
                            best.track_id,
                            best_dist,
                            self.auto_trigger_dist,
                            self.tracker.robot_pose is not None,
                        )
                    )
                )
            return
        if best_dist < self.auto_trigger_min_dist:
            return
        self._fire_pick(best, reason="auto_near")

    def on_trigger(self, msg):
        if not msg.data:
            self._send({"type": "cancel"})
            self._pick_busy = False
            self.get_logger().info("cancel envoyé")
            return

        track = self.tracker.best_confirmed()
        if track is None and self.allow_unconfirmed:
            cands = list(self.tracker.tracks.values())
            if cands:
                track = max(cands, key=lambda t: (t.hits, t.conf))

        if track is None:
            self.get_logger().error(
                "aucun objet validé (≥%.1fs) — aborted" % self.confirm_sec
            )
            self.status_pub.publish(String(data="no_confirmed_track"))
            return

        self._fire_pick(track, reason="manual")

    def _send(self, payload):
        try:
            raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(raw, (self.robot_ip, self.robot_port))
        except OSError as exc:
            self.get_logger().error("UDP send: %s" % exc)

    def _track_xyz_for_marker(self, tr):
        """Position affichable dans memory_marker_frame (base_link de préférence)."""
        if tr.frame == "odom" and self.tracker.robot_pose is not None:
            ox, oy, oyaw = self.tracker.robot_pose
            return odom_to_base(tr.x, tr.y, tr.z, ox, oy, oyaw)
        if tr.frame == "camera":
            return optical_to_base(tr.x, tr.y, tr.z)
        # déjà stocké comme base-ish / fallback
        return (tr.x, tr.y, tr.z)

    def _make_memory_markers(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        clear = Marker()
        clear.header.stamp = stamp
        clear.header.frame_id = self.marker_frame
        clear.ns = "go2_memory"
        clear.id = 0
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for tr in self.tracker.tracks.values():
            x, y, z = self._track_xyz_for_marker(tr)
            mid = int(tr.track_id) * 2

            sphere = Marker()
            sphere.header.stamp = stamp
            sphere.header.frame_id = self.marker_frame
            sphere.ns = "go2_memory"
            sphere.id = mid + 1
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = float(x)
            sphere.pose.position.y = float(y)
            sphere.pose.position.z = float(z)
            sphere.pose.orientation.w = 1.0
            scale = self.marker_scale * (1.0 if tr.confirmed else 0.7)
            sphere.scale.x = scale
            sphere.scale.y = scale
            sphere.scale.z = scale
            if tr.confirmed:
                # vert vif si visible, orange si en mémoire hors FOV
                if tr.visible:
                    sphere.color.r, sphere.color.g, sphere.color.b = 0.1, 0.95, 0.25
                else:
                    sphere.color.r, sphere.color.g, sphere.color.b = 1.0, 0.55, 0.1
                sphere.color.a = 0.95 if tr.visible else 0.75
            else:
                # candidat en cours de validation — bleu
                sphere.color.r, sphere.color.g, sphere.color.b = 0.2, 0.5, 1.0
                sphere.color.a = 0.55
            sphere.lifetime.sec = 0
            sphere.lifetime.nanosec = 300000000
            arr.markers.append(sphere)

            text = Marker()
            text.header = sphere.header
            text.ns = "go2_memory"
            text.id = mid + 2
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = float(x)
            text.pose.position.y = float(y)
            text.pose.position.z = float(z) + 0.10
            text.pose.orientation.w = 1.0
            text.scale.z = 0.07
            text.color.r = text.color.g = text.color.b = 1.0
            text.color.a = 1.0
            state = (
                "OK"
                if tr.confirmed and tr.visible
                else ("MEM" if tr.confirmed else "…%.1fs" % tr.streak())
            )
            text.text = "id%d %s" % (tr.track_id, state)
            text.lifetime.sec = 0
            text.lifetime.nanosec = 300000000
            arr.markers.append(text)

        return arr

    def _publish_tracks(self):
        tracks = self.tracker.to_json_list()
        self.tracks_pub.publish(
            String(
                data=json.dumps(
                    {
                        "tracks": tracks,
                        "has_odom": self.tracker.robot_pose is not None,
                    },
                    separators=(",", ":"),
                )
            )
        )
        self.memory_marker_pub.publish(self._make_memory_markers())

    def _poll_status(self):
        if self._status_sock is None:
            return
        while True:
            try:
                data, _addr = self._status_sock.recvfrom(4096)
            except (BlockingIOError, InterruptedError, OSError):
                break
            try:
                obj = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                continue
            typ = str(obj.get("type") or "")
            if typ == "odom_pose":
                try:
                    self.tracker.set_robot_pose(
                        float(obj["x"]), float(obj["y"]), float(obj["theta"])
                    )
                except (KeyError, TypeError, ValueError):
                    pass
                continue
            text = str(obj.get("status") or "")
            if text:
                self.status_pub.publish(String(data=text))
                self.get_logger().info("[robot] %s" % text)
                low = text.lower()
                if low.startswith(
                    (
                        "sequence_done",
                        "sequence_exit",
                        "sequence_timeout",
                        "sequence_fail",
                        "idle",
                        "canceled",
                    )
                ):
                    self._pick_busy = False
                elif low.startswith(
                    ("approaching", "approach_done", "sequence_start", "busy")
                ):
                    self._pick_busy = True

    def destroy_node(self):
        try:
            self._sock.close()
        except OSError:
            pass
        if self._status_sock is not None:
            try:
                self._status_sock.close()
            except OSError:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PickTrigger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
