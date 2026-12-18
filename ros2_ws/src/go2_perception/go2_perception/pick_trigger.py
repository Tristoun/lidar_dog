#!/usr/bin/env python3
"""PC trigger + mémoire de tracks.

- Associe les détections 3D (bearing / odom) → validation après 3 s de vue.
- Garde les objets confirmés même hors FOV (approche).
- /go2/pick_sequence Bool → UDP pick au Jetson (pose à jour via odom).
"""
import json
import math
import os
import socket
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from go2_perception.collection_logger import CollectionLogger
from go2_perception.detection_tracker import (
    DetectionTracker,
    base_to_odom,
    odom_to_base,
    optical_to_base,
)


class PickTrigger(Node):
    def __init__(self):
        super().__init__("go2_pick_trigger")
        p = self.declare_parameter
        self.robot_ip = str(p("robot_ip", "10.42.0.1").value)
        self.robot_port = int(p("robot_udp_port", 5010).value)
        self.status_port = int(p("status_udp_port", 5011).value)
        # Miroir tracks → lidar_viewer Qt (:5013, même socket obstacles UI)
        self.gui_ip = str(p("gui_ip", "127.0.0.1").value)
        self.gui_port = int(p("gui_udp_port", 5013).value)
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
        # Dès 1ʳᵉ détection : stop robot → confirmer → pick ; sinon reprise patrouille
        self.stop_to_validate = bool(p("stop_to_validate", True).value)
        # Aligné robot require_patrol : pas de validate/pick hors patrouille
        self.require_patrol = bool(p("require_patrol", True).value)
        # Rapport collectes (CSV + GUI) — défaut: <lidar_dog>/collections.csv
        # …/go2_perception/go2_perception → src → ros2_ws → lidar_dog (4×..)
        _repo = os.path.abspath(os.path.join(os.path.dirname(__file__), *([".."] * 4)))
        default_csv = os.path.join(_repo, "collections.csv")
        self.collections_csv = str(p("collections_csv", default_csv).value)
        self.origin_lat = float(p("geo_origin_lat", 48.8566).value)
        self.origin_lon = float(p("geo_origin_lon", 2.3522).value)
        # Après grab+recul : vérifier si l'objet est encore visible
        self.verify_enable = bool(p("verify_enable", True).value)
        self.verify_settle_sec = float(p("verify_settle_sec", 1.5).value)
        self.verify_window_sec = float(p("verify_window_sec", 2.5).value)
        self.verify_match_dist = float(p("verify_match_dist", 0.90).value)
        self.max_pick_attempts = int(p("max_pick_attempts", 2).value)
        # Soft-lock breaker si verify_ready sans fin / UDP perdu
        self.verify_timeout_sec = float(p("verify_timeout_sec", 12.0).value)
        # Objets failed (2ᵉ tentative) : ne pas relancer la boucle au même endroit
        self.failed_match_dist = float(p("failed_match_dist", 0.80).value)

        self.tracker = DetectionTracker(
            confirm_sec=self.confirm_sec,
            coast_sec=self.coast_sec,
            min_conf=self.min_conf,
        )
        self._pick_busy = False
        self._validate_holding = False
        self._patrol_active = False
        self._sent_track_ids = set()
        self._failed_xy = []  # [(x_odom, y_odom), ...] pick failed → blacklist
        self._last_wait_log = 0.0
        self._pending_collect = None  # dict en attente de sequence_done / fail
        self._pick_attempt = 0
        self._verify_active = False
        self._verify_t0 = 0.0
        self._verify_seen = False
        # track_id → yaw odom au moment du rejected_side_blocked
        # (on n'essaie plus tant que le cap n'a pas assez changé = autre sens)
        self._side_block_yaw = {}
        self._side_block_min_dyaw = float(
            p("side_block_min_dyaw", 1.2).value
        )  # ~70°
        self.collections = CollectionLogger(
            self.collections_csv,
            origin_lat=self.origin_lat,
            origin_lon=self.origin_lon,
        )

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
        self.create_timer(0.1, self._maybe_validate_hold)
        self.create_timer(0.2, self._maybe_auto_trigger)
        self.create_timer(0.2, self._maybe_verify)
        self.create_timer(0.2, self._send_gui_state)
        self._last_robot_status = ""
        self._estop_latched = False

        self.get_logger().info(
            "trigger /go2/pick_sequence → UDP %s:%d · /go2/arm_reset → home · "
            "confirm≥%.1fs · stop_to_validate=%s · auto_trigger=%s dist≤%.2fm · "
            "memory → /go2/memory_markers · collections → %s"
            % (
                self.robot_ip,
                self.robot_port,
                self.confirm_sec,
                self.stop_to_validate,
                self.auto_trigger,
                self.auto_trigger_dist,
                self.collections_csv,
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
                # Stop-to-validate : fire dès confirmation (robot déjà à l'arrêt)
                if (
                    self.stop_to_validate
                    and self.auto_trigger
                    and not self._pick_busy
                    and (not self.require_patrol or self._patrol_active)
                    and int(tr.track_id) not in self._sent_track_ids
                ):
                    self._fire_pick(tr, reason="validated")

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

    def _collect_pose_from_track(self, track):
        """Pose objet en odom pour le rapport CSV / carte."""
        if track.frame == "odom":
            ox, oy, oz = float(track.x), float(track.y), float(track.z)
        elif self.tracker.robot_pose is not None:
            if track.frame == "camera":
                bx, by, bz = optical_to_base(track.x, track.y, track.z)
            else:
                bx, by, _dist = self._track_base_xy(track)
                bz = float(track.z)
            rx, ry, ryaw = self.tracker.robot_pose
            ox, oy, oz = base_to_odom(bx, by, bz, rx, ry, ryaw)
        else:
            bx, by, _ = self._track_base_xy(track)
            ox, oy, oz = float(bx), float(by), float(track.z)
        return {
            "label": track.label,
            "conf": float(track.conf),
            "track_id": int(track.track_id),
            "x": float(ox),
            "y": float(oy),
            "z": float(oz),
        }

    def _record_collection(self, reason="sequence_done", status="success"):
        pending = self._pending_collect
        self._pending_collect = None
        self._verify_active = False
        if not pending:
            return
        row = self.collections.record(
            label=pending["label"],
            x=pending["x"],
            y=pending["y"],
            z=pending.get("z", 0.0),
            conf=pending.get("conf", 0.0),
            track_id=pending.get("track_id", 0),
            status=status,
        )
        payload = self.collections.gui_payload(row)
        payload["reason"] = reason
        try:
            raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(raw, (self.gui_ip, self.gui_port))
        except OSError as exc:
            self.get_logger().warn("UDP collection GUI: %s" % exc)
        self.get_logger().info(
            "collecte[%s] %s @ odom=(%.2f,%.2f) → %s"
            % (
                row["status"],
                row["type"],
                float(row["x_odom"]),
                float(row["y_odom"]),
                self.collections_csv,
            )
        )
        self.status_pub.publish(
            String(
                data="collected[%s] %s lat=%s lon=%s"
                % (row["status"], row["type"], row["lat"], row["lon"])
            )
        )

    def _object_still_visible(self):
        """True si un track même label est encore près de la pose pending (odom)."""
        pending = self._pending_collect
        if not pending:
            return False
        tid = int(pending.get("track_id") or 0)
        label = str(pending.get("label") or "").lower()
        px = float(pending["x"])
        py = float(pending["y"])
        for tr in self.tracker.tracks.values():
            if not tr.visible:
                continue
            if tid and int(tr.track_id) == tid:
                return True
            if label and str(tr.label).lower() != label:
                continue
            pose = self._collect_pose_from_track(tr)
            if math.hypot(pose["x"] - px, pose["y"] - py) <= self.verify_match_dist:
                return True
        return False

    def _remember_failed_object(self, pending=None):
        """Blacklist track + pose odom pour ne pas retenter le même objet."""
        pending = pending or self._pending_collect
        tid = getattr(self, "_pending_sent_id", None)
        if tid is None and pending:
            tid = pending.get("track_id")
        if tid is not None:
            self._sent_track_ids.add(int(tid))
        if pending:
            try:
                fx = float(pending["x"])
                fy = float(pending["y"])
                self._failed_xy.append((fx, fy))
                self.get_logger().info(
                    "failed_object saved @ (%.2f,%.2f) track=%s — skip futurs picks"
                    % (fx, fy, tid)
                )
            except (KeyError, TypeError, ValueError):
                pass

    def _is_failed_object(self, track):
        if int(track.track_id) in self._sent_track_ids:
            return True
        if not self._failed_xy:
            return False
        pose = self._collect_pose_from_track(track)
        px, py = float(pose["x"]), float(pose["y"])
        for fx, fy in self._failed_xy:
            if math.hypot(px - fx, py - fy) <= self.failed_match_dist:
                return True
        return False

    def _abort_verify_fail(self, reason="verify_failed"):
        """Fin d'observation → CSV failed + blacklist objet + reprise patrouille."""
        pending = self._pending_collect
        self._remember_failed_object(pending)
        self._send({"type": "verify_result", "result": "fail"})
        if pending:
            # _record_collection clear pending — reposer brièvement
            self._pending_collect = pending
            self._record_collection(reason=reason, status="failed")
        self._verify_active = False
        self._pick_busy = False
        self._validate_holding = False
        self._pending_sent_id = None
        self._send({"type": "validate_release"})
        self.get_logger().warn(
            "observation abandonnée (%s) after %d try — objet mémorisé, patrouille"
            % (reason, self._pick_attempt)
        )
        self.status_pub.publish(String(data="verify_abort_patrol"))

    def _begin_verify(self):
        if not self.verify_enable:
            # Robot attend verify_result — prioriser la suite pick (deposit)
            self._send({"type": "verify_result", "result": "ok"})
            return
        self._verify_active = True
        self._verify_t0 = time.monotonic()
        self._verify_seen = False
        self._pick_busy = True  # prioriser pick : bloque validate/auto
        self.get_logger().info(
            "verify start attempt=%d settle=%.1fs window=%.1fs"
            % (self._pick_attempt, self.verify_settle_sec, self.verify_window_sec)
        )
        self.status_pub.publish(String(data="verifying"))

    def _maybe_verify(self):
        if not self._verify_active:
            return
        elapsed = time.monotonic() - self._verify_t0
        # Watchdog : soft-lock si la fenêtre ne se termine jamais / UDP mort
        if self.verify_timeout_sec > 0.0 and elapsed >= self.verify_timeout_sec:
            self._abort_verify_fail(reason="verify_timeout")
            return
        if elapsed < self.verify_settle_sec:
            return
        if self._object_still_visible():
            self._verify_seen = True
        if elapsed < self.verify_settle_sec + self.verify_window_sec:
            return
        # Fenêtre terminée
        self._verify_active = False
        if self._verify_seen:
            if self._pick_attempt >= self.max_pick_attempts:
                self._abort_verify_fail(reason="verify_failed_max")
            else:
                self.get_logger().info(
                    "verify RETRY — objet encore visible (attempt %d→%d)"
                    % (self._pick_attempt, self._pick_attempt + 1)
                )
                self._pick_attempt += 1
                self._pick_busy = True
                self._send({"type": "verify_result", "result": "retry"})
        else:
            # Observation OK → prioriser la fin de pick (deposit)
            self.get_logger().info("verify OK — objet disparu → deposit")
            self._pick_busy = True
            self._send({"type": "verify_result", "result": "ok"})

    def _yaw_now(self):
        pose = self.tracker.robot_pose
        if pose is None:
            return None
        return float(pose[2])

    def _side_block_active(self, track_id):
        """True si ce track a été refusé pour place latérale et le cap n'a pas assez tourné."""
        tid = int(track_id)
        if tid not in self._side_block_yaw:
            return False
        yaw = self._yaw_now()
        if yaw is None:
            return True
        blocked_yaw = self._side_block_yaw[tid]
        dyaw = abs(math.atan2(math.sin(yaw - blocked_yaw), math.cos(yaw - blocked_yaw)))
        if dyaw >= self._side_block_min_dyaw:
            del self._side_block_yaw[tid]
            self.get_logger().info(
                "side_block cleared track=%d dyaw=%.0f° — nouvel essai possible"
                % (tid, math.degrees(dyaw))
            )
            return False
        return True

    def _note_side_blocked(self, track_id=None):
        tid = track_id
        if tid is None:
            tid = getattr(self, "_pending_sent_id", None)
        if tid is None and self._pending_collect:
            tid = self._pending_collect.get("track_id")
        if tid is None:
            return
        yaw = self._yaw_now()
        if yaw is None:
            yaw = 0.0
        self._side_block_yaw[int(tid)] = float(yaw)
        self.get_logger().info(
            "side_block track=%d yaw=%.0f° — attend autre sens (≥%.0f°)"
            % (int(tid), math.degrees(yaw), math.degrees(self._side_block_min_dyaw))
        )

    def _fire_pick(self, track, reason="manual"):
        if self.require_patrol and not self._patrol_active:
            self.get_logger().info(
                "pick ignoré — patrouille inactive (track=%d)" % track.track_id
            )
            self.status_pub.publish(String(data="rejected_no_patrol"))
            return
        if self._is_failed_object(track):
            now = time.monotonic()
            if now - self._last_wait_log >= 3.0:
                self._last_wait_log = now
                self.get_logger().info(
                    "pick ignoré track=%d — objet déjà failed (blacklist)"
                    % track.track_id
                )
                self.status_pub.publish(
                    String(data="skip_failed_object id=%d" % track.track_id)
                )
            return
        if self._side_block_active(track.track_id):
            # Ne pas rester en hold : reprendre la patrouille tout de suite
            if self._validate_holding or self._pick_busy:
                self._send({"type": "validate_release"})
                self._validate_holding = False
                self._pick_busy = False
            now = time.monotonic()
            if now - self._last_wait_log >= 3.0:
                self._last_wait_log = now
                self.get_logger().info(
                    "pick différé track=%d — reprise patrouille (autre sens)"
                    % track.track_id
                )
                self.status_pub.publish(
                    String(data="wait_other_side id=%d" % track.track_id)
                )
            return
        payload = self.tracker.pick_payload(track)
        self._send(payload)
        self._pick_busy = True
        self._validate_holding = False  # pick prend le relais du hold
        self._verify_active = False
        self._pick_attempt = 1
        # _sent_track_ids rempli seulement quand le robot accepte (approaching)
        self._pending_sent_id = int(track.track_id)
        _bx, _by, dist = self._track_base_xy(track)
        self._pending_collect = self._collect_pose_from_track(track)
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

    def _maybe_validate_hold(self):
        """Stop patrouille dès qu'un candidat apparaît ; release si perdu sans confirm."""
        if not self.stop_to_validate:
            return
        if self.require_patrol and not self._patrol_active:
            if self._validate_holding:
                self._send({"type": "validate_release"})
                self._validate_holding = False
            return
        # Pick / verify prioritaire : ne pas relancer une observation validate
        if self._pick_busy or self._verify_active:
            return

        pending_visible = [
            t
            for t in self.tracker.tracks.values()
            if (not t.confirmed) and t.visible and t.streak() > 0.0
        ]
        # Inclut les trous FOV courts (coast_unconfirmed) pour ne pas release trop tôt
        pending_any = [t for t in self.tracker.tracks.values() if not t.confirmed]
        confirmed_unsent = [
            t
            for t in self.tracker.tracks.values()
            if t.confirmed and int(t.track_id) not in self._sent_track_ids
        ]

        if pending_visible and not self._validate_holding:
            self._send({"type": "validate_hold"})
            self._validate_holding = True
            best = max(pending_visible, key=lambda t: (t.streak(), t.conf))
            self.get_logger().info(
                "validate_hold track=%d %s streak=%.1fs — stop robot"
                % (best.track_id, best.label, best.streak())
            )
            self.status_pub.publish(
                String(
                    data="validating id=%d %s streak=%.1f"
                    % (best.track_id, best.label, best.streak())
                )
            )
            return

        # Confirmés non envoyés : le fire est géré dans on_det / auto_trigger
        if confirmed_unsent:
            return

        if self._validate_holding and not pending_any:
            self._send({"type": "validate_release"})
            self._validate_holding = False
            self.get_logger().info("validate_release — reprise patrouille")
            self.status_pub.publish(String(data="validate_failed"))

    def _maybe_auto_trigger(self):
        if not self.auto_trigger or self._pick_busy:
            return
        if self.require_patrol and not self._patrol_active:
            return
        # Avec stop_to_validate, le pick part à la confirmation (on_det)
        if self.stop_to_validate and self._validate_holding:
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
            self._validate_holding = False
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

    def _tracks_for_gui(self):
        """Tracks avec bx/by en base_link pour le viewer Qt."""
        out = []
        for tr in self.tracker.tracks.values():
            bx, by, _dist = self._track_base_xy(tr)
            out.append(
                {
                    "track_id": int(tr.track_id),
                    "label": tr.label,
                    "conf": float(tr.conf),
                    "bx": float(bx),
                    "by": float(by),
                    "x": float(bx),
                    "y": float(by),
                    "z": float(tr.z),
                    "confirmed": bool(tr.confirmed),
                    "visible": bool(tr.visible),
                    "streak_sec": round(tr.streak(), 2),
                    "age_sec": round(tr.age(), 2),
                }
            )
        return out

    def _send_gui_tracks(self, tracks):
        if not self.gui_ip or self.gui_port <= 0:
            return
        payload = {
            "type": "tracks",
            "tracks": tracks,
            "has_odom": self.tracker.robot_pose is not None,
        }
        try:
            raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(raw, (self.gui_ip, self.gui_port))
        except OSError:
            pass

    def _send_gui_state(self):
        """État robot → lidar_viewer (Connected / Patrouille / Pick up / ESTOP)."""
        if not self.gui_ip or self.gui_port <= 0:
            return
        detail = self._last_robot_status or ""
        # Ne PAS re-latch depuis un vieux detail : sinon estop_link_lost
        # reste affiché même après stand_recover / robot_ready.
        estop = bool(self._estop_latched)
        pick = bool(self._pick_busy or self._validate_holding) and not estop
        if estop:
            mode = "estop"
            if not detail.lower().startswith("estop"):
                detail = detail or "estop"
        elif pick:
            mode = "pick"
        elif self._patrol_active:
            mode = "patrol"
        else:
            mode = "idle"
            if detail.lower().startswith("estop"):
                detail = "connected"
        payload = {
            "type": "robot_state",
            "patrol": bool(self._patrol_active) and not estop,
            "pick": bool(self._pick_busy) and not estop,
            "validating": bool(self._validate_holding) and not estop,
            "estop": bool(estop),
            "mode": mode,
            "detail": detail or mode,
        }
        try:
            raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(raw, (self.gui_ip, self.gui_port))
        except OSError:
            pass

    def _publish_tracks(self):
        tracks = self.tracker.to_json_list()
        gui_tracks = self._tracks_for_gui()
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
        self._send_gui_tracks(gui_tracks)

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
            if typ == "patrol_active":
                self._patrol_active = bool(obj.get("active"))
                if self._patrol_active:
                    # Nouveau path accepté côté robot = fin d'ESTOP
                    self._estop_latched = False
                    if str(self._last_robot_status).lower().startswith("estop"):
                        self._last_robot_status = "patrol"
                self.get_logger().info(
                    "patrol_active=%s (UDP)" % self._patrol_active
                )
                continue
            text = str(obj.get("status") or "")
            if text:
                self._last_robot_status = text
                self.status_pub.publish(String(data=text))
                self.get_logger().info("[robot] %s" % text)
                low = text.lower()
                if low.startswith("estop") or low.startswith("rejected_no_sensors"):
                    self._estop_latched = True
                    self._pick_busy = False
                    self._validate_holding = False
                    self._verify_active = False
                    self._pending_sent_id = None
                elif low in (
                    "stand_recover",
                    "estop_clear",
                    "connected",
                    "idle",
                    "path_done",
                    "robot_ready",
                ) or low.startswith("resume_") or low.startswith("path_loaded"):
                    self._estop_latched = False
                    self.get_logger().info("ESTOP latch cleared (%s)" % low)
                elif low.startswith("sequence_done"):
                    self._record_collection(
                        reason="sequence_done", status="success"
                    )
                    self._pick_busy = False
                    self._validate_holding = False
                    self._verify_active = False
                    self._pending_sent_id = None
                elif low.startswith("verify_ready") or low.startswith("grab_done"):
                    # Robot debout + reculé → fenêtre de re-détection
                    self._pick_busy = True
                    self._validate_holding = False
                    self._begin_verify()
                elif low.startswith("pick_failed") or low.startswith(
                    "verify_fail"
                ) or low.startswith("verify_timeout"):
                    if self._pending_collect:
                        self._remember_failed_object(self._pending_collect)
                        self._record_collection(
                            reason="pick_failed", status="failed"
                        )
                    self._pick_busy = False
                    self._validate_holding = False
                    self._verify_active = False
                    self._pending_sent_id = None
                    self._send({"type": "validate_release"})
                elif low.startswith("rejected_side_blocked"):
                    self._note_side_blocked()
                    self._pending_collect = None
                    self._pick_busy = False
                    self._validate_holding = False
                    self._verify_active = False
                    self._pending_sent_id = None
                    # S'assurer que le robot relâche aussi le hold patrouille
                    self._send({"type": "validate_release"})
                elif low.startswith(
                    (
                        "sequence_exit",
                        "sequence_timeout",
                        "sequence_fail",
                        "idle",
                        "canceled",
                        "validate_failed",
                        "timeout",
                        "odom_lost",
                        "rejected_",
                    )
                ):
                    self._pending_collect = None
                    self._pick_busy = False
                    self._validate_holding = False
                    self._verify_active = False
                    self._pending_sent_id = None
                    if low.startswith(("timeout", "odom_lost", "canceled", "rejected_")):
                        self._send({"type": "validate_release"})
                elif low.startswith(
                    (
                        "approaching",
                        "approach_done",
                        "sequence_start",
                        "sequence_grab",
                        "sequence_deposit",
                        "verify_backoff",
                        "verify_retry",
                        "busy",
                    )
                ):
                    self._pick_busy = True
                    self._validate_holding = False
                    tid = getattr(self, "_pending_sent_id", None)
                    if tid is not None:
                        self._sent_track_ids.add(int(tid))
                        self._pending_sent_id = None
                elif low.startswith("validating") or low.startswith("verifying"):
                    self._validate_holding = True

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
