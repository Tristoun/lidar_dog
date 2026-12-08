"""Multi-object tracker for Go2 pick.

- Associe les détections même si la profondeur change (robot qui avance).
- Valide un track après `confirm_sec` de visibilité continue.
- Garde les tracks confirmés en mémoire (odom si dispo) quand l'objet sort du champ.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


def _hypot3(x, y, z):
    return math.sqrt(x * x + y * y + z * z)


def optical_to_base(x, y, z, tx=0.30, ty=0.0, tz=0.08):
    """camera optical (X right, Y down, Z fwd) → base_link."""
    return (tx + z, ty - x, tz - y)


def base_to_odom(bx, by, bz, ox, oy, oyaw):
    c, s = math.cos(oyaw), math.sin(oyaw)
    return (ox + c * bx - s * by, oy + s * bx + c * by, bz)


def odom_to_base(wx, wy, wz, ox, oy, oyaw):
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = wx - ox, wy - oy
    return (c * dx + s * dy, -s * dx + c * dy, wz)


@dataclass
class Track:
    track_id: int
    label: str
    conf: float
    # Position in odom if robot_pose known, else camera optical.
    x: float
    y: float
    z: float
    frame: str  # "odom" | "camera"
    # Unit bearing in camera optical (for association without odom).
    bearing: Tuple[float, float, float]
    t_first: float
    t_last: float
    streak_start: float
    confirmed: bool = False
    hits: int = 1
    visible: bool = True

    def age(self, now=None):
        now = time.monotonic() if now is None else now
        return now - self.t_first

    def since_seen(self, now=None):
        now = time.monotonic() if now is None else now
        return now - self.t_last

    def streak(self, now=None):
        now = time.monotonic() if now is None else now
        if self.streak_start is None:
            return 0.0
        return max(0.0, now - self.streak_start)


@dataclass
class DetectionTracker:
    confirm_sec: float = 3.0
    miss_reset_sec: float = 0.6  # trou max avant reset streak (non confirmé)
    coast_sec: float = 60.0  # mémoire après perte de vue (confirmés)
    coast_unconfirmed_sec: float = 1.5
    match_angle_deg: float = 18.0  # association par direction caméra
    match_dist_m: float = 0.55  # association en odom XY
    min_conf: float = 0.35
    cam_tx: float = 0.30
    cam_ty: float = 0.0
    cam_tz: float = 0.08
    ema: float = 0.35  # lissage position (0=keep old, 1=raw)

    _next_id: int = 1
    tracks: Dict[int, Track] = field(default_factory=dict)
    robot_pose: Optional[Tuple[float, float, float]] = None  # x,y,yaw odom
    robot_pose_time: float = 0.0

    def set_robot_pose(self, x, y, yaw, now=None):
        self.robot_pose = (float(x), float(y), float(yaw))
        self.robot_pose_time = time.monotonic() if now is None else now
        # Passe les tracks encore en "camera" → odom pour que la dist
        # suive le robot pendant la patrouille (mémoire hors FOV).
        ox, oy, oyaw = self.robot_pose
        for tr in self.tracks.values():
            if tr.frame != "camera":
                continue
            bx, by, bz = optical_to_base(
                tr.x, tr.y, tr.z, self.cam_tx, self.cam_ty, self.cam_tz
            )
            wx, wy, wz = base_to_odom(bx, by, bz, ox, oy, oyaw)
            tr.x, tr.y, tr.z = wx, wy, wz
            tr.frame = "odom"

    def _bearing(self, x, y, z):
        n = _hypot3(x, y, z)
        if n < 1e-6:
            return (0.0, 0.0, 1.0)
        return (x / n, y / n, z / n)

    def _angle_ok(self, b0, b1):
        dot = max(-1.0, min(1.0, b0[0] * b1[0] + b0[1] * b1[1] + b0[2] * b1[2]))
        ang = math.degrees(math.acos(dot))
        return ang <= self.match_angle_deg

    def _to_storage(self, cx, cy, cz):
        """Camera optical → storage frame (odom if pose, else camera)."""
        if self.robot_pose is None:
            return cx, cy, cz, "camera"
        bx, by, bz = optical_to_base(cx, cy, cz, self.cam_tx, self.cam_ty, self.cam_tz)
        ox, oy, oyaw = self.robot_pose
        wx, wy, wz = base_to_odom(bx, by, bz, ox, oy, oyaw)
        return wx, wy, wz, "odom"

    def update(self, detections, now=None):
        """detections: list of dicts with label, conf, position{x,y,z} in camera optical."""
        now = time.monotonic() if now is None else now
        cos_gate = math.cos(math.radians(self.match_angle_deg))

        cand = []
        for d in detections:
            pos = d.get("position")
            if not isinstance(pos, dict):
                continue
            conf = float(d.get("conf") or 0.0)
            if conf < self.min_conf:
                continue
            try:
                cx, cy, cz = float(pos["x"]), float(pos["y"]), float(pos["z"])
            except (KeyError, TypeError, ValueError):
                continue
            if cz < 0.05 or not math.isfinite(cx + cy + cz):
                continue
            label = str(d.get("label") or "?")
            bearing = self._bearing(cx, cy, cz)
            sx, sy, sz, frame = self._to_storage(cx, cy, cz)
            cand.append(
                {
                    "label": label,
                    "conf": conf,
                    "cam": (cx, cy, cz),
                    "bearing": bearing,
                    "store": (sx, sy, sz),
                    "frame": frame,
                }
            )

        matched_ids = set()
        used = set()

        # Greedy match: prefer same label + best score
        for tid, tr in list(self.tracks.items()):
            best_j, best_score = None, -1e9
            for j, c in enumerate(cand):
                if j in used:
                    continue
                # Label ignoré pour l'instant — association spatiale seule.
                score = 0.0
                if tr.frame == "odom" and c["frame"] == "odom":
                    dist = math.hypot(c["store"][0] - tr.x, c["store"][1] - tr.y)
                    if dist > self.match_dist_m:
                        continue
                    score = 2.0 - dist + 0.1 * c["conf"]
                else:
                    # Direction caméra : la profondeur peut changer librement.
                    b0, b1 = tr.bearing, c["bearing"]
                    dot = b0[0] * b1[0] + b0[1] * b1[1] + b0[2] * b1[2]
                    if dot < cos_gate:
                        continue
                    score = dot + 0.1 * c["conf"]
                if score > best_score:
                    best_score, best_j = score, j
            if best_j is None:
                continue
            c = cand[best_j]
            used.add(best_j)
            matched_ids.add(tid)
            a = self.ema
            tr.x = (1 - a) * tr.x + a * c["store"][0]
            tr.y = (1 - a) * tr.y + a * c["store"][1]
            tr.z = (1 - a) * tr.z + a * c["store"][2]
            tr.frame = c["frame"]
            tr.bearing = c["bearing"]
            tr.conf = c["conf"]
            tr.label = c["label"]  # info seule, pas un critère
            tr.t_last = now
            tr.hits += 1
            tr.visible = True
            if tr.streak_start is None:
                tr.streak_start = now
            if (not tr.confirmed) and (now - tr.streak_start) >= self.confirm_sec:
                tr.confirmed = True

        # New tracks
        for j, c in enumerate(cand):
            if j in used:
                continue
            tid = self._next_id
            self._next_id += 1
            sx, sy, sz = c["store"]
            self.tracks[tid] = Track(
                track_id=tid,
                label=c["label"],
                conf=c["conf"],
                x=sx,
                y=sy,
                z=sz,
                frame=c["frame"],
                bearing=c["bearing"],
                t_first=now,
                t_last=now,
                streak_start=now,
                confirmed=False,
                hits=1,
                visible=True,
            )

        # Misses / coast / drop
        for tid, tr in list(self.tracks.items()):
            if tid in matched_ids:
                continue
            tr.visible = False
            gap = now - tr.t_last
            if not tr.confirmed:
                if gap > self.miss_reset_sec:
                    tr.streak_start = None
                if gap > self.coast_unconfirmed_sec:
                    del self.tracks[tid]
            else:
                # confirmé : on garde la dernière pose (odom) même hors FOV
                if gap > self.coast_sec:
                    del self.tracks[tid]

        return list(self.tracks.values())

    def best_confirmed(self, prefer_label=""):
        # prefer_label ignoré — on prend le plus proche (base_link / camera).
        _ = prefer_label
        now = time.monotonic()
        best = None
        for tr in self.tracks.values():
            if not tr.confirmed:
                continue
            if tr.frame == "odom" and self.robot_pose is not None:
                ox, oy, oyaw = self.robot_pose
                bx, by, bz = odom_to_base(tr.x, tr.y, tr.z, ox, oy, oyaw)
                dist = math.hypot(bx, by)
            elif tr.frame == "camera":
                bx, by, bz = optical_to_base(tr.x, tr.y, tr.z)
                dist = math.hypot(bx, by)
            else:
                dist = math.hypot(tr.x, tr.y)
            # plus proche d'abord ; tie-break hits/conf/récence
            score = (
                -dist,
                0.0 if tr.since_seen(now) > 5.0 else 1.0,
                tr.hits,
                tr.conf,
            )
            if best is None or score > best[0]:
                best = (score, tr)
        return None if best is None else best[1]

    def pick_payload(self, track: Track):
        """Build UDP pick dict. Prefer base_link if odom available."""
        now = time.monotonic()
        if track.frame == "odom" and self.robot_pose is not None:
            ox, oy, oyaw = self.robot_pose
            bx, by, bz = odom_to_base(track.x, track.y, track.z, ox, oy, oyaw)
            return {
                "type": "pick",
                "frame_id": "base_link",
                "x": float(bx),
                "y": float(by),
                "z": float(bz),
                "label": track.label,
                "conf": float(track.conf),
                "track_id": track.track_id,
                "confirmed": True,
                "age_sec": float(track.age(now)),
                "since_seen_sec": float(track.since_seen(now)),
                "visible": bool(track.visible),
            }
        # camera optical fallback
        return {
            "type": "pick",
            "frame_id": "camera_color_optical_frame",
            "x": float(track.x),
            "y": float(track.y),
            "z": float(track.z),
            "label": track.label,
            "conf": float(track.conf),
            "track_id": track.track_id,
            "confirmed": True,
            "age_sec": float(track.age(now)),
            "since_seen_sec": float(track.since_seen(now)),
            "visible": bool(track.visible),
        }

    def to_json_list(self):
        now = time.monotonic()
        out = []
        for tr in self.tracks.values():
            out.append(
                {
                    "track_id": tr.track_id,
                    "label": tr.label,
                    "conf": tr.conf,
                    "x": tr.x,
                    "y": tr.y,
                    "z": tr.z,
                    "frame": tr.frame,
                    "confirmed": tr.confirmed,
                    "visible": tr.visible,
                    "hits": tr.hits,
                    "age_sec": round(tr.age(now), 2),
                    "streak_sec": round(tr.streak(now), 2),
                    "since_seen_sec": round(tr.since_seen(now), 2),
                }
            )
        return out
