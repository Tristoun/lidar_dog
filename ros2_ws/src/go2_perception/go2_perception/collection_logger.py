"""Journal des déchets collectés → CSV + payload GUI."""
from __future__ import annotations

import csv
import math
import os
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional


CSV_FIELDS = [
    "timestamp_iso",
    "unix_time",
    "type",
    "conf",
    "track_id",
    "x_odom",
    "y_odom",
    "z_odom",
    "lat",
    "lon",
    "status",  # success | failed
]


def odom_to_latlon(x: float, y: float, origin_lat: float, origin_lon: float):
    """x=est (m), y=nord (m) → WGS84 (approx locale)."""
    lat = float(origin_lat) + (float(y) / 111320.0)
    cos_lat = math.cos(math.radians(float(origin_lat)))
    meters_per_deg_lon = 111320.0 * max(0.2, cos_lat)
    lon = float(origin_lon) + (float(x) / meters_per_deg_lon)
    return lat, lon


class CollectionLogger:
    def __init__(
        self,
        csv_path: str,
        origin_lat: float = 48.8566,
        origin_lon: float = 2.3522,
    ):
        self.csv_path = os.path.expanduser(csv_path)
        self.origin_lat = float(origin_lat)
        self.origin_lon = float(origin_lon)
        self.rows: List[Dict[str, Any]] = []
        self._ensure_header()
        self._load_existing()

    def _ensure_header(self):
        d = os.path.dirname(self.csv_path)
        if d:
            os.makedirs(d, exist_ok=True)
        if not os.path.isfile(self.csv_path):
            with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
                csv.DictWriter(f, fieldnames=CSV_FIELDS).writeheader()
            return
        # Migrate old CSV without status column
        try:
            with open(self.csv_path, newline="", encoding="utf-8") as f:
                reader = csv.DictReader(f)
                fields = list(reader.fieldnames or [])
                rows = list(reader)
            if "status" in fields:
                return
            for row in rows:
                row.setdefault("status", "success")
            with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
                w.writeheader()
                for row in rows:
                    w.writerow({k: row.get(k, "") for k in CSV_FIELDS})
        except OSError:
            pass

    def _load_existing(self):
        if not os.path.isfile(self.csv_path):
            return
        try:
            with open(self.csv_path, newline="", encoding="utf-8") as f:
                for row in csv.DictReader(f):
                    self.rows.append(row)
        except OSError:
            pass

    def set_origin(self, lat: float, lon: float):
        self.origin_lat = float(lat)
        self.origin_lon = float(lon)

    def record(
        self,
        label: str,
        x: float,
        y: float,
        z: float = 0.0,
        conf: float = 0.0,
        track_id: int = 0,
        when: Optional[float] = None,
        status: str = "success",
    ) -> Dict[str, Any]:
        import time

        now = time.time() if when is None else float(when)
        lat, lon = odom_to_latlon(x, y, self.origin_lat, self.origin_lon)
        st = str(status or "success").lower()
        if st in ("ok", "succeed", "true", "1"):
            st = "success"
        elif st in ("fail", "failed", "not_succeed", "false", "0"):
            st = "failed"
        row = {
            "timestamp_iso": datetime.fromtimestamp(now, tz=timezone.utc)
            .astimezone()
            .isoformat(timespec="seconds"),
            "unix_time": "%.3f" % now,
            "type": str(label or "?"),
            "conf": "%.3f" % float(conf),
            "track_id": str(int(track_id)),
            "x_odom": "%.3f" % float(x),
            "y_odom": "%.3f" % float(y),
            "z_odom": "%.3f" % float(z),
            "lat": "%.8f" % lat,
            "lon": "%.8f" % lon,
            "status": st,
        }
        self.rows.append(row)
        with open(self.csv_path, "a", newline="", encoding="utf-8") as f:
            csv.DictWriter(f, fieldnames=CSV_FIELDS).writerow(row)
        return row

    def gui_payload(self, row: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "type": "collection",
            "timestamp_iso": row["timestamp_iso"],
            "label": row["type"],
            "conf": float(row["conf"]),
            "track_id": int(float(row["track_id"] or 0)),
            "x": float(row["x_odom"]),
            "y": float(row["y_odom"]),
            "z": float(row.get("z_odom") or 0),
            "lat": float(row["lat"]),
            "lon": float(row["lon"]),
            "status": row.get("status") or "success",
            "csv_path": self.csv_path,
        }
