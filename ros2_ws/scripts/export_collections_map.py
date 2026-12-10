#!/usr/bin/env python3
"""Génère une carte Folium HTML depuis collections.csv."""
from __future__ import annotations

import argparse
import csv
import os
import sys


def main():
    ap = argparse.ArgumentParser()
    _repo = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap.add_argument(
        "--csv",
        default=os.path.join(_repo, "collections.csv"),
    )
    ap.add_argument(
        "--out",
        default=os.path.join(_repo, "collections_map.html"),
    )
    args = ap.parse_args()

    if not os.path.isfile(args.csv):
        print("CSV introuvable:", args.csv, file=sys.stderr)
        return 1

    rows = []
    with open(args.csv, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                rows.append(
                    {
                        "lat": float(row["lat"]),
                        "lon": float(row["lon"]),
                        "type": row.get("type") or "?",
                        "ts": row.get("timestamp_iso") or "",
                        "conf": row.get("conf") or "",
                    }
                )
            except (KeyError, ValueError):
                continue

    try:
        import folium
    except ImportError:
        print("pip install folium", file=sys.stderr)
        return 1

    if not rows:
        center = [48.8566, 2.3522]
    else:
        center = [
            sum(r["lat"] for r in rows) / len(rows),
            sum(r["lon"] for r in rows) / len(rows),
        ]

    m = folium.Map(location=center, zoom_start=18, tiles="OpenStreetMap")
    for r in rows:
        folium.Marker(
            [r["lat"], r["lon"]],
            popup="%s<br>%s<br>conf=%s" % (r["type"], r["ts"], r["conf"]),
            tooltip=r["type"],
            icon=folium.Icon(color="green", icon="trash", prefix="fa"),
        ).add_to(m)

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    m.save(args.out)
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
