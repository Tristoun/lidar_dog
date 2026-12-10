"""UDP framing (must match go2_camera_bridge on the Jetson)."""
import struct
from typing import Dict, Optional, Tuple

MAGIC_COLOR = b"G2JP"
MAGIC_DEPTH = b"G2DP"
MAGIC_DEPTH_RAW = b"G2DZ"
MAGIC_INTRINSICS = b"G2IN"
MAGIC_DETS = b"G2DT"  # edge YOLO detections JSON (chunked like JPEG)
HEADER_FMT = "<4sIHHHH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
INTRINSICS_FMT = "<4sffffHH"
INTRINSICS_SIZE = struct.calcsize(INTRINSICS_FMT)
DEFAULT_CHUNK = 1200

MAGIC = MAGIC_COLOR


def pack_chunks(payload, seq, width, height, chunk_size=DEFAULT_CHUNK, magic=MAGIC_COLOR):
    if chunk_size < 64:
        chunk_size = 64
    n = max(1, (len(payload) + chunk_size - 1) // chunk_size)
    out = []
    for i in range(n):
        part = payload[i * chunk_size : (i + 1) * chunk_size]
        hdr = struct.pack(
            HEADER_FMT,
            magic,
            seq & 0xFFFFFFFF,
            i & 0xFFFF,
            n & 0xFFFF,
            width & 0xFFFF,
            height & 0xFFFF,
        )
        out.append(hdr + part)
    return out


def pack_intrinsics(fx, fy, cx, cy, width, height):
    return struct.pack(
        INTRINSICS_FMT,
        MAGIC_INTRINSICS,
        float(fx),
        float(fy),
        float(cx),
        float(cy),
        int(width) & 0xFFFF,
        int(height) & 0xFFFF,
    )


def unpack_intrinsics(datagram):
    # type: (bytes) -> Optional[dict]
    if len(datagram) < INTRINSICS_SIZE:
        return None
    magic, fx, fy, cx, cy, width, height = struct.unpack(
        INTRINSICS_FMT, datagram[:INTRINSICS_SIZE]
    )
    if magic != MAGIC_INTRINSICS:
        return None
    return {
        "fx": float(fx),
        "fy": float(fy),
        "cx": float(cx),
        "cy": float(cy),
        "width": int(width),
        "height": int(height),
    }


class JpegReassembler(object):
    def __init__(self, magic=MAGIC_COLOR, stale_sec=0.35, max_inflight=1):
        # max_inflight=1: abandon older incomplete frames as soon as a newer
        # seq starts — cuts display/YOLO lag under WiFi reordering/loss.
        self.magic = magic
        self.stale_sec = stale_sec
        self.max_inflight = max(1, int(max_inflight))
        self._buf = {}  # type: Dict[int, dict]

    def push(self, datagram, now):
        # type: (bytes, float) -> Optional[Tuple[int, int, int, bytes]]
        if len(datagram) < HEADER_SIZE:
            return None
        magic, seq, index, count, width, height = struct.unpack(
            HEADER_FMT, datagram[:HEADER_SIZE]
        )
        if magic != self.magic or count < 1 or index >= count:
            return None
        payload = datagram[HEADER_SIZE:]
        slot = self._buf.get(seq)
        if slot is None:
            slot = {
                "count": count,
                "w": width,
                "h": height,
                "parts": {},
                "t0": now,
            }
            self._buf[seq] = slot
        slot["parts"][index] = payload
        slot["count"] = count
        slot["w"] = width
        slot["h"] = height
        # Never drop the seq we are filling — stale drop used to KeyError here.
        self._drop_stale(now, keep_seq=seq)
        self._trim_inflight(keep_seq=seq)
        if len(slot["parts"]) >= slot["count"]:
            pieces = [slot["parts"].get(i) for i in range(slot["count"])]
            if any(p is None for p in pieces):
                return None
            blob = b"".join(pieces)
            self._buf.pop(seq, None)
            return seq, width, height, blob
        return None

    def _drop_stale(self, now, keep_seq=None):
        dead = [
            s
            for s, v in self._buf.items()
            if s != keep_seq and now - v["t0"] > self.stale_sec
        ]
        for s in dead:
            self._buf.pop(s, None)

    def _trim_inflight(self, keep_seq=None):
        """Keep only the newest incomplete frames — reduces lag under loss."""
        if len(self._buf) <= self.max_inflight:
            return
        # Prefer higher seq (wrap-aware enough for short windows).
        ordered = sorted(self._buf.keys(), reverse=True)
        keep = set(ordered[: self.max_inflight])
        if keep_seq is not None:
            keep.add(keep_seq)
        for s in list(self._buf.keys()):
            if s not in keep:
                self._buf.pop(s, None)
