#!/usr/bin/env python3
"""
Fake robot for testing lidar_viewer. No third-party packages needed.

 - Generates a test occupancy map (test_map.pgm + test_map.yaml) if it doesn't exist.
 - Drives a robot around that map (wander + obstacle avoidance).
 - Sends over UDP, as JSON:
       reset : initial pose (once, at start)
       odom  : incremental motion (robot frame) at --rate Hz
       scan  : simulated 360-degree lidar (raycast on the map) every --scan-every ticks

Usage:
    python3 robot_simulator.py                       # -> 127.0.0.1:5005
    python3 robot_simulator.py --host 192.168.1.20   # viewer on another PC
    python3 robot_simulator.py --odom-noise 0.03     # watch dead-reckoning drift
"""
import argparse
import json
import math
import os
import random
import socket
import time

HERE = os.path.dirname(os.path.abspath(__file__))


# ----------------------------------------------------------------------------- map
def make_test_map(yaml_path, res=0.05, w_m=12.0, h_m=8.0):
    W, H = int(w_m / res), int(h_m / res)
    grid = bytearray([254]) * (W * H)           # 254 = free (ROS convention), 0 = occupied

    def fill(x0, y0, x1, y1, val=0):
        c0, c1 = max(0, int(x0 / res)), min(W, int(math.ceil(x1 / res)))
        r0, r1 = max(0, H - int(math.ceil(y1 / res))), min(H, H - int(y0 / res))
        for r in range(r0, r1):
            grid[r * W + c0:r * W + c1] = bytes([val]) * (c1 - c0)

    t = 0.15
    fill(0, 0, w_m, t)                          # outer walls
    fill(0, h_m - t, w_m, h_m)
    fill(0, 0, t, h_m)
    fill(w_m - t, 0, w_m, h_m)
    fill(4.0, 0, 4.0 + t, 5.0)                  # inner walls with gaps
    fill(8.0, 3.0, 8.0 + t, h_m)
    fill(6.0, 1.5, 7.0, 2.5)                    # boxes
    fill(2.0, 5.5, 3.0, 6.5)
    fill(10.0, 5.0, 10.5, 5.5)

    base = os.path.splitext(yaml_path)[0]
    with open(base + ".pgm", "wb") as f:
        f.write(b"P5\n# test map\n%d %d\n255\n" % (W, H))
        f.write(bytes(grid))
    with open(yaml_path, "w") as f:
        f.write("image: %s\nresolution: %g\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.196\n" % (os.path.basename(base) + ".pgm", res))
    print("Generated test map:", yaml_path)


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    pos = 0

    def token():
        nonlocal pos
        while True:
            while pos < len(data) and data[pos:pos + 1].isspace():
                pos += 1
            if data[pos:pos + 1] == b"#":
                while pos < len(data) and data[pos:pos + 1] != b"\n":
                    pos += 1
            else:
                break
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        return data[start:pos]

    magic, w, h, maxv = token(), int(token()), int(token()), int(token())
    if magic != b"P5" or maxv > 255:
        raise ValueError("only 8-bit binary PGM (P5) supported by the simulator")
    pos += 1
    return w, h, data[pos:pos + w * h]


class World:
    def __init__(self, yaml_path):
        info = {}
        with open(yaml_path) as f:
            for line in f:
                line = line.split("#")[0]
                if ":" in line:
                    k, v = line.split(":", 1)
                    info[k.strip()] = v.strip()
        self.res = float(info["resolution"])
        o = info["origin"].strip("[]").split(",")
        self.ox, self.oy = float(o[0]), float(o[1])
        negate = int(info.get("negate", "0")) != 0
        pgm = os.path.join(os.path.dirname(yaml_path), info["image"].strip("'\""))
        self.w, self.h, px = read_pgm(pgm)
        # occupied if occupancy probability > 0.65
        self.occ = bytearray(
            1 if ((v / 255.0 if negate else (255 - v) / 255.0) > 0.65) else 0 for v in px)

    def occupied(self, x, y):
        c = math.floor((x - self.ox) / self.res)
        r = self.h - 1 - math.floor((y - self.oy) / self.res)
        if c < 0 or r < 0 or c >= self.w or r >= self.h:
            return True
        return self.occ[r * self.w + c] == 1

    def raycast(self, x, y, a, max_r):
        dx, dy = math.cos(a), math.sin(a)
        step = self.res
        d = step
        while d < max_r:
            if self.occupied(x + dx * d, y + dy * d):
                return d
            d += step
        return None


# ----------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1", help="PC running lidar_viewer")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--map", default=os.path.join(HERE, "test_map.yaml"))
    ap.add_argument("--make-map", action="store_true", help="(re)generate the test map and exit")
    ap.add_argument("--start", type=float, nargs=3, default=[1.5, 1.5, 0.0], metavar=("X", "Y", "YAW"))
    ap.add_argument("--rate", type=float, default=20.0, help="odometry rate, Hz")
    ap.add_argument("--scan-every", type=int, default=2, help="send a scan every N odometry ticks")
    ap.add_argument("--rays", type=int, default=360)
    ap.add_argument("--range-max", type=float, default=8.0)
    ap.add_argument("--speed", type=float, default=0.5, help="m/s")
    ap.add_argument("--turn-rate", type=float, default=1.2, help="rad/s")
    ap.add_argument("--lidar-noise", type=float, default=0.01, help="range std-dev, m")
    ap.add_argument("--odom-noise", type=float, default=0.0,
                    help="relative odometry error std-dev (e.g. 0.03 = 3%%) -> dead-reckoning drift")
    ap.add_argument("--duration", type=float, default=0.0, help="seconds, 0 = forever")
    args = ap.parse_args()

    if args.make_map or not os.path.exists(args.map):
        make_test_map(args.map)
        if args.make_map:
            return

    world = World(args.map)
    x, y, th = args.start
    if world.occupied(x, y):
        raise SystemExit("Start pose is inside an obstacle; choose another with --start")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.host, args.port)

    def send(obj):
        sock.sendto(json.dumps(obj, separators=(",", ":")).encode(), dest)

    send({"type": "reset", "x": x, "y": y, "theta": th})
    print("Sending to %s:%d  (Ctrl+C to stop)" % dest)

    dt = 1.0 / args.rate
    tick = 0
    turn_left = 0.0
    turn_dir = 1.0
    t_start = time.time()

    try:
        while True:
            t0 = time.time()

            # --- simple behaviour: go straight, turn away when something is close
            ahead = [world.raycast(x, y, th + o, 1.0) for o in (-0.35, 0.0, 0.35)]
            blocked = any(d is not None and d < 0.6 for d in ahead)
            if turn_left > 0:
                v, w = 0.0, turn_dir * args.turn_rate
                turn_left -= dt
            elif blocked:
                turn_dir = random.choice((-1.0, 1.0))
                turn_left = random.uniform(0.6, 1.6) * (math.pi / 2) / args.turn_rate
                v, w = 0.0, turn_dir * args.turn_rate
            else:
                v, w = args.speed, random.gauss(0.0, 0.05)

            # --- true motion
            d_fwd, d_th = v * dt, w * dt
            x += d_fwd * math.cos(th + d_th / 2)
            y += d_fwd * math.sin(th + d_th / 2)
            th += d_th

            # --- odometry (what the robot "measures")
            k1 = 1.0 + random.gauss(0.0, args.odom_noise)
            k2 = 1.0 + random.gauss(0.0, args.odom_noise)
            send({"type": "odom", "dx": round(d_fwd * k1, 5), "dy": 0.0, "dtheta": round(d_th * k2, 5)})

            # --- lidar
            if tick % args.scan_every == 0:
                inc = 2 * math.pi / args.rays
                ranges = []
                for i in range(args.rays):
                    r = world.raycast(x, y, th + i * inc, args.range_max)
                    ranges.append(0.0 if r is None else round(max(0.0, r + random.gauss(0, args.lidar_noise)), 3))
                send({"type": "scan", "angle_min": 0.0, "angle_inc": inc,
                      "range_min": 0.05, "range_max": args.range_max, "ranges": ranges})

            tick += 1
            if tick % int(args.rate) == 0:
                print("t=%5.1fs  true pose: x=%.2f y=%.2f yaw=%.0f deg" %
                      (time.time() - t_start, x, y, math.degrees(th) % 360))
            if args.duration and time.time() - t_start >= args.duration:
                break
            time.sleep(max(0.0, dt - (time.time() - t0)))
    except KeyboardInterrupt:
        print("\nstopped")


if __name__ == "__main__":
    main()
