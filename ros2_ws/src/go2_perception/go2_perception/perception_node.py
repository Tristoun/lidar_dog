#!/usr/bin/env python3
"""Receive Go2 JPEG/depth UDP → ROS 2 + YOLO + 3D localisation (D435i_ROS-style).

Debug:
  ros2 topic hz /go2/camera/image/compressed
  ros2 topic echo /go2/detections
  ros2 topic echo /go2/detections_3d
  # RViz / Foxglove: MarkerArray /go2/detection_markers  (Fixed Frame = camera_color_optical_frame or base_link)
"""
import json
import socket
import threading
import time
import zlib

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Quaternion
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import String
from vision_msgs.msg import (
    BoundingBox3D,
    Detection3D,
    Detection3DArray,
    ObjectHypothesisWithPose,
)
from visualization_msgs.msg import Marker, MarkerArray

from go2_perception.udp_jpeg import (
    MAGIC_COLOR,
    MAGIC_DEPTH,
    MAGIC_DEPTH_RAW,
    MAGIC_DETS,
    JpegReassembler,
    unpack_intrinsics,
)


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("go2_perception")
        p = self.declare_parameter
        self.listen_port = int(p("udp_port", 5007).value)
        self.depth_port = int(p("depth_udp_port", 5008).value)
        self.depth_raw_port = int(p("depth_raw_port", 5009).value)
        self.dets_udp_port = int(p("dets_udp_port", 5016).value)
        self.enable_depth = bool(p("enable_depth", False).value)
        self.enable_raw_depth = bool(p("enable_raw_depth", False).value)
        # Edge mode: Jetson runs YOLO@960 and sends G2DT JSON; PC only republishes.
        self.edge_mode = bool(p("edge_mode", True).value)
        self.enable_yolo = bool(p("enable_yolo", not self.edge_mode).value)
        if self.edge_mode:
            self.enable_yolo = False
        self.model_path = str(p("model_path", "yolov8n.pt").value)
        self.imgsz = int(p("imgsz", 960).value)
        self.conf = float(p("conf", 0.25).value)
        self.publish_annotated = bool(p("publish_annotated", True).value)
        self.min_depth = float(p("min_depth", 0.15).value)
        self.max_depth = float(p("max_depth", 8.0).value)
        self.depth_margin = float(p("depth_margin", 0.15).value)
        self.frame_id = str(p("frame_id", "camera_color_optical_frame").value)
        self.marker_scale = float(p("marker_scale", 0.12).value)

        self.img_pub = self.create_publisher(
            CompressedImage, "/go2/camera/image/compressed", 10
        )
        self.depth_pub = None
        if self.enable_depth:
            self.depth_pub = self.create_publisher(
                CompressedImage, "/go2/camera/depth_color/compressed", 10
            )
        self.info_pub = self.create_publisher(
            CameraInfo, "/go2/camera/camera_info", 10
        )
        self.det_pub = self.create_publisher(String, "/go2/detections", 10)
        self.det3d_pub = self.create_publisher(
            Detection3DArray, "/go2/detections_3d", 10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, "/go2/detection_markers", 10
        )
        self.ann_pub = None
        if self.publish_annotated:
            self.ann_pub = self.create_publisher(
                CompressedImage, "/go2/camera/annotated/compressed", 10
            )

        self._reasm = JpegReassembler(magic=MAGIC_COLOR)
        self._reasm_depth = JpegReassembler(magic=MAGIC_DEPTH)
        self._reasm_raw = JpegReassembler(magic=MAGIC_DEPTH_RAW)
        self._reasm_dets = JpegReassembler(magic=MAGIC_DETS)
        self._lock = threading.Lock()
        # Image path (latency-critical): publish ASAP, never wait on YOLO.
        self._pub_color = None  # (seq, w, h, jpeg_bytes)
        self._pub_depth = None
        self._yolo_frame = None  # latest for worker (may drop)
        self._yolo_event = threading.Event()
        self._latest_raw = None  # (seq, w, h, z16 ndarray)
        self._edge_payload = None  # latest edge JSON dict
        self._intrinsics = None
        self._stop = False
        self._sock = None
        self._sock_depth = None
        self._sock_raw = None
        self._sock_dets = None
        self._n_frames = 0
        self._n_pub = 0
        self._n_decode_fail = 0
        self._n_det_frames = 0
        self._last_stats = time.monotonic()

        self._thread = threading.Thread(target=self._udp_loop, name="jpeg_udp")
        self._thread.daemon = True
        self._thread.start()
        if self.enable_depth:
            self._thread_d = threading.Thread(
                target=self._udp_depth_loop, name="depth_udp"
            )
            self._thread_d.daemon = True
            self._thread_d.start()
        if self.enable_raw_depth:
            self._thread_r = threading.Thread(
                target=self._udp_raw_loop, name="depth_raw_udp"
            )
            self._thread_r.daemon = True
            self._thread_r.start()
        if self.edge_mode:
            self._thread_e = threading.Thread(
                target=self._udp_dets_loop, name="dets_udp"
            )
            self._thread_e.daemon = True
            self._thread_e.start()

        self._cv2 = None
        self._np = None
        self._model = None
        self._device = "cpu"
        try:
            import numpy as np

            self._np = np
        except Exception as exc:
            self.get_logger().error("numpy indisponible: %s" % exc)
        if self.enable_yolo:
            self._init_yolo()
            self._yolo_thread = threading.Thread(
                target=self._yolo_loop, name="yolo_worker"
            )
            self._yolo_thread.daemon = True
            self._yolo_thread.start()

        # Fast publish only — YOLO runs on its own thread (or edge UDP).
        self.create_timer(0.01, self._pub_tick)
        depth_txt = ""
        if self.enable_depth:
            depth_txt += " · depth colormap :%d" % self.depth_port
        if self.enable_raw_depth:
            depth_txt += " · depth raw :%d" % self.depth_raw_port
        if self.edge_mode:
            depth_txt += " · edge dets :%d" % self.dets_udp_port
        self.get_logger().info(
            "écoute UDP :%d → /go2/camera/image/compressed%s · yolo=%s edge=%s"
            % (
                self.listen_port,
                depth_txt,
                bool(self._model),
                self.edge_mode,
            )
        )

    def _init_yolo(self):
        try:
            import cv2
            import numpy as np
            import torch
            from ultralytics import YOLO
        except Exception as exc:
            self.get_logger().error(
                "YOLO indisponible (%s). Images ROS seulement." % exc
            )
            self.enable_yolo = False
            return
        self._cv2 = cv2
        self._np = np
        self._device = 0 if torch.cuda.is_available() else "cpu"
        try:
            self._model = YOLO(self.model_path)
            dummy = np.zeros((480, 640, 3), dtype=np.uint8) #size of stream img
            self._model.predict(
                dummy,
                imgsz=self.imgsz,
                device=self._device,
                conf=self.conf,
                visualize=False,
                verbose=False,
            )
            self.get_logger().info(
                "YOLO %s device=%s imgsz=%d"
                % (self.model_path, self._device, self.imgsz)
            )
        except Exception as exc:
            self.get_logger().error("chargement YOLO: %s" % exc)
            self._model = None
            self.enable_yolo = False

    def _bind_udp(self, port, label, rcvbuf=(256 << 10)):
        # Small RCVBUF drops stale packets in-kernel → lower display lag.
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, int(rcvbuf))
        except OSError:
            pass
        try:
            sock.bind(("0.0.0.0", port))
        except OSError as exc:
            self.get_logger().error("bind UDP :%d (%s): %s" % (port, label, exc))
            sock.close()
            return None
        sock.settimeout(0.2)
        self.get_logger().info("UDP %s bind 0.0.0.0:%d" % (label, port))
        return sock

    def _drain_recv(self, sock, on_datagram):
        """Recv until empty; on_datagram returns completed frame or None."""
        latest = None
        sock.setblocking(False)
        try:
            while True:
                try:
                    data, _addr = sock.recvfrom(2048)
                except (BlockingIOError, InterruptedError):
                    break
                except OSError:
                    break
                got = on_datagram(data)
                if got is not None:
                    latest = got
        finally:
            sock.setblocking(True)
            try:
                sock.settimeout(0.2)
            except OSError:
                pass
        return latest

    def _maybe_intrinsics(self, data):
        intr = unpack_intrinsics(data)
        if intr is None:
            return False
        with self._lock:
            self._intrinsics = intr
        return True

    def _udp_loop(self):
        sock = self._bind_udp(self.listen_port, "color", rcvbuf=(256 << 10))
        if sock is None:
            return
        self._sock = sock

        def on_datagram(data):
            if self._maybe_intrinsics(data):
                return None
            return self._reasm.push(data, time.monotonic())

        while not self._stop:
            try:
                data, _addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            latest = on_datagram(data)
            drained = self._drain_recv(sock, on_datagram)
            if drained is not None:
                latest = drained
            if latest is None:
                continue
            with self._lock:
                self._pub_color = latest
                self._yolo_frame = latest
            self._yolo_event.set()
        try:
            sock.close()
        except OSError:
            pass

    def _udp_depth_loop(self):
        sock = self._bind_udp(self.depth_port, "depth", rcvbuf=(256 << 10))
        if sock is None:
            return
        self._sock_depth = sock

        def on_datagram(data):
            return self._reasm_depth.push(data, time.monotonic())

        while not self._stop:
            try:
                data, _addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            latest = on_datagram(data)
            drained = self._drain_recv(sock, on_datagram)
            if drained is not None:
                latest = drained
            if latest is None:
                continue
            with self._lock:
                self._pub_depth = latest
        try:
            sock.close()
        except OSError:
            pass

    def _udp_raw_loop(self):
        # Larger buf ok — depth is throttled on robot; not on the live view path.
        sock = self._bind_udp(self.depth_raw_port, "depth_raw", rcvbuf=(1 << 20))
        if sock is None:
            return
        self._sock_raw = sock
        while not self._stop:
            try:
                data, _addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if self._maybe_intrinsics(data):
                continue
            got = self._reasm_raw.push(data, time.monotonic())
            if got is None:
                continue
            seq, w, h, blob = got
            try:
                raw = zlib.decompress(blob)
            except zlib.error:
                continue
            if self._np is None:
                try:
                    import numpy as np

                    self._np = np
                except Exception:
                    continue
            expected = w * h * 2
            if len(raw) != expected:
                continue
            depth = self._np.frombuffer(raw, dtype=self._np.uint16).reshape((h, w))
            with self._lock:
                self._latest_raw = (seq, w, h, depth.copy())
        try:
            sock.close()
        except OSError:
            pass

    def _udp_dets_loop(self):
        sock = self._bind_udp(self.dets_udp_port, "edge_dets", rcvbuf=(512 << 10))
        if sock is None:
            return
        self._sock_dets = sock

        def on_datagram(data):
            if self._maybe_intrinsics(data):
                return None
            return self._reasm_dets.push(data, time.monotonic())

        while not self._stop:
            try:
                data, _addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            latest = on_datagram(data)
            drained = self._drain_recv(sock, on_datagram)
            if drained is not None:
                latest = drained
            if latest is None:
                continue
            _seq, _w, _h, blob = latest
            try:
                payload = json.loads(blob.decode("utf-8"))
            except (ValueError, UnicodeDecodeError):
                continue
            with self._lock:
                self._edge_payload = payload
        try:
            sock.close()
        except OSError:
            pass

    def deproject(self, u, v, z, intr):
        """Pixel (u,v) + depth z (m) → Point in camera optical frame."""
        x = (u - intr["cx"]) * z / intr["fx"]
        y = (v - intr["cy"]) * z / intr["fy"]
        return Point(x=float(x), y=float(y), z=float(z))

    def get_robust_depth(self, depth_image, x1, y1, x2, y2):
        """Median depth (m) inside a shrunk bbox — same idea as D435i_ROS.py."""
        if self._np is None:
            return None
        h, w = depth_image.shape
        mx = int((x2 - x1) * self.depth_margin)
        my = int((y2 - y1) * self.depth_margin)
        x1s = max(0, x1 + mx)
        y1s = max(0, y1 + my)
        x2s = min(w, x2 - mx)
        y2s = min(h, y2 - my)
        if x2s <= x1s or y2s <= y1s:
            return None
        roi = depth_image[y1s:y2s, x1s:x2s].astype(self._np.float32) / 1000.0
        valid = roi[(roi > self.min_depth) & (roi < self.max_depth)]
        if valid.size < 10:
            return None
        return float(self._np.median(valid))

    def _publish_camera_info(self, stamp, intr):
        msg = CameraInfo()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.width = int(intr.get("width", 640))
        msg.height = int(intr.get("height", 480))
        fx, fy, cx, cy = intr["fx"], intr["fy"], intr["cx"], intr["cy"]
        msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.distortion_model = "plumb_bob"
        self.info_pub.publish(msg)

    def _make_markers(self, stamp, detections_xyz):
        arr = MarkerArray()
        # Clear previous
        clear = Marker()
        clear.header.stamp = stamp
        clear.header.frame_id = self.frame_id
        clear.ns = "go2_det"
        clear.id = 0
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for i, d in enumerate(detections_xyz):
            pos = d["position"]
            label = d.get("label", "?")
            conf = d.get("conf", 0.0)

            sphere = Marker()
            sphere.header.stamp = stamp
            sphere.header.frame_id = self.frame_id
            sphere.ns = "go2_det"
            sphere.id = i * 2 + 1
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = pos
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = self.marker_scale
            sphere.scale.y = self.marker_scale
            sphere.scale.z = self.marker_scale
            sphere.color.r = 0.1
            sphere.color.g = 0.9
            sphere.color.b = 0.2
            sphere.color.a = 0.9
            sphere.lifetime.sec = 0
            sphere.lifetime.nanosec = 400000000
            arr.markers.append(sphere)

            text = Marker()
            text.header = sphere.header
            text.ns = "go2_det"
            text.id = i * 2 + 2
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = pos.x
            text.pose.position.y = pos.y
            text.pose.position.z = pos.z - 0.08
            text.pose.orientation.w = 1.0
            text.scale.z = 0.06
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 1.0
            text.text = "%s %.2f  z=%.2fm" % (label, conf, pos.z)
            text.lifetime.sec = 0
            text.lifetime.nanosec = 400000000
            arr.markers.append(text)
        return arr

    def _maybe_log_stats(self):
        now = time.monotonic()
        if now - self._last_stats < 5.0:
            return
        self.get_logger().info(
            "cam stats 5s: pub=%d yolo_frames=%d decode_fail=%d with_det=%d"
            % (self._n_pub, self._n_frames, self._n_decode_fail, self._n_det_frames)
        )
        self._n_pub = 0
        self._n_frames = 0
        self._n_decode_fail = 0
        self._n_det_frames = 0
        self._last_stats = now

    def _publish_edge_dets(self, payload, stamp):
        dets = payload.get("detections") or []
        if dets:
            self._n_det_frames += 1
        self._n_frames += 1
        # Keep schema compatible with pick_trigger tracker.
        out = {
            "seq": payload.get("seq"),
            "width": payload.get("width"),
            "height": payload.get("height"),
            "frame_id": payload.get("frame_id", self.frame_id),
            "has_depth": payload.get("has_depth", False),
            "has_intrinsics": payload.get("has_intrinsics", False),
            "detections": dets,
            "edge": True,
            "infer_ms": payload.get("infer_ms"),
            "device": payload.get("device"),
        }
        self.det_pub.publish(String(data=json.dumps(out, separators=(",", ":"))))

        det_array = Detection3DArray()
        det_array.header.stamp = stamp
        det_array.header.frame_id = self.frame_id
        dets_xyz = []
        for d in dets:
            pos = d.get("position")
            if not pos:
                continue
            point = Point(
                x=float(pos["x"]), y=float(pos["y"]), z=float(pos["z"])
            )
            label = d.get("label", "?")
            conf = float(d.get("conf", 0.0))
            det = Detection3D()
            det.header = det_array.header
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = label
            hyp.hypothesis.score = conf
            hyp.pose.pose.position = point
            hyp.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
            det.results.append(hyp)
            bbox = BoundingBox3D()
            bbox.center.position = point
            bbox.center.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
            bbox.size.x = 0.15
            bbox.size.y = 0.15
            bbox.size.z = 0.15
            det.bbox = bbox
            det_array.detections.append(det)
            dets_xyz.append({"label": label, "conf": conf, "position": point})
        self.det3d_pub.publish(det_array)
        self.marker_pub.publish(self._make_markers(stamp, dets_xyz))

    def _pub_tick(self):
        """Publish latest preview JPEG + edge dets — never runs YOLO here."""
        with self._lock:
            latest = self._pub_color
            self._pub_color = None
            latest_d = self._pub_depth
            self._pub_depth = None
            edge = self._edge_payload
            self._edge_payload = None
            intr = self._intrinsics

        stamp = self.get_clock().now().to_msg()
        if intr is not None:
            self._publish_camera_info(stamp, intr)

        if latest_d is not None and self.depth_pub is not None:
            _seq, _w, _h, djpeg = latest_d
            dmsg = CompressedImage()
            dmsg.header.stamp = stamp
            dmsg.header.frame_id = "go2_camera_depth"
            dmsg.format = "jpeg"
            dmsg.data = djpeg
            self.depth_pub.publish(dmsg)

        if edge is not None:
            self._publish_edge_dets(edge, stamp)

        if latest is not None:
            _seq, _w, _h, jpeg = latest
            msg = CompressedImage()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
            msg.format = "jpeg"
            msg.data = jpeg
            self.img_pub.publish(msg)
            if self.ann_pub is not None and self.edge_mode:
                # Preview from Jetson is already annotated when edge_vision sends it.
                amsg = CompressedImage()
                amsg.header = msg.header
                amsg.format = "jpeg"
                amsg.data = jpeg
                self.ann_pub.publish(amsg)
            self._n_pub += 1

        self._maybe_log_stats()

    def _yolo_loop(self):
        while not self._stop:
            self._yolo_event.wait(timeout=0.5)
            self._yolo_event.clear()
            if self._stop or not self._model or self._cv2 is None:
                continue
            with self._lock:
                latest = self._yolo_frame
                self._yolo_frame = None
                latest_raw = self._latest_raw
                intr = self._intrinsics
            if latest is None:
                continue
            self._run_yolo(latest, latest_raw, intr)

    def _run_yolo(self, latest, latest_raw, intr):
        seq, w, h, jpeg = latest
        stamp = self.get_clock().now().to_msg()
        self._n_frames += 1
        arr = self._np.frombuffer(jpeg, dtype=self._np.uint8)
        bgr = self._cv2.imdecode(arr, self._cv2.IMREAD_COLOR)
        if bgr is None:
            self._n_decode_fail += 1
            self._maybe_log_stats()
            return

        results = self._model.predict(
            bgr,
            imgsz=self.imgsz,
            device=self._device,
            conf=self.conf,
            visualize=False,
            verbose=False,
        )
        dets = []
        dets_xyz = []
        annotated = bgr
        depth_img = latest_raw[3] if latest_raw is not None else None

        det_array = Detection3DArray()
        det_array.header.stamp = stamp
        det_array.header.frame_id = self.frame_id

        if results:
            r0 = results[0]
            names = r0.names or {}
            if r0.boxes is not None:
                for box in r0.boxes:
                    xyxy = box.xyxy[0].tolist()
                    cls_id = int(box.cls[0].item()) if box.cls is not None else -1
                    conf = float(box.conf[0].item()) if box.conf is not None else 0.0
                    label = names.get(cls_id, str(cls_id))
                    x1, y1, x2, y2 = [int(v) for v in xyxy]
                    entry = {
                        "class_id": cls_id,
                        "label": label,
                        "conf": conf,
                        "xyxy": [float(v) for v in xyxy],
                    }

                    if depth_img is not None and intr is not None:
                        hc, wc = bgr.shape[0], bgr.shape[1]
                        hd, wd = depth_img.shape[0], depth_img.shape[1]
                        if hd != hc or wd != wc:
                            sx = float(wd) / float(wc)
                            sy = float(hd) / float(hc)
                            dx1 = int(x1 * sx)
                            dy1 = int(y1 * sy)
                            dx2 = int(x2 * sx)
                            dy2 = int(y2 * sy)
                        else:
                            dx1, dy1, dx2, dy2 = x1, y1, x2, y2
                        z = self.get_robust_depth(depth_img, dx1, dy1, dx2, dy2)
                        if z is not None:
                            u = 0.5 * (x1 + x2)
                            v = 0.5 * (y1 + y2)
                            point = self.deproject(u, v, z, intr)
                            entry["position"] = {
                                "x": point.x,
                                "y": point.y,
                                "z": point.z,
                            }
                            entry["depth_m"] = z

                            det = Detection3D()
                            det.header = det_array.header
                            hyp = ObjectHypothesisWithPose()
                            hyp.hypothesis.class_id = label
                            hyp.hypothesis.score = conf
                            hyp.pose.pose.position = point
                            hyp.pose.pose.orientation = Quaternion(
                                x=0.0, y=0.0, z=0.0, w=1.0
                            )
                            det.results.append(hyp)
                            bbox = BoundingBox3D()
                            bbox.center.position = point
                            bbox.center.orientation = Quaternion(
                                x=0.0, y=0.0, z=0.0, w=1.0
                            )
                            bbox.size.x = 0.15
                            bbox.size.y = 0.15
                            bbox.size.z = 0.15
                            det.bbox = bbox
                            det_array.detections.append(det)
                            dets_xyz.append(
                                {"label": label, "conf": conf, "position": point}
                            )

                    dets.append(entry)
            if self.ann_pub is not None:
                try:
                    annotated = r0.plot()
                except Exception:
                    annotated = bgr

        if dets:
            self._n_det_frames += 1
        self._maybe_log_stats()

        self.det_pub.publish(
            String(
                data=json.dumps(
                    {
                        "seq": seq,
                        "width": w,
                        "height": h,
                        "frame_id": self.frame_id,
                        "has_depth": depth_img is not None,
                        "has_intrinsics": intr is not None,
                        "detections": dets,
                    },
                    separators=(",", ":"),
                )
            )
        )
        self.det3d_pub.publish(det_array)
        self.marker_pub.publish(self._make_markers(stamp, dets_xyz))

        if self.ann_pub is not None:
            ok, enc = self._cv2.imencode(
                ".jpg", annotated, [int(self._cv2.IMWRITE_JPEG_QUALITY), 50]
            )
            if ok:
                amsg = CompressedImage()
                amsg.header.stamp = stamp
                amsg.header.frame_id = self.frame_id
                amsg.format = "jpeg"
                amsg.data = enc.tobytes()
                self.ann_pub.publish(amsg)

    def destroy_node(self):
        self._stop = True
        self._yolo_event.set()
        for sock in (self._sock, self._sock_depth, self._sock_raw, self._sock_dets):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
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
