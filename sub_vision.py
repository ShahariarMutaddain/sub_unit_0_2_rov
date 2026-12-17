#!/usr/bin/env python3
"""
Live Underwater Camera Viewer, Object Detector & Distance Measurer for sub_unit_0_2.

Runs in a separate window alongside Gazebo Harmonic OR directly on real ROV hardware:
  - Gazebo RGB-D camera:     python3 sub_vision.py --source gazebo
  - Intel RealSense (HW):    python3 sub_vision.py --source realsense
  - USB / Pi / Underwater:   python3 sub_vision.py --source 0 --hfov 80
  - Video file test:         python3 sub_vision.py --source dive_clip.mp4
  - With YOLOv8 model:       python3 sub_vision.py --source gazebo --model yolov8n.pt

Window hotkeys:
  D : Toggle RGB-only vs RGB + Colorized Depth side-by-side view
  O : Toggle depth-based unknown obstacle detection
  W : Toggle underwater white-balance correction
  S : Save annotated PNG snapshot
  Q / Esc : Quit
"""

import argparse
import base64
from datetime import datetime
import json
import os
import subprocess
import sys
import threading
import time
from typing import Optional, Tuple

import cv2
import numpy as np

from vision_core import (
    CameraIntrinsics,
    UnderwaterVisionPipeline,
    annotate_frame,
)


class GazeboRgbdSource:
    """Reads live RGB + Depth + CameraInfo from Gazebo Harmonic RGB-D camera sensor."""

    def __init__(self, topic_prefix: str = "/sub_unit_0_2/camera"):
        self.topic_prefix = topic_prefix.rstrip("/")
        self.image_topic = f"{self.topic_prefix}/image"
        self.depth_topic = f"{self.topic_prefix}/depth_image"
        self.info_topic = f"{self.topic_prefix}/camera_info"

        self._lock = threading.Lock()
        self._bgr: Optional[np.ndarray] = None
        self._depth: Optional[np.ndarray] = None
        self._intrinsics = CameraIntrinsics()
        self._stop = False
        self._procs = []
        self._native = False

        if not self._init_native():
            self._init_cli_fallback()

    def _init_native(self) -> bool:
        try:
            import gz.transport13 as gz_t
            import gz.msgs10.image_pb2 as image_pb2
            import gz.msgs10.camera_info_pb2 as camera_info_pb2

            self._node = gz_t.Node()
            self._node.subscribe(image_pb2.Image, self.image_topic, self._on_native_rgb)
            self._node.subscribe(image_pb2.Image, self.depth_topic, self._on_native_depth)
            self._node.subscribe(camera_info_pb2.CameraInfo, self.info_topic, self._on_native_info)
            self._native = True
            return True
        except Exception:
            return False

    def _on_native_rgb(self, msg):
        w, h = int(msg.width), int(msg.height)
        if w <= 0 or h <= 0 or not msg.data:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if arr.size == w * h * 3:
            bgr = cv2.cvtColor(arr.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
        elif arr.size == w * h * 4:
            bgr = cv2.cvtColor(arr.reshape((h, w, 4)), cv2.COLOR_RGBA2BGR)
        elif arr.size == w * h:
            bgr = cv2.cvtColor(arr.reshape((h, w)), cv2.COLOR_GRAY2BGR)
        else:
            return
        with self._lock:
            self._bgr = bgr
            if self._intrinsics.width != w or self._intrinsics.height != h:
                self._intrinsics = CameraIntrinsics.from_hfov(w, h, 80.0)

    def _on_native_depth(self, msg):
        w, h = int(msg.width), int(msg.height)
        if w <= 0 or h <= 0 or not msg.data:
            return
        arr = np.frombuffer(msg.data, dtype=np.float32)
        if arr.size == w * h:
            depth = arr.reshape((h, w)).copy()
            with self._lock:
                self._depth = depth

    def _on_native_info(self, msg):
        w, h = int(msg.width), int(msg.height)
        k = list(msg.intrinsics.k) if msg.HasField("intrinsics") else []
        if w > 0 and h > 0 and k:
            with self._lock:
                self._intrinsics = CameraIntrinsics.from_k_matrix(w, h, k)

    def _init_cli_fallback(self):
        print(
            "[VISION] gz.transport13 Python bindings not found; using `gz topic -e --json-output` stream.\n"
            "         For max FPS, install: sudo apt install -y python3-gz-transport13 python3-gz-msgs10",
            file=sys.stderr,
        )
        t_rgb = threading.Thread(target=self._cli_stream_worker, args=(self.image_topic, "rgb"), daemon=True)
        t_dep = threading.Thread(target=self._cli_stream_worker, args=(self.depth_topic, "depth"), daemon=True)
        t_rgb.start()
        t_dep.start()

    def _cli_stream_worker(self, topic: str, kind: str):
        proc = subprocess.Popen(
            ["gz", "topic", "-e", "--json-output", "-t", topic],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        self._procs.append(proc)
        try:
            assert proc.stdout is not None
            for line in proc.stdout:
                if self._stop:
                    break
                line = line.strip()
                if not line or not line.startswith("{"):
                    continue
                try:
                    obj = json.loads(line)
                    w = int(obj.get("width", 0))
                    h = int(obj.get("height", 0))
                    raw = base64.b64decode(obj["data"])
                except Exception:
                    continue
                if kind == "rgb":
                    arr = np.frombuffer(raw, dtype=np.uint8)
                    if arr.size == w * h * 3:
                        bgr = cv2.cvtColor(arr.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
                        with self._lock:
                            self._bgr = bgr
                            if self._intrinsics.width != w or self._intrinsics.height != h:
                                self._intrinsics = CameraIntrinsics.from_hfov(w, h, 80.0)
                elif kind == "depth":
                    arr = np.frombuffer(raw, dtype=np.float32)
                    if arr.size == w * h:
                        with self._lock:
                            self._depth = arr.reshape((h, w)).copy()
        finally:
            proc.terminate()

    def read(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], CameraIntrinsics]:
        with self._lock:
            bgr = None if self._bgr is None else self._bgr.copy()
            depth = None if self._depth is None else self._depth.copy()
            intr = self._intrinsics
        return bgr, depth, intr

    def close(self):
        self._stop = True
        for p in self._procs:
            try:
                p.terminate()
            except Exception:
                pass


class RealSenseSource:
    """Hardware Intel RealSense D435/D455/D405 aligned RGB-D source."""

    def __init__(self, width: int = 640, height: int = 480, fps: int = 30):
        try:
            import pyrealsense2 as rs
        except ImportError as exc:
            raise RuntimeError("pyrealsense2 not installed. Run `pip install pyrealsense2`.") from exc

        self._rs = rs
        self._pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        profile = self._pipeline.start(cfg)

        self._depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self._align = rs.align(rs.stream.color)

        color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_stream.get_intrinsics()
        self._intrinsics = CameraIntrinsics(
            width=intr.width,
            height=intr.height,
            fx=intr.fx,
            fy=intr.fy,
            cx=intr.ppx,
            cy=intr.ppy,
        )

    def read(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], CameraIntrinsics]:
        frames = self._pipeline.wait_for_frames(timeout_ms=2000)
        aligned = self._align.process(frames)
        color_frame = aligned.get_color_frame()
        depth_frame = aligned.get_depth_frame()
        if not color_frame:
            return None, None, self._intrinsics
        bgr = np.asanyarray(color_frame.get_data())
        depth = None
        if depth_frame:
            depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * float(self._depth_scale)
            depth[depth <= 0.0] = np.nan
        return bgr, depth, self._intrinsics

    def close(self):
        self._pipeline.stop()


class OpenCVCameraSource:
    """Hardware USB/CSI/IP webcam or recorded video source with pinhole intrinsics."""

    def __init__(self, source: str, width: int = 640, height: int = 480, hfov_deg: float = 80.0):
        cap_arg = int(source) if source.isdigit() else source
        self._cap = cv2.VideoCapture(cap_arg)
        if not self._cap.isOpened():
            raise RuntimeError(f"Unable to open camera/video source: {source}")
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        actual_w = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH) or width)
        actual_h = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or height)
        self._intrinsics = CameraIntrinsics.from_hfov(actual_w, actual_h, hfov_deg)

    def read(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], CameraIntrinsics]:
        ok, bgr = self._cap.read()
        if not ok:
            return None, None, self._intrinsics
        h, w = bgr.shape[:2]
        if w != self._intrinsics.width or h != self._intrinsics.height:
            self._intrinsics = CameraIntrinsics.from_hfov(w, h, 80.0)
        return bgr, None, self._intrinsics

    def close(self):
        self._cap.release()


class DetectionPublisher:
    """Optional Gazebo topic publisher so autonomous control scripts can read CV detections."""

    def __init__(self, topic: str = "/sub_unit_0_2/vision/detections"):
        self._pub = None
        try:
            import gz.transport13 as gz_t
            import gz.msgs10.stringmsg_pb2 as stringmsg_pb2

            self._node = gz_t.Node()
            self._msg_cls = stringmsg_pb2.StringMsg
            self._pub = self._node.advertise(topic, self._msg_cls)
        except Exception:
            self._pub = None

    def publish(self, detections):
        if self._pub is None:
            return
        msg = self._msg_cls()
        msg.data = json.dumps([d.to_dict() for d in detections])
        self._pub.publish(msg)


def write_vision_state(path: str, source_label: str, width: int, height: int, detections):
    """Atomically publish latest vision detections for sub_control.py / autonomous mode."""
    payload = {
        "timestamp": time.time(),
        "monotonic": time.monotonic(),
        "source": source_label,
        "width": int(width),
        "height": int(height),
        "detections": [d.to_dict() for d in detections],
    }
    tmp = f"{path}.tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        os.replace(tmp, path)
    except Exception:
        pass


def main():
    parser = argparse.ArgumentParser(description="Live submarine camera vision & distance measurement")
    parser.add_argument(
        "--source",
        default="gazebo",
        help="Camera source: 'gazebo', 'realsense', '0' (or /dev/video0), or a video path (default: gazebo)",
    )
    parser.add_argument("--topic-prefix", default="/sub_unit_0_2/camera", help="Gazebo RGB-D camera topic prefix")
    parser.add_argument("--model", default=None, help="Optional YOLOv8/YOLO11 .pt or .onnx weights path")
    parser.add_argument("--conf", type=float, default=0.35, help="YOLO confidence threshold (default: 0.35)")
    parser.add_argument("--no-color", action="store_true", help="Disable built-in underwater color/geometry detector")
    parser.add_argument("--detect-obstacles", action="store_true", help="Enable close-range depth obstacle clustering")
    parser.add_argument("--underwater-wb", action="store_true", help="Apply underwater white-balance correction")
    parser.add_argument("--known-width", type=float, default=None, help="Fallback real object width (m) for mono cameras")
    parser.add_argument("--hfov", type=float, default=80.0, help="Horizontal FOV (deg) for mono OpenCV cameras")
    parser.add_argument("--no-depth-view", action="store_true", help="Show RGB feed only (hide side-by-side depth map)")
    parser.add_argument("--raw", action="store_true", help="Show raw camera view without bounding boxes")
    parser.add_argument("--headless", action="store_true", help="Run without opening a GUI window")
    parser.add_argument("--print-json", action="store_true", help="Print detection JSON lines to stdout")
    parser.add_argument("--publish-detections", action="store_true", help="Publish detections to /sub_unit_0_2/vision/detections")
    parser.add_argument(
        "--vision-file",
        default="/tmp/sub_unit_0_2_vision.json",
        help="Shared JSON state file read by sub_control.py autonomous mode (default: /tmp/sub_unit_0_2_vision.json)",
    )
    args = parser.parse_args()

    src_arg = args.source.strip()
    if src_arg.lower() == "gazebo":
        cam = GazeboRgbdSource(args.topic_prefix)
        source_label = "GAZEBO RGB-D"
    elif src_arg.lower() == "realsense":
        cam = RealSenseSource()
        source_label = "REALSENSE HW"
    else:
        src_val = "0" if src_arg.lower() == "webcam" else src_arg
        cam = OpenCVCameraSource(src_val, hfov_deg=args.hfov)
        source_label = f"CAM ({src_val})"

    pipeline = UnderwaterVisionPipeline(
        yolo_model_path=args.model,
        conf_threshold=args.conf,
        use_color_detector=not args.no_color,
        detect_obstacles=args.detect_obstacles,
        underwater_wb=args.underwater_wb,
        known_width_m=args.known_width,
    )

    pub = DetectionPublisher() if args.publish_detections else None
    show_depth = not args.no_depth_view
    win_name = "sub_unit_0_2 - Underwater Vision & Rangefinder"

    print(f"[VISION] Listening on {source_label}. Waiting for camera frames...")
    if not args.headless:
        print("[VISION] Hotkeys in window: [D] Depth view | [O] Obstacles | [W] White-balance | [S] Snapshot | [Q/Esc] Quit")

    last_t = time.monotonic()
    fps = 0.0
    last_log_t = 0.0
    waiting_printed = False

    try:
        while True:
            bgr, depth_m, intr = cam.read()
            if bgr is None:
                if not waiting_printed:
                    print(f"[VISION] Waiting for frames from {args.topic_prefix}/image (make sure Gazebo is unpaused / playing)...")
                    waiting_printed = True
                if not args.headless:
                    blank = np.zeros((360, 640, 3), dtype=np.uint8)
                    cv2.putText(blank, "Waiting for submarine camera feed...", (95, 175), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (200, 220, 240), 2)
                    cv2.putText(blank, f"Topic: {args.topic_prefix}/image", (130, 210), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (140, 170, 200), 1)
                    cv2.imshow(win_name, blank)
                    if (cv2.waitKey(50) & 0xFF) in (ord("q"), 27):
                        break
                else:
                    time.sleep(0.05)
                continue

            waiting_printed = False
            now = time.monotonic()
            dt = max(1e-4, now - last_t)
            last_t = now
            fps = 0.85 * fps + 0.15 * (1.0 / dt) if fps > 0 else (1.0 / dt)

            detections = [] if args.raw else pipeline.process(bgr, intr, depth_m)

            if args.vision_file:
                write_vision_state(args.vision_file, source_label, intr.width, intr.height, detections)

            if pub is not None:
                pub.publish(detections)

            if args.print_json:
                print(json.dumps({"ts": round(now, 3), "detections": [d.to_dict() for d in detections]}), flush=True)
            elif detections and (now - last_log_t) > 0.5:
                last_log_t = now
                summary = ", ".join(
                    f"{d.label}@{d.distance_m:.2f}m({d.bearing_deg:+.0f}deg)" if d.distance_m is not None else d.label
                    for d in detections[:4]
                )
                print(f"\r[VISION] {summary}                    ", end="", flush=True)

            if not args.headless:
                vis = bgr if args.raw else annotate_frame(
                    bgr=bgr,
                    detections=detections,
                    intrinsics=intr,
                    depth_m=depth_m,
                    fps=fps,
                    source_label=source_label,
                    show_depth=show_depth,
                )
                cv2.imshow(win_name, vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                elif key == ord("d"):
                    show_depth = not show_depth
                elif key == ord("o"):
                    pipeline.detect_obstacles = not pipeline.detect_obstacles
                elif key == ord("w"):
                    pipeline.underwater_wb = not pipeline.underwater_wb
                elif key == ord("s"):
                    fname = f"vision_snapshot_{datetime.now().strftime('%Y%m%d_%H%M%S')}.png"
                    cv2.imwrite(fname, vis)
                    print(f"\n[VISION] Saved {fname}")
            else:
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        if not args.headless:
            cv2.destroyAllWindows()
        print()


if __name__ == "__main__":
    main()
