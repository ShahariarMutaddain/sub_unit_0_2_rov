#!/usr/bin/env python3
"""
Hardware-portable Underwater Computer Vision & 3D Rangefinding Core for sub_unit_0_2.

Works identically on:
  - Gazebo Harmonic RGB-D simulation (/sub_unit_0_2/camera/image + depth_image)
  - RealSense D435/D455/D405 hardware on the physical ROV
  - Monocular USB/CSI/BlueRobotics underwater cameras (pinhole distance fallback)

Capabilities:
  1. Object Identification:
     - Built-in underwater color + geometry detector (RoboSub gate posts/bars,
       yellow target markers, red buoys, green markers) - zero external weights.
     - Optional depth-map obstacle clustering (identifies close unknown objects).
     - Optional YOLOv8 / YOLO11 / ONNX neural detector (`ultralytics`) when `--model`
       is provided for arbitrary real-world or custom-trained objects.
  2. Distance & 3D Position Measurement:
     - Direct depth-map ranging (inner 50% bbox foreground percentile) giving exact
       forward Z, lateral X, vertical Y, Euclidean range (m), and horizontal bearing (deg).
     - Monocular pinhole range fallback `Z = (fx * W_real) / W_px` when no depth
       channel is available.
"""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


@dataclass
class CameraIntrinsics:
    width: int = 640
    height: int = 480
    fx: float = 381.36  # 80 deg HFOV at 640 px
    fy: float = 381.36
    cx: float = 320.0
    cy: float = 240.0

    @classmethod
    def from_hfov(cls, width: int, height: int, hfov_deg: float = 80.0) -> "CameraIntrinsics":
        fx = (width * 0.5) / math.tan(math.radians(hfov_deg) * 0.5)
        return cls(width=width, height=height, fx=fx, fy=fx, cx=width * 0.5, cy=height * 0.5)

    @classmethod
    def from_k_matrix(cls, width: int, height: int, k: List[float]) -> "CameraIntrinsics":
        if len(k) >= 9 and k[0] > 1.0 and k[4] > 1.0:
            return cls(width=width, height=height, fx=float(k[0]), fy=float(k[4]), cx=float(k[2]), cy=float(k[5]))
        return cls.from_hfov(width, height)


@dataclass
class Detection:
    label: str
    confidence: float
    bbox: Tuple[int, int, int, int]  # (x1, y1, x2, y2)
    distance_m: Optional[float]      # Forward distance Z (meters)
    range_m: Optional[float]         # 3D Euclidean range sqrt(X^2+Y^2+Z^2)
    bearing_deg: float               # Horizontal angle (+ right, - left)
    elevation_deg: float             # Vertical angle (+ up, - down)
    xyz_cam: Optional[Tuple[float, float, float]]  # (X_right, Y_down, Z_fwd) meters
    method: str                      # "depth" | "mono" | "none"
    color_bgr: Tuple[int, int, int]

    def to_dict(self) -> dict:
        return {
            "label": self.label,
            "confidence": round(float(self.confidence), 3),
            "bbox": [int(v) for v in self.bbox],
            "distance_m": round(float(self.distance_m), 3) if self.distance_m is not None else None,
            "range_m": round(float(self.range_m), 3) if self.range_m is not None else None,
            "bearing_deg": round(float(self.bearing_deg), 2),
            "elevation_deg": round(float(self.elevation_deg), 2),
            "xyz_cam_m": [round(float(v), 3) for v in self.xyz_cam] if self.xyz_cam is not None else None,
            "method": self.method,
        }


# Known physical widths (meters) for monocular pinhole fallback on hardware without depth
DEFAULT_KNOWN_WIDTHS_M: Dict[str, float] = {
    "target_marker": 0.06,
    "robosub_gate": 1.45,
    "robosub_gate_post": 0.05,
    "robosub_gate_bar": 1.45,
    "red_buoy": 0.20,
    "green_marker": 0.15,
    "person": 0.45,
    "bottle": 0.07,
    "cup": 0.08,
    "chair": 0.50,
}


def underwater_white_balance(bgr: np.ndarray) -> np.ndarray:
    """Simple gray-world / red-channel boost for real murky underwater cameras."""
    img = bgr.astype(np.float32)
    b_mean, g_mean, r_mean = cv2.mean(img)[:3]
    avg = (b_mean + g_mean + r_mean) / 3.0
    if r_mean > 1.0 and g_mean > 1.0 and b_mean > 1.0:
        img[:, :, 0] *= min(1.8, avg / b_mean)
        img[:, :, 1] *= min(1.8, avg / g_mean)
        img[:, :, 2] *= min(2.2, avg / r_mean)
    return np.clip(img, 0, 255).astype(np.uint8)


def measure_object_distance(
    bbox: Tuple[int, int, int, int],
    label: str,
    intrinsics: CameraIntrinsics,
    depth_m: Optional[np.ndarray],
    obj_mask: Optional[np.ndarray] = None,
    known_widths_m: Optional[Dict[str, float]] = None,
    default_known_width_m: Optional[float] = None,
    min_depth_m: float = 0.08,
    max_depth_m: float = 12.0,
) -> Tuple[Optional[float], Optional[float], float, float, Optional[Tuple[float, float, float]], str]:
    """Compute forward distance, 3D Euclidean range, bearing, elevation, and 3D cam coords."""
    x1, y1, x2, y2 = bbox
    w = max(1, x2 - x1)
    h = max(1, y2 - y1)
    u_c = 0.5 * (x1 + x2)
    v_c = 0.5 * (y1 + y2)

    bearing_deg = math.degrees(math.atan2(u_c - intrinsics.cx, intrinsics.fx))
    elevation_deg = math.degrees(math.atan2(-(v_c - intrinsics.cy), intrinsics.fy))

    if depth_m is not None:
        dh, dw = depth_m.shape[:2]
        sx = dw / float(max(1, intrinsics.width))
        sy = dh / float(max(1, intrinsics.height))
        fx1 = max(0, min(dw - 1, int(x1 * sx)))
        fx2 = max(fx1 + 1, min(dw, int(x2 * sx)))
        fy1 = max(0, min(dh - 1, int(y1 * sy)))
        fy2 = max(fy1 + 1, min(dh, int(y2 * sy)))

        valid = np.array([], dtype=np.float32)
        if obj_mask is not None:
            mask_resized = obj_mask
            if obj_mask.shape[:2] != (dh, dw):
                mask_resized = cv2.resize(obj_mask, (dw, dh), interpolation=cv2.INTER_NEAREST)
            roi_d = depth_m[fy1:fy2, fx1:fx2]
            roi_m = mask_resized[fy1:fy2, fx1:fx2] > 0
            valid = roi_d[roi_m & np.isfinite(roi_d) & (roi_d >= min_depth_m) & (roi_d <= max_depth_m)]

        if valid.size < 4:
            # Foreground clustering inside bbox (handles hollow arches/gates and curved buoys)
            roi_full = depth_m[fy1:fy2, fx1:fx2]
            all_valid = roi_full[np.isfinite(roi_full) & (roi_full >= min_depth_m) & (roi_full <= max_depth_m)]
            if all_valid.size > 0:
                p10 = float(np.percentile(all_valid, 10))
                fg = all_valid[all_valid <= p10 + 0.35]
                valid = fg if fg.size > 0 else all_valid

        if valid.size > 0:
            z_fwd = float(np.median(valid))
            x_right = (u_c - intrinsics.cx) * z_fwd / intrinsics.fx
            y_down = (v_c - intrinsics.cy) * z_fwd / intrinsics.fy
            rng = math.sqrt(x_right * x_right + y_down * y_down + z_fwd * z_fwd)
            return z_fwd, rng, bearing_deg, elevation_deg, (x_right, y_down, z_fwd), "depth"

    # Monocular pinhole fallback for standard USB/Pi cameras
    widths = known_widths_m or DEFAULT_KNOWN_WIDTHS_M
    known_w = widths.get(label, default_known_width_m)
    if known_w is not None and known_w > 0.0 and w > 2:
        z_fwd = (intrinsics.fx * known_w) / float(w)
        x_right = (u_c - intrinsics.cx) * z_fwd / intrinsics.fx
        y_down = (v_c - intrinsics.cy) * z_fwd / intrinsics.fy
        rng = math.sqrt(x_right * x_right + y_down * y_down + z_fwd * z_fwd)
        return z_fwd, rng, bearing_deg, elevation_deg, (x_right, y_down, z_fwd), "mono"

    return None, None, bearing_deg, elevation_deg, None, "none"


class UnderwaterVisionPipeline:
    """Combines optional YOLO inference, calibrated underwater color detection, and depth ranging."""

    def __init__(
        self,
        yolo_model_path: Optional[str] = None,
        conf_threshold: float = 0.35,
        use_color_detector: bool = True,
        detect_obstacles: bool = False,
        underwater_wb: bool = False,
        known_width_m: Optional[float] = None,
        min_area_px: int = 180,
    ):
        self.conf_threshold = conf_threshold
        self.use_color_detector = use_color_detector
        self.detect_obstacles = detect_obstacles
        self.underwater_wb = underwater_wb
        self.known_width_m = known_width_m
        self.min_area_px = min_area_px
        self.yolo_model = None

        if yolo_model_path:
            try:
                from ultralytics import YOLO
                self.yolo_model = YOLO(yolo_model_path)
            except ImportError as exc:
                raise RuntimeError(
                    "ultralytics is not installed. Run `pip install ultralytics` or omit --model "
                    "to use the built-in OpenCV underwater detector."
                ) from exc

    def _detect_color_targets(self, bgr: np.ndarray) -> List[Tuple[str, float, Tuple[int, int, int, int], Tuple[int, int, int], Optional[np.ndarray]]]:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        raw = []

        # Color rules tuned for both Gazebo pond targets and physical painted PVC/buoys
        specs = [
            # (base_label, [(low_hsv, high_hsv), ...], draw_bgr, min_area)
            ("gate", [((5, 110, 95), (22, 255, 255))], (0, 140, 255), self.min_area_px),
            ("target_marker", [((22, 110, 100), (36, 255, 255))], (0, 230, 255), max(100, self.min_area_px // 2)),
            ("red_buoy", [((0, 120, 90), (5, 255, 255)), ((170, 120, 90), (180, 255, 255))], (60, 60, 255), self.min_area_px),
            ("green_marker", [((42, 90, 80), (85, 255, 255))], (80, 235, 80), self.min_area_px),
        ]

        for base_label, ranges, color_bgr, min_area in specs:
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < min_area:
                    continue
                x, y, w, h = cv2.boundingRect(cnt)
                if w < 6 or h < 6:
                    continue
                aspect = w / float(h)
                label = base_label
                if base_label == "gate":
                    if aspect > 2.2:
                        label = "robosub_gate_bar"
                    elif aspect < 0.75:
                        label = "robosub_gate_post"
                    else:
                        label = "robosub_gate"
                fill_ratio = area / float(w * h)
                conf = min(0.98, 0.55 + 0.35 * fill_ratio)
                raw.append((label, conf, (x, y, x + w, y + h), color_bgr, mask))

        return raw

    def _detect_depth_obstacles(
        self,
        depth_m: Optional[np.ndarray],
        intrinsics: CameraIntrinsics,
        existing_boxes: List[Tuple[int, int, int, int]],
    ) -> List[Tuple[str, float, Tuple[int, int, int, int], Tuple[int, int, int], Optional[np.ndarray]]]:
        if depth_m is None:
            return []
        dh, dw = depth_m.shape[:2]
        # Segment close foreground objects (< 3.5 m) excluding the lower floor strip
        valid = np.isfinite(depth_m) & (depth_m > 0.15) & (depth_m < 3.5)
        mask = valid.astype(np.uint8) * 255
        # Ignore bottom 15% rows where flat pond floor meets bottom of frame
        mask[int(dh * 0.85):, :] = 0
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        sx = intrinsics.width / float(dw)
        sy = intrinsics.height / float(dh)
        out = []
        for cnt in contours:
            if cv2.contourArea(cnt) < 400:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            # Skip full-wall horizontal spans
            if w > dw * 0.80:
                continue
            box = (int(x * sx), int(y * sy), int((x + w) * sx), int((y + h) * sy))
            # Skip if already covered by a named detection
            bx1, by1, bx2, by2 = box
            overlapped = False
            for ex1, ey1, ex2, ey2 in existing_boxes:
                ix1, iy1 = max(bx1, ex1), max(by1, ey1)
                ix2, iy2 = min(bx2, ex2), min(by2, ey2)
                if ix2 > ix1 and iy2 > iy1:
                    inter = (ix2 - ix1) * (iy2 - iy1)
                    if inter > 0.35 * max(1, (bx2 - bx1) * (by2 - by1)):
                        overlapped = True
                        break
            if not overlapped:
                out.append(("obstacle", 0.70, box, (255, 190, 50), mask))
        return out

    def process(
        self,
        bgr: np.ndarray,
        intrinsics: CameraIntrinsics,
        depth_m: Optional[np.ndarray] = None,
    ) -> List[Detection]:
        proc_bgr = underwater_white_balance(bgr) if self.underwater_wb else bgr
        raw_boxes: List[Tuple[str, float, Tuple[int, int, int, int], Tuple[int, int, int], Optional[np.ndarray]]] = []

        if self.yolo_model is not None:
            results = self.yolo_model.predict(proc_bgr, conf=self.conf_threshold, verbose=False)
            for res in results:
                names = res.names
                for box in res.boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    x1, y1, x2, y2 = [int(round(v)) for v in box.xyxy[0].tolist()]
                    label = str(names.get(cls_id, f"class_{cls_id}"))
                    raw_boxes.append((label, conf, (x1, y1, x2, y2), (255, 120, 40), None))

        if self.use_color_detector:
            raw_boxes.extend(self._detect_color_targets(proc_bgr))

        if self.detect_obstacles:
            raw_boxes.extend(self._detect_depth_obstacles(depth_m, intrinsics, [b[2] for b in raw_boxes]))

        detections: List[Detection] = []
        for label, conf, bbox, color_bgr, obj_mask in raw_boxes:
            z_fwd, rng, brg, elv, xyz, method = measure_object_distance(
                bbox=bbox,
                label=label,
                intrinsics=intrinsics,
                depth_m=depth_m,
                obj_mask=obj_mask,
                default_known_width_m=self.known_width_m,
            )
            detections.append(
                Detection(
                    label=label,
                    confidence=conf,
                    bbox=bbox,
                    distance_m=z_fwd,
                    range_m=rng,
                    bearing_deg=brg,
                    elevation_deg=elv,
                    xyz_cam=xyz,
                    method=method,
                    color_bgr=color_bgr,
                )
            )

        # Sort closest measurable objects first
        detections.sort(key=lambda d: (d.distance_m is None, d.distance_m if d.distance_m is not None else 999.0))
        return detections


def colorize_depth(depth_m: Optional[np.ndarray], max_range_m: float = 6.0) -> Optional[np.ndarray]:
    if depth_m is None:
        return None
    clean = np.where(np.isfinite(depth_m) & (depth_m > 0.0), np.clip(depth_m, 0.0, max_range_m), max_range_m)
    norm = (255.0 * (1.0 - clean / max_range_m)).astype(np.uint8)
    colored = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
    # Paint invalid / out-of-range pixels dark slate
    invalid = ~np.isfinite(depth_m) | (depth_m <= 0.0)
    colored[invalid] = (28, 28, 32)
    return colored


def annotate_frame(
    bgr: np.ndarray,
    detections: List[Detection],
    intrinsics: CameraIntrinsics,
    depth_m: Optional[np.ndarray] = None,
    fps: float = 0.0,
    source_label: str = "CAMERA",
    show_depth: bool = True,
) -> np.ndarray:
    canvas = bgr.copy()
    h, w = canvas.shape[:2]
    cx, cy = int(round(intrinsics.cx)), int(round(intrinsics.cy))

    # Draw center aiming reticle + center-pixel depth readout
    cv2.line(canvas, (cx - 14, cy), (cx + 14, cy), (220, 220, 220), 1, cv2.LINE_AA)
    cv2.line(canvas, (cx, cy - 14), (cx, cy + 14), (220, 220, 220), 1, cv2.LINE_AA)
    if depth_m is not None:
        dh, dw = depth_m.shape[:2]
        dcx = max(0, min(dw - 1, int(round(cx * dw / float(w)))))
        dcy = max(0, min(dh - 1, int(round(cy * dh / float(h)))))
        center_z = float(depth_m[dcy, dcx])
        if math.isfinite(center_z) and 0.05 < center_z < 20.0:
            cv2.putText(
                canvas,
                f"CTR {center_z:.2f}m",
                (cx + 10, cy - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (230, 245, 255),
                1,
                cv2.LINE_AA,
            )

    # Draw object bounding boxes and distance badges
    for det in detections:
        x1, y1, x2, y2 = det.bbox
        col = det.color_bgr
        cv2.rectangle(canvas, (x1, y1), (x2, y2), col, 2)

        if det.distance_m is not None:
            tag = f"{det.label} {det.distance_m:.2f}m ({det.bearing_deg:+.0f}deg) [{det.method.upper()}]"
        else:
            tag = f"{det.label} ({det.bearing_deg:+.0f}deg)"

        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.50, 1)
        ty = max(th + 8, y1)
        cv2.rectangle(canvas, (x1, ty - th - 8), (min(w - 1, x1 + tw + 8), ty), col, -1)
        cv2.putText(canvas, tag, (x1 + 4, ty - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (15, 15, 18), 1, cv2.LINE_AA)

        # Draw target center dot
        tx, ty_c = (x1 + x2) // 2, (y1 + y2) // 2
        cv2.circle(canvas, (tx, ty_c), 3, col, -1)

    # Top status bar
    hud = f"{source_label} | {w}x{h} | {fps:.1f} FPS | Objects: {len(detections)}"
    cv2.rectangle(canvas, (0, 0), (w, 28), (18, 22, 28), -1)
    cv2.putText(canvas, hud, (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 245, 255), 1, cv2.LINE_AA)

    # Bottom closest-target summary
    if detections and detections[0].distance_m is not None:
        closest = detections[0]
        bar = (
            f"CLOSEST: {closest.label} | Dist={closest.distance_m:.2f}m | "
            f"Range={closest.range_m:.2f}m | Bearing={closest.bearing_deg:+.1f}deg"
        )
        cv2.rectangle(canvas, (0, h - 26), (w, h), (18, 22, 28), -1)
        cv2.putText(canvas, bar, (10, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (110, 245, 180), 1, cv2.LINE_AA)

    if show_depth and depth_m is not None:
        dvis = colorize_depth(depth_m)
        if dvis is not None:
            dvis = cv2.resize(dvis, (w, h), interpolation=cv2.INTER_NEAREST)
            cv2.rectangle(dvis, (0, 0), (w, 28), (18, 22, 28), -1)
            cv2.putText(dvis, "DEPTH MAP (0.0m - 6.0m)", (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 245, 255), 1, cv2.LINE_AA)
            return np.hstack([canvas, dvis])

    return canvas
