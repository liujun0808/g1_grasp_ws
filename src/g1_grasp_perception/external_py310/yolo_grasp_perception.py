#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np


T_PELVIS_D435 = np.array(
    [
        [0.674302388, 0.0, 0.738455341, 0.053660000],
        [0.0, 1.0, 0.0, 0.017530000],
        [-0.738455341, 0.0, 0.674302388, 0.473870000],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)

# Conventional ROS camera_link <- optical_frame rotation:
# optical x right, y down, z forward; link x forward, y left, z up.
T_D435_OPTICAL = np.array(
    [
        [0.0, 0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


@dataclass
class Detection:
    class_name: str
    confidence: float
    xyxy: tuple[float, float, float, float]
    center_uv: tuple[int, int]
    depth_m: float | None = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="YOLO + RealSense target pose producer for G1 grasp."
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--once", action="store_true", help="Run one detection and exit.")
    mode.add_argument("--continuous", action="store_true", help="Keep detecting until Ctrl-C.")

    parser.add_argument("--model", default="models/yolo/yolo11n.pt", help="YOLO .pt path.")
    parser.add_argument("--target-class", default="apple", help="Class name to grasp.")
    parser.add_argument("--conf", type=float, default=0.35, help="Minimum YOLO confidence.")
    parser.add_argument(
        "--selection-policy",
        choices=["nearest_center", "highest_confidence", "nearest_depth"],
        default="nearest_center",
        help="How to choose one target if multiple detections match.",
    )
    parser.add_argument("--depth-patch-size", type=int, default=11)
    parser.add_argument("--min-depth", type=float, default=0.15)
    parser.add_argument("--max-depth", type=float, default=2.0)

    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--warmup-frames", type=int, default=15)

    parser.add_argument(
        "--input-frame",
        choices=["optical", "d435_link"],
        default="optical",
        help="Frame of deprojected 3D point. RealSense deprojection is usually optical.",
    )
    parser.add_argument("--offset-x", type=float, default=0.0)
    parser.add_argument("--offset-y", type=float, default=0.0)
    parser.add_argument("--offset-z", type=float, default=0.0)

    parser.add_argument("--bridge-host", default="127.0.0.1")
    parser.add_argument("--bridge-port", type=int, default=50052)
    parser.add_argument("--frame-id", default="pelvis")
    parser.add_argument("--dry-run", action="store_true", help="Print JSON without sending TCP.")
    parser.add_argument("--save-debug", default="", help="Optional path to save annotated image.")
    parser.add_argument("--show", action="store_true", help="Show debug image with OpenCV.")
    args = parser.parse_args()
    if not args.once and not args.continuous:
        args.once = True
    return args


def import_runtime_dependencies():
    try:
        import cv2
        import pyrealsense2 as rs
        from ultralytics import YOLO
    except ImportError as exc:
        raise SystemExit(
            "Missing dependency in current Python environment. Install in conda py310:\n"
            "  pip install numpy scipy opencv-python ultralytics pyrealsense2\n"
            f"Original error: {exc}"
        ) from exc
    return cv2, rs, YOLO


def quaternion_from_matrix(rotation: np.ndarray) -> dict[str, float]:
    m = rotation
    trace = float(np.trace(m))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s

    norm = math.sqrt(w * w + x * x + y * y + z * z)
    return {"w": w / norm, "x": x / norm, "y": y / norm, "z": z / norm}


def downward_grasp_orientation() -> dict[str, float]:
    # End-effector local Z axis points downward in pelvis/base.
    rotation = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, -1.0],
        ],
        dtype=np.float64,
    )
    return quaternion_from_matrix(rotation)


def median_depth_in_patch(
    depth_m: np.ndarray,
    u: int,
    v: int,
    patch_size: int,
    min_depth: float,
    max_depth: float,
) -> float | None:
    radius = max(1, patch_size // 2)
    h, w = depth_m.shape[:2]
    x0 = max(0, u - radius)
    x1 = min(w, u + radius + 1)
    y0 = max(0, v - radius)
    y1 = min(h, v + radius + 1)
    patch = depth_m[y0:y1, x0:x1]
    valid = patch[(patch >= min_depth) & (patch <= max_depth)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def pixel_to_camera_xyz(u: int, v: int, depth_m: float, intrinsics: Any) -> np.ndarray:
    x = (float(u) - float(intrinsics.ppx)) * depth_m / float(intrinsics.fx)
    y = (float(v) - float(intrinsics.ppy)) * depth_m / float(intrinsics.fy)
    z = depth_m
    return np.array([x, y, z], dtype=np.float64)


def transform_point(transform: np.ndarray, point_xyz: np.ndarray) -> np.ndarray:
    point_h = np.array([point_xyz[0], point_xyz[1], point_xyz[2], 1.0], dtype=np.float64)
    return (transform @ point_h)[:3]


def choose_transform(input_frame: str) -> np.ndarray:
    if input_frame == "optical":
        return T_PELVIS_D435 @ T_D435_OPTICAL
    return T_PELVIS_D435


def collect_detections(result: Any, target_class: str, conf_threshold: float) -> list[Detection]:
    names = result.names
    target = target_class.strip().lower()
    detections: list[Detection] = []
    boxes = result.boxes
    if boxes is None:
        return detections

    for box in boxes:
        cls_id = int(box.cls[0].item())
        class_name = str(names.get(cls_id, cls_id)).lower()
        confidence = float(box.conf[0].item())
        if class_name != target or confidence < conf_threshold:
            continue
        x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
        u = int(round((x1 + x2) * 0.5))
        v = int(round((y1 + y2) * 0.5))
        detections.append(
            Detection(
                class_name=class_name,
                confidence=confidence,
                xyxy=(x1, y1, x2, y2),
                center_uv=(u, v),
            )
        )
    return detections


def select_detection(
    detections: list[Detection],
    policy: str,
    image_width: int,
    image_height: int,
) -> Detection:
    if not detections:
        raise RuntimeError("no matching detection")
    if policy == "highest_confidence":
        return max(detections, key=lambda det: det.confidence)
    if policy == "nearest_depth":
        with_depth = [det for det in detections if det.depth_m is not None]
        if with_depth:
            return min(with_depth, key=lambda det: float(det.depth_m))
    cx = image_width * 0.5
    cy = image_height * 0.5
    return min(
        detections,
        key=lambda det: (det.center_uv[0] - cx) ** 2 + (det.center_uv[1] - cy) ** 2,
    )


def payload_from_detection(
    detection: Detection,
    intrinsics: Any,
    transform_pelvis_camera: np.ndarray,
    args: argparse.Namespace,
) -> dict[str, Any]:
    if detection.depth_m is None:
        raise RuntimeError("selected detection has no valid depth")

    p_camera = pixel_to_camera_xyz(
        detection.center_uv[0], detection.center_uv[1], detection.depth_m, intrinsics
    )
    p_pelvis = transform_point(transform_pelvis_camera, p_camera)
    p_pelvis += np.array([args.offset_x, args.offset_y, args.offset_z], dtype=np.float64)

    orientation = downward_grasp_orientation()
    x1, y1, x2, y2 = detection.xyxy
    return {
        "frame_id": args.frame_id,
        "position": {
            "x": float(p_pelvis[0]),
            "y": float(p_pelvis[1]),
            "z": float(p_pelvis[2]),
        },
        "orientation": orientation,
        "confidence": float(detection.confidence),
        "meta": {
            "class_name": detection.class_name,
            "bbox_xyxy": [x1, y1, x2, y2],
            "center_uv": [int(detection.center_uv[0]), int(detection.center_uv[1])],
            "depth_m": float(detection.depth_m),
            "input_frame": args.input_frame,
        },
    }


def send_payload(payload: dict[str, Any], host: str, port: int, dry_run: bool) -> None:
    line = json.dumps(payload, ensure_ascii=False)
    print(line)
    if dry_run:
        print("dry-run: target pose was not sent")
        return
    with socket.create_connection((host, port), timeout=2.0) as sock:
        sock.sendall((line + "\n").encode("utf-8"))
        ack = sock.recv(4096).decode("utf-8", errors="replace").strip()
        print(f"bridge ack: {ack}")


def draw_debug(cv2: Any, color_bgr: np.ndarray, detections: list[Detection], selected: Detection | None):
    image = color_bgr.copy()
    for det in detections:
        x1, y1, x2, y2 = [int(round(v)) for v in det.xyxy]
        color = (0, 255, 0) if det is selected else (0, 180, 255)
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        label = f"{det.class_name} {det.confidence:.2f}"
        if det.depth_m is not None:
            label += f" {det.depth_m:.2f}m"
        cv2.putText(image, label, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        cv2.circle(image, det.center_uv, 4, color, -1)
    return image


def run_once(model: Any, pipeline: Any, align: Any, depth_scale: float, args: argparse.Namespace):
    cv2, _, _ = import_runtime_dependencies()
    frames = pipeline.wait_for_frames()
    aligned = align.process(frames)
    color_frame = aligned.get_color_frame()
    depth_frame = aligned.get_depth_frame()
    if not color_frame or not depth_frame:
        raise RuntimeError("failed to get aligned color/depth frames")

    color_bgr = np.asanyarray(color_frame.get_data())
    depth_raw = np.asanyarray(depth_frame.get_data())
    depth_m = depth_raw.astype(np.float32) * float(depth_scale)
    intrinsics = color_frame.profile.as_video_stream_profile().get_intrinsics()

    results = model(color_bgr, conf=args.conf, verbose=False)
    detections = collect_detections(results[0], args.target_class, args.conf)
    for det in detections:
        u, v = det.center_uv
        det.depth_m = median_depth_in_patch(
            depth_m, u, v, args.depth_patch_size, args.min_depth, args.max_depth
        )

    selected = select_detection(detections, args.selection_policy, color_bgr.shape[1], color_bgr.shape[0])
    if selected.depth_m is None:
        raise RuntimeError("selected detection has no valid depth")

    transform = choose_transform(args.input_frame)
    payload = payload_from_detection(selected, intrinsics, transform, args)

    if args.save_debug or args.show:
        debug = draw_debug(cv2, color_bgr, detections, selected)
        if args.save_debug:
            path = Path(args.save_debug)
            path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(path), debug)
            print(f"saved debug image: {path}")
        if args.show:
            cv2.imshow("g1 yolo grasp perception", debug)
            cv2.waitKey(1)

    send_payload(payload, args.bridge_host, args.bridge_port, args.dry_run)


def main() -> int:
    args = parse_args()
    _, rs, YOLO = import_runtime_dependencies()

    model_path = str(Path(args.model).expanduser())
    model = YOLO(model_path)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)
    config.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()
    print(f"RealSense depth_scale={depth_scale}")

    try:
        for _ in range(max(0, args.warmup_frames)):
            pipeline.wait_for_frames()

        if args.once:
            run_once(model, pipeline, align, depth_scale, args)
            return 0

        while True:
            try:
                run_once(model, pipeline, align, depth_scale, args)
            except Exception as exc:
                print(f"perception warning: {exc}", file=sys.stderr)
            time.sleep(0.2)
    finally:
        pipeline.stop()


if __name__ == "__main__":
    raise SystemExit(main())
