from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Optional, Tuple

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


# URDF 中 d435_link 相对 pelvis/base 的固定外参。
T_PELVIS_D435 = np.array(
    [
    [ 0.000000000000, -0.738455340626,  0.674302387584, 0.053660000000],
    [-1.000000000000,  0.000000000000,  0.000000000000, 0.017530000000],
    [ 0.000000000000, -0.674302387584, -0.738455340626, 0.473870000000],
    [ 0.000000000000,  0.000000000000,  0.000000000000, 1.000000000000],
        # [0.674302388, 0.0, 0.738455341, 0.047660000],
        # [0.0, 1.0, 0.0, 0.01753000],
        # [-0.738455341, 0.0, 0.674302388, 0.462870000],
        # [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)

# RealSense ROS2 的 color/depth optical frame 常见约定：
# optical x 向右，y 向下，z 向前；URDF 的 d435_link 更接近 camera_link。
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
    xyxy: Tuple[float, float, float, float]
    center_uv: Tuple[int, int]
    depth_m: Optional[float] = None


@dataclass
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


def quaternion_from_matrix(rotation: np.ndarray) -> Tuple[float, float, float, float]:
    """将 3x3 旋转矩阵转为 ROS Pose 使用的四元数 wxyz。"""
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
    return w / norm, x / norm, y / norm, z / norm


def palm_down_grasp_quaternion(active_arm: str) -> Tuple[float, float, float, float]:
    if active_arm == "left":
        # 左手掌心是末端 -Y。让 -Y 指向 base -Z，等价于 +Y 指向 base +Z。
        # 这里取：ee X -> base +X, ee Y -> base +Z, ee Z -> base -Y
        rotation = np.array(
            [
                [1.0, 0.0, 0.0],
                [0.0, 0.0, -1.0],
                [0.0, 1.0, 0.0],
            ],
            dtype=np.float64,
        )
    else:
        # 右手掌心是末端 +Y。让 +Y 指向 base -Z。
        # 这里取：ee X -> base +X, ee Y -> base -Z, ee Z -> base +Y
        rotation = np.array(
            [
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, -1.0, 0.0],
            ],
            dtype=np.float64,
        )
    # return 0.4349, 0.5460, -0.5329, 0.4782
    return 0.0683,-0.6736,0.7359,0.0029 
    # return quaternion_from_matrix(rotation) wxyz


def transform_point(transform: np.ndarray, point_xyz: np.ndarray) -> np.ndarray:
    point_h = np.array([point_xyz[0], point_xyz[1], point_xyz[2], 1.0], dtype=np.float64)
    return (transform @ point_h)[:3]


class YoloGraspNode(Node):
    """系统 Python3.8 ROS2 感知节点：订阅 RealSense ROS2 话题并发布抓取目标位姿。"""

    def __init__(self):
        super().__init__("yolo_grasp_perception")

        self.declare_parameter("model_path", "models/yolo/yolo11n.pt")
        self.declare_parameter("target_class", "remote")
        self.declare_parameter("confidence_threshold", 0.2)
        self.declare_parameter("selection_policy", "nearest_center")
        self.declare_parameter("depth_patch_size", 11)
        self.declare_parameter("min_depth", 0.15)
        self.declare_parameter("max_depth", 2.0)
        self.declare_parameter("input_frame", "no_optical")
        self.declare_parameter("offset_x", 0.0)
        self.declare_parameter("offset_y", 0.0)
        self.declare_parameter("offset_z", 0.0)
        self.declare_parameter("target_pose_topic", "/g1_grasp/target_pose")
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("frame_id", "pelvis")
        self.declare_parameter("run_once", True)
        self.declare_parameter("timer_period_sec", 1.0)
        self.declare_parameter("save_debug_path", "src/g1_grasp_perception/debug/yolo_debug.jpg")
        self.declare_parameter("show_debug", False)
        self.declare_parameter("publish_target", True)
        self.declare_parameter("active_arm", "right")

        self.active_arm = str(self.get_parameter("active_arm").value).strip().lower()
        self.model_path = str(self.get_parameter("model_path").value)
        self.target_class = str(self.get_parameter("target_class").value).strip().lower()
        self.confidence_threshold = float(self.get_parameter("confidence_threshold").value)
        self.selection_policy = str(self.get_parameter("selection_policy").value)
        self.depth_patch_size = int(self.get_parameter("depth_patch_size").value)
        self.min_depth = float(self.get_parameter("min_depth").value)
        self.max_depth = float(self.get_parameter("max_depth").value)
        self.input_frame = str(self.get_parameter("input_frame").value).strip().lower()
        self.offset = np.array(
            [
                float(self.get_parameter("offset_x").value),
                float(self.get_parameter("offset_y").value),
                float(self.get_parameter("offset_z").value),
            ],
            dtype=np.float64,
        )
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.run_once = bool(self.get_parameter("run_once").value)
        self.save_debug_path = str(self.get_parameter("save_debug_path").value)
        self.show_debug = bool(self.get_parameter("show_debug").value)
        self.publish_target = bool(self.get_parameter("publish_target").value)

        target_pose_topic = str(self.get_parameter("target_pose_topic").value)
        color_topic = str(self.get_parameter("color_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        camera_info_topic = str(self.get_parameter("camera_info_topic").value)

        self.publisher = self.create_publisher(PoseStamped, target_pose_topic, 10)
        self.done = False
        self._busy = False
        self.latest_color: Optional[Image] = None
        self.latest_depth: Optional[Image] = None
        self.latest_camera_info: Optional[CameraInfo] = None

        self.cv2, yolo_cls = self._import_runtime_dependencies()
        self.model = yolo_cls(str(Path(self.model_path).expanduser()))

        image_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )
        self.color_sub = self.create_subscription(Image, color_topic, self._on_color, image_qos)
        self.depth_sub = self.create_subscription(Image, depth_topic, self._on_depth, image_qos)
        self.info_sub = self.create_subscription(CameraInfo, camera_info_topic, self._on_camera_info, image_qos)

        period = float(self.get_parameter("timer_period_sec").value)
        self.timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            "YOLO grasp perception ready: "
            f"model={self.model_path} target_class={self.target_class} "
            f"color={color_topic} depth={depth_topic} camera_info={camera_info_topic} "
            f"target_topic={target_pose_topic} run_once={self.run_once}"
        )

    def _import_runtime_dependencies(self):
        try:
            import cv2
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                "Missing dependency in system Python3.8. Install: "
                "python3 -m pip install --user numpy scipy opencv-python ultralytics"
            ) from exc
        return cv2, YOLO

    def _on_color(self, msg: Image):
        self.latest_color = msg

    def _on_depth(self, msg: Image):
        self.latest_depth = msg

    def _on_camera_info(self, msg: CameraInfo):
        self.latest_camera_info = msg

    def _on_timer(self):
        if self.done or self._busy:
            return
        if self.latest_color is None or self.latest_depth is None or self.latest_camera_info is None:
            self.get_logger().info(
                "Waiting for RealSense topics: "
                f"color={self.latest_color is not None} "
                f"depth={self.latest_depth is not None} "
                f"camera_info={self.latest_camera_info is not None}"
            )
            return

        self._busy = True
        try:
            self.detect_and_publish()
            if self.run_once:
                self.done = True
        except Exception as exc:
            self.get_logger().warn(f"YOLO perception failed: {exc}")
            if self.run_once:
                self.done = True
        finally:
            self._busy = False

    def detect_and_publish(self):
        color_bgr = self._image_to_bgr(self.latest_color)
        depth_m = self._depth_image_to_meters(self.latest_depth)
        intrinsics = self._camera_info_to_intrinsics(self.latest_camera_info)

        results = self.model(color_bgr, conf=self.confidence_threshold, verbose=False)
        detections = self._collect_detections(results[0])
        for detection in detections:
            u, v = detection.center_uv
            detection.depth_m = self._median_depth(depth_m, u, v)

        if not detections:
            self.get_logger().warn(f"no detection for class '{self.target_class}', saving debug image only")
            self._save_debug_image(color_bgr, detections, None)
            return

        selected = self._select_detection(detections, color_bgr.shape[1], color_bgr.shape[0])
        if selected.depth_m is None:
            self._save_debug_image(color_bgr, detections, selected)
            raise RuntimeError("selected detection has no valid depth")

        p_camera = self._pixel_to_camera_xyz(
            selected.center_uv[0], selected.center_uv[1], selected.depth_m, intrinsics
        )
        p_base = transform_point(self._camera_to_base_transform(), p_camera) + self.offset

        self.get_logger().info(
            "Selected target: "
            f"class={selected.class_name} conf={selected.confidence:.3f} "
            f"bbox=({selected.xyxy[0]:.1f},{selected.xyxy[1]:.1f},{selected.xyxy[2]:.1f},{selected.xyxy[3]:.1f}) "
            f"uv=({selected.center_uv[0]},{selected.center_uv[1]}) depth={selected.depth_m:.3f} m"
        )
        self.get_logger().info(
            f"Target in camera({self.input_frame}) xyz=({p_camera[0]:.4f}, {p_camera[1]:.4f}, {p_camera[2]:.4f}) m"
        )
        self.get_logger().info(
            f"Target in base({self.frame_id}) xyz=({p_base[0]:.4f}, {p_base[1]:.4f}, {p_base[2]:.4f}) m"
        )

        self._save_debug_image(color_bgr, detections, selected)

        if self.publish_target:
            msg = self._make_pose_msg(p_base)
            self.publisher.publish(msg)
            self.get_logger().info(
                "Published target pose: "
                f"frame={msg.header.frame_id} "
                f"pos=({msg.pose.position.x:.4f}, {msg.pose.position.y:.4f}, {msg.pose.position.z:.4f}) "
                f"quat=({msg.pose.orientation.w:.4f}, {msg.pose.orientation.x:.4f}, "
                f"{msg.pose.orientation.y:.4f}, {msg.pose.orientation.z:.4f})"
            )

    def _image_to_bgr(self, msg: Image) -> np.ndarray:
        if msg.encoding not in ("bgr8", "rgb8", "bgra8", "rgba8"):
            raise RuntimeError(f"unsupported color image encoding: {msg.encoding}")
        channels = 4 if msg.encoding in ("bgra8", "rgba8") else 3
        row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        array = row[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
        if msg.encoding == "bgr8":
            return array.copy()
        if msg.encoding == "rgb8":
            return self.cv2.cvtColor(array, self.cv2.COLOR_RGB2BGR)
        if msg.encoding == "bgra8":
            return self.cv2.cvtColor(array, self.cv2.COLOR_BGRA2BGR)
        return self.cv2.cvtColor(array, self.cv2.COLOR_RGBA2BGR)

    def _depth_image_to_meters(self, msg: Image) -> np.ndarray:
        if msg.encoding in ("16UC1", "mono16"):
            item_size = np.dtype(np.uint16).itemsize
            row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            packed = row[:, : msg.width * item_size].copy()
            depth_raw = packed.view(np.uint16).reshape(msg.height, msg.width)
            return depth_raw.astype(np.float32) * 0.001
        if msg.encoding == "32FC1":
            item_size = np.dtype(np.float32).itemsize
            row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            packed = row[:, : msg.width * item_size].copy()
            return packed.view(np.float32).reshape(msg.height, msg.width)
        raise RuntimeError(f"unsupported depth image encoding: {msg.encoding}")

    @staticmethod
    def _camera_info_to_intrinsics(msg: CameraInfo) -> CameraIntrinsics:
        return CameraIntrinsics(fx=float(msg.k[0]), fy=float(msg.k[4]), cx=float(msg.k[2]), cy=float(msg.k[5]))

    def _collect_detections(self, result: Any) -> List[Detection]:
        detections = []
        names = result.names
        boxes = result.boxes
        if boxes is None:
            return detections
        for box in boxes:
            cls_id = int(box.cls[0].item())
            class_name = str(names.get(cls_id, cls_id)).lower()
            confidence = float(box.conf[0].item())
            if class_name != self.target_class or confidence < self.confidence_threshold:
                continue
            x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
            u = int(round((x1 + x2) * 0.5))
            v = int(round((y1 + y2) * 0.5))
            detections.append(Detection(class_name, confidence, (x1, y1, x2, y2), (u, v)))
        return detections

    def _median_depth(self, depth_m: np.ndarray, u: int, v: int) -> Optional[float]:
        radius = max(1, self.depth_patch_size // 2)
        h, w = depth_m.shape[:2]
        x0 = max(0, u - radius)
        x1 = min(w, u + radius + 1)
        y0 = max(0, v - radius)
        y1 = min(h, v + radius + 1)
        patch = depth_m[y0:y1, x0:x1]
        valid = patch[(patch >= self.min_depth) & (patch <= self.max_depth)]
        if valid.size == 0:
            return None
        return float(np.median(valid))

    def _select_detection(self, detections: List[Detection], image_width: int, image_height: int) -> Detection:
        if self.selection_policy == "highest_confidence":
            return max(detections, key=lambda det: det.confidence)
        if self.selection_policy == "nearest_depth":
            with_depth = [det for det in detections if det.depth_m is not None]
            if with_depth:
                return min(with_depth, key=lambda det: float(det.depth_m))
        cx = image_width * 0.5
        cy = image_height * 0.5
        return min(
            detections,
            key=lambda det: (det.center_uv[0] - cx) ** 2 + (det.center_uv[1] - cy) ** 2,
        )

    @staticmethod
    def _pixel_to_camera_xyz(u: int, v: int, depth_m: float, intrinsics: CameraIntrinsics) -> np.ndarray:
        x = (float(u) - intrinsics.cx) * depth_m / intrinsics.fx
        y = (float(v) - intrinsics.cy) * depth_m / intrinsics.fy
        z = depth_m
        return np.array([x, y, z], dtype=np.float64)

    def _camera_to_base_transform(self) -> np.ndarray:
        if self.input_frame == "optical":
            return T_PELVIS_D435 @ T_D435_OPTICAL
            # return T_PELVIS_D435
        return T_PELVIS_D435

    def _make_pose_msg(self, position: np.ndarray) -> PoseStamped:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = float(position[0])
        msg.pose.position.y = float(position[1])
        msg.pose.position.z = float(position[2])
        w, x, y, z = palm_down_grasp_quaternion(self.active_arm)
        msg.pose.orientation.w = float(w)
        msg.pose.orientation.x = float(x)
        msg.pose.orientation.y = float(y)
        msg.pose.orientation.z = float(z)
        return msg

    def _save_debug_image(
        self,
        color_bgr: np.ndarray,
        detections: List[Detection],
        selected: Optional[Detection],
    ):
        if not self.save_debug_path and not self.show_debug:
            return
        image = color_bgr.copy()
        if not detections:
            self.cv2.putText(
                image,
                f"no target: {self.target_class}",
                (20, 35),
                self.cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
            )
        for detection in detections:
            x1, y1, x2, y2 = [int(round(v)) for v in detection.xyxy]
            color = (0, 255, 0) if detection is selected else (0, 180, 255)
            self.cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
            label = f"{detection.class_name} {detection.confidence:.2f}"
            if detection.depth_m is not None:
                label += f" {detection.depth_m:.2f}m"
            self.cv2.putText(
                image,
                label,
                (x1, max(15, y1 - 6)),
                self.cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                color,
                1,
            )
            self.cv2.circle(image, detection.center_uv, 4, color, -1)

        if self.save_debug_path:
            path = Path(self.save_debug_path).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self.cv2.imwrite(str(path), image)
            self.get_logger().info(f"Saved debug image: {path}")
        if self.show_debug:
            self.cv2.imshow("g1 yolo grasp perception", image)
            self.cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = YoloGraspNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.run_once:
            rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
