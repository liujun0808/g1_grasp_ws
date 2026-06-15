from __future__ import annotations

import json
import socket
import threading
from typing import Any

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node


class TargetPoseBridge(Node):
    """
    ros2 launch g1_grasp_bringup grasp_pipeline.launch.py start_target_bridge:=true
    把外部 conda 感知程序发来的 JSON 目标位姿转成 ROS2 PoseStamped。
      [ 0.674302388,  0.0,  0.738455341,  0.053660000 ],
        [ 0.0,          1.0,  0.0,          0.017530000 ],
        [-0.738455341,  0.0,  0.674302388,  0.473870000 ],
        [ 0.0,          0.0,  0.0,          1.0         ]
    这个节点运行在系统 Python3.8 + ROS2 Foxy 环境中，只负责通信桥接：
    - conda 感知程序：负责 D435i 采集、检测、定位，最后通过 TCP 发一行 JSON。
    - 本 bridge：接收 JSON，发布 /g1_grasp/target_pose。
    - C++ motion 节点：订阅 /g1_grasp/target_pose，收到后触发 IK 和轨迹规划。

    JSON 一行一个目标，推荐格式：
    {
      "frame_id": "pelvis",
      "position": {"x": 0.35, "y": -0.20, "z": 0.80},
      "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
      "confidence": 0.92
    }

    也支持数组写法：
    {
      "frame_id": "pelvis",
      "position": [0.35, -0.20, 0.80],
      "orientation": [1.0, 0.0, 0.0, 0.0]
    }
    """

    def __init__(self):
        super().__init__("target_pose_bridge")

        # listen_host 默认只监听本机，避免网络上其他设备误触发机器人动作。
        self.declare_parameter("listen_host", "127.0.0.1")
        self.declare_parameter("listen_port", 50052)
        self.declare_parameter("target_pose_topic", "/g1_grasp/target_pose")
        self.declare_parameter("default_frame_id", "pelvis")
        self.declare_parameter("min_confidence", 0.0)

        self.listen_host = str(self.get_parameter("listen_host").value)
        self.listen_port = int(self.get_parameter("listen_port").value)
        self.default_frame_id = str(self.get_parameter("default_frame_id").value)
        self.min_confidence = float(self.get_parameter("min_confidence").value)

        topic = str(self.get_parameter("target_pose_topic").value)
        self.publisher = self.create_publisher(PoseStamped, topic, 10)
        self._stop_event = threading.Event()
        self._server_thread = threading.Thread(target=self._serve_tcp, daemon=True)
        self._server_thread.start()

        self.get_logger().info(
            f"Target pose bridge listening on {self.listen_host}:{self.listen_port}, "
            f"publishing {topic}"
        )

    def destroy_node(self):
        """节点退出时通知 TCP 线程停止。"""
        self._stop_event.set()
        super().destroy_node()

    def _serve_tcp(self):
        """TCP server：每个连接可以发送多行 JSON，每行触发一次目标位姿发布。"""
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((self.listen_host, self.listen_port))
            server.listen(5)
            server.settimeout(0.5)

            while rclpy.ok() and not self._stop_event.is_set():
                try:
                    conn, addr = server.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                threading.Thread(
                    target=self._handle_connection, args=(conn, addr), daemon=True
                ).start()

    def _handle_connection(self, conn: socket.socket, addr):
        """处理一个 TCP client。conda 感知程序可连接后发送一行或多行 JSON。"""
        self.get_logger().info(f"Perception client connected: {addr}")
        with conn:
            buffer = ""
            while rclpy.ok() and not self._stop_event.is_set():
                data = conn.recv(4096)
                if not data:
                    break
                buffer += data.decode("utf-8")
                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    self._handle_json_line(line.strip(), conn)

            if buffer.strip():
                self._handle_json_line(buffer.strip(), conn)
        self.get_logger().info(f"Perception client disconnected: {addr}")

    def _handle_json_line(self, line: str, conn: socket.socket):
        """解析一行 JSON，成功后发布 PoseStamped，并给 client 回一行 JSON ack。"""
        if not line:
            return
        try:
            payload = json.loads(line)
            msg = self._payload_to_pose(payload)
            self.publisher.publish(msg)
            self.get_logger().info(
                "Published target pose: "
                f"frame={msg.header.frame_id} "
                f"xyz=({msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}, {msg.pose.position.z:.3f})"
            )
            self._send_ack(conn, {"ok": True, "message": "target pose published"})
        except Exception as exc:
            self.get_logger().warn(f"Invalid target pose JSON: {exc}")
            self._send_ack(conn, {"ok": False, "message": str(exc)})

    def _payload_to_pose(self, payload: dict[str, Any]) -> PoseStamped:
        """将感知程序输出的 JSON 转成 geometry_msgs/PoseStamped。"""
        confidence = float(payload.get("confidence", 1.0))
        if confidence < self.min_confidence:
            raise ValueError(
                f"confidence {confidence:.3f} is below min_confidence {self.min_confidence:.3f}"
            )

        pos = payload.get("position")
        ori = payload.get("orientation")
        if pos is None or ori is None:
            raise ValueError("JSON must contain 'position' and 'orientation'")

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(payload.get("frame_id", self.default_frame_id))
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self._read_xyz(pos)
        (
            msg.pose.orientation.w,
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
        ) = self._read_wxyz(ori)
        return msg

    @staticmethod
    def _read_xyz(value) -> tuple[float, float, float]:
        if isinstance(value, dict):
            return float(value["x"]), float(value["y"]), float(value["z"])
        if isinstance(value, list) and len(value) == 3:
            return float(value[0]), float(value[1]), float(value[2])
        raise ValueError("position must be {x,y,z} or [x,y,z]")

    @staticmethod
    def _read_wxyz(value) -> tuple[float, float, float, float]:
        if isinstance(value, dict):
            return float(value["w"]), float(value["x"]), float(value["y"]), float(value["z"])
        if isinstance(value, list) and len(value) == 4:
            return float(value[0]), float(value[1]), float(value[2]), float(value[3])
        raise ValueError("orientation must be {w,x,y,z} or [w,x,y,z]")

    @staticmethod
    def _send_ack(conn: socket.socket, payload: dict[str, Any]):
        try:
            conn.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        except OSError:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = TargetPoseBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
