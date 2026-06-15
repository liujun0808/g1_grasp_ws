from __future__ import annotations

import json
import os
import queue
import subprocess
import sys
import threading
import time
from typing import Any

from g1_grasp_interfaces.srv import SolveIk
import rclpy
from rclpy.node import Node


def pose_to_worker_dict(pose_msg) -> dict[str, list[float]]:
    """把 ROS Pose 转成纯 JSON 数据，方便发给 conda Python3.10 worker。"""
    return {
        "wxyz": [
            float(pose_msg.orientation.w),
            float(pose_msg.orientation.x),
            float(pose_msg.orientation.y),
            float(pose_msg.orientation.z),
        ],
        "xyz": [
            float(pose_msg.position.x),
            float(pose_msg.position.y),
            float(pose_msg.position.z),
        ],
    }


class PyrokiIkServer(Node):
    """ROS2 Foxy 侧的 IK service 桥接节点。

    重要背景：
    - ROS2 Foxy/rclpy 在 G1 的 Ubuntu 20.04 上通常绑定 Python 3.8。
    - PyRoki 当前最低需要 Python 3.10。
    - 因此不能在同一个 Python 进程里同时 import rclpy 和 pyroki。

    本节点只 import rclpy，运行在系统 Python3.8 中；真正的 PyRoki/RobotCollision
    求解由 conda Python3.10 子进程 `pyroki_worker.py` 完成。两者通过 stdin/stdout
    传 JSON 行通信，对 C++ motion 节点仍表现为普通 ROS2 service。
    """

    def __init__(self):
        super().__init__("pyroki_ik_server")

        # ROS2 参数：launch 可以覆盖；不覆盖时使用默认值。
        self.declare_parameter("urdf_path", "/home/unitree/liujun/g1_grasp_ws/src/g1_grasp_motion/models/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf")
        self.declare_parameter("service_name", "/g1_grasp/solve_ik")
        self.declare_parameter("pyroki_python_executable", "")
        self.declare_parameter("worker_request_timeout_sec", 120.0)
        self.declare_parameter("left_ee_frame", "L_hand_base_link")
        self.declare_parameter("right_ee_frame", "R_hand_base_link")
        self.declare_parameter("left_target_offset_y", 0.08)
        self.declare_parameter("right_target_offset_y", -0.08)
        self.declare_parameter("position_error_tolerance", 0.03)
        self.declare_parameter("self_collision_margin", 0.02)
        self.declare_parameter("self_collision_weight", 5.0)

        self.urdf_path = self.get_parameter("urdf_path").value
        self.worker_timeout = float(self.get_parameter("worker_request_timeout_sec").value)
        self.worker_python = self._select_worker_python()

        # 用一个锁保证同一时间只给 worker 发一个请求，避免 stdout 响应顺序混乱。
        self._worker_lock = threading.Lock()
        self._worker_stdout_queue: queue.Queue[str] = queue.Queue()
        self._worker = self._start_worker()

        service_name = self.get_parameter("service_name").value
        self.create_service(SolveIk, service_name, self._on_solve_ik)
        self.get_logger().info(f"PyRoki bridge service ready on {service_name}")

    def destroy_node(self):
        """节点退出时顺手关闭 worker 子进程。"""
        if hasattr(self, "_worker") and self._worker and self._worker.poll() is None:
            self._worker.terminate()
            try:
                self._worker.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._worker.kill()
        super().destroy_node()

    def _select_worker_python(self) -> str:
        """选择运行 PyRoki worker 的 Python 解释器。"""
        param_value = self.get_parameter("pyroki_python_executable").value
        env_value = os.environ.get("G1_PYROKI_PYTHON", "")
        python_exe = str(param_value or env_value or sys.executable)
        if python_exe == sys.executable:
            self.get_logger().warn(
                "G1_PYROKI_PYTHON/pyroki_python_executable is not set. "
                "Worker will use current Python; this will fail if current Python is 3.8 "
                "and PyRoki requires >=3.10."
            )
        return os.path.expanduser(python_exe)

    def _start_worker(self) -> subprocess.Popen:
        """启动 conda Python3.10 worker，并把 stderr 转发到 ROS 日志。"""
        cmd = [
            self.worker_python,
            "-m",
            "g1_grasp_pyroki.pyroki_worker",
            "--urdf-path",
            self.urdf_path,
            "--left-ee-frame",
            self.get_parameter("left_ee_frame").value,
            "--right-ee-frame",
            self.get_parameter("right_ee_frame").value,
            "--left-target-offset-y",
            str(float(self.get_parameter("left_target_offset_y").value)),
            "--right-target-offset-y",
            str(float(self.get_parameter("right_target_offset_y").value)),
            "--position-error-tolerance",
            str(float(self.get_parameter("position_error_tolerance").value)),
            "--self-collision-margin",
            str(float(self.get_parameter("self_collision_margin").value)),
            "--self-collision-weight",
            str(float(self.get_parameter("self_collision_weight").value)),
        ]

        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        self.get_logger().info(f"Starting PyRoki worker: {' '.join(cmd)}")
        worker = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            env=env,
        )

        threading.Thread(target=self._read_worker_stdout, args=(worker,), daemon=True).start()
        threading.Thread(target=self._read_worker_stderr, args=(worker,), daemon=True).start()
        return worker

    def _read_worker_stdout(self, worker: subprocess.Popen):
        """worker 的 stdout 只允许输出 JSON 响应行。"""
        assert worker.stdout is not None
        for line in worker.stdout:
            line = line.strip()
            if line:
                self._worker_stdout_queue.put(line)

    def _read_worker_stderr(self, worker: subprocess.Popen):
        """worker 的普通日志走 stderr，这里转进 ROS 日志。"""
        assert worker.stderr is not None
        for line in worker.stderr:
            line = line.strip()
            if line:
                self.get_logger().info(f"[pyroki_worker] {line}")

    def _on_solve_ik(self, request, response):
        """ROS2 service 回调：把请求转成 JSON 发给 worker，再把 JSON 响应转成 service 响应。"""
        response.joint_names = []
        response.motor_indices = []
        response.q_solution = []
        response.position_error = 0.0
        response.orientation_error = 0.0

        payload = {
            "active_arm": request.active_arm,
            "target_pose": pose_to_worker_dict(request.target_pose.pose),
            "seed_joint_names": list(request.seed_joint_names),
            "seed_positions": [float(x) for x in request.seed_positions],
        }

        result = self._call_worker(payload)
        response.success = bool(result.get("success", False))
        response.message = str(result.get("message", "worker returned no message"))
        response.joint_names = [str(x) for x in result.get("joint_names", [])]
        response.motor_indices = [int(x) for x in result.get("motor_indices", [])]
        response.q_solution = [float(x) for x in result.get("q_solution", [])]
        response.position_error = float(result.get("position_error", 0.0))
        response.orientation_error = float(result.get("orientation_error", 0.0))
        self.get_logger().info(
            "PyRoki worker response: "
            f"success={response.success} "
            f"active_arm={request.active_arm} "
            f"position_error={response.position_error:.4f} m "
            f"orientation_error={response.orientation_error:.4f} rad "
            f"message='{response.message}'"
        )
        return response

    def _call_worker(self, payload: dict[str, Any]) -> dict[str, Any]:
        """同步调用 worker。超时后返回失败，C++ motion 节点会回退 Pinocchio IK。"""
        with self._worker_lock:
            if self._worker.poll() is not None:
                return {
                    "success": False,
                    "message": f"PyRoki worker exited with code {self._worker.returncode}",
                }
            try:
                assert self._worker.stdin is not None
                self._worker.stdin.write(json.dumps(payload) + "\n")
                self._worker.stdin.flush()
                line = self._worker_stdout_queue.get(timeout=self.worker_timeout)
                return json.loads(line)
            except queue.Empty:
                return {
                    "success": False,
                    "message": f"PyRoki worker timeout after {self.worker_timeout:.1f}s",
                }
            except Exception as exc:
                return {
                    "success": False,
                    "message": f"PyRoki worker bridge exception: {exc}",
                }


def main(args=None):
    rclpy.init(args=args)
    node = PyrokiIkServer()
    try:
        # spin 让 ROS2 service 可以持续接收请求。
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
