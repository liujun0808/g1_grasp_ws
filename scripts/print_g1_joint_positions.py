#!/usr/bin/env python3
from __future__ import annotations

import argparse
from typing import Sequence

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from unitree_hg.msg import LowState


# Unitree G1 29DoF 的低层电机索引和 URDF 关节名对应关系。
# 带灵巧手 URDF 会额外包含手指关节，但 Unitree LowState/LowCmd 的 G1 本体电机仍是 0-28。
G1_JOINT_NAMES = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]


class G1JointPrinter(Node):
    """订阅 Unitree LowState，并打印 G1 29 个本体关节的位置/速度。"""

    def __init__(
        self,
        lowstate_topic: str,
        joint_state_topic: str,
        print_joint_states: bool,
        print_period_sec: float,
    ):
        super().__init__("g1_joint_position_printer")
        self.lowstate_topic = lowstate_topic
        self.joint_state_topic = joint_state_topic
        self.print_joint_states = print_joint_states
        self.latest_lowstate: LowState | None = None
        self.latest_joint_state: JointState | None = None

        self.create_subscription(LowState, lowstate_topic, self._on_lowstate, 10)
        if print_joint_states:
            self.create_subscription(JointState, joint_state_topic, self._on_joint_state, 10)

        self.create_timer(print_period_sec, self._print_latest)
        self.get_logger().info(
            f"Listening lowstate='{lowstate_topic}', "
            f"joint_states={'enabled' if print_joint_states else 'disabled'}"
        )

    def _on_lowstate(self, msg: LowState):
        self.latest_lowstate = msg

    def _on_joint_state(self, msg: JointState):
        self.latest_joint_state = msg

    def _print_latest(self):
        if self.latest_lowstate is None:
            self.get_logger().warn(f"Waiting for LowState on {self.lowstate_topic}")
            return

        print("\n========== Unitree LowState: G1 29 joints ==========")
        print("index  joint_name                         q(rad)       dq(rad/s)")
        for i, name in enumerate(G1_JOINT_NAMES):
            motor = self.latest_lowstate.motor_state[i]
            print(f"{i:02d}     {name:<32} {motor.q: .6f}   {motor.dq: .6f}")

        if self.print_joint_states and self.latest_joint_state is not None:
            self._print_joint_state(self.latest_joint_state)

    @staticmethod
    def _print_joint_state(msg: JointState):
        print("\n========== /joint_states ==========")
        print("index  joint_name                         position")
        for i, name in enumerate(msg.name):
            if i >= len(msg.position):
                break
            print(f"{i:02d}     {name:<32} {msg.position[i]: .6f}")


def parse_args(argv: Sequence[str] | None = None):
    parser = argparse.ArgumentParser(description="Print Unitree G1 joint positions from LowState.")
    parser.add_argument("--lowstate-topic", default="lowstate", help="Unitree LowState topic.")
    parser.add_argument("--joint-state-topic", default="/joint_states", help="JointState topic.")
    parser.add_argument(
        "--print-joint-states",
        action="store_true",
        help="Also print /joint_states when available.",
    )
    parser.add_argument("--period", type=float, default=1.0, help="Print period in seconds.")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None):
    args = parse_args(argv)
    rclpy.init()
    node = G1JointPrinter(
        lowstate_topic=args.lowstate_topic,
        joint_state_topic=args.joint_state_topic,
        print_joint_states=args.print_joint_states,
        print_period_sec=max(args.period, 0.1),
    )
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
