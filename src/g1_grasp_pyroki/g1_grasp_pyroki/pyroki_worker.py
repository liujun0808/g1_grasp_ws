from __future__ import annotations

import argparse
import json
import sys
import traceback
from typing import Sequence

import numpy as np


# 双臂关节名和 Unitree 29 电机索引的对应关系。
# 这里不依赖 ROS2，只作为 JSON 响应返回给 ROS2 bridge 节点。
LEFT_JOINTS = [
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
]
RIGHT_JOINTS = [
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]
LEFT_MOTORS = [15, 16, 17, 18, 19, 20, 21]
RIGHT_MOTORS = [22, 23, 24, 25, 26, 27, 28]


class CollisionIkSolver:
    """运行在 conda Python3.10 中的 PyRoki collision-aware IK 求解器。"""

    def __init__(self, args: argparse.Namespace):
        # PyRoki 相关依赖只在 worker 内导入，避免污染 ROS2 Foxy 的 Python3.8 进程。
        import jax.numpy as jnp
        import pyroki as pk
        from pyroki.collision import RobotCollision
        import yourdfpy

        self.jnp = jnp
        self.pk = pk
        self.left_ee_frame = args.left_ee_frame
        self.right_ee_frame = args.right_ee_frame
        self.left_target_offset_y = args.left_target_offset_y
        self.right_target_offset_y = args.right_target_offset_y
        self.position_error_tolerance = args.position_error_tolerance
        self.self_collision_margin = args.self_collision_margin
        self.self_collision_weight = args.self_collision_weight

        urdf = yourdfpy.URDF.load(args.urdf_path)
        self.robot = pk.Robot.from_urdf(urdf)
        self.robot_coll = RobotCollision.from_urdf(urdf, ignore_immediate_adjacents=True)
        self._warn_missing_names()
        print(
            "Loaded PyRoki robot and RobotCollision: "
            f"{len(self.robot.joints.actuated_names)} actuated joints, "
            f"{len(self.robot.links.names)} links.",
            file=sys.stderr,
            flush=True,
        )

    def solve(self, request: dict) -> dict:
        """处理一条 JSON IK 请求，并返回 JSON 可序列化结果。"""
        joint_names, motor_indices = self._select_chain(request.get("active_arm", ""))
        if not joint_names:
            return {
                "success": False,
                "message": f"Unsupported active_arm: {request.get('active_arm', '')}",
                "joint_names": [],
                "motor_indices": [],
                "q_solution": [],
            }

        try:
            q_full_seed = self._make_full_seed(request)
            target_link_names, target_wxyzs, target_positions = self._make_targets(request)
            joint_mask = self._make_joint_mask(joint_names)
            q_full = self._solve_ik_with_collision(
                target_link_names=target_link_names,
                target_wxyzs=target_wxyzs,
                target_positions=target_positions,
                joint_mask=joint_mask,
                seed=q_full_seed,
            )
            q_selected = self._select_solution(q_full, joint_names)
            pos_error, ori_error = self._compute_pose_error(
                q_full, target_link_names, target_wxyzs, target_positions
            )
            success = bool(pos_error <= self.position_error_tolerance)
            return {
                "success": success,
                "message": (
                    "PyRoki collision-aware IK succeeded."
                    if success
                    else f"PyRoki IK position error too large: {pos_error:.4f} m"
                ),
                "joint_names": joint_names,
                "motor_indices": motor_indices,
                "q_solution": q_selected.tolist(),
                "position_error": float(pos_error),
                "orientation_error": float(ori_error),
            }
        except Exception as exc:
            traceback.print_exc(file=sys.stderr)
            return {
                "success": False,
                "message": f"PyRoki worker exception: {exc}",
                "joint_names": joint_names,
                "motor_indices": motor_indices,
                "q_solution": self._seed_for_joints(request, joint_names),
                "position_error": 0.0,
                "orientation_error": 0.0,
            }

    def _warn_missing_names(self):
        """启动时检查 URDF 是否包含当前代码默认使用的关节和末端 frame。"""
        actuated = set(self.robot.joints.actuated_names)
        links = set(self.robot.links.names)
        missing_joints = [name for name in LEFT_JOINTS + RIGHT_JOINTS if name not in actuated]
        missing_links = [
            name for name in [self.left_ee_frame, self.right_ee_frame] if name not in links
        ]
        if missing_joints:
            print(f"URDF missing arm actuated joints: {missing_joints}", file=sys.stderr)
        if missing_links:
            print(f"URDF missing end-effector links: {missing_links}", file=sys.stderr)

    def _solve_ik_with_collision(
        self,
        target_link_names: Sequence[str],
        target_wxyzs: np.ndarray,
        target_positions: np.ndarray,
        joint_mask: np.ndarray,
        seed: np.ndarray,
    ) -> np.ndarray:
        target_indices = [self.robot.links.names.index(name) for name in target_link_names]
        q = _solve_ik_with_collision_jax(
            self.robot,
            self.robot_coll,
            self.jnp.asarray(target_wxyzs),
            self.jnp.asarray(target_positions),
            self.jnp.asarray(target_indices, dtype=self.jnp.int32),
            self.jnp.asarray(joint_mask)[None, :],
            self.jnp.asarray(seed),
            self.self_collision_margin,
            self.self_collision_weight,
        )
        return np.asarray(q, dtype=np.float64)

    def _compute_pose_error(
        self,
        q_full: np.ndarray,
        target_link_names: Sequence[str],
        target_wxyzs: np.ndarray,
        target_positions: np.ndarray,
    ) -> tuple[float, float]:
        fk = np.asarray(self.robot.forward_kinematics(self.jnp.asarray(q_full)))
        max_pos_error = 0.0
        max_ori_error = 0.0
        for i, link_name in enumerate(target_link_names):
            link_index = self.robot.links.names.index(link_name)
            actual = fk[link_index]
            pos_error = float(np.linalg.norm(actual[4:7] - target_positions[i]))
            max_pos_error = max(max_pos_error, pos_error)
            dot = abs(float(np.dot(actual[0:4], target_wxyzs[i])))
            dot = min(1.0, max(-1.0, dot))
            max_ori_error = max(max_ori_error, 2.0 * np.arccos(dot))
        return max_pos_error, max_ori_error

    def _make_full_seed(self, request: dict) -> np.ndarray:
        seed_by_name = dict(zip(request.get("seed_joint_names", []), request.get("seed_positions", [])))
        default = np.asarray(self.robot.joint_var_cls(0).default_factory(), dtype=np.float64)
        seed = default.copy()
        for i, name in enumerate(self.robot.joints.actuated_names):
            if name in seed_by_name:
                seed[i] = float(seed_by_name[name])
        return seed

    def _make_joint_mask(self, joint_names: Sequence[str]) -> np.ndarray:
        allowed = set(joint_names)
        return np.array(
            [1.0 if name in allowed else 0.0 for name in self.robot.joints.actuated_names],
            dtype=np.float64,
        )

    def _make_targets(self, request: dict):
        target_pose = request["target_pose"]
        wxyz = np.asarray(target_pose["wxyz"], dtype=np.float64)
        xyz = np.asarray(target_pose["xyz"], dtype=np.float64)
        active_arm = request.get("active_arm", "")
        if active_arm == "left":
            return [self.left_ee_frame], wxyz[None, :], xyz[None, :]
        if active_arm == "right":
            return [self.right_ee_frame], wxyz[None, :], xyz[None, :]

        left_xyz = xyz.copy()
        right_xyz = xyz.copy()
        left_xyz[1] += self.left_target_offset_y
        right_xyz[1] += self.right_target_offset_y
        return (
            [self.left_ee_frame, self.right_ee_frame],
            np.stack([wxyz, wxyz]),
            np.stack([left_xyz, right_xyz]),
        )

    def _select_solution(self, q_full: np.ndarray, joint_names: Sequence[str]) -> np.ndarray:
        index_by_name = {name: i for i, name in enumerate(self.robot.joints.actuated_names)}
        return np.array([q_full[index_by_name[name]] for name in joint_names], dtype=np.float64)

    @staticmethod
    def _select_chain(active_arm: str):
        if active_arm == "left":
            return LEFT_JOINTS, LEFT_MOTORS
        if active_arm == "right":
            return RIGHT_JOINTS, RIGHT_MOTORS
        if active_arm == "both":
            return LEFT_JOINTS + RIGHT_JOINTS, LEFT_MOTORS + RIGHT_MOTORS
        return [], []

    @staticmethod
    def _seed_for_joints(request: dict, joint_names: Sequence[str]):
        seed = dict(zip(request.get("seed_joint_names", []), request.get("seed_positions", [])))
        return [float(seed.get(name, 0.0)) for name in joint_names]


def _solve_ik_with_collision_jax(
    robot,
    robot_coll,
    target_wxyz,
    target_position,
    target_link_indices,
    joint_mask,
    seed,
    self_collision_margin,
    self_collision_weight,
):
    """PyRoki collision-aware IK，参考 pyroki_snippets.solve_ik_with_collision。"""
    import jax
    import jax.numpy as jnp
    import jax_dataclasses as jdc
    import jaxlie
    import jaxls
    import pyroki as pk

    @jdc.jit
    def _inner(
        robot,
        robot_coll,
        target_wxyz,
        target_position,
        target_link_indices,
        joint_mask,
        seed,
        self_collision_margin,
        self_collision_weight,
    ):
        JointVar = robot.joint_var_cls
        target_pose = jaxlie.SE3.from_rotation_and_translation(
            jaxlie.SO3(target_wxyz), target_position
        )
        batch_axes = target_pose.get_batch_axes()
        joint_var = JointVar(0)
        costs = [
            pk.costs.pose_cost_analytic_jac(
                jax.tree.map(lambda x: x[None], robot),
                JointVar(jnp.full(batch_axes, 0)),
                target_pose,
                target_link_indices,
                pos_weight=50.0,
                ori_weight=10.0,
                joint_mask=joint_mask,
            ),
            pk.costs.rest_cost(joint_var, rest_pose=seed, weight=1.0),
            pk.costs.self_collision_cost(
                robot,
                robot_coll=robot_coll,
                joint_var=joint_var,
                margin=self_collision_margin,
                weight=self_collision_weight,
            ),
            pk.costs.limit_constraint(robot, joint_var),
        ]
        sol = (
            jaxls.LeastSquaresProblem(costs=costs, variables=[joint_var])
            .analyze()
            .solve(
                verbose=False,
                linear_solver="dense_cholesky",
                trust_region=jaxls.TrustRegionConfig(lambda_initial=10.0),
                initial_vals=jaxls.VarValues.make([joint_var.with_value(seed)]),
            )
        )
        return sol[joint_var]

    return _inner(
        robot,
        robot_coll,
        target_wxyz,
        target_position,
        target_link_indices,
        joint_mask,
        seed,
        self_collision_margin,
        self_collision_weight,
    )


def parse_args():
    parser = argparse.ArgumentParser(description="PyRoki collision-aware IK worker")
    parser.add_argument("--urdf-path", required=True)
    parser.add_argument("--left-ee-frame", default="L_hand_base_link")
    parser.add_argument("--right-ee-frame", default="R_hand_base_link")
    parser.add_argument("--left-target-offset-y", type=float, default=0.08)
    parser.add_argument("--right-target-offset-y", type=float, default=-0.08)
    parser.add_argument("--position-error-tolerance", type=float, default=0.03)
    parser.add_argument("--self-collision-margin", type=float, default=0.02)
    parser.add_argument("--self-collision-weight", type=float, default=5.0)
    return parser.parse_args()


def main():
    solver = CollisionIkSolver(parse_args())
    print("PyRoki worker ready.", file=sys.stderr, flush=True)
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            result = solver.solve(json.loads(line))
        except Exception as exc:
            traceback.print_exc(file=sys.stderr)
            result = {
                "success": False,
                "message": f"PyRoki worker top-level exception: {exc}",
                "joint_names": [],
                "motor_indices": [],
                "q_solution": [],
                "position_error": 0.0,
                "orientation_error": 0.0,
            }
        print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
