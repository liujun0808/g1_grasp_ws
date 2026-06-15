#pragma once

#include <vector>

#include <Eigen/Dense>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/spatial/se3.hpp>

#include "g1_grasp_motion/types.hpp"

namespace g1_grasp_motion
{

// 按关节名从 Pinocchio 完整 q 向量中提取关节角。
// 当前默认假设双臂关节都是 1DoF 关节。
inline std::vector<double> positionsForJoints(
  const pinocchio::Model & model,
  const std::vector<std::string> & joints,
  const Eigen::VectorXd & q)
{
  std::vector<double> positions;
  positions.reserve(joints.size());
  for (const auto & joint : joints) {
    const auto joint_id = model.getJointId(joint);
    const auto q_index = model.joints[joint_id].idx_q();
    positions.push_back(q_index >= 0 && q_index < q.size() ? q[q_index] : 0.0);
  }
  return positions;
}

// 单臂末端 IK：输入完整机器人位形 seed，只优化 arm.joints 对应的速度自由度。
// 输出仅返回该单臂关节角，方便后续拼接成双臂目标。
inline IkResult solveArmIk(
  const pinocchio::Model & model,
  pinocchio::Data & data,
  const ArmSpec & arm,
  const pinocchio::SE3 & target,
  const Eigen::VectorXd & seed,
  const IkOptions & options)
{
  IkResult result;
  auto q = seed;
  const auto frame_id = model.getFrameId(arm.ee_frame);
  if (frame_id >= model.nframes) {
    return result;
  }

  std::vector<int> velocity_indices;
  velocity_indices.reserve(arm.joints.size());
  for (const auto & joint : arm.joints) {
    const auto joint_id = model.getJointId(joint);
    if (joint_id >= model.njoints) {
      return result;
    }
    // Pinocchio 的雅可比矩阵按速度自由度 nv 排列。
    velocity_indices.push_back(model.joints[joint_id].idx_v());
  }

  for (int iter = 0; iter < options.max_iterations; ++iter) {
    // 更新当前位形下的正运动学和所有 frame 位姿。
    pinocchio::forwardKinematics(model, data, q);
    pinocchio::updateFramePlacements(model, data);

    // SE3 对数映射把末端位姿误差转成 6D twist 误差。
    const auto error = pinocchio::log6(data.oMf[frame_id].actInv(target)).toVector();
    result.error_norm = error.norm();
    if (result.error_norm < options.tolerance) {
      result.success = true;
      result.positions = positionsForJoints(model, arm.joints, q);
      return result;
    }

    Eigen::MatrixXd full_jacobian(6, model.nv);
    full_jacobian.setZero();
    pinocchio::computeFrameJacobian(model, data, q, frame_id, pinocchio::LOCAL, full_jacobian);

    Eigen::MatrixXd jacobian(6, static_cast<int>(velocity_indices.size()));
    for (std::size_t i = 0; i < velocity_indices.size(); ++i) {
      jacobian.col(static_cast<int>(i)) = full_jacobian.col(velocity_indices[i]);
    }

    // 阻尼最小二乘 IK：在接近奇异位形时比直接伪逆更稳定。
    const Eigen::Matrix<double, 6, 6> damping =
      options.damping * Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::VectorXd dq_arm =
      jacobian.transpose() * (jacobian * jacobian.transpose() + damping).ldlt().solve(error);

    Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    for (std::size_t i = 0; i < velocity_indices.size(); ++i) {
      v[velocity_indices[i]] = options.step_size * dq_arm[static_cast<int>(i)];
    }
    // 使用 Pinocchio integrate，兼容非欧式配置空间。
    q = pinocchio::integrate(model, q, v);
  }

  result.positions = positionsForJoints(model, arm.joints, q);
  return result;
}

}  // namespace g1_grasp_motion
