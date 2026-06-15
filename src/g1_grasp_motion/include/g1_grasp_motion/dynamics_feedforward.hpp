#pragma once

#include <vector>

#include <Eigen/Dense>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include "g1_grasp_motion/types.hpp"

namespace g1_grasp_motion
{

// 根据 Ruckig 采样点计算双臂关节前馈力矩。
// q_seed 是完整机器人位形，函数只覆盖双臂关节，其余自由度保持 seed。
inline std::vector<double> computeArmFeedforwardTorque(
  const pinocchio::Model & model,
  pinocchio::Data & data,
  const std::vector<std::string> & arm_joint_names,
  const TrajectorySample & sample,
  const Eigen::VectorXd & q_seed)
{
  auto q = q_seed;
  Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
  Eigen::VectorXd a = Eigen::VectorXd::Zero(model.nv);

  for (std::size_t i = 0; i < arm_joint_names.size() && i < sample.q.size(); ++i) {
    // 将 14 维双臂 q/dq/ddq 写回 Pinocchio 完整 q/v/a 向量。
    const auto joint_id = model.getJointId(arm_joint_names[i]);
    if (joint_id >= model.njoints) {
      continue;
    }

    const auto q_index = model.joints[joint_id].idx_q();
    const auto v_index = model.joints[joint_id].idx_v();
    if (q_index >= 0 && q_index < q.size()) {
      q[q_index] = sample.q[i];
    }
    if (v_index >= 0 && v_index < v.size()) {
      v[v_index] = sample.dq[i];
      a[v_index] = sample.ddq[i];
    }
  }

  // RNEA 计算 tau = M(q)ddq + C(q,dq)dq + g(q)，作为低层 PD 的前馈力矩。
  const Eigen::VectorXd tau = pinocchio::rnea(model, data, q, v, a);
  std::vector<double> arm_tau(arm_joint_names.size(), 0.0);
  for (std::size_t i = 0; i < arm_joint_names.size(); ++i) {
    const auto joint_id = model.getJointId(arm_joint_names[i]);
    const auto v_index = model.joints[joint_id].idx_v();
    if (v_index >= 0 && v_index < tau.size()) {
      arm_tau[i] = tau[v_index];
    }
  }
  return arm_tau;
}

}  // namespace g1_grasp_motion
