#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace g1_grasp_motion
{

// G1 低层 LowCmd/LowState 中共有 29 个电机。官方双臂低层例程使用 15-28 号电机。
constexpr int kG1NumMotor = 29;
constexpr int kLeftShoulderPitch = 15;
constexpr int kRightWristYaw = 28;

// 单臂描述：URDF 关节名、Unitree LowCmd 电机索引、末端 frame 和目标偏移。
// joints 与 motor_indices 必须一一对应，否则 q/dq/tau 会映射到错误电机。
struct ArmSpec
{
  std::string name;
  std::string ee_frame;
  std::vector<std::string> joints;
  std::vector<int64_t> motor_indices;
  double target_offset_y{0.0};
};

// IK 输出。positions 顺序与 ArmSpec::joints 一致。
struct IkResult
{
  bool success{false};
  std::vector<double> positions;
  double error_norm{0.0};
};

// 阻尼最小二乘 IK 参数。
struct IkOptions
{
  int max_iterations{80};
  double tolerance{1e-3};
  double damping{1e-4};
  double step_size{0.35};
};

// Ruckig 每个控制周期输出的轨迹采样点。
// q/dq 用于 LowCmd，ddq 与 q/dq 一起用于 RNEA 前馈力矩。
struct TrajectorySample
{
  std::vector<double> q;
  std::vector<double> dq;
  std::vector<double> ddq;
};

// Ruckig 时间参数化约束。dt 也作为 LowCmd 定时发送周期。
struct RuckigLimits
{
  double dt{0.002};
  double max_velocity{1.2};
  double max_acceleration{2.5};
  double max_jerk{20.0};
};

inline std::vector<std::string> combineJointNames(const ArmSpec & left, const ArmSpec & right)
{
  // 统一使用“左臂在前、右臂在后”的 14 维顺序。
  std::vector<std::string> names = left.joints;
  names.insert(names.end(), right.joints.begin(), right.joints.end());
  return names;
}

inline std::vector<int64_t> combineMotorIndices(const ArmSpec & left, const ArmSpec & right)
{
  // 顺序必须与 combineJointNames 一致，便于把轨迹采样点写回 LowCmd。
  std::vector<int64_t> indices = left.motor_indices;
  indices.insert(indices.end(), right.motor_indices.begin(), right.motor_indices.end());
  return indices;
}

inline std::vector<double> mergeArmPositions(
  const std::vector<double> & left,
  const std::vector<double> & right)
{
  // 将左右臂 IK 结果拼成双臂目标。
  std::vector<double> merged = left;
  merged.insert(merged.end(), right.begin(), right.end());
  return merged;
}

}  // namespace g1_grasp_motion
