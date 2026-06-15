#pragma once

#include <vector>

#include <ruckig/ruckig.hpp>

#include "g1_grasp_motion/types.hpp"

namespace g1_grasp_motion
{

// 生成固定长度向量，用于填充 Ruckig 的速度、加速度和 jerk 约束。
inline std::vector<double> repeated(std::size_t size, double value)
{
  return std::vector<double>(size, value);
}

// 对单段关节空间运动 start -> target 做时间参数化。
// 结果追加到 samples 中，每个 sample 都包含 q/dq/ddq。
inline bool appendRuckigSegment(
  const std::vector<double> & start,
  const std::vector<double> & target,
  const RuckigLimits & limits,
  std::vector<TrajectorySample> & samples)
{
  const auto dofs = start.size();
  ruckig::Ruckig<ruckig::DynamicDOFs> otg{dofs, limits.dt};
  ruckig::InputParameter<ruckig::DynamicDOFs> input{dofs};
  ruckig::OutputParameter<ruckig::DynamicDOFs> output{dofs};

  // 当前实现每段从静止开始、到静止结束。后续可扩展为段间速度连续。
  input.current_position = start;
  input.current_velocity = repeated(dofs, 0.0);
  input.current_acceleration = repeated(dofs, 0.0);
  input.target_position = target;
  input.target_velocity = repeated(dofs, 0.0);
  input.target_acceleration = repeated(dofs, 0.0);
  input.max_velocity = repeated(dofs, limits.max_velocity);
  input.max_acceleration = repeated(dofs, limits.max_acceleration);
  input.max_jerk = repeated(dofs, limits.max_jerk);

  for (int step = 0; step < 3000; ++step) {
    const auto result = otg.update(input, output);
    if (result < ruckig::Result::Working) {
      return false;
    }

    // 每次 update 产生一个控制周期的离散采样点。
    samples.push_back(TrajectorySample{
      std::vector<double>(output.new_position.begin(), output.new_position.end()),
      std::vector<double>(output.new_velocity.begin(), output.new_velocity.end()),
      std::vector<double>(output.new_acceleration.begin(), output.new_acceleration.end())});

    if (result == ruckig::Result::Finished) {
      return true;
    }
    output.pass_to_input(input);
  }
  return false;
}

}  // namespace g1_grasp_motion
