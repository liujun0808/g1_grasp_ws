#pragma once

#include <array>
#include <cstdint>

#include <unitree_hg/msg/low_cmd.hpp>

#include "g1_grasp_motion/types.hpp"

namespace g1_grasp_motion
{

// 宇树 G1 不同电机减速箱类别。这里主要用于默认 kp/kd 的差异化入口。
enum class GearboxType
{
  S,
  M,
  L
};

inline const std::array<GearboxType, kG1NumMotor> & g1MotorTypes()
{
  // 顺序对应 LowCmd.motor_cmd[0..28]。双臂 15-28 在官方例程中按 S 类处理。
  static const std::array<GearboxType, kG1NumMotor> types{
    GearboxType::M, GearboxType::M, GearboxType::M, GearboxType::L, GearboxType::S, GearboxType::S,
    GearboxType::M, GearboxType::M, GearboxType::M, GearboxType::L, GearboxType::S, GearboxType::S,
    GearboxType::M, GearboxType::S, GearboxType::S,
    GearboxType::S, GearboxType::S, GearboxType::S, GearboxType::S, GearboxType::S, GearboxType::S,
    GearboxType::S, GearboxType::S, GearboxType::S, GearboxType::S, GearboxType::S, GearboxType::S,
    GearboxType::S, GearboxType::S};
  return types;
}

inline double defaultKp(GearboxType type)
{
  // 与官方示例接近的默认增益；实机前仍应根据负载和安全条件调小验证。
  switch (type) {
    case GearboxType::L:
      return 100.0;
    case GearboxType::M:
    case GearboxType::S:
      return 40.0;
  }
  return 0.0;
}

inline double defaultKd(GearboxType)
{
  return 1.0;
}

inline uint32_t crc32Core(const uint32_t * ptr, uint32_t len)
{
  // 与宇树官方 motor_crc_hg.h 中 LowCmd CRC32 的计算方式保持一致。
  uint32_t xbit = 0;
  uint32_t data = 0;
  uint32_t crc32 = 0xFFFFFFFF;
  constexpr uint32_t polynomial = 0x04c11db7;

  for (uint32_t i = 0; i < len; ++i) {
    xbit = 1U << 31U;
    data = ptr[i];
    for (uint32_t bits = 0; bits < 32U; ++bits) {
      if ((crc32 & 0x80000000U) != 0U) {
        crc32 <<= 1U;
        crc32 ^= polynomial;
      } else {
        crc32 <<= 1U;
      }
      if ((data & xbit) != 0U) {
        crc32 ^= polynomial;
      }
      xbit >>= 1U;
    }
  }
  return crc32;
}

inline void fillLowCmdCrc(unitree_hg::msg::LowCmd & cmd)
{
  // 最后一个 uint32_t 字段是 crc，因此参与计算的长度需要减 1。
  cmd.crc = crc32Core(
    reinterpret_cast<uint32_t *>(&cmd),
    (sizeof(unitree_hg::msg::LowCmd) >> 2U) - 1U);
}

inline bool isArmMotorIndex(int motor_index)
{
  // 当前节点只主动控制 15-28 号双臂电机。
  return motor_index >= kLeftShoulderPitch && motor_index <= kRightWristYaw;
}

}  // namespace g1_grasp_motion
