#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <unitree_hg/msg/low_cmd.hpp>
#include <unitree_hg/msg/low_state.hpp>

#include "g1/g1_motion_switch_client.hpp"
#include "g1_grasp_motion/types.hpp"
#include "g1_grasp_motion/unitree_lowcmd.hpp"
#include "motor_crc_hg.h"

namespace
{

constexpr int kTestMotorIndex = 27;  // right_wrist_pitch，右臂倒数第二个电机。
constexpr double kPi = 3.14159265358979323846;

}  // namespace

class RightWristMotorTestNode : public rclcpp::Node
{
public:
  RightWristMotorTestNode()
  : Node("right_wrist_motor_test")
  {
    declare_parameter("lowcmd_topic", "lowcmd");
    declare_parameter("lowstate_topic", "lowstate");
    declare_parameter("control_dt", 0.002);
    declare_parameter("amplitude_rad", 0.08);
    declare_parameter("motion_duration_sec", 2.0);
    declare_parameter("hold_before_sec", 1.0);
    declare_parameter("hold_after_sec", 1.0);
    declare_parameter("kp", 40.0);
    declare_parameter("kd", 1.0);
    declare_parameter("non_arm_kp", 0.0);
    declare_parameter("non_arm_kd", 0.0);
    declare_parameter("mode_pr", 0);
    declare_parameter("auto_release_motion_service", false);

    lowcmd_topic_ = get_parameter("lowcmd_topic").as_string();
    lowstate_topic_ = get_parameter("lowstate_topic").as_string();
    control_dt_ = get_parameter("control_dt").as_double();
    amplitude_rad_ = get_parameter("amplitude_rad").as_double();
    motion_duration_sec_ = get_parameter("motion_duration_sec").as_double();
    hold_before_sec_ = get_parameter("hold_before_sec").as_double();
    hold_after_sec_ = get_parameter("hold_after_sec").as_double();
    kp_ = get_parameter("kp").as_double();
    kd_ = get_parameter("kd").as_double();
    non_arm_kp_ = get_parameter("non_arm_kp").as_double();
    non_arm_kd_ = get_parameter("non_arm_kd").as_double();
    mode_pr_ = static_cast<uint8_t>(get_parameter("mode_pr").as_int());
    auto_release_motion_service_ = get_parameter("auto_release_motion_service").as_bool();

    // motion_switch_client_ = std::make_shared<unitree::robot::g1::MotionSwitchClient>(this);

    // 这里故意保持和 dual_arm_motion_node 当前写法一致：普通 rclcpp publisher，队列深度 10。
    // 如果该最小测试也不动，下一步再单独把 QoS 改成 BestEffort 对照官方裸 DDS 订阅端。
    lowcmd_pub_ = create_publisher<unitree_hg::msg::LowCmd>(lowcmd_topic_, 10);
    lowstate_sub_ = create_subscription<unitree_hg::msg::LowState>(
      lowstate_topic_, 10,
      std::bind(&RightWristMotorTestNode::onLowState, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(control_dt_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&RightWristMotorTestNode::onTimer, this));

    RCLCPP_INFO(
      get_logger(),
      "Right wrist motor test ready. motor=%d lowcmd=%s lowstate=%s amplitude=%.3f rad",
      kTestMotorIndex, lowcmd_topic_.c_str(), lowstate_topic_.c_str(), amplitude_rad_);

    if (auto_release_motion_service_) {
      motion_switch_client_ = std::make_shared<unitree::robot::g1::MotionSwitchClient>(this);
      startMotionReleaseThread();
    } else {
      motion_service_released_ = true;
      RCLCPP_INFO(
        get_logger(),
        "Automatic ReleaseMode is disabled. Please make sure the robot is already in debug/low-level controllable state.");
    }
  }

  ~RightWristMotorTestNode() override
  {
    release_thread_running_ = false;
    if (release_thread_.joinable()) {
      release_thread_.join();
    }
  }

private:
  enum class Phase
  {
    WaitLowState,
    HoldBefore,
    MoveOutAndBack,
    HoldAfter,
    Done
  };

  void startMotionReleaseThread()
  {
    // 与主 motion 节点保持一致：后台释放 sport/ai 等高层运动服务，让 lowcmd 可接管。
    release_thread_ = std::thread([this]() {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      releaseMotionServiceIfAvailable();
    });
  }

  void releaseMotionServiceIfAvailable()
  {
    while (rclcpp::ok() && release_thread_running_ && queryMotionStatus() != 0) {
      RCLCPP_WARN(get_logger(), "Try to deactivate the motion control-related service.");
      const int32_t ret = motion_switch_client_->ReleaseMode();
      if (ret == 0) {
        RCLCPP_INFO(get_logger(), "ReleaseMode succeeded.");
      } else {
        RCLCPP_ERROR(get_logger(), "ReleaseMode failed. Error code: %d", ret);
      }
      std::this_thread::sleep_for(std::chrono::seconds(2));
    }
    motion_service_released_ = rclcpp::ok() && release_thread_running_;
  }

  int queryMotionStatus()
  {
    std::string robot_form;
    std::string motion_name;
    const int32_t ret = motion_switch_client_->CheckMode(robot_form, motion_name);
    if (ret != 0) {
      RCLCPP_ERROR(get_logger(), "CheckMode failed. Error code: %d", ret);
      return 1;
    }
    if (motion_name.empty()) {
      RCLCPP_INFO(get_logger(), "The motion control-related service is deactivated.");
      return 0;
    }
    RCLCPP_WARN(get_logger(), "Service %s is active.", queryServiceName(robot_form, motion_name).c_str());
    return 1;
  }

  static std::string queryServiceName(const std::string & form, const std::string & name)
  {
    if (form == "0") {
      if (name == "normal") {return "sport_mode";}
      if (name == "ai") {return "ai_sport";}
      if (name == "advanced") {return "advanced_sport";}
    } else {
      if (name == "ai-w") {return "wheeled_sport(go2W)";}
      if (name == "normal-w") {return "wheeled_sport(b2W)";}
    }
    return "";
  }

  void onLowState(const unitree_hg::msg::LowState::SharedPtr msg)
  {
    lowstate_received_ = true;
    mode_machine_ = msg->mode_machine;
    for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
      motor_q_[i] = msg->motor_state[i].q;
      motor_dq_[i] = msg->motor_state[i].dq;
    }
  }

  void onTimer()
  {
    if (!lowstate_received_ || !motion_service_released_) {
      return;
    }

    if (phase_ == Phase::WaitLowState) {
      start_q_ = motor_q_[kTestMotorIndex];
      phase_start_ = now();
      phase_ = Phase::HoldBefore;
      RCLCPP_INFO(
        get_logger(), "Captured motor[%d] start_q=%.6f rad. Holding current pose first.",
        kTestMotorIndex, start_q_);
    }

    const double elapsed = (now() - phase_start_).seconds();
    double target_q = start_q_;
    double target_dq = 0.0;

    if (phase_ == Phase::HoldBefore) {
      target_q = start_q_;
      if (elapsed >= hold_before_sec_) {
        phase_start_ = now();
        phase_ = Phase::MoveOutAndBack;
        RCLCPP_INFO(get_logger(), "Starting small motor[%d] motion.", kTestMotorIndex);
      }
    } else if (phase_ == Phase::MoveOutAndBack) {
      const double duration = std::max(0.1, motion_duration_sec_);
      const double t = std::min(elapsed, duration);
      const double s = t / duration;

      // 半个正弦：起点为 start_q，中间达到 start_q + amplitude，结束回到 start_q。
      target_q = start_q_ + amplitude_rad_ * std::sin(kPi * s);
      target_dq = amplitude_rad_ * kPi / duration * std::cos(kPi * s);

      if (elapsed >= duration) {
        phase_start_ = now();
        phase_ = Phase::HoldAfter;
        target_q = start_q_;
        target_dq = 0.0;
        RCLCPP_INFO(get_logger(), "Motor[%d] returned to start_q. Holding before exit.", kTestMotorIndex);
      }
    } else if (phase_ == Phase::HoldAfter) {
      target_q = start_q_;
      if (elapsed >= hold_after_sec_) {
        phase_ = Phase::Done;
        RCLCPP_INFO(get_logger(), "Right wrist motor test finished. Node will keep publishing hold command.");
      }
    } else {
      target_q = start_q_;
    }

    publishCommand(target_q, target_dq);
  }

  void publishCommand(double target_q, double target_dq)
  {
    auto cmd = unitree_hg::msg::LowCmd();
    cmd.mode_pr = mode_pr_;
    cmd.mode_machine = mode_machine_;

    fillHoldMotors(cmd);

    // 只覆盖测试电机的目标位置；其他电机已经在 fillHoldMotors() 中保持当前反馈位置。
    // 注意：官方 g1_dual_arm_example 对 29 个电机都写 mode=1，因此这里也保持一致。
    cmd.motor_cmd[kTestMotorIndex].mode = 1;
    cmd.motor_cmd[kTestMotorIndex].q = target_q;
    cmd.motor_cmd[kTestMotorIndex].dq = target_dq;
    cmd.motor_cmd[kTestMotorIndex].kp = kp_;
    cmd.motor_cmd[kTestMotorIndex].kd = kd_;
    cmd.motor_cmd[kTestMotorIndex].tau = 0.0;

    // 官方 g1_dual_arm_example 使用 get_crc()：先拷贝到官方 raw LowCmd 结构体再计算 CRC。
    // 这里不要直接对 ROS2 msg 内存 reinterpret_cast，否则 CRC 可能和底层期望不一致。
    get_crc(cmd);
    lowcmd_pub_->publish(cmd);
  }

  void fillHoldMotors(unitree_hg::msg::LowCmd & cmd) const
  {
    // 对齐宇树官方 g1_dual_arm_example：LowCmd 中 29 个电机全部 mode=1。
    // 为了做最小单关节测试，非测试电机的 q 使用当前 lowstate 反馈值，相当于主动保持原位。
    const auto & motor_types = g1_grasp_motion::g1MotorTypes();
    for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
      cmd.motor_cmd[i].mode = 1;
      cmd.motor_cmd[i].q = motor_q_[i];
      cmd.motor_cmd[i].dq = 0.0;
      cmd.motor_cmd[i].tau = 0.0;
      cmd.motor_cmd[i].kp =
        non_arm_kp_ > 0.0 ? non_arm_kp_ : g1_grasp_motion::defaultKp(motor_types[i]);
      cmd.motor_cmd[i].kd =
        non_arm_kd_ > 0.0 ? non_arm_kd_ : g1_grasp_motion::defaultKd(motor_types[i]);
    }
  }

  std::string lowcmd_topic_;
  std::string lowstate_topic_;
  double control_dt_{0.002};
  double amplitude_rad_{0.08};
  double motion_duration_sec_{2.0};
  double hold_before_sec_{1.0};
  double hold_after_sec_{1.0};
  double kp_{40.0};
  double kd_{1.0};
  double non_arm_kp_{0.0};
  double non_arm_kd_{0.0};
  uint8_t mode_pr_{0};
  uint8_t mode_machine_{0};
  bool auto_release_motion_service_{false};

  bool lowstate_received_{false};
  std::atomic_bool release_thread_running_{true};
  std::atomic_bool motion_service_released_{false};
  Phase phase_{Phase::WaitLowState};
  rclcpp::Time phase_start_;
  double start_q_{0.0};
  std::array<double, g1_grasp_motion::kG1NumMotor> motor_q_{};
  std::array<double, g1_grasp_motion::kG1NumMotor> motor_dq_{};

  std::shared_ptr<unitree::robot::g1::MotionSwitchClient> motion_switch_client_;
  std::thread release_thread_;
  rclcpp::Publisher<unitree_hg::msg::LowCmd>::SharedPtr lowcmd_pub_;
  rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr lowstate_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RightWristMotorTestNode>());
  rclcpp::shutdown();
  return 0;
}
