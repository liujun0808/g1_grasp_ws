#include <array>
#include <chrono>
#include <cstdio>
#include <exception>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <unitree_hg/msg/low_state.hpp>

#include "g1_grasp_motion/types.hpp"

namespace
{

// Unitree G1 29DoF URDF 的非 fixed 关节顺序。这个顺序和 LowState/LowCmd 的 0-28 电机索引一致。
// 带灵巧手 URDF 会在 29 以后追加手指关节，但 G1 本体 29 个电机索引不变。
const std::array<std::string, g1_grasp_motion::kG1NumMotor> kG1JointNames = {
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
  "right_wrist_yaw_joint"};

void writeJointPosition(
  const pinocchio::Model & model,
  Eigen::VectorXd & q,
  const std::string & joint_name,
  const double position)
{
  const auto joint_id = model.getJointId(joint_name);
  if (joint_id >= model.njoints) {
    return;
  }

  const auto q_index = model.joints[joint_id].idx_q();
  if (q_index >= 0 && q_index < q.size()) {
    q[q_index] = position;
  }
}

std::string se3ToText(const pinocchio::SE3 & pose)
{
  const Eigen::Quaterniond quat(pose.rotation());
  const auto & t = pose.translation();
  char buffer[512];
  std::snprintf(
    buffer, sizeof(buffer),
    "xyz=[%.4f %.4f %.4f] quat_xyzw=[%.4f %.4f %.4f %.4f]",
    t.x(), t.y(), t.z(), quat.x(), quat.y(), quat.z(), quat.w());
  return std::string(buffer);
}

}  // namespace

class ArmFkStateNode : public rclcpp::Node
{
public:
  ArmFkStateNode()
  : Node("arm_fk_state_node")
  {
    declareParameters();
    loadParameters();
    loadModel();

    lowstate_sub_ = create_subscription<unitree_hg::msg::LowState>(
      lowstate_topic_, 10,
      std::bind(&ArmFkStateNode::onLowState, this, std::placeholders::_1));
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, 10,
      std::bind(&ArmFkStateNode::onJointState, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(print_period_sec_);
    print_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ArmFkStateNode::printCurrentFk, this));

    RCLCPP_INFO(
      get_logger(),
      "Arm FK node started. root/base frame is URDF root '%s'. left=%s right=%s",
      base_frame_name_.c_str(), left_ee_frame_.c_str(), right_ee_frame_.c_str());
  }

private:
  void declareParameters()
  {
    // urdf_path 必须传入当前使用的 G1 URDF；计算结果默认是在 URDF 根 link，也就是 pelvis/base 下。
    declare_parameter("urdf_path", "/home/unitree/liujun/g1_grasp_ws/src/g1_grasp_motion/models/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf");
    declare_parameter("base_frame_name", "pelvis");
    declare_parameter("left_ee_frame", "L_hand_base_link");
    declare_parameter("right_ee_frame", "R_hand_base_link");
    declare_parameter("lowstate_topic", "lowstate");
    declare_parameter("joint_state_topic", "/joint_states");
    declare_parameter("print_period_sec", 1.0);
  }

  void loadParameters()
  {
    urdf_path_ = get_parameter("urdf_path").as_string();
    base_frame_name_ = get_parameter("base_frame_name").as_string();
    left_ee_frame_ = get_parameter("left_ee_frame").as_string();
    right_ee_frame_ = get_parameter("right_ee_frame").as_string();
    lowstate_topic_ = get_parameter("lowstate_topic").as_string();
    joint_state_topic_ = get_parameter("joint_state_topic").as_string();
    print_period_sec_ = get_parameter("print_period_sec").as_double();
    if (print_period_sec_ <= 0.0) {
      print_period_sec_ = 1.0;
    }
  }

  void loadModel()
  {
    if (urdf_path_.empty()) {
      throw std::runtime_error("urdf_path is empty. Please pass -p urdf_path:=/path/to/g1.urdf");
    }

    pinocchio::urdf::buildModel(urdf_path_, model_);
    data_ = std::make_unique<pinocchio::Data>(model_);
    q_seed_ = pinocchio::neutral(model_);

    left_frame_id_ = model_.getFrameId(left_ee_frame_);
    right_frame_id_ = model_.getFrameId(right_ee_frame_);
    if (left_frame_id_ >= model_.nframes) {
      throw std::runtime_error("left_ee_frame was not found in URDF: " + left_ee_frame_);
    }
    if (right_frame_id_ >= model_.nframes) {
      throw std::runtime_error("right_ee_frame was not found in URDF: " + right_ee_frame_);
    }
  }

  void onLowState(const unitree_hg::msg::LowState::SharedPtr msg)
  {
    lowstate_received_ = true;
    for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
      motor_q_[i] = msg->motor_state[i].q;
    }
  }

  void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    joint_state_received_ = true;
    for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      joint_state_positions_[msg->name[i]] = msg->position[i];
    }
  }

  Eigen::VectorXd currentConfiguration() const
  {
    auto q = q_seed_;

    // 先用 /joint_states 覆盖已有同名关节，便于仿真或 robot_state_publisher 调试。
    for (const auto & item : joint_state_positions_) {
      writeJointPosition(model_, q, item.first, item.second);
    }

    // 再用 Unitree LowState 覆盖 G1 本体 29 个电机，实机上以低层反馈为准。
    if (lowstate_received_) {
      for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
        writeJointPosition(model_, q, kG1JointNames[i], motor_q_[i]);
      }
    }

    return q;
  }

  void printCurrentFk()
  {
    if (!lowstate_received_ && !joint_state_received_) {
      RCLCPP_WARN(
        get_logger(),
        "Waiting for %s or %s before printing FK.",
        lowstate_topic_.c_str(), joint_state_topic_.c_str());
      return;
    }

    const auto q = currentConfiguration();
    pinocchio::forwardKinematics(model_, *data_, q);
    pinocchio::updateFramePlacements(model_, *data_);

    const auto & left_pose = data_->oMf[left_frame_id_];
    const auto & right_pose = data_->oMf[right_frame_id_];
    RCLCPP_INFO(
      get_logger(),
      "base(%s) -> %s: %s",
      base_frame_name_.c_str(), left_ee_frame_.c_str(), se3ToText(left_pose).c_str());
    RCLCPP_INFO(
      get_logger(),
      "base(%s) -> %s: %s",
      base_frame_name_.c_str(), right_ee_frame_.c_str(), se3ToText(right_pose).c_str());
  }

  std::string urdf_path_;
  std::string base_frame_name_;
  std::string left_ee_frame_;
  std::string right_ee_frame_;
  std::string lowstate_topic_;
  std::string joint_state_topic_;
  double print_period_sec_{1.0};

  bool lowstate_received_{false};
  bool joint_state_received_{false};
  std::array<double, g1_grasp_motion::kG1NumMotor> motor_q_{};
  std::map<std::string, double> joint_state_positions_;

  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  Eigen::VectorXd q_seed_;
  pinocchio::FrameIndex left_frame_id_{0};
  pinocchio::FrameIndex right_frame_id_{0};

  rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr lowstate_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr print_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ArmFkStateNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("arm_fk_state_node"), "Fatal error: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
