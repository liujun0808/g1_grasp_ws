#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/se3.hpp>

#include <g1_grasp_interfaces/srv/solve_ik.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <unitree_hg/msg/low_cmd.hpp>
#include <unitree_hg/msg/low_state.hpp>

#include "g1_grasp_motion/dynamics_feedforward.hpp"
#include "g1_grasp_motion/pinocchio_ik.hpp"
#include "g1_grasp_motion/ruckig_trajectory.hpp"
#include "g1_grasp_motion/unitree_lowcmd.hpp"
#include "motor_crc_hg.h"

namespace
{

using SolveIk = g1_grasp_interfaces::srv::SolveIk;

pinocchio::SE3 poseMsgToSe3(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaterniond q(
    pose.orientation.w,
    pose.orientation.x,
    pose.orientation.y,
    pose.orientation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }

  return pinocchio::SE3(
    q.toRotationMatrix(),
    Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z));
}

}  // namespace

class DualArmMotionNode : public rclcpp::Node
{
public:
  DualArmMotionNode()
  : Node("dual_arm_motion")
  {
    declareParameters();
    loadParameters();
    loadModel();

    ik_client_ = create_client<SolveIk>(ik_service_name_);
    lowcmd_pub_ = create_publisher<unitree_hg::msg::LowCmd>(lowcmd_topic_, 10);
    lowstate_sub_ = create_subscription<unitree_hg::msg::LowState>(
      lowstate_topic_, 10, std::bind(&DualArmMotionNode::onLowState, this, std::placeholders::_1));
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, 10,
      std::bind(&DualArmMotionNode::onJointState, this, std::placeholders::_1));
    target_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      target_pose_topic_, 10,
      std::bind(&DualArmMotionNode::onTargetPose, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(ruckig_limits_.dt);
    command_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&DualArmMotionNode::writeLowCommand, this));

    RCLCPP_INFO(
      get_logger(),
      "G1 grasp motion ready. active_arm=%s ik_backend=%s lowcmd=%s lowstate=%s "
      "dry_run=%s enable_lowcmd=%s",
      active_arm_.c_str(), ik_backend_.c_str(), lowcmd_topic_.c_str(), lowstate_topic_.c_str(),
      dry_run_ ? "true" : "false", enable_lowcmd_ ? "true" : "false");
    RCLCPP_INFO(
      get_logger(),
      "ReleaseMode/MotionSwitchClient is removed from this node. "
      "Please set the robot to debug/low-level controllable state before running.");
  }

private:
  enum class MotionPhase
  {
    WaitLowState,
    MoveToHome,
    HoldHome,
    PlanningGrasp,
    ExecuteGrasp,
    WaitBeforeGrasp,
    CloseHand,
    PlanningLiftShift,
    ExecuteLiftShift,
    PlanningPlace,
    ExecutePlace,
    OpenHand,
    ReturnHome,
    HoldGrasp
  };

  enum class TrajectoryPurpose
  {
    None,
    Home,
    Grasp,
    LiftShift,
    Place,
    ReturnHome
  };

  void declareParameters()
  {
    // Safety switch: by default this node only plans and logs.
    declare_parameter("dry_run", true);
    declare_parameter("enable_lowcmd", false);

    // active_arm supports left/right/both.
    declare_parameter("active_arm", "right");
    declare_parameter("ik_backend", "pinocchio_cpp");
    declare_parameter("ik_service_name", "/g1_grasp/solve_ik");
    declare_parameter("ik_service_wait_timeout_sec", 5.0);
    declare_parameter("urdf_path", "");
    declare_parameter("target_pose_topic", "/g1_grasp/target_pose");
    declare_parameter("joint_state_topic", "/joint_states");
    declare_parameter("lowcmd_topic", "lowcmd");
    declare_parameter("lowstate_topic", "lowstate");
    declare_parameter("left_ee_frame", "L_hand_base_link");
    declare_parameter("right_ee_frame", "R_hand_base_link");

    declare_parameter("left_arm_joints", std::vector<std::string>{
      "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
      "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
      "left_wrist_yaw_joint"});
    declare_parameter("right_arm_joints", std::vector<std::string>{
      "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
      "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
      "right_wrist_yaw_joint"});

    declare_parameter("left_arm_motor_indices", std::vector<int64_t>{15, 16, 17, 18, 19, 20, 21});
    declare_parameter("right_arm_motor_indices", std::vector<int64_t>{22, 23, 24, 25, 26, 27, 28});
    declare_parameter("left_target_offset_y", 0.08);
    declare_parameter("right_target_offset_y", -0.08);

    // Home pose specifies 7 joints per arm; non-arm motors are held separately.
    declare_parameter("left_home_positions", std::vector<double>{-0.2, 1.12, 0.0, 0.35, 0.0, 0.0, 0.0});
    declare_parameter("right_home_positions", std::vector<double>{-0.2, -1.12, 0.0, 0.35, 0.0, 0.0, 0.0});

    declare_parameter("ik_max_iterations", 80);
    declare_parameter("ik_tolerance", 1e-3);
    declare_parameter("ik_damping", 1e-4);
    declare_parameter("ik_step_size", 0.35);
    declare_parameter("control_dt", 0.002);
    declare_parameter("max_velocity", 1.0);
    declare_parameter("max_acceleration", 2.0);
    declare_parameter("max_jerk", 10.0);
    declare_parameter("arm_kp", 40.0);
    declare_parameter("arm_kd", 1.0);
    declare_parameter("non_arm_kp", 0.0);
    declare_parameter("non_arm_kd", 0.0);
    declare_parameter("non_arm_hold_zero", true);
    declare_parameter("feedforward_scale", 1.0);
    declare_parameter("mode_pr", 0);
    declare_parameter("pregrasp_height", 0.018);
    declare_parameter("pregrasp_offset_y", -0.032);
    declare_parameter("pregrasp_grasp_wait_sec", 1.0);
    declare_parameter("use_pyroki_for_grasp", false);

    // Post-grasp sequence parameters: half-grasp, lift-shift, place, open, home.
    declare_parameter("enable_hand_control", true);
    declare_parameter("hand_command_program", "ros2 run g1_grasp_motion inspire_hand_command");
    declare_parameter("hand_network_interface", "");
    declare_parameter("hand_grasp_value", 0.2);
    declare_parameter("hand_open_value", 1.0);
    declare_parameter("hand_action_wait_sec", 1.5);
    declare_parameter("lift_shift_y", -0.1);
    declare_parameter("lift_shift_z", 0.1);
    declare_parameter("lift_shift_x", -0.05);
    declare_parameter("place_z", -0.1);
  }

  void loadParameters()
  {
    dry_run_ = get_parameter("dry_run").as_bool();
    enable_lowcmd_ = get_parameter("enable_lowcmd").as_bool();
    active_arm_ = get_parameter("active_arm").as_string();
    ik_backend_ = get_parameter("ik_backend").as_string();
    ik_service_name_ = get_parameter("ik_service_name").as_string();
    ik_service_wait_timeout_sec_ = get_parameter("ik_service_wait_timeout_sec").as_double();
    urdf_path_ = get_parameter("urdf_path").as_string();
    target_pose_topic_ = get_parameter("target_pose_topic").as_string();
    joint_state_topic_ = get_parameter("joint_state_topic").as_string();
    lowcmd_topic_ = get_parameter("lowcmd_topic").as_string();
    lowstate_topic_ = get_parameter("lowstate_topic").as_string();
    left_home_positions_ = get_parameter("left_home_positions").as_double_array();
    right_home_positions_ = get_parameter("right_home_positions").as_double_array();
    arm_kp_ = get_parameter("arm_kp").as_double();
    arm_kd_ = get_parameter("arm_kd").as_double();
    non_arm_kp_ = get_parameter("non_arm_kp").as_double();
    non_arm_kd_ = get_parameter("non_arm_kd").as_double();
    non_arm_hold_zero_ = get_parameter("non_arm_hold_zero").as_bool();
    feedforward_scale_ = get_parameter("feedforward_scale").as_double();
    mode_pr_ = static_cast<uint8_t>(get_parameter("mode_pr").as_int());

    pregrasp_height_ = get_parameter("pregrasp_height").as_double();
    pregrasp_offset_y_ = get_parameter("pregrasp_offset_y").as_double();
    pregrasp_grasp_wait_sec_ = get_parameter("pregrasp_grasp_wait_sec").as_double();
    use_pyroki_for_grasp_ = get_parameter("use_pyroki_for_grasp").as_bool();
    enable_hand_control_ = get_parameter("enable_hand_control").as_bool();
    hand_command_program_ = get_parameter("hand_command_program").as_string();
    hand_network_interface_ = get_parameter("hand_network_interface").as_string();
    hand_grasp_value_ = get_parameter("hand_grasp_value").as_double();
    hand_open_value_ = get_parameter("hand_open_value").as_double();
    hand_action_wait_sec_ = get_parameter("hand_action_wait_sec").as_double();
    lift_shift_y_ = get_parameter("lift_shift_y").as_double();
    lift_shift_z_ = get_parameter("lift_shift_z").as_double();
    lift_shift_x_ = get_parameter("lift_shift_x").as_double();
    place_z_ = get_parameter("place_z").as_double();
    ik_options_.max_iterations = static_cast<int>(get_parameter("ik_max_iterations").as_int());
    ik_options_.tolerance = get_parameter("ik_tolerance").as_double();
    ik_options_.damping = get_parameter("ik_damping").as_double();
    ik_options_.step_size = get_parameter("ik_step_size").as_double();
    ruckig_limits_.dt = get_parameter("control_dt").as_double();
    ruckig_limits_.max_velocity = get_parameter("max_velocity").as_double();
    ruckig_limits_.max_acceleration = get_parameter("max_acceleration").as_double();
    ruckig_limits_.max_jerk = get_parameter("max_jerk").as_double();

    left_arm_ = g1_grasp_motion::ArmSpec{
      "left",
      get_parameter("left_ee_frame").as_string(),
      get_parameter("left_arm_joints").as_string_array(),
      get_parameter("left_arm_motor_indices").as_integer_array(),
      get_parameter("left_target_offset_y").as_double()};
    right_arm_ = g1_grasp_motion::ArmSpec{
      "right",
      get_parameter("right_ee_frame").as_string(),
      get_parameter("right_arm_joints").as_string_array(),
      get_parameter("right_arm_motor_indices").as_integer_array(),
      get_parameter("right_target_offset_y").as_double()};

    resizeHomeVector(left_home_positions_, left_arm_.joints.size(), "left_home_positions");
    resizeHomeVector(right_home_positions_, right_arm_.joints.size(), "right_home_positions");

    if (!isValidActiveArm(active_arm_)) {
      RCLCPP_WARN(get_logger(), "Invalid active_arm '%s'; fallback to right.", active_arm_.c_str());
      active_arm_ = "right";
    }
  }

  void loadModel()
  {
    // Pinocchio is used for C++ IK fallback and RNEA feedforward torque.
    if (urdf_path_.empty()) {
      RCLCPP_WARN(get_logger(), "urdf_path is empty. Pinocchio fallback and RNEA are inactive.");
      return;
    }

    try {
      pinocchio::urdf::buildModel(urdf_path_, model_);
      data_ = std::make_unique<pinocchio::Data>(model_);
      q_seed_ = pinocchio::neutral(model_);
      model_loaded_ = true;
      RCLCPP_INFO(get_logger(), "Loaded G1 URDF: %s", urdf_path_.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Failed to load URDF with Pinocchio: %s", e.what());
    }
  }

  void onLowState(const unitree_hg::msg::LowState::SharedPtr msg)
  {
    mode_machine_ = msg->mode_machine;
    for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
      motor_q_[i] = msg->motor_state[i].q;
      motor_dq_[i] = msg->motor_state[i].dq;
    }

    if (!lowstate_received_) {
      non_arm_hold_motor_q_ = motor_q_;
      if (non_arm_hold_zero_) {
        for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
          if (!g1_grasp_motion::isArmMotorIndex(i)) {
            non_arm_hold_motor_q_[i] = 0.0;
          }
        }
      }
      RCLCPP_INFO(
        get_logger(),
        "Initialized non-arm hold targets. strategy=%s",
        non_arm_hold_zero_ ? "official_zero" : "first_lowstate_snapshot");
    }
    lowstate_received_ = true;
  }

  void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // /joint_states is only a fallback cache; lowstate is preferred for arm motors.
    for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      current_joint_positions_[msg->name[i]] = msg->position[i];
    }
  }

  void onTargetPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!readyForPlanning()) {
      return;
    }
    if (phase_ != MotionPhase::HoldHome && phase_ != MotionPhase::HoldGrasp) {
      RCLCPP_WARN(
        get_logger(),
        "Target pose is ignored because motion node is busy. phase=%s",
        phaseName(phase_).c_str());
      return;
    }

    phase_ = MotionPhase::PlanningGrasp;
    RCLCPP_INFO(
      get_logger(),
      "Received target pose: frame=%s pos=(%.4f, %.4f, %.4f) quat=(%.4f, %.4f, %.4f, %.4f)",
      msg->header.frame_id.c_str(),
      msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
      msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y,
      msg->pose.orientation.z);

    auto pregrasp_target = *msg;
    pregrasp_target.pose.position.y += pregrasp_offset_y_;
    pregrasp_target.pose.position.z += pregrasp_height_;
    grasp_pose_ = pregrasp_target;

    planCartesianTarget(pregrasp_target, TrajectoryPurpose::Grasp);
  }

  bool readyForPlanning()
  {
    if (!model_loaded_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Skipping target because Pinocchio model is not loaded.");
      return false;
    }
    if (!lowstate_received_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Skipping target until first Unitree lowstate is received.");
      return false;
    }
    return true;
  }

  void requestPyrokiIk(const geometry_msgs::msg::PoseStamped & target, const Eigen::VectorXd & q0)
  {
    const auto wait_timeout =
      std::chrono::duration<double>(std::max(0.0, ik_service_wait_timeout_sec_));
    if (!ik_client_->wait_for_service(
        std::chrono::duration_cast<std::chrono::nanoseconds>(wait_timeout)))
    {
      RCLCPP_WARN(get_logger(), "PyRoki IK service is unavailable; fallback to Pinocchio C++ IK.");
      planWithPinocchio(target.pose, q0);
      return;
    }

    auto request = std::make_shared<SolveIk::Request>();
    request->active_arm = active_arm_;
    request->target_pose = target;
    request->seed_joint_names = selectedJointNames();
    request->seed_positions = positionsForSelectedJoints(q0);

    ik_client_->async_send_request(
      request,
      [this, target, q0](rclcpp::Client<SolveIk>::SharedFuture future) {
        const auto response = future.get();
        if (!response->success) {
          RCLCPP_WARN(
            get_logger(),
            "PyRoki IK failed: %s. Fallback to Pinocchio C++ IK.",
            response->message.c_str());
          planWithPinocchio(target.pose, q0);
          return;
        }
        RCLCPP_INFO(
          get_logger(),
          "PyRoki IK accepted: active_arm=%s position_error=%.4f m orientation_error=%.4f rad message='%s'",
          active_arm_.c_str(), response->position_error, response->orientation_error,
          response->message.c_str());
        acceptIkSolution(response->joint_names, response->motor_indices, response->q_solution, q0);
      });
  }

  void planWithPinocchio(const geometry_msgs::msg::Pose & target_pose, const Eigen::VectorXd & q0)
  {
    if (active_arm_ == "left") {
      const auto target = poseMsgToSe3(target_pose);
      const auto result = solveArmTarget(left_arm_, target, q0);
      if (!result.success) {
        RCLCPP_WARN(get_logger(), "Left arm IK failed.");
        phase_ = failurePhaseForPurpose(next_ik_purpose_);
        return;
      }
      RCLCPP_INFO(get_logger(), "Pinocchio C++ IK accepted: active_arm=left.");
      acceptIkSolution(left_arm_.joints, left_arm_.motor_indices, result.positions, q0);
      return;
    }

    if (active_arm_ == "right") {
      const auto target = poseMsgToSe3(target_pose);
      const auto result = solveArmTarget(right_arm_, target, q0);
      if (!result.success) {
        RCLCPP_WARN(get_logger(), "Right arm IK failed.");
        phase_ = failurePhaseForPurpose(next_ik_purpose_);
        return;
      }
      RCLCPP_INFO(get_logger(), "Pinocchio C++ IK accepted: active_arm=right.");
      acceptIkSolution(right_arm_.joints, right_arm_.motor_indices, result.positions, q0);
      return;
    }

    auto left_target = poseMsgToSe3(target_pose);
    auto right_target = poseMsgToSe3(target_pose);
    left_target.translation().y() += left_arm_.target_offset_y;
    right_target.translation().y() += right_arm_.target_offset_y;
    const auto left_result = solveArmTarget(left_arm_, left_target, q0);
    const auto right_result = solveArmTarget(right_arm_, right_target, q0);
    if (!left_result.success || !right_result.success) {
      RCLCPP_WARN(get_logger(), "Dual-arm IK failed.");
      phase_ = failurePhaseForPurpose(next_ik_purpose_);
      return;
    }
    RCLCPP_INFO(get_logger(), "Pinocchio C++ IK accepted: active_arm=both.");
    acceptIkSolution(
      g1_grasp_motion::combineJointNames(left_arm_, right_arm_),
      g1_grasp_motion::combineMotorIndices(left_arm_, right_arm_),
      g1_grasp_motion::mergeArmPositions(left_result.positions, right_result.positions),
      q0);
  }

  void planCartesianTarget(
    const geometry_msgs::msg::PoseStamped & target,
    TrajectoryPurpose purpose)
  {
    next_ik_purpose_ = purpose;
    phase_ = planningPhaseForPurpose(purpose);

    const auto q0 = currentConfigurationFromState();
    // PyRoki collision-aware IK is optional for the first grasp/pregrasp target.
    // The later lift-shift/place motions are small local moves, so Pinocchio IK keeps
    // the sequence responsive instead of waiting for another PyRoki optimization.
    if (purpose == TrajectoryPurpose::Grasp && use_pyroki_for_grasp_ && ik_backend_ == "pyroki") {
      requestPyrokiIk(target, q0);
      return;
    }

    if (ik_backend_ == "pyroki") {
      RCLCPP_INFO(
        get_logger(),
        "Use Pinocchio C++ IK for %s motion.",
        purposeName(purpose).c_str());
    }
    planWithPinocchio(target.pose, q0);
  }

  g1_grasp_motion::IkResult solveArmTarget(
    const g1_grasp_motion::ArmSpec & arm,
    const pinocchio::SE3 & target,
    const Eigen::VectorXd & seed)
  {
    return g1_grasp_motion::solveArmIk(model_, *data_, arm, target, seed, ik_options_);
  }

  void acceptIkSolution(
    const std::vector<std::string> & joint_names,
    const std::vector<int64_t> & motor_indices,
    const std::vector<double> & q_solution,
    const Eigen::VectorXd & q0)
  {
    if (joint_names.size() != motor_indices.size() || joint_names.size() != q_solution.size()) {
      RCLCPP_ERROR(get_logger(), "IK response dimensions are inconsistent.");
      phase_ = MotionPhase::HoldHome;
      return;
    }

    const auto current = positionsForJointList(joint_names, q0);
    const auto purpose = next_ik_purpose_;
    if (!startTrajectory(joint_names, motor_indices, current, q_solution, purpose))
    {
      phase_ = MotionPhase::HoldHome;
      return;
    }

    phase_ = executePhaseForPurpose(purpose);
    RCLCPP_INFO(
      get_logger(),
      "Generated %zu %s samples for active_arm=%s.",
      planned_samples_.size(), purposeName(purpose).c_str(), active_arm_.c_str());
  }

  bool startTrajectory(
    const std::vector<std::string> & joint_names,
    const std::vector<int64_t> & motor_indices,
    const std::vector<double> & start,
    const std::vector<double> & target,
    TrajectoryPurpose purpose)
  {
    if (joint_names.size() != motor_indices.size() || joint_names.size() != start.size() ||
      start.size() != target.size())
    {
      RCLCPP_ERROR(get_logger(), "Trajectory dimensions are inconsistent.");
      return false;
    }

    std::vector<g1_grasp_motion::TrajectorySample> samples;
    const bool ok = g1_grasp_motion::appendRuckigSegment(start, target, ruckig_limits_, samples);
    if (samples.empty()) {
      RCLCPP_ERROR(get_logger(), "Ruckig generated an empty trajectory.");
      return false;
    }

    planned_joint_names_ = joint_names;
    planned_motor_indices_ = motor_indices;
    planned_samples_ = std::move(samples);
    sample_index_ = 0;
    trajectory_purpose_ = purpose;
    for (const auto motor_index64 : planned_motor_indices_) {
      const int motor_index = static_cast<int>(motor_index64);
      if (isValidMotorIndex(motor_index)) {
        hold_motor_tau_[motor_index] = 0.0;
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "Ruckig trajectory ready: samples=%zu purpose=%s ruckig_ok=%s.",
      planned_samples_.size(), purposeName(purpose).c_str(), ok ? "true" : "false");
    return true;
  }

  void maybeStartHomeTrajectory()
  {
    if (phase_ != MotionPhase::WaitLowState || !lowstate_received_) {
      return;
    }

    commanded_motor_q_ = non_arm_hold_motor_q_;
    home_motor_q_ = non_arm_hold_motor_q_;
    for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
      if (g1_grasp_motion::isArmMotorIndex(i)) {
        commanded_motor_q_[i] = motor_q_[i];
        home_motor_q_[i] = motor_q_[i];
      }
    }
    applyHomeArmTargets(home_motor_q_);

    const auto joint_names = g1_grasp_motion::combineJointNames(left_arm_, right_arm_);
    const auto motor_indices = g1_grasp_motion::combineMotorIndices(left_arm_, right_arm_);
    const auto start = motorPositions(motor_indices, motor_q_);
    const auto target = motorPositions(motor_indices, home_motor_q_);

    if (dry_run_ || !enable_lowcmd_) {
      commanded_motor_q_ = home_motor_q_;
      phase_ = MotionPhase::HoldHome;
      RCLCPP_INFO(
        get_logger(),
        "Dry-run or LowCmd disabled. Home command target is prepared without publishing motor commands.");
      return;
    }

    if (startTrajectory(joint_names, motor_indices, start, target, TrajectoryPurpose::Home)) {
      phase_ = MotionPhase::MoveToHome;
      RCLCPP_INFO(
        get_logger(),
        "Moving to configured home pose with %zu arm joints.",
        motor_indices.size());
      return;
    }

    phase_ = MotionPhase::HoldHome;
    commanded_motor_q_ = home_motor_q_;
  }

  void applyHomeArmTargets(std::array<double, g1_grasp_motion::kG1NumMotor> & target) const
  {
    for (std::size_t i = 0; i < left_arm_.motor_indices.size() && i < left_home_positions_.size(); ++i) {
      const int motor_index = static_cast<int>(left_arm_.motor_indices[i]);
      if (isValidMotorIndex(motor_index)) {
        target[motor_index] = left_home_positions_[i];
      }
    }

    for (std::size_t i = 0; i < right_arm_.motor_indices.size() && i < right_home_positions_.size(); ++i) {
      const int motor_index = static_cast<int>(right_arm_.motor_indices[i]);
      if (isValidMotorIndex(motor_index)) {
        target[motor_index] = right_home_positions_[i];
      }
    }
  }

  std::vector<double> motorPositions(
    const std::vector<int64_t> & motor_indices,
    const std::array<double, g1_grasp_motion::kG1NumMotor> & source) const
  {
    std::vector<double> positions;
    positions.reserve(motor_indices.size());
    for (const auto motor_index64 : motor_indices) {
      const int motor_index = static_cast<int>(motor_index64);
      positions.push_back(isValidMotorIndex(motor_index) ? source[motor_index] : 0.0);
    }
    return positions;
  }

  Eigen::VectorXd currentConfigurationFromState() const
  {
    // Start from Pinocchio neutral q and overwrite the 14 arm joints from lowstate.
    auto q = q_seed_;
    const auto joint_names = g1_grasp_motion::combineJointNames(left_arm_, right_arm_);
    const auto motor_indices = g1_grasp_motion::combineMotorIndices(left_arm_, right_arm_);

    for (std::size_t i = 0; i < joint_names.size() && i < motor_indices.size(); ++i) {
      const auto joint_id = model_.getJointId(joint_names[i]);
      if (joint_id >= model_.njoints) {
        continue;
      }

      const auto q_index = model_.joints[joint_id].idx_q();
      if (q_index < 0 || q_index >= q.size()) {
        continue;
      }

      const int motor_index = static_cast<int>(motor_indices[i]);
      if (isValidMotorIndex(motor_index)) {
        q[q_index] = motor_q_[motor_index];
      } else {
        const auto found = current_joint_positions_.find(joint_names[i]);
        if (found != current_joint_positions_.end()) {
          q[q_index] = found->second;
        }
      }
    }
    return q;
  }

  std::vector<std::string> selectedJointNames() const
  {
    if (active_arm_ == "left") {
      return left_arm_.joints;
    }
    if (active_arm_ == "right") {
      return right_arm_.joints;
    }
    return g1_grasp_motion::combineJointNames(left_arm_, right_arm_);
  }

  std::vector<double> positionsForSelectedJoints(const Eigen::VectorXd & q) const
  {
    return positionsForJointList(selectedJointNames(), q);
  }

  std::vector<double> positionsForJointList(
    const std::vector<std::string> & joint_names,
    const Eigen::VectorXd & q) const
  {
    return g1_grasp_motion::positionsForJoints(model_, joint_names, q);
  }

  static bool isValidActiveArm(const std::string & value)
  {
    return value == "left" || value == "right" || value == "both";
  }

  void resizeHomeVector(std::vector<double> & values, std::size_t expected_size, const char * name)
  {
    if (values.size() == expected_size) {
      return;
    }
    RCLCPP_WARN(
      get_logger(),
      "%s size is %zu, expected %zu. Missing values are filled with 0.0; extra values are ignored.",
      name, values.size(), expected_size);
    values.resize(expected_size, 0.0);
  }

  static bool isValidMotorIndex(int motor_index)
  {
    return motor_index >= 0 && motor_index < g1_grasp_motion::kG1NumMotor;
  }

  void writeLowCommand()
  {
    maybeStartHomeTrajectory();
    maybeAdvanceTimedPhase();

    if (!enable_lowcmd_ || dry_run_ || !lowstate_received_) {
      return;
    }

    auto cmd = unitree_hg::msg::LowCmd();
    cmd.mode_pr = mode_pr_;
    cmd.mode_machine = mode_machine_;

    fillHoldMotors(cmd);

    if (hasActiveTrajectory()) {
      const auto & sample = planned_samples_[std::min(sample_index_, planned_samples_.size() - 1)];
      writeSampleToCommand(cmd, sample);
      updateCommandedArmPositions(sample);
      advanceTrajectory();
    }

    get_crc(cmd);
    lowcmd_pub_->publish(cmd);
  }

  bool hasActiveTrajectory() const
  {
    return !planned_samples_.empty() &&
           sample_index_ < planned_samples_.size() &&
           (phase_ == MotionPhase::MoveToHome ||
            phase_ == MotionPhase::ExecuteGrasp ||
            phase_ == MotionPhase::ExecuteLiftShift ||
            phase_ == MotionPhase::ExecutePlace ||
            phase_ == MotionPhase::ReturnHome);
  }

  void advanceTrajectory()
  {
    if (sample_index_ + 1 < planned_samples_.size()) {
      ++sample_index_;
      return;
    }

    updateHoldTorqueFromFinalSample();
    const auto finished_purpose = trajectory_purpose_;

    planned_samples_.clear();
    planned_joint_names_.clear();
    planned_motor_indices_.clear();
    sample_index_ = 0;
    trajectory_purpose_ = TrajectoryPurpose::None;

    if (finished_purpose == TrajectoryPurpose::Home) {
      phase_ = MotionPhase::HoldHome;
      commanded_motor_q_ = home_motor_q_;
      RCLCPP_INFO(get_logger(), "Home pose reached. Holding and waiting for target pose.");
    } else if (finished_purpose == TrajectoryPurpose::Grasp) {
      startWaitBeforeGrasp();
    } else if (finished_purpose == TrajectoryPurpose::LiftShift) {
      planPlaceMotion();
    } else if (finished_purpose == TrajectoryPurpose::Place) {
      startHandTimedPhase(MotionPhase::OpenHand, hand_open_value_, "open");
    } else if (finished_purpose == TrajectoryPurpose::ReturnHome) {
      phase_ = MotionPhase::HoldHome;
      commanded_motor_q_ = home_motor_q_;
      RCLCPP_INFO(get_logger(), "Returned to home pose. Holding and waiting for next target.");
    }
  }

  void maybeAdvanceTimedPhase()
  {
    if (phase_ != MotionPhase::WaitBeforeGrasp &&
      phase_ != MotionPhase::CloseHand &&
      phase_ != MotionPhase::OpenHand)
    {
      return;
    }
    if (std::chrono::steady_clock::now() < timed_phase_deadline_) {
      return;
    }

    if (phase_ == MotionPhase::WaitBeforeGrasp) {
      startHandTimedPhase(MotionPhase::CloseHand, hand_grasp_value_, "half-grasp");
    } else if (phase_ == MotionPhase::CloseHand) {
      planLiftShiftMotion();
    } else if (phase_ == MotionPhase::OpenHand) {
      startReturnHomeTrajectory();
    }
  }

  void startWaitBeforeGrasp()
  {
    phase_ = MotionPhase::WaitBeforeGrasp;
    timed_phase_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(std::max(0.0, pregrasp_grasp_wait_sec_)));
    RCLCPP_INFO(
      get_logger(),
      "Pregrasp pose reached. Waiting %.2f s before half-grasp.",
      pregrasp_grasp_wait_sec_);
  }

  void startHandTimedPhase(MotionPhase phase, double value, const char * label)
  {
    phase_ = phase;
    commandHand(value, label);
    timed_phase_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(std::max(0.0, hand_action_wait_sec_)));
    RCLCPP_INFO(
      get_logger(),
      "Hand %s command sent. Waiting %.2f s before next motion.",
      label, hand_action_wait_sec_);
  }

  void commandHand(double value, const char * label)
  {
    if (!enable_hand_control_) {
      RCLCPP_INFO(get_logger(), "Skip hand %s because hand control is disabled.", label);
      return;
    }
    if (hand_command_program_.empty()) {
      RCLCPP_WARN(get_logger(), "Skip hand %s because hand_command_program is empty.", label);
      return;
    }

    std::ostringstream command;
    command << hand_command_program_
            << " --active-arm " << active_arm_
            << " --value " << std::clamp(value, 0.0, 1.0)
            << " --repeat 5 --period-sec 0.05";
    if (!hand_network_interface_.empty()) {
      command << " --network " << hand_network_interface_;
    }

    const auto command_string = command.str();
    RCLCPP_INFO(get_logger(), "Run hand command: %s", command_string.c_str());
    std::thread([command_string]() {
      std::system(command_string.c_str());
    }).detach();
  }

  void planLiftShiftMotion()
  {
    lift_shift_pose_ = grasp_pose_;
    lift_shift_pose_.pose.position.x += lift_shift_x_;
    lift_shift_pose_.pose.position.y += lift_shift_y_;
    lift_shift_pose_.pose.position.z += lift_shift_z_;
    RCLCPP_INFO(
      get_logger(),
      "Planning lift-shift motion: dx=%.3f dy=%.3f dz=%.3f.",lift_shift_x_,
      lift_shift_y_, lift_shift_z_);
    planCartesianTarget(lift_shift_pose_, TrajectoryPurpose::LiftShift);
  }

  void planPlaceMotion()
  {
    place_pose_ = lift_shift_pose_;
    place_pose_.pose.position.z += place_z_;
    RCLCPP_INFO(get_logger(), "Planning place motion: dz=%.3f.", place_z_);
    planCartesianTarget(place_pose_, TrajectoryPurpose::Place);
  }

  void startReturnHomeTrajectory()
  {
    const auto joint_names = g1_grasp_motion::combineJointNames(left_arm_, right_arm_);
    const auto motor_indices = g1_grasp_motion::combineMotorIndices(left_arm_, right_arm_);
    const auto start = motorPositions(motor_indices, motor_q_);
    const auto target = motorPositions(motor_indices, home_motor_q_);

    if (!startTrajectory(joint_names, motor_indices, start, target, TrajectoryPurpose::ReturnHome)) {
      phase_ = MotionPhase::HoldGrasp;
      return;
    }

    phase_ = MotionPhase::ReturnHome;
    RCLCPP_INFO(get_logger(), "Returning to home pose.");
  }

  void updateHoldTorqueFromFinalSample()
  {
    if (planned_samples_.empty() || planned_joint_names_.empty() || planned_motor_indices_.empty()) {
      return;
    }

    auto hold_sample = planned_samples_.back();
    std::fill(hold_sample.dq.begin(), hold_sample.dq.end(), 0.0);
    std::fill(hold_sample.ddq.begin(), hold_sample.ddq.end(), 0.0);

    const auto tau_ff = g1_grasp_motion::computeArmFeedforwardTorque(
      model_, *data_, planned_joint_names_, hold_sample, currentConfigurationFromState());

    for (std::size_t i = 0; i < planned_motor_indices_.size() && i < tau_ff.size(); ++i) {
      const int motor_index = static_cast<int>(planned_motor_indices_[i]);
      if (g1_grasp_motion::isArmMotorIndex(motor_index)) {
        hold_motor_tau_[motor_index] = tau_ff[i] * feedforward_scale_;
      }
    }
  }

  void fillHoldMotors(unitree_hg::msg::LowCmd & cmd) const
  {
    // Match the official low-level example: write all 29 motors with mode=1.
    // Non-arm motors hold their configured target; arm motors hold the last command target.
    const auto & motor_types = g1_grasp_motion::g1MotorTypes();
    for (int i = 0; i < g1_grasp_motion::kG1NumMotor; ++i) {
      cmd.motor_cmd[i].mode = 1;
      cmd.motor_cmd[i].q =
        g1_grasp_motion::isArmMotorIndex(i) ? commanded_motor_q_[i] : non_arm_hold_motor_q_[i];
      cmd.motor_cmd[i].dq = 0.0;
      cmd.motor_cmd[i].tau = g1_grasp_motion::isArmMotorIndex(i) ? hold_motor_tau_[i] : 0.0;
      cmd.motor_cmd[i].kp =
        non_arm_kp_ > 0.0 ? non_arm_kp_ : g1_grasp_motion::defaultKp(motor_types[i]);
      cmd.motor_cmd[i].kd =
        non_arm_kd_ > 0.0 ? non_arm_kd_ : g1_grasp_motion::defaultKd(motor_types[i]);
    }
  }

  void writeSampleToCommand(
    unitree_hg::msg::LowCmd & cmd,
    const g1_grasp_motion::TrajectorySample & sample)
  {
    const auto tau_ff = g1_grasp_motion::computeArmFeedforwardTorque(
      model_, *data_, planned_joint_names_, sample, currentConfigurationFromState());

    for (std::size_t i = 0; i < planned_motor_indices_.size() && i < sample.q.size(); ++i) {
      const int motor_index = static_cast<int>(planned_motor_indices_[i]);
      if (!g1_grasp_motion::isArmMotorIndex(motor_index)) {
        continue;
      }

      cmd.motor_cmd[motor_index].mode = 1;
      cmd.motor_cmd[motor_index].q = sample.q[i];
      cmd.motor_cmd[motor_index].dq = sample.dq[i];
      cmd.motor_cmd[motor_index].kp = arm_kp_;
      cmd.motor_cmd[motor_index].kd = arm_kd_;
      cmd.motor_cmd[motor_index].tau = tau_ff[i] * feedforward_scale_;
      hold_motor_tau_[motor_index] = cmd.motor_cmd[motor_index].tau;
    }
  }

  void updateCommandedArmPositions(const g1_grasp_motion::TrajectorySample & sample)
  {
    for (std::size_t i = 0; i < planned_motor_indices_.size() && i < sample.q.size(); ++i) {
      const int motor_index = static_cast<int>(planned_motor_indices_[i]);
      if (g1_grasp_motion::isArmMotorIndex(motor_index)) {
        commanded_motor_q_[motor_index] = sample.q[i];
      }
    }
  }

  static std::string phaseName(MotionPhase phase)
  {
    switch (phase) {
      case MotionPhase::WaitLowState:
        return "WaitLowState";
      case MotionPhase::MoveToHome:
        return "MoveToHome";
      case MotionPhase::HoldHome:
        return "HoldHome";
      case MotionPhase::PlanningGrasp:
        return "PlanningGrasp";
      case MotionPhase::ExecuteGrasp:
        return "ExecuteGrasp";
      case MotionPhase::WaitBeforeGrasp:
        return "WaitBeforeGrasp";
      case MotionPhase::CloseHand:
        return "CloseHand";
      case MotionPhase::PlanningLiftShift:
        return "PlanningLiftShift";
      case MotionPhase::ExecuteLiftShift:
        return "ExecuteLiftShift";
      case MotionPhase::PlanningPlace:
        return "PlanningPlace";
      case MotionPhase::ExecutePlace:
        return "ExecutePlace";
      case MotionPhase::OpenHand:
        return "OpenHand";
      case MotionPhase::ReturnHome:
        return "ReturnHome";
      case MotionPhase::HoldGrasp:
        return "HoldGrasp";
    }
    return "Unknown";
  }

  static MotionPhase planningPhaseForPurpose(TrajectoryPurpose purpose)
  {
    switch (purpose) {
      case TrajectoryPurpose::Grasp:
        return MotionPhase::PlanningGrasp;
      case TrajectoryPurpose::LiftShift:
        return MotionPhase::PlanningLiftShift;
      case TrajectoryPurpose::Place:
        return MotionPhase::PlanningPlace;
      default:
        return MotionPhase::PlanningGrasp;
    }
  }

  static MotionPhase executePhaseForPurpose(TrajectoryPurpose purpose)
  {
    switch (purpose) {
      case TrajectoryPurpose::Home:
        return MotionPhase::MoveToHome;
      case TrajectoryPurpose::Grasp:
        return MotionPhase::ExecuteGrasp;
      case TrajectoryPurpose::LiftShift:
        return MotionPhase::ExecuteLiftShift;
      case TrajectoryPurpose::Place:
        return MotionPhase::ExecutePlace;
      case TrajectoryPurpose::ReturnHome:
        return MotionPhase::ReturnHome;
      case TrajectoryPurpose::None:
        return MotionPhase::HoldHome;
    }
    return MotionPhase::HoldHome;
  }

  static MotionPhase failurePhaseForPurpose(TrajectoryPurpose purpose)
  {
    return purpose == TrajectoryPurpose::Grasp ? MotionPhase::HoldHome : MotionPhase::HoldGrasp;
  }

  static std::string purposeName(TrajectoryPurpose purpose)
  {
    switch (purpose) {
      case TrajectoryPurpose::None:
        return "none";
      case TrajectoryPurpose::Home:
        return "home";
      case TrajectoryPurpose::Grasp:
        return "grasp";
      case TrajectoryPurpose::LiftShift:
        return "lift_shift";
      case TrajectoryPurpose::Place:
        return "place";
      case TrajectoryPurpose::ReturnHome:
        return "return_home";
    }
    return "unknown";
  }

  bool dry_run_{true};
  bool enable_lowcmd_{false};
  bool model_loaded_{false};
  bool lowstate_received_{false};
  uint8_t mode_pr_{0};
  uint8_t mode_machine_{0};
  std::string active_arm_{"right"};
  std::string ik_backend_{"pinocchio_cpp"};
  std::string ik_service_name_{"/g1_grasp/solve_ik"};
  double ik_service_wait_timeout_sec_{5.0};
  std::string urdf_path_;
  std::string target_pose_topic_;
  std::string joint_state_topic_;
  std::string lowcmd_topic_;
  std::string lowstate_topic_;
  g1_grasp_motion::ArmSpec left_arm_;
  g1_grasp_motion::ArmSpec right_arm_;
  g1_grasp_motion::IkOptions ik_options_;
  g1_grasp_motion::RuckigLimits ruckig_limits_;
  std::vector<double> left_home_positions_{-0.2, 1.12, 0.0, 0.35, 0.0, 0.0, 0.0};
  std::vector<double> right_home_positions_{-0.2, -1.12, 0.0, 0.35, 0.0, 0.0, 0.0};
  double arm_kp_{40.0};
  double arm_kd_{1.0};
  double non_arm_kp_{0.0};
  double non_arm_kd_{0.0};
  bool non_arm_hold_zero_{true};
  double feedforward_scale_{1.0};
  double pregrasp_height_{0.03};
  double pregrasp_offset_y_{-0.03};
  double pregrasp_grasp_wait_sec_{1.0};
  bool use_pyroki_for_grasp_{false};
  bool enable_hand_control_{true};
  std::string hand_command_program_{"ros2 run g1_grasp_motion inspire_hand_command"};
  std::string hand_network_interface_;
  double hand_grasp_value_{0.8};
  double hand_open_value_{1.0};
  double hand_action_wait_sec_{2.0};
  double lift_shift_y_{-0.1};
  double lift_shift_z_{0.1};
  double lift_shift_x_{-0.05};
  double place_z_{-0.1};
  std::array<double, g1_grasp_motion::kG1NumMotor> motor_q_{};
  std::array<double, g1_grasp_motion::kG1NumMotor> motor_dq_{};
  std::array<double, g1_grasp_motion::kG1NumMotor> commanded_motor_q_{};
  std::array<double, g1_grasp_motion::kG1NumMotor> home_motor_q_{};
  std::array<double, g1_grasp_motion::kG1NumMotor> non_arm_hold_motor_q_{};
  std::array<double, g1_grasp_motion::kG1NumMotor> hold_motor_tau_{};
  std::vector<std::string> planned_joint_names_;
  std::vector<int64_t> planned_motor_indices_;
  std::vector<g1_grasp_motion::TrajectorySample> planned_samples_;
  std::size_t sample_index_{0};
  MotionPhase phase_{MotionPhase::WaitLowState};
  TrajectoryPurpose trajectory_purpose_{TrajectoryPurpose::None};
  TrajectoryPurpose next_ik_purpose_{TrajectoryPurpose::Grasp};
  std::chrono::steady_clock::time_point timed_phase_deadline_{};
  geometry_msgs::msg::PoseStamped grasp_pose_;
  geometry_msgs::msg::PoseStamped lift_shift_pose_;
  geometry_msgs::msg::PoseStamped place_pose_;

  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  Eigen::VectorXd q_seed_;
  std::map<std::string, double> current_joint_positions_;

  rclcpp::Client<SolveIk>::SharedPtr ik_client_;
  rclcpp::Publisher<unitree_hg::msg::LowCmd>::SharedPtr lowcmd_pub_;
  rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr lowstate_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
  rclcpp::TimerBase::SharedPtr command_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DualArmMotionNode>());
  rclcpp::shutdown();
  return 0;
}
