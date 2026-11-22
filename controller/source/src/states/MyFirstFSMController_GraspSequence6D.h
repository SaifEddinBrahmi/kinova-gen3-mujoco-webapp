#pragma once

#include <mc_control/fsm/State.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <SpaceVecAlg/SpaceVecAlg>
#include <geometry_msgs/msg/inertia_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

namespace mc_tasks
{
struct EndEffectorTask;
struct PostureTask;
}

struct MyFirstFSMController_GraspSequence6D : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  enum class Phase
  {
    WAIT_GOAL,
    MOVE_PREGRASP_POSE,
    HOLD_PREGRASP,
    OPEN,
    APPROACH_POSE,
    WAIT_CLOSE_APPROVAL,
    CLOSE,
    LIFT_POSE,
    POST_LIFT_SETTLE,
    HOLD,
    ERROR
  };

  struct TargetPose
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    std::string frame_id;
  };

  using Clock = std::chrono::steady_clock;

  void publishReached(bool reached);
  void publishDone(bool done);
  void publishStatus(const std::string & status);
  void setPhase(Phase phase, const std::string & status);
  void resetSequence(const std::string & reason);
  bool inputsReady() const;
  bool pregraspReady() const;
  bool finalGraspReady() const;
  bool poseMsgToTarget(const geometry_msgs::msg::PoseStamped & msg,
                       TargetPose & target,
                       TargetPose * tcp_pose = nullptr);
  TargetPose applyGraspToEe(const TargetPose & grasp_pose) const;
  Eigen::Quaterniond rpyToQuaternion(const Eigen::Vector3d & rpy) const;
  void applyGripperCommand(double command, const std::string & reason);
  bool stepTowardPose(const TargetPose & target, double max_position_step);
  bool poseReached(mc_control::fsm::Controller & ctl, const TargetPose & target) const;
  void holdCurrentPose(mc_control::fsm::Controller & ctl);
  bool motionAllowed() const;
  std::string motionAllowedReason() const;
  static std::uint64_t stampNanoseconds(const builtin_interfaces::msg::Time & stamp);
  bool payloadMatchesGrasp(std::string & reason) const;
  bool preparePayloadForAdmittance(mc_control::fsm::Controller & ctl,
                                   std::string & reason);
  double maximumArmJointSpeed(const mc_control::fsm::Controller & ctl) const;
  void resetPostLiftStability(const mc_control::fsm::Controller & ctl,
                              const std::string & reason);
  bool updatePostLiftStability(const mc_control::fsm::Controller & ctl);
  double phaseElapsed() const;
  const char * phaseName(Phase phase) const;

  std::string body_name_ = "bracelet_link";
  std::string pregrasp_pose_topic_ = "/grasp_sequence/pregrasp_pose";
  std::string grasp_pose_topic_ = "/grasp_sequence/grasp_pose";
  std::string payload_topic_ = "/grasp_sequence/payload";
  std::string open_topic_ = "/grasp_sequence/open";
  std::string close_command_topic_ = "/grasp_sequence/close_command";
  std::string start_topic_ = "/grasp_sequence/start";
  std::string close_topic_ = "/grasp_sequence/close";
  std::string reset_topic_ = "/grasp_sequence/reset";
  std::string co_manipulation_start_topic_ = "/co_manipulation/start";
  std::string go_home_topic_ = "/go_home";
  std::string reached_topic_ = "/cartesian_reached";
  std::string done_topic_ = "/grasp_sequence/done";
  std::string status_topic_ = "/grasp_sequence/status";
  std::string motion_allowed_topic_ = "/grasp_safety/motion_allowed";
  std::string payload_force_sensor_name_ = "EEForceSensor";
  std::string left_knuckle_joint_ = "robotiq_85_left_knuckle_joint";
  std::string right_knuckle_joint_ = "robotiq_85_right_knuckle_joint";

  double ee_stiffness_ = 5.0;
  double ee_weight_ = 100.0;
  double posture_stiffness_ = 5.0;
  double posture_weight_ = 100.0;
  double gripper_max_close_rad_ = 0.8;
  double pregrasp_step_m_ = 0.0001;
  double approach_step_m_ = 0.00005;
  double lift_step_m_ = 0.00008;
  double max_orientation_step_rad_ = 0.002;
  double position_threshold_m_ = 0.01;
  double orientation_threshold_rad_ = 0.08;
  double open_hold_s_ = 0.5;
  double pregrasp_hold_s_ = 0.5;
  double grasp_settle_s_ = 1.0;
  double close_hold_s_ = 3.0;
  double phase_timeout_s_ = 60.0;
  double motion_allowed_timeout_s_ = 0.5;
  double post_lift_stable_hold_s_ = 0.75;
  double post_lift_max_joint_speed_rad_s_ = 0.02;
  double post_lift_max_translation_variation_m_ = 0.001;
  double post_lift_max_orientation_variation_rad_ = 0.01;
  double close_command_ = 1.0;
  Eigen::Vector3d lift_vector_ = Eigen::Vector3d(0.0, 0.0, 0.10);
  Eigen::Vector3d grasp_to_ee_xyz_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d grasp_to_ee_rpy_ = Eigen::Vector3d::Zero();

  std::shared_ptr<mc_tasks::EndEffectorTask> ee_task_;
  std::shared_ptr<mc_tasks::PostureTask> posture_task_;

  TargetPose pregrasp_pose_;
  TargetPose grasp_pose_;
  TargetPose grasp_tcp_pose_;
  TargetPose lift_pose_;
  TargetPose commanded_pose_;

  Phase phase_ = Phase::WAIT_GOAL;
  Clock::time_point phase_start_time_ = Clock::now();
  bool have_pregrasp_pose_ = false;
  bool have_grasp_pose_ = false;
  bool have_payload_ = false;
  bool payload_required_for_native_admittance_ = true;
  bool have_open_command_ = false;
  bool have_close_command_ = false;
  bool start_requested_ = false;
  bool close_requested_ = false;
  bool auto_start_ = true;
  bool require_close_confirmation_ = false;
  bool require_dynamic_close_command_ = true;
  bool fully_open_before_approach_ = true;
  bool auto_start_co_manipulation_after_lift_ = false;
  bool require_motion_allowed_ = false;
  bool have_motion_allowed_ = false;
  bool motion_allowed_ = false;
  bool reset_requested_ = false;
  std::atomic<bool> co_manipulation_requested_{false};
  bool go_home_ = false;
  bool gripper_available_ = false;
  bool open_applied_ = false;
  bool close_applied_ = false;
  int wait_log_counter_ = 0;
  int move_log_counter_ = 0;
  int safety_hold_log_counter_ = 0;
  Clock::time_point motion_allowed_time_ = Clock::now();
  Clock::time_point post_lift_stable_since_ = Clock::now();
  sva::PTransformd post_lift_reference_pose_ = sva::PTransformd::Identity();
  std::string post_lift_waiting_reason_ = "not started";
  double post_lift_max_joint_speed_ = 0.0;
  double post_lift_translation_variation_ = 0.0;
  double post_lift_orientation_variation_ = 0.0;
  double post_lift_stable_duration_ = 0.0;
  std::uint64_t grasp_stamp_ns_ = 0;
  std::uint64_t payload_stamp_ns_ = 0;
  double payload_mass_kg_ = 0.0;
  Eigen::Vector3d payload_com_tcp_m_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d payload_inertia_tcp_ = Eigen::Matrix3d::Zero();
  double open_command_ = 0.0;
  double requested_close_command_ = 1.0;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pregrasp_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr grasp_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::InertiaStamped>::SharedPtr payload_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr open_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr close_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr close_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr co_manipulation_start_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go_home_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_allowed_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reached_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};
