#pragma once

#include <mc_control/fsm/State.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <SpaceVecAlg/SpaceVecAlg>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace mc_tasks
{
struct EndEffectorTask;
struct PostureTask;
}

struct MyFirstFSMController_TPPickPlace6D : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  enum class Phase
  {
    WAIT_INPUT,
    PREVIEW_READY,
    MOVE_PREGRASP,
    OPEN,
    APPROACH,
    SETTLE,
    CLOSE,
    LIFT,
    TRANSFER,
    DESCEND,
    RELEASE,
    RETREAT,
    HOLD,
    COMPLETE,
    ERROR
  };

  struct TargetPose
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  };

  using Clock = std::chrono::steady_clock;

  void setPhase(Phase phase, const std::string & detail);
  const char * phaseName(Phase phase) const;
  double phaseElapsed() const;
  bool poseMessage(const geometry_msgs::msg::PoseStamped & message, TargetPose & target) const;
  TargetPose graspToEndEffector(const TargetPose & grasp) const;
  Eigen::Quaterniond rpyQuaternion(const Eigen::Vector3d & rpy) const;
  bool updatePreview(std::string & reason);
  bool targetInsideWorkspace(const TargetPose & target, std::string & reason) const;
  bool allTargetsInsideWorkspace(std::string & reason) const;
  void applyGripper(double command, const std::string & reason);
  void stepToward(const TargetPose & target, double position_step);
  bool reached(const mc_control::fsm::Controller & ctl, const TargetPose & target) const;
  void hold(mc_control::fsm::Controller & ctl);
  void publishStatus(const std::string & detail);
  void publishDone(bool done);
  void addGui(mc_control::fsm::Controller & ctl);
  sva::PTransformd asTransform(const TargetPose & pose) const;

  std::string body_name_ = "end_effector_link";
  std::string target_frame_ = "control/kinova_with_gripper/base_link";
  std::string pregrasp_topic_ = "/tp_pick_place/candidate/pregrasp_pose";
  std::string grasp_topic_ = "/tp_pick_place/candidate/grasp_pose";
  std::string open_topic_ = "/tp_pick_place/candidate/open";
  std::string close_topic_ = "/tp_pick_place/candidate/close_command";
  std::string destination_topic_ = "/tp_pick_place/destination_offset";
  std::string preview_topic_ = "/tp_pick_place/preview";
  std::string start_topic_ = "/tp_pick_place/start";
  std::string cancel_topic_ = "/tp_pick_place/cancel";
  std::string home_topic_ = "/tp_pick_place/home";
  std::string status_topic_ = "/tp_pick_place/controller_status";
  std::string done_topic_ = "/tp_pick_place/done";
  std::string left_knuckle_joint_ = "robotiq_85_left_knuckle_joint";
  std::string right_knuckle_joint_ = "robotiq_85_right_knuckle_joint";

  double ee_stiffness_ = 5.0;
  double ee_weight_ = 100.0;
  double posture_stiffness_ = 5.0;
  double posture_weight_ = 100.0;
  double gripper_max_close_rad_ = 0.8;
  double open_command_ = 0.0;
  double fallback_close_command_ = 1.0;
  double move_step_m_ = 0.00010;
  double approach_step_m_ = 0.00005;
  double max_orientation_step_rad_ = 0.002;
  double position_threshold_m_ = 0.005;
  double orientation_threshold_rad_ = 0.05;
  double pregrasp_hold_s_ = 0.5;
  double open_hold_s_ = 0.5;
  double grasp_settle_s_ = 1.0;
  double close_hold_s_ = 2.5;
  double release_hold_s_ = 1.0;
  double complete_hold_s_ = 1.0;
  double phase_timeout_s_ = 60.0;
  Eigen::Vector3d lift_vector_ = Eigen::Vector3d(0.0, 0.0, 0.10);
  Eigen::Vector3d workspace_min_ = Eigen::Vector3d(-0.65, -0.55, 0.05);
  Eigen::Vector3d workspace_max_ = Eigen::Vector3d(0.65, 0.55, 1.05);
  Eigen::Vector3d grasp_to_ee_xyz_ = Eigen::Vector3d(-0.144, 0.0, 0.0);
  Eigen::Vector3d grasp_to_ee_rpy_ = Eigen::Vector3d(1.5708, 0.0, 1.5708);

  std::shared_ptr<mc_tasks::EndEffectorTask> ee_task_;
  std::shared_ptr<mc_tasks::PostureTask> posture_task_;
  bool gripper_available_ = false;
  bool carrying_object_ = false;
  bool released_object_ = false;
  bool gripper_phase_applied_ = false;

  TargetPose pending_pregrasp_;
  TargetPose pending_grasp_;
  Eigen::Vector3d pending_destination_offset_ = Eigen::Vector3d::Zero();
  double pending_open_command_ = 0.0;
  double pending_close_command_ = 1.0;
  bool have_pending_pregrasp_ = false;
  bool have_pending_grasp_ = false;
  bool have_pending_destination_ = false;
  bool have_pending_open_ = false;
  bool have_pending_close_ = false;

  TargetPose pregrasp_pose_;
  TargetPose grasp_pose_;
  TargetPose lift_pose_;
  TargetPose transfer_pose_;
  TargetPose place_pose_;
  TargetPose retreat_pose_;
  TargetPose commanded_pose_;
  Eigen::Vector3d frozen_destination_offset_ = Eigen::Vector3d::Zero();
  double frozen_open_command_ = 0.0;
  double frozen_close_command_ = 1.0;

  mutable std::mutex input_mutex_;
  std::atomic<bool> preview_requested_{false};
  std::atomic<bool> start_requested_{false};
  std::atomic<bool> cancel_requested_{false};
  std::atomic<bool> home_requested_{false};

  Phase phase_ = Phase::WAIT_INPUT;
  Clock::time_point phase_start_ = Clock::now();

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pregrasp_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr grasp_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr open_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr close_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr destination_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr preview_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cancel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr home_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
};
