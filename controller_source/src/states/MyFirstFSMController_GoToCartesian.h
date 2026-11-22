#pragma once

#include <mc_control/fsm/State.h>

#include <Eigen/Core>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <string>
#include <vector>

namespace mc_tasks
{
struct EndEffectorTask;
struct PostureTask;
}

struct MyFirstFSMController_GoToCartesian : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  void publishReached(bool reached);

  std::string body_name_ = "bracelet_link";
  std::string topic_ = "/target_cartesian";
  std::string go_home_topic_ = "/go_home";
  std::string stop_topic_ = "/stop_motion";
  std::string gripper_topic_ = "/gripper_cmd";
  std::string reached_topic_ = "/cartesian_reached";
  std::string left_knuckle_joint_ = "robotiq_85_left_knuckle_joint";
  std::string right_knuckle_joint_ = "robotiq_85_right_knuckle_joint";
  double gripper_max_close_rad_ = 0.8;
  double ee_stiffness_ = 5.0;
  double ee_weight_ = 100.0;
  double posture_stiffness_ = 3.0;
  double posture_weight_ = 100.0;
  double max_target_step_m_ = 0.0002; // max cartesian target update per cycle
  double position_threshold_m_ = 0.002; // report reached within 2 mm

  std::shared_ptr<mc_tasks::EndEffectorTask> ee_task_;
  std::shared_ptr<mc_tasks::PostureTask> posture_task_;

  Eigen::Vector3d target_pos_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d commanded_target_pos_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d start_rot_ = Eigen::Matrix3d::Identity();

  bool goal_received_ = false; // set by /target_cartesian callback
  bool goal_is_active_ = false; // true while moving to a target
  bool goal_reached_ = false;  // true once within threshold — robot frozen at pose
  bool arm_posture_locked_ = false;
  bool go_home_ = false;       // set by /go_home callback
  bool stop_requested_ = false;
  bool gripper_available_ = false;
  bool gripper_cmd_received_ = false;
  double gripper_cmd_ = 0.0; // [0,1] 0=open, 1=closed
  int log_counter_ = 0;        // for periodic position logging

  std::vector<std::string> arm_joint_names_;

  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go_home_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gripper_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reached_pub_;
};
