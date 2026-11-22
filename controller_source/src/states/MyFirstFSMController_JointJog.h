#pragma once

#include <mc_control/fsm/State.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace mc_tasks
{
struct PostureTask;
}

struct MyFirstFSMController_JointJog : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  void applyTarget(mc_control::fsm::Controller & ctl, const std::vector<double> & target);

  std::string target_topic_ = "/kinova_webapp/joint_targets";
  std::string go_home_topic_ = "/go_home";
  std::string stop_topic_ = "/stop_motion";
  double posture_stiffness_ = 5.0;
  double posture_weight_ = 100.0;

  std::shared_ptr<mc_tasks::PostureTask> posture_task_;
  std::vector<std::string> arm_joint_names_;
  std::vector<double> pending_target_;
  bool target_received_ = false;
  bool go_home_ = false;
  bool stop_requested_ = false;
  std::mutex command_mutex_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go_home_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
};
