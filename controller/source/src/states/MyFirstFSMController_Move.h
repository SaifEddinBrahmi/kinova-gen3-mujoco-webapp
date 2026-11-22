#pragma once

#include <mc_control/fsm/State.h>

#include <std_msgs/msg/bool.hpp>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <vector>

namespace mc_tasks
{
struct PostureTask;
}

struct MyFirstFSMController_Move : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::shared_ptr<mc_tasks::PostureTask> posture_task_;
  std::vector<std::vector<double>> target_posture_;
  std::vector<size_t> moved_joint_indices_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go_home_sub_;
  int counter_ = 0;
  double posture_stiffness_ = 3.0;
  double posture_weight_ = 100.0;
  bool go_home_ = false;
  bool target_reached_ = false;
  bool timeout_warned_ = false;
};
