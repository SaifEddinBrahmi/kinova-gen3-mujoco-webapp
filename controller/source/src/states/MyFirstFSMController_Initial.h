#pragma once

#include <mc_control/fsm/State.h>

#include <atomic>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace mc_tasks
{
struct PostureTask;
}

struct MyFirstFSMController_Initial : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  enum class Selection
  {
    None,
    Home,
    Move,
    GoToCartesian,
    JointJog,
    GraspSequence6D,
    TPPickPlace6D,
    CoManipulationAdmittanceTest,
    HandEyeCalibration
  };
  void holdCurrentPosture(mc_control::fsm::Controller & ctl);

  std::shared_ptr<mc_tasks::PostureTask> posture_task_;
  double hold_stiffness_ = 5.0;
  double hold_weight_ = 100.0;
  std::atomic<Selection> selection_{Selection::None};
  std::string tp_mode_topic_ = "/tp_pick_place/select_mode";
  std::string home_topic_ = "/go_home";
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tp_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr home_sub_;
};
