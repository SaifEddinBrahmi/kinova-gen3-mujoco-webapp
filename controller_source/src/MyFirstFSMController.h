#pragma once

#include <mc_control/mc_controller.h>
#include <mc_control/fsm/Controller.h>
#include <mc_tasks/PostureTask.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <memory>
#include <mutex>
#include <thread>

#include "api.h"

struct MyFirstFSMController_DLLAPI MyFirstFSMController : public mc_control::fsm::Controller
{
  MyFirstFSMController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  ~MyFirstFSMController() override;

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Start the shared ROSBridge callback executor outside the control thread. */
  bool ensureRosExecutor();

  bool cycleCompleted() const noexcept { return cycle_completed_; }

  void cycleCompleted(bool completed) noexcept { cycle_completed_ = completed; }

private:
  void stopRosExecutor();
  void publishWebappState();

  bool cycle_completed_ = false;
  std::mutex ros_executor_mutex_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> ros_executor_;
  rclcpp::Node::SharedPtr ros_node_;
  std::thread ros_executor_thread_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr webapp_joints_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr webapp_tcp_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr webapp_gripper_pub_;
  int webapp_publish_counter_ = 0;
};
