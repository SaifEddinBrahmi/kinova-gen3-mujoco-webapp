#include "MyFirstFSMController_JointJog.h"

#include "../MyFirstFSMController.h"

#include <mc_tasks/PostureTask.h>
#include <mc_rtc_ros/ros.h>

#include <algorithm>
#include <cmath>

void MyFirstFSMController_JointJog::configure(const mc_rtc::Configuration & config)
{
  config("target_topic", target_topic_);
  config("go_home_topic", go_home_topic_);
  config("stop_topic", stop_topic_);
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
}

void MyFirstFSMController_JointJog::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  arm_joint_names_.clear();

  const auto & mb = ctl.robot().mb();
  const auto & q = ctl.robot().mbc().q;
  for(size_t i = 1; i < q.size(); ++i)
  {
    if(q[i].empty()) { continue; }
    const auto & name = mb.joint(i).name();
    if(name.find("robotiq_85") != std::string::npos) { continue; }
    arm_joint_names_.push_back(name);
  }

  if(!posture_task_ || arm_joint_names_.size() != 7)
  {
    mc_rtc::log::error("JointJog: expected a 7-DOF arm posture task");
    return;
  }

  posture_task_->selectActiveJoints(ctl.solver(), arm_joint_names_);
  std::map<std::string, std::vector<double>> hold;
  pending_target_.clear();
  for(const auto & name : arm_joint_names_)
  {
    const auto index = mb.jointIndexByName().at(name);
    hold[name] = q[index];
    pending_target_.push_back(q[index][0]);
  }
  posture_task_->target(hold);
  posture_task_->stiffness(posture_stiffness_);
  posture_task_->weight(posture_weight_);

  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    target_received_ = false;
    go_home_ = false;
    stop_requested_ = false;
  }

  if(auto nh = mc_rtc::ROSBridge::get_node_handle())
  {
    target_sub_ = nh->create_subscription<std_msgs::msg::Float64MultiArray>(
        target_topic_, 10,
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
        {
          if(msg->data.size() != 7
             || !std::all_of(msg->data.begin(), msg->data.end(), [](double value) { return std::isfinite(value); }))
          {
            mc_rtc::log::warning("JointJog: ignoring target with {} values", msg->data.size());
            return;
          }
          std::lock_guard<std::mutex> lock(command_mutex_);
          pending_target_.assign(msg->data.begin(), msg->data.end());
          target_received_ = true;
        });
    go_home_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        go_home_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data)
          {
            std::lock_guard<std::mutex> lock(command_mutex_);
            go_home_ = true;
          }
        });
    stop_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        stop_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data)
          {
            std::lock_guard<std::mutex> lock(command_mutex_);
            stop_requested_ = true;
          }
        });
  }
  mc_rtc::log::info("JointJog: listening on '{}'", target_topic_);
}

void MyFirstFSMController_JointJog::applyTarget(
    mc_control::fsm::Controller & ctl_, const std::vector<double> & target)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  std::map<std::string, std::vector<double>> posture;
  for(size_t i = 0; i < arm_joint_names_.size(); ++i)
  {
    const auto index = ctl.robot().mb().jointIndexByName().at(arm_joint_names_[i]);
    double value = target[i];
    const auto & lower = ctl.robot().ql()[index];
    const auto & upper = ctl.robot().qu()[index];
    if(!lower.empty() && !upper.empty())
    {
      value = std::clamp(value, lower[0], upper[0]);
    }
    posture[arm_joint_names_[i]] = {value};
  }
  posture_task_->target(posture);
}

bool MyFirstFSMController_JointJog::run(mc_control::fsm::Controller & ctl)
{
  std::vector<double> target;
  bool go_home = false;
  bool stop = false;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    target = pending_target_;
    go_home = go_home_;
    stop = stop_requested_;
    target_received_ = false;
    stop_requested_ = false;
  }

  if(go_home)
  {
    output("DONE");
    return true;
  }
  if(stop)
  {
    const auto & q = ctl.robot().mbc().q;
    std::vector<double> hold;
    for(const auto & name : arm_joint_names_)
    {
      hold.push_back(q[ctl.robot().mb().jointIndexByName().at(name)][0]);
    }
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      pending_target_ = hold;
    }
    applyTarget(ctl, hold);
  }
  else if(target.size() == arm_joint_names_.size())
  {
    applyTarget(ctl, target);
  }
  return false;
}

void MyFirstFSMController_JointJog::teardown(mc_control::fsm::Controller & ctl_)
{
  target_sub_.reset();
  go_home_sub_.reset();
  stop_sub_.reset();
  if(posture_task_)
  {
    posture_task_->resetJointsSelector(ctl_.solver());
  }
  posture_task_.reset();
}

EXPORT_SINGLE_STATE("MyFirstFSMController_JointJog", MyFirstFSMController_JointJog)
