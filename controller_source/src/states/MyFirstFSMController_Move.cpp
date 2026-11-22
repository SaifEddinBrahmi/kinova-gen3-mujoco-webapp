#include "MyFirstFSMController_Move.h"

#include "../MyFirstFSMController.h"

#include <mc_tasks/PostureTask.h>
#include <mc_rtc_ros/ros.h>

#include "postureUtils.h"

void MyFirstFSMController_Move::configure(const mc_rtc::Configuration & config)
{
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
}

void MyFirstFSMController_Move::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);

  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  counter_ = 0;
  go_home_ = false;
  target_reached_ = false;
  timeout_warned_ = false;

  if(!posture_task_)
  {
    mc_rtc::log::error("Move: no posture task for robot {}", ctl.robot().name());
    return;
  }

  constexpr const char * kHomePostureKey = "MyFirstFSMController::HomePosture";
  if(!ctl.datastore().has(kHomePostureKey))
  {
    // Capture the true home posture once to avoid cumulative offset drift.
    ctl.datastore().make<std::vector<std::vector<double>>>(kHomePostureKey, ctl.robot().mbc().q);
  }

  const auto & home_posture = ctl.datastore().get<std::vector<std::vector<double>>>(kHomePostureKey);
  target_posture_ = home_posture;
  moved_joint_indices_.clear();

  // Move farther than the original example by offsetting multiple joints.
  const std::vector<double> joint_offsets = {0.8, -0.6, 0.4};
  size_t moved_joints = 0;
  for(size_t i = 1; i < target_posture_.size() && moved_joints < joint_offsets.size(); ++i)
  {
    if(!target_posture_[i].empty())
    {
      target_posture_[i][0] += joint_offsets[moved_joints];
      moved_joint_indices_.push_back(i);
      ++moved_joints;
    }
  }

  if(moved_joints == 0)
  {
    mc_rtc::log::error("Move: no actuated joint found to modify posture target");
    return;
  }

  posture_task_->posture(target_posture_);
  posture_task_->stiffness(posture_stiffness_);
  posture_task_->weight(posture_weight_);

  auto nh = mc_rtc::ROSBridge::get_node_handle();
  if(nh)
  {
    go_home_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        "/go_home", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data)
          {
            go_home_ = true;
            mc_rtc::log::info("Move: /go_home received, returning home");
          }
        });
    mc_rtc::log::info("Move: will hold target until /go_home is true");
  }
  else
  {
    mc_rtc::log::warning("Move: ROS not available, cannot listen to /go_home");
  }
}

bool MyFirstFSMController_Move::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  constexpr double kPostureReachedThreshold = 0.05;
  constexpr int kMoveTimeoutCycles = 3000;

  if(!posture_task_)
  {
    output("MOVED");
    return true;
  }

  if(go_home_)
  {
    output("MOVED");
    return true;
  }

  if(target_reached_) { return false; }

  const double target_err = postureMaxError(ctl.robot().mbc().q, target_posture_, moved_joint_indices_);

  if(target_err < kPostureReachedThreshold)
  {
    target_reached_ = true;
    mc_rtc::log::success("Move: target reached, holding pose until /go_home");
    return false;
  }

  ++counter_;
  if(counter_ > kMoveTimeoutCycles && !timeout_warned_)
  {
    timeout_warned_ = true;
    mc_rtc::log::warning("Move: target not reached in time, still holding target until /go_home");
  }

  return false;
}

void MyFirstFSMController_Move::teardown(mc_control::fsm::Controller &)
{
  go_home_sub_.reset();
  posture_task_.reset();
}

EXPORT_SINGLE_STATE("MyFirstFSMController_Move", MyFirstFSMController_Move)
