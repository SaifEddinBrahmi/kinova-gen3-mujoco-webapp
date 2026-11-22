#include "MyFirstFSMController_ReturnHome.h"

#include "../MyFirstFSMController.h"

#include <mc_tasks/PostureTask.h>

#include "postureUtils.h"

#include <string>

void MyFirstFSMController_ReturnHome::configure(const mc_rtc::Configuration & config)
{
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
}

void MyFirstFSMController_ReturnHome::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);

  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  counter_ = 0;

  if(!posture_task_)
  {
    mc_rtc::log::error("ReturnHome: no posture task for robot {}", ctl.robot().name());
    return;
  }

  constexpr const char * kHomePostureKey = "MyFirstFSMController::HomePosture";
  if(ctl.datastore().has(kHomePostureKey))
  {
    initial_posture_ = ctl.datastore().get<std::vector<std::vector<double>>>(kHomePostureKey);
  }
  else
  {
    initial_posture_ = ctl.robot().mbc().q;
    ctl.datastore().make<std::vector<std::vector<double>>>(kHomePostureKey, initial_posture_);
  }

  // Track all actuated arm joints (ignore Robotiq joints so go-home does not depend on gripper state).
  moved_joint_indices_.clear();
  for(size_t i = 1; i < initial_posture_.size(); ++i)
  {
    if(initial_posture_[i].empty()) { continue; }
    const auto & jn = ctl.robot().mb().joint(i).name();
    if(jn.find("robotiq_85") != std::string::npos) { continue; }
    moved_joint_indices_.push_back(i);
  }

  mc_rtc::log::info("ReturnHome: tracking {} arm joints", moved_joint_indices_.size());

  posture_task_->posture(initial_posture_);
  posture_task_->stiffness(posture_stiffness_);
  posture_task_->weight(posture_weight_);
}

bool MyFirstFSMController_ReturnHome::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  constexpr double kPostureReachedThreshold = 0.01;
  constexpr int kReturnTimeoutCycles = 5000;

  if(!posture_task_)
  {
    ctl.cycleCompleted(true);
    output("DONE");
    return true;
  }

  const double init_err = postureMaxError(ctl.robot().mbc().q, initial_posture_, moved_joint_indices_);
  if(init_err < kPostureReachedThreshold)
  {
    ctl.cycleCompleted(true);
    output("DONE");
    return true;
  }

  if(++counter_ > kReturnTimeoutCycles)
  {
    mc_rtc::log::warning("ReturnHome: timeout, forcing completion");
    ctl.cycleCompleted(true);
    output("DONE");
    return true;
  }

  return false;
}

void MyFirstFSMController_ReturnHome::teardown(mc_control::fsm::Controller &)
{
  posture_task_.reset();
}

EXPORT_SINGLE_STATE("MyFirstFSMController_ReturnHome", MyFirstFSMController_ReturnHome)
