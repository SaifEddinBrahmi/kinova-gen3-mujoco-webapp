#include "MyFirstFSMController_Initial.h"

#include "../MyFirstFSMController.h"

#include <mc_tasks/PostureTask.h>
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc_ros/ros.h>

#include <string>
#include <vector>

void MyFirstFSMController_Initial::configure(const mc_rtc::Configuration & config)
{
  config("tp_mode_topic", tp_mode_topic_);
  config("home_topic", home_topic_);
  config("hold_stiffness", hold_stiffness_);
  config("hold_weight", hold_weight_);
}

void MyFirstFSMController_Initial::holdCurrentPosture(mc_control::fsm::Controller & ctl)
{
  posture_task_ = static_cast<MyFirstFSMController &>(ctl).getPostureTask(ctl.robot().name());
  if(!posture_task_)
  {
    mc_rtc::log::error("Initial: no posture task available for startup hold");
    return;
  }

  std::vector<std::string> active_joints;
  const auto & q = ctl.robot().mbc().q;
  for(size_t index = 1; index < q.size(); ++index)
  {
    if(!q[index].empty()) { active_joints.push_back(ctl.robot().mb().joint(index).name()); }
  }

  // MuJoCo has no hardware servo holding the arm while Initial waits for a
  // command. Hold the measured startup posture until a mode is selected.
  posture_task_->selectActiveJoints(ctl.solver(), active_joints);
  posture_task_->posture(q);
  posture_task_->stiffness(hold_stiffness_);
  posture_task_->weight(hold_weight_);
}

void MyFirstFSMController_Initial::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  ctl.cycleCompleted(false);
  selection_.store(Selection::None, std::memory_order_release);
  holdCurrentPosture(ctl);

  if(ctl.ensureRosExecutor())
  {
    auto node = mc_rtc::ROSBridge::get_node_handle();
    if(node)
    {
      tp_mode_sub_ = node->create_subscription<std_msgs::msg::String>(
          tp_mode_topic_, 10,
          [this](const std_msgs::msg::String::SharedPtr message)
          {
            if(message->data == "cartesian")
            {
              selection_.store(Selection::GoToCartesian, std::memory_order_release);
            }
            else if(message->data == "joint_jog")
            {
              selection_.store(Selection::JointJog, std::memory_order_release);
            }
            else if(message->data == "pick_place")
            {
              selection_.store(Selection::TPPickPlace6D, std::memory_order_release);
            }
            else if(message->data == "calibration")
            {
              selection_.store(Selection::HandEyeCalibration, std::memory_order_release);
            }
          });
      home_sub_ = node->create_subscription<std_msgs::msg::Bool>(
          home_topic_, 10,
          [this](const std_msgs::msg::Bool::SharedPtr message)
          {
            if(message->data)
            {
              selection_.store(Selection::Home, std::memory_order_release);
            }
          });
    }
  }

  constexpr const char * kHomePostureKey = "MyFirstFSMController::HomePosture";
  if(!ctl.datastore().has(kHomePostureKey))
  {
    // Capture home once at startup so ReturnHome can always go back correctly.
    ctl.datastore().make<std::vector<std::vector<double>>>(kHomePostureKey, ctl.robot().mbc().q);
    mc_rtc::log::info("Initial: captured HomePosture from startup configuration");
  }

  ctl.gui()->addElement(
      {"Initial"},
      mc_rtc::gui::Label("Choose action:", []() -> std::string { return "Select a mode:"; }),
      mc_rtc::gui::Button("Do Move", [this]() { selection_.store(Selection::Move, std::memory_order_release); }),
      mc_rtc::gui::Button("Go To Cartesian",
                          [this]() { selection_.store(Selection::GoToCartesian, std::memory_order_release); }),
      mc_rtc::gui::Button("Joint Jog",
                          [this]() { selection_.store(Selection::JointJog, std::memory_order_release); }),
      mc_rtc::gui::Button("Grasp Sequence 6D",
                          [this]() { selection_.store(Selection::GraspSequence6D, std::memory_order_release); }),
      mc_rtc::gui::Button("TP Pick and Place",
                          [this]() { selection_.store(Selection::TPPickPlace6D, std::memory_order_release); }),
      mc_rtc::gui::Button(
          "Admittance Control Test",
          [this]() { selection_.store(Selection::CoManipulationAdmittanceTest, std::memory_order_release); }),
      mc_rtc::gui::Button("Hand-Eye Calibration",
                          [this]() { selection_.store(Selection::HandEyeCalibration, std::memory_order_release); }));
}

bool MyFirstFSMController_Initial::run(mc_control::fsm::Controller &)
{
  const Selection selection = selection_.load(std::memory_order_acquire);
  if(selection == Selection::Home)
  {
    output("GO_HOME");
    return true;
  }
  if(selection == Selection::Move)
  {
    output("GO");
    return true;
  }
  if(selection == Selection::GoToCartesian)
  {
    output("GO_CARTESIAN");
    return true;
  }
  if(selection == Selection::JointJog)
  {
    output("GO_JOINT_JOG");
    return true;
  }
  if(selection == Selection::GraspSequence6D)
  {
    output("GO_GRASP_6D");
    return true;
  }
  if(selection == Selection::TPPickPlace6D)
  {
    output("GO_TP_PICK_PLACE");
    return true;
  }
  if(selection == Selection::CoManipulationAdmittanceTest)
  {
    output("GO_ADMITTANCE_TEST");
    return true;
  }
  if(selection == Selection::HandEyeCalibration)
  {
    output("GO_HAND_EYE_CALIBRATION");
    return true;
  }
  return false;
}

void MyFirstFSMController_Initial::teardown(mc_control::fsm::Controller & ctl_)
{
  tp_mode_sub_.reset();
  home_sub_.reset();
  if(posture_task_)
  {
    posture_task_->resetJointsSelector(ctl_.solver());
  }
  posture_task_.reset();
  ctl_.gui()->removeCategory({"Initial"});
}

EXPORT_SINGLE_STATE("MyFirstFSMController_Initial", MyFirstFSMController_Initial)
