#include "MyFirstFSMController_TPPickPlace6D.h"

#include "../MyFirstFSMController.h"

#include <mc_rtc/gui/Label.h>
#include <mc_rtc/gui/Transform.h>
#include <mc_rtc_ros/ros.h>
#include <mc_tasks/EndEffectorTask.h>
#include <mc_tasks/PostureTask.h>

#include <algorithm>
#include <cmath>
#include <sstream>

void MyFirstFSMController_TPPickPlace6D::configure(const mc_rtc::Configuration & config)
{
  config("body", body_name_);
  config("target_frame", target_frame_);
  config("pregrasp_topic", pregrasp_topic_);
  config("grasp_topic", grasp_topic_);
  config("open_topic", open_topic_);
  config("close_topic", close_topic_);
  config("destination_topic", destination_topic_);
  config("preview_topic", preview_topic_);
  config("start_topic", start_topic_);
  config("cancel_topic", cancel_topic_);
  config("home_topic", home_topic_);
  config("status_topic", status_topic_);
  config("done_topic", done_topic_);
  config("left_knuckle_joint", left_knuckle_joint_);
  config("right_knuckle_joint", right_knuckle_joint_);
  config("ee_stiffness", ee_stiffness_);
  config("ee_weight", ee_weight_);
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
  config("gripper_max_close_rad", gripper_max_close_rad_);
  config("open_command", open_command_);
  config("fallback_close_command", fallback_close_command_);
  config("move_step_m", move_step_m_);
  config("approach_step_m", approach_step_m_);
  config("max_orientation_step_rad", max_orientation_step_rad_);
  config("position_threshold_m", position_threshold_m_);
  config("orientation_threshold_rad", orientation_threshold_rad_);
  config("pregrasp_hold_s", pregrasp_hold_s_);
  config("open_hold_s", open_hold_s_);
  config("grasp_settle_s", grasp_settle_s_);
  config("close_hold_s", close_hold_s_);
  config("release_hold_s", release_hold_s_);
  config("complete_hold_s", complete_hold_s_);
  config("phase_timeout_s", phase_timeout_s_);
  config("lift_vector", lift_vector_);
  config("workspace_min", workspace_min_);
  config("workspace_max", workspace_max_);
  config("grasp_to_ee_xyz", grasp_to_ee_xyz_);
  config("grasp_to_ee_rpy", grasp_to_ee_rpy_);
}

const char * MyFirstFSMController_TPPickPlace6D::phaseName(Phase phase) const
{
  switch(phase)
  {
    case Phase::WAIT_INPUT:
      return "WAIT_INPUT";
    case Phase::PREVIEW_READY:
      return "PREVIEW_READY";
    case Phase::MOVE_PREGRASP:
      return "MOVE_PREGRASP";
    case Phase::OPEN:
      return "OPEN";
    case Phase::APPROACH:
      return "APPROACH";
    case Phase::SETTLE:
      return "SETTLE";
    case Phase::CLOSE:
      return "CLOSE";
    case Phase::LIFT:
      return "LIFT";
    case Phase::TRANSFER:
      return "TRANSFER";
    case Phase::DESCEND:
      return "DESCEND";
    case Phase::RELEASE:
      return "RELEASE";
    case Phase::RETREAT:
      return "RETREAT";
    case Phase::HOLD:
      return "HOLD";
    case Phase::COMPLETE:
      return "COMPLETE";
    case Phase::ERROR:
      return "ERROR";
  }
  return "UNKNOWN";
}

void MyFirstFSMController_TPPickPlace6D::setPhase(Phase phase, const std::string & detail)
{
  phase_ = phase;
  phase_start_ = Clock::now();
  gripper_phase_applied_ = false;
  const std::string message = detail.empty() ? phaseName(phase_) : detail;
  publishStatus(std::string(phaseName(phase_)) + ": " + message);
  mc_rtc::log::info("TPPickPlace6D: {}", message);
}

double MyFirstFSMController_TPPickPlace6D::phaseElapsed() const
{
  return std::chrono::duration<double>(Clock::now() - phase_start_).count();
}

Eigen::Quaterniond MyFirstFSMController_TPPickPlace6D::rpyQuaternion(const Eigen::Vector3d & rpy) const
{
  const Eigen::AngleAxisd roll(rpy.x(), Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch(rpy.y(), Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd yaw(rpy.z(), Eigen::Vector3d::UnitZ());
  Eigen::Quaterniond result = yaw * pitch * roll;
  result.normalize();
  return result;
}

bool MyFirstFSMController_TPPickPlace6D::poseMessage(
    const geometry_msgs::msg::PoseStamped & message,
    TargetPose & target) const
{
  const Eigen::Vector3d position(
      message.pose.position.x, message.pose.position.y, message.pose.position.z);
  Eigen::Quaterniond orientation(message.pose.orientation.w,
                                 message.pose.orientation.x,
                                 message.pose.orientation.y,
                                 message.pose.orientation.z);
  if(message.header.frame_id != target_frame_ || !position.allFinite()
     || !orientation.coeffs().allFinite() || orientation.norm() < 1e-9)
  {
    return false;
  }
  orientation.normalize();
  target.position = position;
  target.orientation = orientation;
  return true;
}

MyFirstFSMController_TPPickPlace6D::TargetPose
MyFirstFSMController_TPPickPlace6D::graspToEndEffector(const TargetPose & grasp) const
{
  TargetPose target;
  target.position = grasp.position + grasp.orientation * grasp_to_ee_xyz_;
  target.orientation = grasp.orientation * rpyQuaternion(grasp_to_ee_rpy_);
  target.orientation.normalize();
  return target;
}

bool MyFirstFSMController_TPPickPlace6D::targetInsideWorkspace(
    const TargetPose & target,
    std::string & reason) const
{
  if(!target.position.allFinite() || !target.orientation.coeffs().allFinite())
  {
    reason = "target contains non-finite values";
    return false;
  }
  for(int axis = 0; axis < 3; ++axis)
  {
    if(target.position[axis] < workspace_min_[axis] || target.position[axis] > workspace_max_[axis])
    {
      reason = "target is outside the configured workspace";
      return false;
    }
  }
  return true;
}

bool MyFirstFSMController_TPPickPlace6D::allTargetsInsideWorkspace(std::string & reason) const
{
  return targetInsideWorkspace(pregrasp_pose_, reason)
         && targetInsideWorkspace(grasp_pose_, reason)
         && targetInsideWorkspace(lift_pose_, reason)
         && targetInsideWorkspace(transfer_pose_, reason)
         && targetInsideWorkspace(place_pose_, reason)
         && targetInsideWorkspace(retreat_pose_, reason);
}

bool MyFirstFSMController_TPPickPlace6D::updatePreview(std::string & reason)
{
  std::lock_guard<std::mutex> lock(input_mutex_);
  if(!have_pending_pregrasp_ || !have_pending_grasp_ || !have_pending_destination_
     || !have_pending_open_ || !have_pending_close_)
  {
    reason = "waiting for the complete FoundationPose grasp packet and destination";
    return false;
  }
  if(!gripper_available_)
  {
    reason = "Robotiq gripper joints are unavailable";
    return false;
  }
  if(std::abs(pending_destination_offset_.z()) > 1e-6)
  {
    reason = "destination preset must keep the same table height";
    return false;
  }

  pregrasp_pose_ = graspToEndEffector(pending_pregrasp_);
  grasp_pose_ = graspToEndEffector(pending_grasp_);
  frozen_destination_offset_ = pending_destination_offset_;
  frozen_open_command_ = pending_open_command_;
  frozen_close_command_ = pending_close_command_;

  lift_pose_ = grasp_pose_;
  lift_pose_.position += lift_vector_;
  transfer_pose_ = lift_pose_;
  transfer_pose_.position += frozen_destination_offset_;
  place_pose_ = grasp_pose_;
  place_pose_.position += frozen_destination_offset_;
  retreat_pose_ = place_pose_;
  retreat_pose_.position += lift_vector_;

  if(!allTargetsInsideWorkspace(reason)) { return false; }
  return true;
}

void MyFirstFSMController_TPPickPlace6D::applyGripper(double command, const std::string & reason)
{
  if(!posture_task_ || !gripper_available_)
  {
    mc_rtc::log::error("TPPickPlace6D: gripper command blocked ({})", reason);
    return;
  }
  const double clamped = std::clamp(command, 0.0, 1.0);
  const double left = clamped * gripper_max_close_rad_;
  posture_task_->target({{left_knuckle_joint_, {left}}, {right_knuckle_joint_, {-left}}});
  mc_rtc::log::info("TPPickPlace6D: gripper {} command {:.3f}", reason, clamped);
}

void MyFirstFSMController_TPPickPlace6D::stepToward(
    const TargetPose & target,
    double position_step)
{
  Eigen::Vector3d delta = target.position - commanded_pose_.position;
  const double distance = delta.norm();
  if(distance > position_step && distance > 1e-9)
  {
    commanded_pose_.position += delta * (position_step / distance);
  }
  else
  {
    commanded_pose_.position = target.position;
  }

  const double angle = commanded_pose_.orientation.angularDistance(target.orientation);
  if(angle > max_orientation_step_rad_ && angle > 1e-9)
  {
    commanded_pose_.orientation = commanded_pose_.orientation.slerp(
        std::clamp(max_orientation_step_rad_ / angle, 0.0, 1.0), target.orientation);
  }
  else
  {
    commanded_pose_.orientation = target.orientation;
  }
  commanded_pose_.orientation.normalize();
  ee_task_->set_ef_pose(asTransform(commanded_pose_));
}

bool MyFirstFSMController_TPPickPlace6D::reached(
    const mc_control::fsm::Controller & ctl,
    const TargetPose & target) const
{
  const auto & measured = ctl.robot().bodyPosW(body_name_);
  Eigen::Quaterniond orientation(measured.rotation().transpose());
  orientation.normalize();
  return (measured.translation() - target.position).norm() < position_threshold_m_
         && orientation.angularDistance(target.orientation) < orientation_threshold_rad_;
}

void MyFirstFSMController_TPPickPlace6D::hold(mc_control::fsm::Controller & ctl)
{
  const auto & measured = ctl.robot().bodyPosW(body_name_);
  commanded_pose_.position = measured.translation();
  commanded_pose_.orientation = Eigen::Quaterniond(measured.rotation().transpose());
  commanded_pose_.orientation.normalize();
  if(ee_task_) { ee_task_->set_ef_pose(measured); }
}

void MyFirstFSMController_TPPickPlace6D::publishStatus(const std::string & detail)
{
  if(!status_pub_) { return; }
  std_msgs::msg::String message;
  message.data = detail;
  status_pub_->publish(message);
}

void MyFirstFSMController_TPPickPlace6D::publishDone(bool done)
{
  if(!done_pub_) { return; }
  std_msgs::msg::Bool message;
  message.data = done;
  done_pub_->publish(message);
}

sva::PTransformd MyFirstFSMController_TPPickPlace6D::asTransform(const TargetPose & pose) const
{
  return sva::PTransformd(pose.orientation.toRotationMatrix().transpose(), pose.position);
}

void MyFirstFSMController_TPPickPlace6D::addGui(mc_control::fsm::Controller & ctl)
{
  ctl.gui()->addElement(
      {"TP Pick and Place"},
      mc_rtc::gui::Label("Phase", [this]() { return std::string(phaseName(phase_)); }),
      mc_rtc::gui::Label("Object", [this]() { return carrying_object_ ? "Carried" : "Not carried"; }),
      mc_rtc::gui::Label(
          "Destination offset",
          [this]()
          {
            std::ostringstream out;
            out << frozen_destination_offset_.x() << ", " << frozen_destination_offset_.y()
                << ", " << frozen_destination_offset_.z() << " m";
            return out.str();
          }));
  ctl.gui()->addElement(
      {"TP Pick and Place", "Preview"},
      mc_rtc::gui::Transform("Pregrasp", [this]() { return asTransform(pregrasp_pose_); }),
      mc_rtc::gui::Transform("Grasp", [this]() { return asTransform(grasp_pose_); }),
      mc_rtc::gui::Transform("Place", [this]() { return asTransform(place_pose_); }));
}

void MyFirstFSMController_TPPickPlace6D::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  ctl.ensureRosExecutor();

  const auto & current = ctl.robot().bodyPosW(body_name_);
  commanded_pose_.position = current.translation();
  commanded_pose_.orientation = Eigen::Quaterniond(current.rotation().transpose());
  commanded_pose_.orientation.normalize();
  ee_task_ = std::make_shared<mc_tasks::EndEffectorTask>(
      body_name_, ctl.robots(), ctl.robot().robotIndex(), ee_stiffness_, ee_weight_);
  ctl.solver().addTask(ee_task_);
  ee_task_->set_ef_pose(current);

  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  const auto & joints = ctl.robot().mb().jointIndexByName();
  gripper_available_ = posture_task_ && joints.count(left_knuckle_joint_) != 0
                       && joints.count(right_knuckle_joint_) != 0;
  if(posture_task_)
  {
    posture_task_->selectActiveJoints(
        ctl.solver(), gripper_available_ ? std::vector<std::string>{left_knuckle_joint_, right_knuckle_joint_}
                                        : std::vector<std::string>{});
    posture_task_->stiffness(posture_stiffness_);
    posture_task_->weight(posture_weight_);
  }

  carrying_object_ = false;
  released_object_ = false;
  preview_requested_.store(false);
  start_requested_.store(false);
  cancel_requested_.store(false);
  home_requested_.store(false);
  // A state instance can be entered again after a completed sequence. Do not
  // let an old candidate survive if the next webapp packet is incomplete.
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    have_pending_pregrasp_ = false;
    have_pending_grasp_ = false;
    have_pending_destination_ = false;
    have_pending_open_ = false;
    have_pending_close_ = false;
  }

  auto node = mc_rtc::ROSBridge::get_node_handle();
  if(node)
  {
    const auto retained_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    status_pub_ = node->create_publisher<std_msgs::msg::String>(status_topic_, retained_qos);
    done_pub_ = node->create_publisher<std_msgs::msg::Bool>(done_topic_, retained_qos);
    pregrasp_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        pregrasp_topic_, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr message)
        {
          TargetPose pose;
          if(!poseMessage(*message, pose))
          {
            mc_rtc::log::warning("TPPickPlace6D: invalid pregrasp pose ignored");
            return;
          }
          std::lock_guard<std::mutex> lock(input_mutex_);
          pending_pregrasp_ = pose;
          have_pending_pregrasp_ = true;
        });
    grasp_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        grasp_topic_, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr message)
        {
          TargetPose pose;
          if(!poseMessage(*message, pose))
          {
            mc_rtc::log::warning("TPPickPlace6D: invalid grasp pose ignored");
            return;
          }
          std::lock_guard<std::mutex> lock(input_mutex_);
          pending_grasp_ = pose;
          have_pending_grasp_ = true;
        });
    open_sub_ = node->create_subscription<std_msgs::msg::Float64>(
        open_topic_, 10,
        [this](const std_msgs::msg::Float64::SharedPtr message)
        {
          if(!std::isfinite(message->data) || message->data < 0.0 || message->data > 1.0) { return; }
          std::lock_guard<std::mutex> lock(input_mutex_);
          pending_open_command_ = message->data;
          have_pending_open_ = true;
        });
    close_sub_ = node->create_subscription<std_msgs::msg::Float64>(
        close_topic_, 10,
        [this](const std_msgs::msg::Float64::SharedPtr message)
        {
          if(!std::isfinite(message->data) || message->data < 0.0 || message->data > 1.0) { return; }
          std::lock_guard<std::mutex> lock(input_mutex_);
          pending_close_command_ = message->data;
          have_pending_close_ = true;
        });
    destination_sub_ = node->create_subscription<geometry_msgs::msg::Vector3Stamped>(
        destination_topic_, 10,
        [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr message)
        {
          const Eigen::Vector3d offset(message->vector.x, message->vector.y, message->vector.z);
          if(message->header.frame_id != target_frame_ || !offset.allFinite()
             || std::abs(offset.z()) > 1e-6)
          {
            mc_rtc::log::warning(
                "TPPickPlace6D: invalid destination offset or frame ignored");
            return;
          }
          std::lock_guard<std::mutex> lock(input_mutex_);
          pending_destination_offset_ = offset;
          have_pending_destination_ = true;
        });
    preview_sub_ = node->create_subscription<std_msgs::msg::Bool>(
        preview_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr message)
        {
          if(message->data) { preview_requested_.store(true); }
        });
    start_sub_ = node->create_subscription<std_msgs::msg::Bool>(
        start_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr message)
        {
          if(message->data) { start_requested_.store(true); }
        });
    cancel_sub_ = node->create_subscription<std_msgs::msg::Bool>(
        cancel_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr message)
        {
          if(message->data) { cancel_requested_.store(true); }
        });
    home_sub_ = node->create_subscription<std_msgs::msg::Bool>(
        home_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr message)
        {
          if(message->data) { home_requested_.store(true); }
        });
  }
  else
  {
    mc_rtc::log::error("TPPickPlace6D: ROS bridge unavailable");
  }

  addGui(ctl);
  publishDone(false);
  setPhase(Phase::WAIT_INPUT, "waiting for a preview request");
}

bool MyFirstFSMController_TPPickPlace6D::run(mc_control::fsm::Controller & ctl_)
{
  if(!ee_task_) { return false; }

  if(cancel_requested_.exchange(false))
  {
    hold(ctl_);
    setPhase(Phase::HOLD,
             carrying_object_ ? "controlled hold; object remains grasped"
                              : "controlled hold requested");
    return false;
  }

  if(home_requested_.exchange(false))
  {
    if(carrying_object_)
    {
      hold(ctl_);
      publishStatus("HOLD: Home rejected while the object is carried");
      return false;
    }
    hold(ctl_);
    publishStatus("COMPLETE: returning through the controller home state");
    output("DONE");
    return true;
  }

  if(preview_requested_.exchange(false))
  {
    if(phase_ != Phase::WAIT_INPUT && phase_ != Phase::PREVIEW_READY && phase_ != Phase::ERROR
       && !(phase_ == Phase::HOLD && !carrying_object_))
    {
      publishStatus("PREVIEW_REJECTED: current task must finish or be released first");
    }
    else
    {
      std::string reason;
      if(updatePreview(reason))
      {
        publishDone(false);
        setPhase(Phase::PREVIEW_READY, "targets frozen and workspace checks passed");
      }
      else
      {
        hold(ctl_);
        setPhase(Phase::ERROR, "preview rejected: " + reason);
      }
    }
  }

  if(start_requested_.exchange(false))
  {
    if(phase_ == Phase::PREVIEW_READY)
    {
      released_object_ = false;
      setPhase(Phase::MOVE_PREGRASP, "moving to pregrasp");
    }
    else
    {
      publishStatus(std::string(phaseName(phase_)) + ": Start requires a valid preview");
    }
  }

  const bool motion_phase = phase_ == Phase::MOVE_PREGRASP || phase_ == Phase::APPROACH
                            || phase_ == Phase::LIFT || phase_ == Phase::TRANSFER
                            || phase_ == Phase::DESCEND || phase_ == Phase::RETREAT;
  if(motion_phase && phaseElapsed() > phase_timeout_s_)
  {
    hold(ctl_);
    setPhase(Phase::ERROR, "motion timeout; controller is holding position");
    return false;
  }

  switch(phase_)
  {
    case Phase::WAIT_INPUT:
    case Phase::PREVIEW_READY:
    case Phase::HOLD:
    case Phase::ERROR:
      return false;

    case Phase::MOVE_PREGRASP:
      stepToward(pregrasp_pose_, move_step_m_);
      if(reached(ctl_, pregrasp_pose_))
      {
        setPhase(Phase::OPEN, "pregrasp reached; opening gripper");
      }
      return false;

    case Phase::OPEN:
      if(!gripper_phase_applied_)
      {
        applyGripper(frozen_open_command_, "open");
        gripper_phase_applied_ = true;
      }
      if(phaseElapsed() >= open_hold_s_)
      {
        setPhase(Phase::APPROACH, "approaching the frozen grasp pose");
      }
      return false;

    case Phase::APPROACH:
      stepToward(grasp_pose_, approach_step_m_);
      if(reached(ctl_, grasp_pose_))
      {
        setPhase(Phase::SETTLE, "grasp pose reached; settling before close");
      }
      return false;

    case Phase::SETTLE:
      stepToward(grasp_pose_, approach_step_m_);
      if(!reached(ctl_, grasp_pose_))
      {
        phase_start_ = Clock::now();
        return false;
      }
      if(phaseElapsed() >= grasp_settle_s_)
      {
        setPhase(Phase::CLOSE, "closing gripper");
      }
      return false;

    case Phase::CLOSE:
      if(!gripper_phase_applied_)
      {
        applyGripper(frozen_close_command_, "close");
        gripper_phase_applied_ = true;
      }
      if(phaseElapsed() >= close_hold_s_)
      {
        carrying_object_ = true;
        setPhase(Phase::LIFT, "lifting object");
      }
      return false;

    case Phase::LIFT:
      stepToward(lift_pose_, move_step_m_);
      if(reached(ctl_, lift_pose_))
      {
        setPhase(Phase::TRANSFER, "transferring above the destination");
      }
      return false;

    case Phase::TRANSFER:
      stepToward(transfer_pose_, move_step_m_);
      if(reached(ctl_, transfer_pose_))
      {
        setPhase(Phase::DESCEND, "descending to the configured place pose");
      }
      return false;

    case Phase::DESCEND:
      stepToward(place_pose_, approach_step_m_);
      if(reached(ctl_, place_pose_))
      {
        setPhase(Phase::RELEASE, "place pose reached; releasing object");
      }
      return false;

    case Phase::RELEASE:
      if(!gripper_phase_applied_)
      {
        applyGripper(frozen_open_command_, "release");
        gripper_phase_applied_ = true;
      }
      if(phaseElapsed() >= release_hold_s_)
      {
        carrying_object_ = false;
        released_object_ = true;
        setPhase(Phase::RETREAT, "object released; retreating vertically");
      }
      return false;

    case Phase::RETREAT:
      stepToward(retreat_pose_, move_step_m_);
      if(reached(ctl_, retreat_pose_))
      {
        publishDone(true);
        setPhase(Phase::COMPLETE, "pick-and-place complete; returning home");
      }
      return false;

    case Phase::COMPLETE:
      if(phaseElapsed() < complete_hold_s_) { return false; }
      output("DONE");
      return true;
  }
  return false;
}

void MyFirstFSMController_TPPickPlace6D::teardown(mc_control::fsm::Controller & ctl_)
{
  pregrasp_sub_.reset();
  grasp_sub_.reset();
  open_sub_.reset();
  close_sub_.reset();
  destination_sub_.reset();
  preview_sub_.reset();
  start_sub_.reset();
  cancel_sub_.reset();
  home_sub_.reset();
  status_pub_.reset();
  done_pub_.reset();
  ctl_.gui()->removeCategory({"TP Pick and Place"});
  if(posture_task_) { posture_task_->resetJointsSelector(ctl_.solver()); }
  posture_task_.reset();
  if(ee_task_) { ctl_.solver().removeTask(ee_task_); }
  ee_task_.reset();
}

EXPORT_SINGLE_STATE("MyFirstFSMController_TPPickPlace6D", MyFirstFSMController_TPPickPlace6D)
