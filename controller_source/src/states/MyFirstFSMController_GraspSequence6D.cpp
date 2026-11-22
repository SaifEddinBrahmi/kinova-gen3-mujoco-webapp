#include "MyFirstFSMController_GraspSequence6D.h"
#include "PlanarAdmittanceUtils.h"

#include "../MyFirstFSMController.h"

#include <mc_rtc/DataStore.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc_ros/ros.h>
#include <mc_tasks/EndEffectorTask.h>
#include <mc_tasks/PostureTask.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

void MyFirstFSMController_GraspSequence6D::configure(const mc_rtc::Configuration & config)
{
  config("body", body_name_);
  config("pregrasp_pose_topic", pregrasp_pose_topic_);
  config("grasp_pose_topic", grasp_pose_topic_);
  config("payload_topic", payload_topic_);
  config("open_topic", open_topic_);
  config("close_command_topic", close_command_topic_);
  config("start_topic", start_topic_);
  config("close_topic", close_topic_);
  config("reset_topic", reset_topic_);
  config("co_manipulation_start_topic", co_manipulation_start_topic_);
  config("go_home_topic", go_home_topic_);
  config("reached_topic", reached_topic_);
  config("done_topic", done_topic_);
  config("status_topic", status_topic_);
  config("motion_allowed_topic", motion_allowed_topic_);
  config("payload_force_sensor", payload_force_sensor_name_);
  config("left_knuckle_joint", left_knuckle_joint_);
  config("right_knuckle_joint", right_knuckle_joint_);
  config("gripper_max_close_rad", gripper_max_close_rad_);
  config("ee_stiffness", ee_stiffness_);
  config("ee_weight", ee_weight_);
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
  config("pregrasp_step_m", pregrasp_step_m_);
  config("approach_step_m", approach_step_m_);
  config("lift_step_m", lift_step_m_);
  config("max_orientation_step_rad", max_orientation_step_rad_);
  config("position_threshold_m", position_threshold_m_);
  config("orientation_threshold_rad", orientation_threshold_rad_);
  config("open_hold_s", open_hold_s_);
  config("pregrasp_hold_s", pregrasp_hold_s_);
  config("grasp_settle_s", grasp_settle_s_);
  config("close_hold_s", close_hold_s_);
  config("phase_timeout_s", phase_timeout_s_);
  config("motion_allowed_timeout_s", motion_allowed_timeout_s_);
  config("post_lift_stable_hold_s", post_lift_stable_hold_s_);
  config("post_lift_max_joint_speed_rad_s", post_lift_max_joint_speed_rad_s_);
  config("post_lift_max_translation_variation_m", post_lift_max_translation_variation_m_);
  config("post_lift_max_orientation_variation_rad", post_lift_max_orientation_variation_rad_);
  config("close_command", close_command_);
  config("auto_start", auto_start_);
  config("require_close_confirmation", require_close_confirmation_);
  config("require_dynamic_close_command", require_dynamic_close_command_);
  config("fully_open_before_approach", fully_open_before_approach_);
  config("auto_start_co_manipulation_after_lift", auto_start_co_manipulation_after_lift_);
  config("payload_required_for_native_admittance", payload_required_for_native_admittance_);
  config("require_motion_allowed", require_motion_allowed_);
  config("lift_vector", lift_vector_);
  config("grasp_to_ee_xyz", grasp_to_ee_xyz_);
  config("grasp_to_ee_rpy", grasp_to_ee_rpy_);
}

void MyFirstFSMController_GraspSequence6D::publishReached(bool reached)
{
  if(!reached_pub_) { return; }
  std_msgs::msg::Bool msg;
  msg.data = reached;
  reached_pub_->publish(msg);
}

void MyFirstFSMController_GraspSequence6D::publishDone(bool done)
{
  if(!done_pub_) { return; }
  std_msgs::msg::Bool msg;
  msg.data = done;
  done_pub_->publish(msg);
}

void MyFirstFSMController_GraspSequence6D::publishStatus(const std::string & status)
{
  if(!status_pub_) { return; }
  std_msgs::msg::String msg;
  msg.data = status;
  status_pub_->publish(msg);
}

const char * MyFirstFSMController_GraspSequence6D::phaseName(Phase phase) const
{
  switch(phase)
  {
    case Phase::WAIT_GOAL:
      return "WAIT_GOAL";
    case Phase::MOVE_PREGRASP_POSE:
      return "MOVE_PREGRASP_POSE";
    case Phase::HOLD_PREGRASP:
      return "HOLD_PREGRASP";
    case Phase::OPEN:
      return "OPEN";
    case Phase::APPROACH_POSE:
      return "APPROACH_POSE";
    case Phase::WAIT_CLOSE_APPROVAL:
      return "WAIT_CLOSE_APPROVAL";
    case Phase::CLOSE:
      return "CLOSE";
    case Phase::LIFT_POSE:
      return "LIFT_POSE";
    case Phase::POST_LIFT_SETTLE:
      return "POST_LIFT_SETTLE";
    case Phase::HOLD:
      return "HOLD";
    case Phase::ERROR:
      return "ERROR";
  }
  return "UNKNOWN";
}

void MyFirstFSMController_GraspSequence6D::setPhase(Phase phase, const std::string & status)
{
  phase_ = phase;
  phase_start_time_ = Clock::now();
  wait_log_counter_ = 0;
  move_log_counter_ = 0;
  safety_hold_log_counter_ = 0;
  have_motion_allowed_ = false;
  motion_allowed_ = false;
  motion_allowed_time_ = Clock::now();
  const std::string message = status.empty() ? phaseName(phase_) : status;
  publishStatus(message);
  mc_rtc::log::info("GraspSequence6D: {}", message);
}

double MyFirstFSMController_GraspSequence6D::phaseElapsed() const
{
  const auto elapsed = Clock::now() - phase_start_time_;
  return std::chrono::duration<double>(elapsed).count();
}

Eigen::Quaterniond MyFirstFSMController_GraspSequence6D::rpyToQuaternion(const Eigen::Vector3d & rpy) const
{
  const Eigen::AngleAxisd roll(rpy.x(), Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch(rpy.y(), Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd yaw(rpy.z(), Eigen::Vector3d::UnitZ());
  Eigen::Quaterniond q = yaw * pitch * roll;
  q.normalize();
  return q;
}

MyFirstFSMController_GraspSequence6D::TargetPose
MyFirstFSMController_GraspSequence6D::applyGraspToEe(const TargetPose & grasp_pose) const
{
  TargetPose target = grasp_pose;
  const Eigen::Quaterniond grasp_to_ee_q = rpyToQuaternion(grasp_to_ee_rpy_);
  target.position = grasp_pose.position + grasp_pose.orientation * grasp_to_ee_xyz_;
  target.orientation = grasp_pose.orientation * grasp_to_ee_q;
  target.orientation.normalize();
  return target;
}

bool MyFirstFSMController_GraspSequence6D::poseMsgToTarget(const geometry_msgs::msg::PoseStamped & msg,
                                                          TargetPose & target,
                                                          TargetPose * tcp_pose)
{
  Eigen::Quaterniond q(msg.pose.orientation.w,
                       msg.pose.orientation.x,
                       msg.pose.orientation.y,
                       msg.pose.orientation.z);
  if(q.norm() < 1e-9)
  {
    mc_rtc::log::warning("GraspSequence6D: rejected pose with zero quaternion");
    return false;
  }
  q.normalize();

  TargetPose grasp_pose;
  grasp_pose.position = Eigen::Vector3d(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
  grasp_pose.orientation = q;
  grasp_pose.frame_id = msg.header.frame_id;
  if(tcp_pose) { *tcp_pose = grasp_pose; }
  target = applyGraspToEe(grasp_pose);
  return true;
}

bool MyFirstFSMController_GraspSequence6D::inputsReady() const
{
  return pregraspReady() && finalGraspReady();
}

bool MyFirstFSMController_GraspSequence6D::pregraspReady() const
{
  return have_pregrasp_pose_;
}

bool MyFirstFSMController_GraspSequence6D::finalGraspReady() const
{
  const bool close_command_ready = have_close_command_ || !require_dynamic_close_command_;
  return have_grasp_pose_ && have_open_command_ && close_command_ready && (auto_start_ || start_requested_);
}

void MyFirstFSMController_GraspSequence6D::applyGripperCommand(double command, const std::string & reason)
{
  const double clamped = std::clamp(command, 0.0, 1.0);
  if(!posture_task_)
  {
    mc_rtc::log::warning("GraspSequence6D: no posture task, cannot apply gripper {}", reason);
    return;
  }
  if(!gripper_available_)
  {
    mc_rtc::log::warning("GraspSequence6D: no Robotiq gripper joints found, ignoring gripper {}", reason);
    return;
  }

  const double left = clamped * gripper_max_close_rad_;
  const double right = -left;
  posture_task_->target({{left_knuckle_joint_, {left}}, {right_knuckle_joint_, {right}}});
  mc_rtc::log::info("GraspSequence6D: gripper {} cmd={:.3f} -> {}={:.3f} rad, {}={:.3f} rad",
                    reason,
                    clamped,
                    left_knuckle_joint_,
                    left,
                    right_knuckle_joint_,
                    right);
}

bool MyFirstFSMController_GraspSequence6D::stepTowardPose(const TargetPose & target, double max_position_step)
{
  Eigen::Vector3d delta = target.position - commanded_pose_.position;
  const double dn = delta.norm();
  if(dn > max_position_step && dn > 1e-9)
  {
    commanded_pose_.position += (max_position_step / dn) * delta;
  }
  else
  {
    commanded_pose_.position = target.position;
  }

  const double angle = commanded_pose_.orientation.angularDistance(target.orientation);
  if(angle > max_orientation_step_rad_ && angle > 1e-9)
  {
    const double ratio = std::clamp(max_orientation_step_rad_ / angle, 0.0, 1.0);
    commanded_pose_.orientation = commanded_pose_.orientation.slerp(ratio, target.orientation);
  }
  else
  {
    commanded_pose_.orientation = target.orientation;
  }
  commanded_pose_.orientation.normalize();

  ee_task_->set_ef_pose(sva::PTransformd(commanded_pose_.orientation.toRotationMatrix().transpose(),
                                         commanded_pose_.position));
  return dn <= max_position_step && angle <= max_orientation_step_rad_;
}

bool MyFirstFSMController_GraspSequence6D::poseReached(mc_control::fsm::Controller & ctl,
                                                       const TargetPose & target) const
{
  const auto & actual_pose = ctl.robot().bodyPosW(body_name_);
  const Eigen::Vector3d actual_pos = actual_pose.translation();
  Eigen::Quaterniond actual_q(actual_pose.rotation().transpose());
  actual_q.normalize();
  const double pos_err = (actual_pos - target.position).norm();
  const double ori_err = actual_q.angularDistance(target.orientation);
  return pos_err < position_threshold_m_ && ori_err < orientation_threshold_rad_;
}

void MyFirstFSMController_GraspSequence6D::holdCurrentPose(mc_control::fsm::Controller & ctl)
{
  const auto & current_pose = ctl.robot().bodyPosW(body_name_);
  commanded_pose_.position = current_pose.translation();
  commanded_pose_.orientation = Eigen::Quaterniond(current_pose.rotation().transpose());
  commanded_pose_.orientation.normalize();
  ee_task_->set_ef_pose(current_pose);
}

bool MyFirstFSMController_GraspSequence6D::motionAllowed() const
{
  if(!require_motion_allowed_) { return true; }
  if(!have_motion_allowed_ || !motion_allowed_) { return false; }
  if(motion_allowed_timeout_s_ <= 0.0) { return true; }
  const double age = std::chrono::duration<double>(Clock::now() - motion_allowed_time_).count();
  return age <= motion_allowed_timeout_s_;
}

std::string MyFirstFSMController_GraspSequence6D::motionAllowedReason() const
{
  if(!require_motion_allowed_) { return "safety heartbeat disabled"; }
  if(!have_motion_allowed_) { return "waiting for safety heartbeat"; }
  if(!motion_allowed_) { return "perception reported motion blocked"; }
  const double age = std::chrono::duration<double>(Clock::now() - motion_allowed_time_).count();
  if(motion_allowed_timeout_s_ > 0.0 && age > motion_allowed_timeout_s_)
  {
    return "safety heartbeat stale";
  }
  return "motion allowed";
}

std::uint64_t MyFirstFSMController_GraspSequence6D::stampNanoseconds(
    const builtin_interfaces::msg::Time & stamp)
{
  if(stamp.sec < 0) { return 0; }
  return static_cast<std::uint64_t>(stamp.sec) * 1000000000ULL
         + static_cast<std::uint64_t>(stamp.nanosec);
}

bool MyFirstFSMController_GraspSequence6D::payloadMatchesGrasp(std::string & reason) const
{
  if(!have_payload_)
  {
    reason = "waiting for synchronized payload profile";
    return false;
  }
  if(!std::isfinite(payload_mass_kg_) || payload_mass_kg_ <= 0.0)
  {
    reason = "payload mass is not configured; set the measured mean mass";
    return false;
  }
  if(!planar_admittance::synchronizedPayloadStamp(grasp_stamp_ns_, payload_stamp_ns_))
  {
    reason = "payload and selected grasp timestamps do not match";
    return false;
  }
  if(!payload_com_tcp_m_.allFinite() || !payload_inertia_tcp_.allFinite())
  {
    reason = "payload contains non-finite COM or inertia values";
    return false;
  }
  if((payload_inertia_tcp_ - payload_inertia_tcp_.transpose()).norm() > 1e-9
     || payload_inertia_tcp_.diagonal().minCoeff() <= 0.0)
  {
    reason = "payload inertia is not a valid positive symmetric tensor";
    return false;
  }
  return true;
}

bool MyFirstFSMController_GraspSequence6D::preparePayloadForAdmittance(
    mc_control::fsm::Controller & ctl,
    std::string & reason)
{
  if(!payloadMatchesGrasp(reason)) { return false; }
  if(!ctl.realRobot().hasBody(body_name_))
  {
    reason = "measured end-effector body is unavailable for payload transform";
    return false;
  }
  if(!ctl.realRobot().hasForceSensor(payload_force_sensor_name_))
  {
    reason = "payload tool frame force sensor is unavailable";
    return false;
  }

  const auto & ee_pose = ctl.realRobot().bodyPosW(body_name_);
  const Eigen::Matrix3d rotation_world_ee = ee_pose.rotation().transpose();
  const Eigen::Quaterniond grasp_to_ee_q = rpyToQuaternion(grasp_to_ee_rpy_);
  const Eigen::Matrix3d rotation_world_tcp =
      rotation_world_ee * grasp_to_ee_q.toRotationMatrix().transpose();
  const Eigen::Vector3d position_world_tcp =
      ee_pose.translation() - rotation_world_tcp * grasp_to_ee_xyz_;

  const auto & force_sensor = ctl.realRobot().forceSensor(payload_force_sensor_name_);
  const sva::PTransformd sensor_pose = force_sensor.X_0_f(ctl.realRobot());
  const Eigen::Matrix3d rotation_world_tool = sensor_pose.rotation().transpose();
  const Eigen::Vector3d position_world_tool = sensor_pose.translation();

  const auto transformed = planar_admittance::transformPayloadTcpToTool(
      rotation_world_tcp, position_world_tcp,
      rotation_world_tool, position_world_tool,
      payload_com_tcp_m_, payload_inertia_tcp_);
  const Eigen::Vector3d & com_tool = transformed.com_tool_m;
  const Eigen::Matrix3d & inertia_tool = transformed.inertia_tool_kg_m2;

  if(!com_tool.allFinite() || !inertia_tool.allFinite())
  {
    reason = "TCP-to-tool payload transform produced non-finite values";
    return false;
  }

  auto & datastore = ctl.datastore();
  if(datastore.has("GraspSequence::PayloadMass"))
  {
    datastore.assign<double>("GraspSequence::PayloadMass", payload_mass_kg_);
    datastore.assign<Eigen::Vector3d>("GraspSequence::PayloadCoMTool", com_tool);
    datastore.assign<Eigen::Matrix3d>("GraspSequence::PayloadInertiaTool", inertia_tool);
    datastore.assign<std::uint64_t>("GraspSequence::PayloadStamp", payload_stamp_ns_);
    datastore.assign<bool>("GraspSequence::PayloadValid", true);
  }
  else
  {
    datastore.make<double>("GraspSequence::PayloadMass", payload_mass_kg_);
    datastore.make<Eigen::Vector3d>("GraspSequence::PayloadCoMTool", com_tool);
    datastore.make<Eigen::Matrix3d>("GraspSequence::PayloadInertiaTool", inertia_tool);
    datastore.make<std::uint64_t>("GraspSequence::PayloadStamp", payload_stamp_ns_);
    datastore.make<bool>("GraspSequence::PayloadValid", true);
  }
  reason = "payload transformed from selected TCP to Kortex tool frame";
  return true;
}

double MyFirstFSMController_GraspSequence6D::maximumArmJointSpeed(
    const mc_control::fsm::Controller & ctl) const
{
  const auto & robot = ctl.realRobot();
  double maximum = 0.0;
  bool found = false;
  for(const auto & joint_name : robot.refJointOrder())
  {
    if(joint_name.find("robotiq_85_") != std::string::npos) { continue; }
    const int index = robot.jointIndexByName(joint_name);
    if(index < 0 || index >= static_cast<int>(robot.mbc().alpha.size())
       || robot.mbc().alpha[static_cast<size_t>(index)].empty())
    {
      continue;
    }
    maximum = std::max(
        maximum, std::abs(robot.mbc().alpha[static_cast<size_t>(index)][0]));
    found = true;
  }
  return found ? maximum : std::numeric_limits<double>::infinity();
}

void MyFirstFSMController_GraspSequence6D::resetPostLiftStability(
    const mc_control::fsm::Controller & ctl,
    const std::string & reason)
{
  post_lift_reference_pose_ = ctl.realRobot().bodyPosW(body_name_);
  post_lift_stable_since_ = Clock::now();
  post_lift_stable_duration_ = 0.0;
  post_lift_waiting_reason_ = reason;
}

bool MyFirstFSMController_GraspSequence6D::updatePostLiftStability(
    const mc_control::fsm::Controller & ctl)
{
  const auto & measured_pose = ctl.realRobot().bodyPosW(body_name_);
  post_lift_max_joint_speed_ = maximumArmJointSpeed(ctl);
  post_lift_translation_variation_ =
      (measured_pose.translation() - post_lift_reference_pose_.translation()).norm();
  Eigen::Quaterniond reference_q(post_lift_reference_pose_.rotation().transpose());
  Eigen::Quaterniond measured_q(measured_pose.rotation().transpose());
  reference_q.normalize();
  measured_q.normalize();
  post_lift_orientation_variation_ = reference_q.angularDistance(measured_q);

  std::string violation;
  if(!motionAllowed()) { violation = motionAllowedReason(); }
  else if(post_lift_max_joint_speed_ >= post_lift_max_joint_speed_rad_s_)
  {
    violation = "arm is still moving";
  }
  else if(post_lift_translation_variation_ >= post_lift_max_translation_variation_m_)
  {
    violation = "end-effector translation is still settling";
  }
  else if(post_lift_orientation_variation_ >= post_lift_max_orientation_variation_rad_)
  {
    violation = "end-effector orientation is still settling";
  }

  if(!violation.empty())
  {
    resetPostLiftStability(ctl, violation);
    return false;
  }

  post_lift_stable_duration_ =
      std::chrono::duration<double>(Clock::now() - post_lift_stable_since_).count();
  post_lift_waiting_reason_ = "stable hold in progress";
  return post_lift_stable_duration_ >= post_lift_stable_hold_s_;
}

void MyFirstFSMController_GraspSequence6D::resetSequence(const std::string & reason)
{
  have_pregrasp_pose_ = false;
  have_grasp_pose_ = false;
  have_payload_ = false;
  grasp_stamp_ns_ = 0;
  payload_stamp_ns_ = 0;
  have_open_command_ = false;
  have_close_command_ = false;
  start_requested_ = false;
  close_requested_ = false;
  reset_requested_ = false;
  co_manipulation_requested_.store(false);
  open_applied_ = false;
  close_applied_ = false;
  wait_log_counter_ = 0;
  publishReached(true);
  publishDone(false);
  setPhase(Phase::WAIT_GOAL, "WAIT_GOAL: reset - " + reason);
}

void MyFirstFSMController_GraspSequence6D::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);

  const auto & current_pose = ctl.robot().bodyPosW(body_name_);
  commanded_pose_.position = current_pose.translation();
  commanded_pose_.orientation = Eigen::Quaterniond(current_pose.rotation().transpose());
  commanded_pose_.orientation.normalize();

  ee_task_ = std::make_shared<mc_tasks::EndEffectorTask>(
      body_name_, ctl.robots(), ctl.robot().robotIndex(), ee_stiffness_, ee_weight_);
  ctl.solver().addTask(ee_task_);
  ee_task_->set_ef_pose(current_pose);

  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  const auto & joint_index_by_name = ctl.robot().mb().jointIndexByName();
  gripper_available_ = joint_index_by_name.count(left_knuckle_joint_) != 0
                       && joint_index_by_name.count(right_knuckle_joint_) != 0;
  if(posture_task_)
  {
    if(gripper_available_)
    {
      posture_task_->selectActiveJoints(ctl.solver(), {left_knuckle_joint_, right_knuckle_joint_});
    }
    else
    {
      posture_task_->selectActiveJoints(ctl.solver(), {});
      mc_rtc::log::warning("GraspSequence6D: no Robotiq gripper joints found; pose motion remains enabled");
    }
    posture_task_->stiffness(posture_stiffness_);
    posture_task_->weight(posture_weight_);
  }
  else
  {
    mc_rtc::log::warning("GraspSequence6D: no posture task; gripper commands disabled");
  }

  have_pregrasp_pose_ = false;
  have_grasp_pose_ = false;
  have_payload_ = false;
  grasp_stamp_ns_ = 0;
  payload_stamp_ns_ = 0;
  have_open_command_ = false;
  have_close_command_ = false;
  start_requested_ = false;
  close_requested_ = false;
  reset_requested_ = false;
  co_manipulation_requested_.store(false);
  go_home_ = false;
  open_applied_ = false;
  close_applied_ = false;
  wait_log_counter_ = 0;
  move_log_counter_ = 0;
  open_command_ = 0.0;
  requested_close_command_ = close_command_;
  post_lift_waiting_reason_ = "not started";
  post_lift_max_joint_speed_ = 0.0;
  post_lift_translation_variation_ = 0.0;
  post_lift_orientation_variation_ = 0.0;
  post_lift_stable_duration_ = 0.0;

  auto & datastore = ctl.datastore();
  if(datastore.has("GraspSequence::PayloadValid"))
  {
    datastore.assign<bool>("GraspSequence::PayloadValid", false);
  }
  else
  {
    datastore.make<double>("GraspSequence::PayloadMass", 0.0);
    datastore.make<Eigen::Vector3d>("GraspSequence::PayloadCoMTool", Eigen::Vector3d::Zero());
    datastore.make<Eigen::Matrix3d>("GraspSequence::PayloadInertiaTool", Eigen::Matrix3d::Zero());
    datastore.make<std::uint64_t>("GraspSequence::PayloadStamp", 0);
    datastore.make<bool>("GraspSequence::PayloadValid", false);
  }

  auto nh = mc_rtc::ROSBridge::get_node_handle();
  if(nh)
  {
    reached_pub_ = nh->create_publisher<std_msgs::msg::Bool>(reached_topic_, 10);
    done_pub_ = nh->create_publisher<std_msgs::msg::Bool>(done_topic_, 10);
    status_pub_ = nh->create_publisher<std_msgs::msg::String>(status_topic_, 10);

    pregrasp_pose_sub_ = nh->create_subscription<geometry_msgs::msg::PoseStamped>(
        pregrasp_pose_topic_, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
          if(have_pregrasp_pose_) { return; }
          if(poseMsgToTarget(*msg, pregrasp_pose_))
          {
            have_pregrasp_pose_ = true;
            mc_rtc::log::info("GraspSequence6D: received pregrasp TCP -> EE target ({:.3f}, {:.3f}, {:.3f})",
                              pregrasp_pose_.position.x(),
                              pregrasp_pose_.position.y(),
                              pregrasp_pose_.position.z());
          }
        });

    grasp_pose_sub_ = nh->create_subscription<geometry_msgs::msg::PoseStamped>(
        grasp_pose_topic_, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
          if(have_grasp_pose_) { return; }
          if(poseMsgToTarget(*msg, grasp_pose_, &grasp_tcp_pose_))
          {
            have_grasp_pose_ = true;
            grasp_stamp_ns_ = stampNanoseconds(msg->header.stamp);
            mc_rtc::log::info("GraspSequence6D: received grasp TCP -> EE target ({:.3f}, {:.3f}, {:.3f})",
                              grasp_pose_.position.x(),
                              grasp_pose_.position.y(),
                              grasp_pose_.position.z());
          }
        });

    const auto payload_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    payload_sub_ = nh->create_subscription<geometry_msgs::msg::InertiaStamped>(
        payload_topic_, payload_qos,
        [this](const geometry_msgs::msg::InertiaStamped::SharedPtr msg)
        {
          payload_mass_kg_ = msg->inertia.m;
          payload_com_tcp_m_ = Eigen::Vector3d(
              msg->inertia.com.x, msg->inertia.com.y, msg->inertia.com.z);
          payload_inertia_tcp_ << msg->inertia.ixx, msg->inertia.ixy, msg->inertia.ixz,
                                  msg->inertia.ixy, msg->inertia.iyy, msg->inertia.iyz,
                                  msg->inertia.ixz, msg->inertia.iyz, msg->inertia.izz;
          payload_stamp_ns_ = stampNanoseconds(msg->header.stamp);
          have_payload_ = true;
          mc_rtc::log::info(
              "GraspSequence6D: received payload mass={:.6f} kg, stamp={}",
              payload_mass_kg_, payload_stamp_ns_);
        });

    open_sub_ = nh->create_subscription<std_msgs::msg::Float64>(
        open_topic_, 10,
        [this](const std_msgs::msg::Float64::SharedPtr msg)
        {
          if(have_open_command_) { return; }
          if(!std::isfinite(msg->data) || msg->data < 0.0 || msg->data > 1.0)
          {
            mc_rtc::log::warning("GraspSequence6D: rejected invalid open command {}", msg->data);
            return;
          }
          open_command_ = std::clamp(msg->data, 0.0, 1.0);
          have_open_command_ = true;
          mc_rtc::log::info("GraspSequence6D: received open command {:.3f}", open_command_);
        });

    close_command_sub_ = nh->create_subscription<std_msgs::msg::Float64>(
        close_command_topic_, 10,
        [this](const std_msgs::msg::Float64::SharedPtr msg)
        {
          if(have_close_command_) { return; }
          if(!std::isfinite(msg->data) || msg->data < 0.0 || msg->data > 1.0)
          {
            mc_rtc::log::warning("GraspSequence6D: rejected invalid close command {}", msg->data);
            return;
          }
          requested_close_command_ = msg->data;
          have_close_command_ = true;
          mc_rtc::log::info("GraspSequence6D: received dynamic close command {:.3f}",
                            requested_close_command_);
        });

    start_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        start_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data)
          {
            start_requested_ = true;
            mc_rtc::log::info("GraspSequence6D: start requested");
          }
        });

    close_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        close_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(!msg->data) { return; }
          if(phase_ == Phase::WAIT_CLOSE_APPROVAL)
          {
            close_requested_ = true;
            mc_rtc::log::info("GraspSequence6D: close confirmed by operator");
          }
          else
          {
            mc_rtc::log::warning(
                "GraspSequence6D: close command ignored in phase {}; wait for WAIT_CLOSE_APPROVAL",
                phaseName(phase_));
          }
        });

    reset_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        reset_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data) { reset_requested_ = true; }
        });

    co_manipulation_start_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        co_manipulation_start_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data) { co_manipulation_requested_.store(true); }
        });

    go_home_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        go_home_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data)
          {
            go_home_ = true;
            mc_rtc::log::info("GraspSequence6D: /go_home received");
          }
        });

    motion_allowed_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        motion_allowed_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          have_motion_allowed_ = true;
          motion_allowed_ = msg->data;
          motion_allowed_time_ = Clock::now();
        });

    mc_rtc::log::info(
        "GraspSequence6D: listening on '{}', '{}', '{}', '{}', '{}', '{}', '{}', '{}', '{}', and '{}'",
        pregrasp_pose_topic_,
        grasp_pose_topic_,
        payload_topic_,
        open_topic_,
        close_command_topic_,
        start_topic_,
        close_topic_,
        reset_topic_,
        co_manipulation_start_topic_,
        go_home_topic_);
    if(require_motion_allowed_)
    {
      mc_rtc::log::info("GraspSequence6D: safety heartbeat required on '{}' (timeout {:.3f}s)",
                        motion_allowed_topic_,
                        motion_allowed_timeout_s_);
    }
  }
  else
  {
    mc_rtc::log::warning("GraspSequence6D: ROS not available");
  }

  publishReached(true);
  publishDone(false);
  ctl.logger().addLogEntry(
      "grasp_post_lift_max_joint_speed_rad_s", this,
      [this]() { return post_lift_max_joint_speed_; });
  ctl.logger().addLogEntry(
      "grasp_post_lift_translation_variation_m", this,
      [this]() { return post_lift_translation_variation_; });
  ctl.logger().addLogEntry(
      "grasp_post_lift_orientation_variation_rad", this,
      [this]() { return post_lift_orientation_variation_; });
  ctl.logger().addLogEntry(
      "grasp_post_lift_stable_duration_s", this,
      [this]() { return post_lift_stable_duration_; });
  ctl.logger().addLogEntry(
      "grasp_payload_mass_kg", this,
      [this]() { return payload_mass_kg_; });
  ctl.gui()->addElement(
      {"Grasp Sequence"},
      mc_rtc::gui::Label("Phase", [this]() { return std::string(phaseName(phase_)); }),
      mc_rtc::gui::Label("Post-lift wait", [this]() { return post_lift_waiting_reason_; }),
      mc_rtc::gui::Label(
          "Joint speed / translation / rotation",
          [this]()
          {
            std::ostringstream out;
            out << post_lift_max_joint_speed_ << " rad/s / "
                << post_lift_translation_variation_ << " m / "
                << post_lift_orientation_variation_ << " rad";
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Stable hold", [this]() { return std::to_string(post_lift_stable_duration_) + " s"; }),
      mc_rtc::gui::Label(
          "Payload",
          [this]()
          {
            std::string reason;
            if(payloadMatchesGrasp(reason))
            {
              return std::to_string(payload_mass_kg_) + " kg; synchronized";
            }
            return reason;
          }));
  setPhase(Phase::WAIT_GOAL, "WAIT_GOAL");
}

bool MyFirstFSMController_GraspSequence6D::run(mc_control::fsm::Controller & ctl_)
{
  if(reset_requested_)
  {
    if(ctl_.datastore().has("GraspSequence::PayloadValid"))
    {
      ctl_.datastore().assign<bool>("GraspSequence::PayloadValid", false);
    }
    resetSequence("ROS reset");
    holdCurrentPose(ctl_);
    return false;
  }

  if(go_home_)
  {
    publishReached(true);
    publishStatus("GO_HOME");
    output("DONE");
    return true;
  }

  if(!ee_task_) { return false; }

  if(co_manipulation_requested_.exchange(false))
  {
    if(phase_ == Phase::HOLD)
    {
      std::string payload_reason;
      if(payload_required_for_native_admittance_
         && !preparePayloadForAdmittance(ctl_, payload_reason))
      {
        publishStatus("HOLD: admittance blocked - " + payload_reason);
        mc_rtc::log::warning(
            "GraspSequence6D: co-manipulation request blocked - {}", payload_reason);
        return false;
      }
      publishStatus("CO_MANIPULATION: operator approved post-lift admittance");
      output("CO_MANIPULATION");
      return true;
    }
    mc_rtc::log::warning("GraspSequence6D: ignored co-manipulation request in phase {}",
                         phaseName(phase_));
  }

  const bool active_sequence_phase = phase_ != Phase::WAIT_GOAL
                                     && phase_ != Phase::POST_LIFT_SETTLE
                                     && phase_ != Phase::HOLD
                                     && phase_ != Phase::ERROR;
  if(active_sequence_phase && !motionAllowed())
  {
    holdCurrentPose(ctl_);
    phase_start_time_ = Clock::now();
    publishReached(false);
    if(++safety_hold_log_counter_ >= 100)
    {
      safety_hold_log_counter_ = 0;
      const std::string reason = motionAllowedReason();
      publishStatus("SAFETY_HOLD: " + reason);
      mc_rtc::log::warning("GraspSequence6D: holding current pose - {}", reason);
    }
    return false;
  }
  safety_hold_log_counter_ = 0;

  const bool motion_phase = phase_ == Phase::MOVE_PREGRASP_POSE
                            || phase_ == Phase::APPROACH_POSE
                            || phase_ == Phase::LIFT_POSE;
  if(motion_phase && phaseElapsed() > phase_timeout_s_)
  {
    holdCurrentPose(ctl_);
    publishReached(true);
    publishDone(false);
    setPhase(Phase::ERROR, std::string("ERROR: timeout in ") + phaseName(phase_));
    return false;
  }

  switch(phase_)
  {
    case Phase::WAIT_GOAL:
    {
      if(pregraspReady() && motionAllowed())
      {
        publishDone(false);
        publishReached(false);
        commanded_pose_.position = ctl_.robot().bodyPosW(body_name_).translation();
        commanded_pose_.orientation = Eigen::Quaterniond(ctl_.robot().bodyPosW(body_name_).rotation().transpose());
        commanded_pose_.orientation.normalize();
        open_applied_ = false;
        close_applied_ = false;
        setPhase(Phase::MOVE_PREGRASP_POSE, "MOVE_PREGRASP_POSE: pregrasp");
      }
      else if(++wait_log_counter_ >= 200)
      {
        wait_log_counter_ = 0;
        const std::string wait_reason = pregraspReady() ? motionAllowedReason() : "waiting for pregrasp pose";
        publishStatus("WAIT_GOAL: " + wait_reason);
        mc_rtc::log::warning("GraspSequence6D: WAIT_GOAL - {}", wait_reason);
      }
      return false;
    }

    case Phase::MOVE_PREGRASP_POSE:
    {
      stepTowardPose(pregrasp_pose_, pregrasp_step_m_);
      if(poseReached(ctl_, pregrasp_pose_))
      {
        holdCurrentPose(ctl_);
        publishReached(true);
        setPhase(Phase::HOLD_PREGRASP, "HOLD_PREGRASP: pregrasp reached");
      }
      return false;
    }

    case Phase::HOLD_PREGRASP:
    {
      holdCurrentPose(ctl_);
      if(phaseElapsed() < pregrasp_hold_s_) { return false; }
      if(finalGraspReady())
      {
        publishReached(false);
        setPhase(Phase::OPEN, "OPEN: robot-feasible grasp ready");
      }
      else if(++wait_log_counter_ >= 200)
      {
        wait_log_counter_ = 0;
        publishStatus("HOLD_PREGRASP: waiting for robot-feasible grasp and open command");
        mc_rtc::log::warning("GraspSequence6D: at pregrasp, waiting for final grasp inputs "
                             "(grasp={}, open={}, dynamic_close={}, auto_start={}, start={})",
                             have_grasp_pose_,
                             have_open_command_,
                             have_close_command_,
                             auto_start_,
                             start_requested_);
      }
      return false;
    }

    case Phase::OPEN:
    {
      if(!open_applied_)
      {
        applyGripperCommand(fully_open_before_approach_ ? 0.0 : open_command_,
                            fully_open_before_approach_ ? "fully open before approach"
                                                        : "width-based pre-open");
        open_applied_ = true;
      }
      if(phaseElapsed() >= open_hold_s_)
      {
        setPhase(Phase::APPROACH_POSE, "APPROACH_POSE");
      }
      return false;
    }

    case Phase::APPROACH_POSE:
    {
      stepTowardPose(grasp_pose_, approach_step_m_);
      if(poseReached(ctl_, grasp_pose_))
      {
        publishReached(true);
        setPhase(Phase::WAIT_CLOSE_APPROVAL,
                 require_close_confirmation_
                     ? "WAIT_CLOSE_APPROVAL: grasp reached; verify stop, then publish /grasp_sequence/close"
                     : "WAIT_CLOSE_APPROVAL: grasp reached; waiting for settle time");
      }
      return false;
    }

    case Phase::WAIT_CLOSE_APPROVAL:
    {
      // Keep commanding the exact final grasp pose. If the robot leaves the
      // target tolerance, restart the continuous settle interval.
      stepTowardPose(grasp_pose_, approach_step_m_);
      if(!poseReached(ctl_, grasp_pose_))
      {
        phase_start_time_ = Clock::now();
        publishReached(false);
        return false;
      }
      publishReached(true);
      if(phaseElapsed() < grasp_settle_s_) { return false; }
      if(require_close_confirmation_ && !close_requested_)
      {
        if(++wait_log_counter_ >= 200)
        {
          wait_log_counter_ = 0;
          publishStatus("WAIT_CLOSE_APPROVAL: publish /grasp_sequence/close=true");
        }
        return false;
      }
      holdCurrentPose(ctl_);
      setPhase(Phase::CLOSE, "CLOSE: operator confirmed after grasp settled");
      return false;
    }

    case Phase::CLOSE:
    {
      if(!close_applied_)
      {
        const double command = have_close_command_ ? requested_close_command_ : close_command_;
        applyGripperCommand(command, have_close_command_ ? "width-minus-margin close" : "fallback close");
        close_applied_ = true;
      }
      if(phaseElapsed() >= close_hold_s_)
      {
        lift_pose_ = grasp_pose_;
        lift_pose_.position += lift_vector_;
        setPhase(Phase::LIFT_POSE, "LIFT_POSE");
      }
      return false;
    }

    case Phase::LIFT_POSE:
    {
      stepTowardPose(lift_pose_, lift_step_m_);
      if(poseReached(ctl_, lift_pose_))
      {
        stepTowardPose(lift_pose_, lift_step_m_);
        publishReached(true);
        publishDone(true);
        setPhase(Phase::POST_LIFT_SETTLE, "POST_LIFT_SETTLE: holding the exact lift pose");
        resetPostLiftStability(ctl_, "waiting for stable post-lift hold");
      }
      return false;
    }

    case Phase::POST_LIFT_SETTLE:
    {
      stepTowardPose(lift_pose_, lift_step_m_);
      if(!updatePostLiftStability(ctl_))
      {
        if(++wait_log_counter_ >= 100)
        {
          wait_log_counter_ = 0;
          publishStatus(
              "POST_LIFT_SETTLE: " + post_lift_waiting_reason_
              + "; qdot=" + std::to_string(post_lift_max_joint_speed_)
              + " rad/s, dpos=" + std::to_string(post_lift_translation_variation_)
              + " m, drot=" + std::to_string(post_lift_orientation_variation_) + " rad");
        }
        return false;
      }

      std::string payload_reason;
      const bool payload_ready = preparePayloadForAdmittance(ctl_, payload_reason);
      if(auto_start_co_manipulation_after_lift_)
      {
        if(payload_required_for_native_admittance_ && !payload_ready)
        {
          post_lift_waiting_reason_ = payload_reason;
          if(++wait_log_counter_ >= 100)
          {
            wait_log_counter_ = 0;
            publishStatus("POST_LIFT_SETTLE: stable; admittance blocked - " + payload_reason);
          }
          return false;
        }
        publishStatus("CO_MANIPULATION: stable lift and synchronized payload confirmed");
        output("CO_MANIPULATION");
        return true;
      }

      setPhase(
          Phase::HOLD,
          payload_ready
              ? "HOLD: stable grasp and payload ready; waiting for /co_manipulation/start or /go_home"
              : "HOLD: stable grasp; admittance waits for a valid payload profile");
      return false;
    }

    case Phase::HOLD:
    {
      return false;
    }

    case Phase::ERROR:
    {
      return false;
    }
  }

  return false;
}

void MyFirstFSMController_GraspSequence6D::teardown(mc_control::fsm::Controller & ctl_)
{
  pregrasp_pose_sub_.reset();
  grasp_pose_sub_.reset();
  payload_sub_.reset();
  open_sub_.reset();
  close_command_sub_.reset();
  start_sub_.reset();
  close_sub_.reset();
  reset_sub_.reset();
  co_manipulation_start_sub_.reset();
  go_home_sub_.reset();
  reached_pub_.reset();
  done_pub_.reset();
  status_pub_.reset();
  ctl_.gui()->removeCategory({"Grasp Sequence"});
  ctl_.logger().removeLogEntries(this);
  if(posture_task_) { posture_task_->resetJointsSelector(ctl_.solver()); }
  posture_task_.reset();
  if(ee_task_) { ctl_.solver().removeTask(ee_task_); }
  ee_task_.reset();
}

EXPORT_SINGLE_STATE("MyFirstFSMController_GraspSequence6D", MyFirstFSMController_GraspSequence6D)
