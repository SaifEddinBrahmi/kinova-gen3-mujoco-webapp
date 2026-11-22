#include "MyFirstFSMController_HandEyeCalibration.h"

#include "../MyFirstFSMController.h"
#include "postureUtils.h"

#include <mc_rtc/Configuration.h>
#include <mc_rtc/gui/ArrayInput.h>
#include <mc_rtc/gui/Box.h>
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/ComboInput.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc/gui/Polygon.h>
#include <mc_rtc/gui/Trajectory.h>
#include <mc_rtc/gui/Transform.h>
#include <mc_rbdyn/rpy_utils.h>
#include <mc_rtc_ros/ros.h>
#include <mc_tasks/EndEffectorTask.h>
#include <mc_tasks/PostureTask.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>

namespace
{
constexpr double kPi = 3.14159265358979323846;

double radians(double degrees)
{
  return degrees * kPi / 180.0;
}

std::string makeRunId()
{
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
  return "mc_rtc_" + std::to_string(milliseconds);
}
}

void MyFirstFSMController_HandEyeCalibration::configure(const mc_rtc::Configuration & config)
{
  config("body", body_name_);
  config("motion_status_topic", motion_status_topic_);
  config("sample_result_topic", sample_result_topic_);
  config("supervisor_status_topic", supervisor_status_topic_);
  config("pose_bank_path", pose_bank_path_);
  config("samples_path", samples_path_);
  config("mode", mode_config_);
  config("ee_stiffness", ee_stiffness_);
  config("ee_weight", ee_weight_);
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
  config("max_translation_speed_m_s", max_translation_speed_m_s_);
  config("max_orientation_speed_rad_s", max_orientation_speed_rad_s_);
  config("position_threshold_m", position_threshold_m_);
  config("orientation_threshold_rad", orientation_threshold_rad_);
  config("home_position_threshold_m", home_position_threshold_m_);
  config("home_orientation_threshold_rad", home_orientation_threshold_rad_);
  config("home_joint_threshold_rad", home_joint_threshold_rad_);
  config("stability_position_m", stability_position_m_);
  config("stability_orientation_rad", stability_orientation_rad_);
  config("stability_joint_velocity_rad_s", stability_joint_velocity_rad_s_);
  config("stable_hold_s", stable_hold_s_);
  config("stability_timeout_s", stability_timeout_s_);
  config("supervisor_max_age_s", supervisor_max_age_s_);
  config("phase_timeout_s", phase_timeout_s_);
  config("sample_timeout_s", sample_timeout_s_);
  config("replay_home_tolerance_rad", replay_home_tolerance_rad_);
  config("min_samples", min_samples_);
  config("target_samples", target_samples_);
  config("dry_run", dry_run_);
  config("return_home_between_poses", return_home_between_poses_);
  config("board_mount_confirmed", board_mount_confirmed_);
  config("board_mount_translation", board_mount_translation_);
  config("board_mount_rpy", board_mount_rpy_);
  config("board_box_size", board_box_size_);
  config("workspace_min", workspace_min_);
  config("workspace_max", workspace_max_);
  config("safety_margin_m", safety_margin_m_);
  config("safety_path_samples", safety_path_samples_);
  config("max_candidate_translation_step_m", max_candidate_translation_step_m_);
  config("max_candidate_orientation_step_rad", max_candidate_orientation_step_rad_);
}

const char * MyFirstFSMController_HandEyeCalibration::phaseName(Phase phase) const
{
  switch(phase)
  {
    case Phase::PREFLIGHT: return "PREFLIGHT";
    case Phase::WAIT_APPROVAL: return "WAIT_APPROVAL";
    case Phase::MOVE_TARGET: return "MOVE_TARGET";
    case Phase::WAIT_STABLE: return "WAIT_STABLE";
    case Phase::SAMPLE_PENDING: return "SAMPLE_PENDING";
    case Phase::RETURN_HOME: return "RETURN_HOME";
    case Phase::COMPLETE: return "COMPLETE";
    case Phase::ERROR: return "ERROR";
  }
  return "UNKNOWN";
}

void MyFirstFSMController_HandEyeCalibration::setPhase(Phase phase, const std::string & detail)
{
  phase_ = phase;
  phase_start_ = Clock::now();
  stability_started_ = false;
  status_text_ = std::string(phaseName(phase)) + (detail.empty() ? "" : ": " + detail);
  mc_rtc::log::info("HandEyeCalibration: {}", status_text_);
}

double MyFirstFSMController_HandEyeCalibration::phaseElapsed() const
{
  return std::chrono::duration<double>(Clock::now() - phase_start_).count();
}

Eigen::Quaterniond MyFirstFSMController_HandEyeCalibration::rpyQuaternion(const Eigen::Vector3d & rpy) const
{
  const Eigen::AngleAxisd roll(rpy.x(), Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch(rpy.y(), Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd yaw(rpy.z(), Eigen::Vector3d::UnitZ());
  Eigen::Quaterniond output = yaw * pitch * roll;
  output.normalize();
  return output;
}

MyFirstFSMController_HandEyeCalibration::TargetPose
MyFirstFSMController_HandEyeCalibration::controlPose(const mc_control::fsm::Controller & ctl) const
{
  const auto & pose = ctl.robot().bodyPosW(body_name_);
  TargetPose output;
  output.position = pose.translation();
  output.orientation = Eigen::Quaterniond(pose.rotation().transpose());
  output.orientation.normalize();
  return output;
}

MyFirstFSMController_HandEyeCalibration::TargetPose
MyFirstFSMController_HandEyeCalibration::measuredPose(const mc_control::fsm::Controller & ctl) const
{
  const auto & pose = ctl.realRobot().bodyPosW(body_name_);
  TargetPose output;
  output.position = pose.translation();
  output.orientation = Eigen::Quaterniond(pose.rotation().transpose());
  output.orientation.normalize();
  return output;
}

MyFirstFSMController_HandEyeCalibration::TargetPose
MyFirstFSMController_HandEyeCalibration::offsetPose(const TargetPose & home,
                                                    const Eigen::Vector3d & translation,
                                                    const Eigen::Vector3d & rpy) const
{
  TargetPose output;
  output.position = home.position + translation;
  output.orientation = home.orientation * rpyQuaternion(rpy);
  output.orientation.normalize();
  return output;
}

MyFirstFSMController_HandEyeCalibration::TargetPose
MyFirstFSMController_HandEyeCalibration::boardPose(const TargetPose & ee_pose) const
{
  TargetPose output;
  output.position = ee_pose.position + ee_pose.orientation * board_mount_translation_;
  output.orientation = ee_pose.orientation * rpyQuaternion(board_mount_rpy_);
  output.orientation.normalize();
  return output;
}

MyFirstFSMController_HandEyeCalibration::TargetPose
MyFirstFSMController_HandEyeCalibration::backingBoxPose(
    const TargetPose & board_plane_pose) const
{
  TargetPose output = board_plane_pose;
  const double half_thickness = 0.5 * std::abs(board_box_size_.z());
  output.position -=
      output.orientation * Eigen::Vector3d(0.0, 0.0, half_thickness);
  return output;
}

std::vector<Eigen::Vector3d>
MyFirstFSMController_HandEyeCalibration::boardPlaneOutline(
    const TargetPose & board_plane_pose) const
{
  const double half_x = 0.5 * std::abs(board_box_size_.x());
  const double half_y = 0.5 * std::abs(board_box_size_.y());
  std::vector<Eigen::Vector3d> outline;
  outline.reserve(5);
  for(const Eigen::Vector3d & local :
      {Eigen::Vector3d(-half_x, -half_y, 0.0),
       Eigen::Vector3d(half_x, -half_y, 0.0),
       Eigen::Vector3d(half_x, half_y, 0.0),
       Eigen::Vector3d(-half_x, half_y, 0.0),
       Eigen::Vector3d(-half_x, -half_y, 0.0)})
  {
    outline.push_back(
        board_plane_pose.position + board_plane_pose.orientation * local);
  }
  return outline;
}

MyFirstFSMController_HandEyeCalibration::TargetPose
MyFirstFSMController_HandEyeCalibration::interpolatePose(const TargetPose & first,
                                                         const TargetPose & second,
                                                         double ratio) const
{
  TargetPose output;
  output.position = (1.0 - ratio) * first.position + ratio * second.position;
  output.orientation = first.orientation.slerp(ratio, second.orientation);
  output.orientation.normalize();
  return output;
}

sva::PTransformd MyFirstFSMController_HandEyeCalibration::asPTransform(const TargetPose & pose) const
{
  return sva::PTransformd(pose.orientation.toRotationMatrix().transpose(), pose.position);
}

void MyFirstFSMController_HandEyeCalibration::holdCurrentPose(mc_control::fsm::Controller & ctl)
{
  if(!ee_task_) { return; }
  commanded_pose_ = controlPose(ctl);
  ee_task_->set_ef_pose(ctl.robot().bodyPosW(body_name_));
  updatePostureReference(ctl);
}

void MyFirstFSMController_HandEyeCalibration::updatePostureReference(
    mc_control::fsm::Controller & ctl)
{
  if(posture_task_) { posture_task_->posture(ctl.robot().mbc().q); }
}

void MyFirstFSMController_HandEyeCalibration::stepToward(
    mc_control::fsm::Controller & ctl,
    const TargetPose & target,
    double time_step_s)
{
  updatePostureReference(ctl);
  const double max_translation_step = max_translation_speed_m_s_ * time_step_s;
  const double max_orientation_step = max_orientation_speed_rad_s_ * time_step_s;
  const Eigen::Vector3d delta = target.position - commanded_pose_.position;
  const double distance = delta.norm();
  if(distance > max_translation_step && distance > 1e-9)
  {
    commanded_pose_.position += delta * (max_translation_step / distance);
  }
  else
  {
    commanded_pose_.position = target.position;
  }

  const double angle = commanded_pose_.orientation.angularDistance(target.orientation);
  if(angle > max_orientation_step && angle > 1e-9)
  {
    commanded_pose_.orientation =
        commanded_pose_.orientation.slerp(max_orientation_step / angle, target.orientation);
  }
  else
  {
    commanded_pose_.orientation = target.orientation;
  }
  commanded_pose_.orientation.normalize();
  ee_task_->set_ef_pose(asPTransform(commanded_pose_));
}

bool MyFirstFSMController_HandEyeCalibration::poseReached(const mc_control::fsm::Controller & ctl,
                                                          const TargetPose & target) const
{
  const TargetPose actual = measuredPose(ctl);
  return (actual.position - target.position).norm() <= position_threshold_m_
         && actual.orientation.angularDistance(target.orientation) <= orientation_threshold_rad_;
}

bool MyFirstFSMController_HandEyeCalibration::homePoseReached(
    const mc_control::fsm::Controller & ctl) const
{
  const TargetPose actual = measuredPose(ctl);
  return (actual.position - home_pose_.position).norm() <= home_position_threshold_m_
         && actual.orientation.angularDistance(home_pose_.orientation)
                <= home_orientation_threshold_rad_;
}

bool MyFirstFSMController_HandEyeCalibration::homePostureReached(const mc_control::fsm::Controller & ctl) const
{
  std::vector<size_t> indices;
  const auto & index_by_name = ctl.robot().mb().jointIndexByName();
  for(const auto & name : arm_joint_names_)
  {
    const auto index = index_by_name.find(name);
    if(index != index_by_name.end()) { indices.push_back(index->second); }
  }
  return postureMaxError(ctl.realRobot().mbc().q, home_posture_, indices)
         <= home_joint_threshold_rad_;
}

bool MyFirstFSMController_HandEyeCalibration::robotStable(const mc_control::fsm::Controller & ctl)
{
  const TargetPose current = measuredPose(ctl);
  double maximum_joint_velocity = 0.0;
  const auto & index_by_name = ctl.realRobot().mb().jointIndexByName();
  const auto & velocity = ctl.realRobot().mbc().alpha;
  for(const auto & name : arm_joint_names_)
  {
    const auto index = index_by_name.find(name);
    if(index == index_by_name.end() || index->second >= velocity.size()) { continue; }
    for(const double value : velocity[index->second])
    {
      maximum_joint_velocity = std::max(maximum_joint_velocity, std::abs(value));
    }
  }
  if(!stability_started_)
  {
    stability_started_ = true;
    stability_start_ = Clock::now();
    stability_reference_ = current;
    return false;
  }
  if((current.position - stability_reference_.position).norm() > stability_position_m_
     || current.orientation.angularDistance(stability_reference_.orientation)
            > stability_orientation_rad_
     || maximum_joint_velocity > stability_joint_velocity_rad_s_)
  {
    stability_start_ = Clock::now();
    stability_reference_ = current;
    return false;
  }
  return std::chrono::duration<double>(Clock::now() - stability_start_).count() >= stable_hold_s_;
}

void MyFirstFSMController_HandEyeCalibration::activateCartesianControl(mc_control::fsm::Controller & ctl)
{
  if(cartesian_active_) { return; }
  if(!replay_mode_) { home_pose_ = measuredPose(ctl); }
  commanded_pose_ = controlPose(ctl);
  ee_task_ = std::make_shared<mc_tasks::EndEffectorTask>(
      body_name_, ctl.robots(), ctl.robot().robotIndex(), ee_stiffness_, ee_weight_);
  ctl.solver().addTask(ee_task_);
  ee_task_->set_ef_pose(ctl.robot().bodyPosW(body_name_));
  if(posture_task_)
  {
    posture_task_->selectActiveJoints(ctl.solver(), arm_joint_names_);
    posture_task_->posture(ctl.robot().mbc().q);
    posture_task_->stiffness(posture_stiffness_);
    posture_task_->weight(posture_weight_);
  }
  cartesian_active_ = true;
}

bool MyFirstFSMController_HandEyeCalibration::poseInsideWorkspace(const TargetPose & ee_pose,
                                                                 std::string & reason) const
{
  const TargetPose board = backingBoxPose(boardPose(ee_pose));
  const Eigen::Vector3d half = 0.5 * board_box_size_.cwiseAbs()
                               + Eigen::Vector3d::Constant(safety_margin_m_);
  for(int x_sign : {-1, 1})
  {
    for(int y_sign : {-1, 1})
    {
      for(int z_sign : {-1, 1})
      {
        const Eigen::Vector3d local(
            x_sign * half.x(), y_sign * half.y(), z_sign * half.z());
        const Eigen::Vector3d world = board.position + board.orientation * local;
        if((world.array() < workspace_min_.array()).any()
           || (world.array() > workspace_max_.array()).any())
        {
          std::ostringstream output;
          output << "board envelope exits workspace at [" << world.transpose() << "]";
          reason = output.str();
          return false;
        }
      }
    }
  }
  reason = "board envelope remains inside configured workspace";
  return true;
}

void MyFirstFSMController_HandEyeCalibration::evaluateCandidateSafety(
    Candidate & candidate, const TargetPose & path_start) const
{
  candidate.safe = true;
  candidate.safety_detail = "safe";
  candidate.board_path.clear();
  const double translation_step = (candidate.target.position - path_start.position).norm();
  const double orientation_step =
      path_start.orientation.angularDistance(candidate.target.orientation);
  if(translation_step > max_candidate_translation_step_m_
     || orientation_step > max_candidate_orientation_step_rad_)
  {
    std::ostringstream output;
    output << "step is too large (translation=" << translation_step * 1000.0
           << " mm, rotation=" << orientation_step * 180.0 / kPi
           << " deg); choose a neighboring pose";
    candidate.safe = false;
    candidate.safety_detail = output.str();
    return;
  }
  const int count = std::max(2, safety_path_samples_);
  for(int index = 0; index < count; ++index)
  {
    const double ratio = static_cast<double>(index) / static_cast<double>(count - 1);
    const TargetPose ee = interpolatePose(path_start, candidate.target, ratio);
    const TargetPose board = boardPose(ee);
    candidate.board_path.push_back(board.position);
    std::string reason;
    if(!poseInsideWorkspace(ee, reason))
    {
      candidate.safe = false;
      candidate.safety_detail = reason;
      return;
    }
  }
  std::ostringstream output;
  output << "small step " << translation_step * 1000.0 << " mm / "
         << orientation_step * 180.0 / kPi
         << " deg; board sweep is inside the workspace";
  candidate.safety_detail = output.str();
}

void MyFirstFSMController_HandEyeCalibration::generateSuggestedCandidates()
{
  candidates_.clear();
  auto add = [this](const std::string & label,
                    const Eigen::Vector3d & xyz,
                    const Eigen::Vector3d & rpy)
  {
    Candidate candidate;
    candidate.label = label;
    candidate.translation_offset = xyz;
    candidate.rpy_offset = rpy;
    candidate.target = offsetPose(home_pose_, xyz, rpy);
    candidate.suggestion_index = candidates_.size();
    evaluateCandidateSafety(candidate, home_pose_);
    candidates_.push_back(candidate);
  };

  // Twenty primary views plus five mild fallback views around home. The
  // accepted-sample target remains 20, so the extra candidates provide a
  // buffer for unreachable, unstable, or poorly observed poses. Since the
  // robot returns home after every pose, each target uses only a few
  // millimetres of translation and at most 15 degrees about a principal axis.
  const struct
  {
    const char * label;
    Eigen::Vector3d xyz;
    Eigen::Vector3d rpy;
  } route[] = {
      {"01_roll+10", {0.005, 0.000, 0.000}, {radians(10.0), radians(0.0), radians(0.0)}},
      {"02_pitch+5_safe", {0.000, 0.003, 0.000}, {radians(0.0), radians(5.0), radians(0.0)}},
      {"03_pitch-5_safe", {0.000, -0.003, 0.000}, {radians(0.0), radians(-5.0), radians(0.0)}},
      {"04_yaw+5_safe", {0.000, 0.000, 0.003}, {radians(0.0), radians(0.0), radians(5.0)}},
      {"05_pitch+10", {0.000, 0.005, 0.000}, {radians(0.0), radians(10.0), radians(0.0)}},
      {"06_pitch-10", {0.000, -0.005, 0.000}, {radians(0.0), radians(-10.0), radians(0.0)}},
      {"07_pitch+15_safe", {0.000, 0.005, 0.000}, {radians(0.0), radians(15.0), radians(0.0)}},
      {"08_pitch-15_safe", {0.000, -0.005, 0.000}, {radians(0.0), radians(-15.0), radians(0.0)}},
      {"09_yaw+10", {0.000, 0.000, 0.005}, {radians(0.0), radians(0.0), radians(10.0)}},
      {"10_yaw-10", {0.000, 0.000, -0.005}, {radians(0.0), radians(0.0), radians(-10.0)}},
      {"11_yaw+15_safe", {0.000, 0.000, 0.005}, {radians(0.0), radians(0.0), radians(15.0)}},
      {"12_yaw-15_safe", {0.000, 0.000, -0.005}, {radians(0.0), radians(0.0), radians(-15.0)}},
      {"13_roll+pitch+", {0.005, 0.005, 0.000}, {radians(10.0), radians(10.0), radians(0.0)}},
      {"14_roll-pitch+", {-0.005, 0.005, 0.000}, {radians(-10.0), radians(10.0), radians(0.0)}},
      {"15_roll+pitch-", {0.005, -0.005, 0.000}, {radians(10.0), radians(-10.0), radians(0.0)}},
      {"16_roll-pitch-", {-0.005, -0.005, 0.000}, {radians(-10.0), radians(-10.0), radians(0.0)}},
      {"17_pitch+yaw+", {0.000, 0.005, 0.005}, {radians(0.0), radians(10.0), radians(10.0)}},
      {"18_pitch-yaw-", {0.000, -0.005, -0.005}, {radians(0.0), radians(-10.0), radians(-10.0)}},
      {"19_roll+yaw-", {0.005, 0.000, -0.005}, {radians(10.0), radians(0.0), radians(-10.0)}},
      {"20_roll-yaw+", {-0.005, 0.000, 0.005}, {radians(-10.0), radians(0.0), radians(10.0)}},
      {"21_pitch+yaw-", {0.000, 0.005, -0.005}, {radians(0.0), radians(10.0), radians(-10.0)}},
      {"22_pitch-yaw+", {0.000, -0.005, 0.005}, {radians(0.0), radians(-10.0), radians(10.0)}},
      {"23_roll+yaw+", {0.005, 0.000, 0.005}, {radians(10.0), radians(0.0), radians(10.0)}},
      {"24_roll-yaw-", {-0.005, 0.000, -0.005}, {radians(-10.0), radians(0.0), radians(-10.0)}},
      {"25_roll+pitch+yaw+", {0.003, 0.003, 0.003}, {radians(7.0), radians(7.0), radians(7.0)}},
  };
  for(const auto & candidate : route) { add(candidate.label, candidate.xyz, candidate.rpy); }
}

bool MyFirstFSMController_HandEyeCalibration::supervisorFresh() const
{
  std::lock_guard<std::mutex> lock(ros_mutex_);
  return supervisor_status_time_ != Clock::time_point::min()
         && std::chrono::duration<double>(Clock::now() - supervisor_status_time_).count()
                <= supervisor_max_age_s_;
}

bool MyFirstFSMController_HandEyeCalibration::supervisorReady(std::string & reason,
                                                              bool require_services) const
{
  std::lock_guard<std::mutex> lock(ros_mutex_);
  if(supervisor_status_time_ == Clock::time_point::min()
     || std::chrono::duration<double>(Clock::now() - supervisor_status_time_).count()
            > supervisor_max_age_s_)
  {
    reason = "headless supervisor heartbeat missing or stale";
    return false;
  }
  if(!supervisor_status_.run_id.empty() && supervisor_status_.run_id != run_id_)
  {
    reason = "supervisor belongs to another calibration run";
    return false;
  }
  if(!supervisor_status_.tracker_valid)
  {
    reason = supervisor_status_.detail.empty() ? "ChArUco tracking is not valid"
                                               : supervisor_status_.detail;
    return false;
  }
  if(require_services && (!supervisor_status_.services_ready || !supervisor_status_.ready))
  {
    reason = supervisor_status_.detail.empty() ? "easy_handeye2 is not ready"
                                               : supervisor_status_.detail;
    return false;
  }
  reason = "ready";
  return true;
}

void MyFirstFSMController_HandEyeCalibration::publishMotionSnapshot()
{
  if(!motion_status_pub_) { return; }
  MotionSnapshot snapshot;
  {
    std::lock_guard<std::mutex> lock(ros_mutex_);
    snapshot = motion_snapshot_;
  }
  kinova_handeye_msgs::msg::MotionStatus message;
  message.stamp = mc_rtc::ROSBridge::get_node_handle()->get_clock()->now();
  message.run_id = snapshot.run_id;
  message.pose_index = snapshot.pose_index;
  message.pose_count = snapshot.pose_count;
  message.pose_label = snapshot.pose_label;
  message.phase = snapshot.phase;
  auto fill = [](geometry_msgs::msg::Pose & output, const TargetPose & input)
  {
    output.position.x = input.position.x();
    output.position.y = input.position.y();
    output.position.z = input.position.z();
    output.orientation.x = input.orientation.x();
    output.orientation.y = input.orientation.y();
    output.orientation.z = input.orientation.z();
    output.orientation.w = input.orientation.w();
  };
  fill(message.target_pose, snapshot.target);
  fill(message.measured_pose, snapshot.measured);
  message.motion_test = snapshot.motion_test;
  message.target_reached = snapshot.target_reached;
  message.robot_stable = snapshot.robot_stable;
  message.request_sample = snapshot.request_sample;
  message.paused = snapshot.paused;
  message.aborted = snapshot.aborted;
  motion_status_pub_->publish(message);
}

void MyFirstFSMController_HandEyeCalibration::refreshMotionSnapshot(
    const mc_control::fsm::Controller & ctl, bool target_reached, bool robot_stable)
{
  MotionSnapshot snapshot;
  snapshot.run_id = run_id_;
  snapshot.pose_index = static_cast<uint32_t>(candidate_index_);
  snapshot.pose_count = static_cast<uint32_t>(candidates_.size());
  snapshot.phase = phaseName(phase_);
  snapshot.measured = measuredPose(ctl);
  snapshot.motion_test = dry_run_;
  snapshot.target_reached = target_reached;
  snapshot.robot_stable = robot_stable;
  snapshot.request_sample = sample_request_active_;
  snapshot.paused = paused_;
  snapshot.aborted = aborted_latched_;
  if(candidate_preview_visible_ && candidate_index_ < candidates_.size())
  {
    snapshot.pose_label = candidates_[candidate_index_].label;
    snapshot.target = candidates_[candidate_index_].target;
  }
  else
  {
    snapshot.pose_label = "home";
    snapshot.target = home_pose_;
  }
  std::lock_guard<std::mutex> lock(ros_mutex_);
  motion_snapshot_ = snapshot;
}

void MyFirstFSMController_HandEyeCalibration::processSampleResult(
    mc_control::fsm::Controller & ctl)
{
  kinova_handeye_msgs::msg::SampleResult result;
  {
    std::lock_guard<std::mutex> lock(ros_mutex_);
    if(!sample_result_ready_) { return; }
    result = sample_result_;
    sample_result_ready_ = false;
  }
  if(result.run_id != run_id_ || result.pose_index != candidate_index_
     || phase_ != Phase::SAMPLE_PENDING)
  {
    mc_rtc::log::warning("HandEyeCalibration: ignored stale sample acknowledgement");
    return;
  }
  sample_request_active_ = false;
  acknowledged_sample_count_ = result.sample_count;
  if(!result.accepted)
  {
    setPhase(Phase::ERROR, "sample rejected: " + result.detail + "; use Retry Sample");
    return;
  }
  AcceptedPose accepted;
  accepted.label = candidates_[candidate_index_].label;
  accepted.suggestion_index = candidates_[candidate_index_].suggestion_index;
  accepted.pose = candidates_[candidate_index_].target;
  accepted_.push_back(accepted);
  accepted_trajectory_.push_back(accepted.pose.position);
  savePoseBank(false);
  const bool enough = acknowledged_sample_count_ >= static_cast<size_t>(target_samples_);
  if(enough)
  {
    beginReturnHome(result.detail, true);
  }
  else if(return_home_between_poses_)
  {
    beginReturnHome(result.detail);
  }
  else
  {
    holdCurrentPose(ctl);
    advanceCandidate(ctl);
  }
}

void MyFirstFSMController_HandEyeCalibration::beginReturnHome(const std::string & detail,
                                                              bool finish_after_home)
{
  sample_request_active_ = false;
  finish_after_home_ = finish_after_home;
  candidate_preview_visible_ = false;
  show_candidate_requested_ = false;
  approve_requested_ = false;
  setPhase(Phase::RETURN_HOME, detail);
}

void MyFirstFSMController_HandEyeCalibration::finishCollection(const std::string & detail)
{
  if(!dry_run_ && acknowledged_sample_count_ < static_cast<size_t>(min_samples_))
  {
    std::ostringstream output;
    output << "only " << acknowledged_sample_count_ << " samples; minimum is " << min_samples_;
    setPhase(Phase::ERROR, output.str());
    return;
  }
  savePoseBank(!dry_run_);
  if(cartesian_active_) { beginReturnHome(detail, true); }
  else { setPhase(Phase::COMPLETE, detail); }
}

void MyFirstFSMController_HandEyeCalibration::advanceCandidate(
    mc_control::fsm::Controller & ctl)
{
  const bool show_after_home = show_after_home_requested_;
  show_after_home_requested_ = false;
  candidate_preview_visible_ = false;
  show_candidate_requested_ = false;
  approve_requested_ = false;
  ++candidate_index_;
  if(candidate_index_ >= candidates_.size())
  {
    if(dry_run_ || acknowledged_sample_count_ >= static_cast<size_t>(min_samples_))
    {
      finishCollection("candidate list complete");
    }
    else
    {
      std::ostringstream output;
      output << "candidate list exhausted with " << acknowledged_sample_count_
             << " samples; minimum is " << min_samples_;
      setPhase(Phase::ERROR, output.str());
    }
    return;
  }
  if(show_after_home)
  {
    Candidate & candidate = candidates_[candidate_index_];
    evaluateCandidateSafety(candidate, measuredPose(ctl));
    candidate_preview_visible_ = true;
    setPhase(Phase::WAIT_APPROVAL,
             "next candidate shown after return home; inspect it, then Approve or Skip");
  }
  else
  {
    setPhase(Phase::WAIT_APPROVAL,
             "at home; press Show Next Candidate to reveal the next target");
  }
}

void MyFirstFSMController_HandEyeCalibration::savePoseBank(bool complete) const
{
  try
  {
    mc_rtc::Configuration root;
    root.add("schema_version", 2);
    root.add("complete", complete);
    root.add("minimum_samples", min_samples_);
    root.add("target_samples", target_samples_);
    root.add("home_pose", asPTransform(home_pose_));
    root.add("board_mount_translation", board_mount_translation_);
    root.add("board_mount_rpy", board_mount_rpy_);
    root.add("board_box_size", board_box_size_);

    auto joints = root.array("home_joints", saved_home_joints_.size());
    for(const auto & joint : saved_home_joints_)
    {
      mc_rtc::Configuration item;
      item.add("name", joint.first);
      item.add("value", joint.second);
      joints.push(item);
    }

    auto poses = root.array("accepted_poses", accepted_.size());
    for(const auto & accepted : accepted_)
    {
      mc_rtc::Configuration item;
      item.add("label", accepted.label);
      item.add("suggestion_index", static_cast<uint64_t>(accepted.suggestion_index));
      item.add("pose", asPTransform(accepted.pose));
      poses.push(item);
    }
    root.save(pose_bank_path_);
  }
  catch(const std::exception & error)
  {
    mc_rtc::log::error("HandEyeCalibration: cannot save pose bank '{}': {}",
                       pose_bank_path_,
                       error.what());
  }
}

bool MyFirstFSMController_HandEyeCalibration::loadReplayPoseBank()
{
  try
  {
    mc_rtc::Configuration root(pose_bank_path_);
    bool complete = false;
    root("complete", complete);
    if(!complete) { return false; }

    Eigen::Vector3d saved_mount_translation;
    Eigen::Vector3d saved_mount_rpy;
    Eigen::Vector3d saved_box_size;
    root("board_mount_translation", saved_mount_translation);
    root("board_mount_rpy", saved_mount_rpy);
    root("board_box_size", saved_box_size);
    if((saved_mount_translation - board_mount_translation_).norm() > 1e-6
       || (saved_mount_rpy - board_mount_rpy_).norm() > 1e-6
       || (saved_box_size - board_box_size_).norm() > 1e-6)
    {
      mc_rtc::log::warning("HandEyeCalibration: pose bank board geometry no longer matches configuration");
      return false;
    }

    sva::PTransformd saved_home;
    root("home_pose", saved_home);
    home_pose_.position = saved_home.translation();
    home_pose_.orientation = Eigen::Quaterniond(saved_home.rotation().transpose());
    home_pose_.orientation.normalize();

    saved_home_joints_.clear();
    for(const auto & joint : root("home_joints"))
    {
      std::string name;
      double value = 0.0;
      joint("name", name);
      joint("value", value);
      saved_home_joints_[name] = value;
    }

    candidates_.clear();
    size_t fallback_index = 0;
    for(const auto & pose_config : root("accepted_poses"))
    {
      Candidate candidate;
      pose_config("label", candidate.label);
      uint64_t suggestion_index = fallback_index;
      pose_config("suggestion_index", suggestion_index);
      candidate.suggestion_index = static_cast<size_t>(suggestion_index);
      sva::PTransformd pose;
      pose_config("pose", pose);
      candidate.target.position = pose.translation();
      candidate.target.orientation = Eigen::Quaterniond(pose.rotation().transpose());
      candidate.target.orientation.normalize();
      evaluateCandidateSafety(candidate, home_pose_);
      candidates_.push_back(candidate);
      ++fallback_index;
    }
    return static_cast<int>(candidates_.size()) >= min_samples_ && !saved_home_joints_.empty();
  }
  catch(const std::exception & error)
  {
    mc_rtc::log::warning("HandEyeCalibration: cannot load replay bank '{}': {}",
                         pose_bank_path_,
                         error.what());
    candidates_.clear();
    saved_home_joints_.clear();
    return false;
  }
}

bool MyFirstFSMController_HandEyeCalibration::savedHomeMatches(
    const mc_control::fsm::Controller & ctl, double & max_error) const
{
  max_error = 0.0;
  const auto & q = ctl.realRobot().mbc().q;
  const auto & indices = ctl.robot().mb().jointIndexByName();
  for(const auto & joint : saved_home_joints_)
  {
    const auto index = indices.find(joint.first);
    if(index == indices.end() || q[index->second].empty()) { return false; }
    max_error = std::max(max_error, std::abs(q[index->second][0] - joint.second));
  }
  return max_error <= replay_home_tolerance_rad_;
}

std::string MyFirstFSMController_HandEyeCalibration::candidateDescription() const
{
  if(candidate_index_ >= candidates_.size()) { return "none"; }
  if(!candidate_preview_visible_)
  {
    std::ostringstream hidden;
    hidden << "hidden | next index " << (candidate_index_ + 1) << "/"
           << candidates_.size() << " | press Show Next Candidate";
    return hidden.str();
  }
  const Candidate & candidate = candidates_[candidate_index_];
  std::ostringstream output;
  output << (candidate_index_ + 1) << "/" << candidates_.size() << " " << candidate.label
         << " | " << (candidate.safe ? "SAFE" : "BLOCKED") << ": " << candidate.safety_detail;
  if(!replay_mode_)
  {
    output << " | xyz_mm=[" << candidate.translation_offset.transpose() * 1000.0
           << "] rpy_deg=[" << candidate.rpy_offset.transpose() * (180.0 / kPi) << "]";
  }
  return output.str();
}

std::string MyFirstFSMController_HandEyeCalibration::progressDescription() const
{
  std::ostringstream output;
  output << (replay_mode_ ? "REPLAY" : "TEACH") << " | " << phaseName(phase_)
         << (dry_run_ ? " | MOTION TEST | tested=" + std::to_string(tested_count_)
                      : " | RECORDED=" + std::to_string(acknowledged_sample_count_) + "/"
                            + std::to_string(target_samples_) + " (min "
                            + std::to_string(min_samples_) + ")");
  output << " | skipped=" << skipped_count_;
  if(paused_) { output << " | PAUSED"; }
  return output.str();
}

std::string MyFirstFSMController_HandEyeCalibration::supervisorDescription() const
{
  std::lock_guard<std::mutex> lock(ros_mutex_);
  if(supervisor_status_time_ == Clock::time_point::min()) { return "NO HEARTBEAT"; }
  const double age = std::chrono::duration<double>(Clock::now() - supervisor_status_time_).count();
  std::ostringstream output;
  output << supervisor_status_.state << " | " << supervisor_status_.detail << " | age="
         << std::fixed << std::setprecision(2) << age << "s";
  return output.str();
}

void MyFirstFSMController_HandEyeCalibration::addGui(mc_control::fsm::Controller & ctl)
{
  auto * controller = &ctl;
  ctl.gui()->addElement(
      {"HandEyeCalibration"},
      mc_rtc::gui::Label("Progress", [this]() { return progressDescription(); }),
      mc_rtc::gui::Label(
          "Selected mode",
          [this]()
          {
            return dry_run_ ? "MOTION TEST (no samples recorded)"
                            : "SAMPLE COLLECTION (accepted poses are recorded)";
          }),
      mc_rtc::gui::Label(
          "Next action",
          [this, controller]() -> std::string
          {
            if(phase_ == Phase::PREFLIGHT)
            {
              if(!board_mount_confirmed_)
              {
                return "Choose one mode, verify the board, then Confirm Board Mount";
              }
              if(!homePostureReached(*controller))
              {
                return "Waiting for the measured robot to reach the saved home posture";
              }
              std::string reason;
              if(!supervisorReady(reason, !dry_run_))
              {
                return "Waiting for calibration stack: " + reason;
              }
              return "Preflight gates passed; preparing the first candidate";
            }
            if(phase_ == Phase::WAIT_APPROVAL)
            {
              return candidate_preview_visible_
                         ? "Inspect candidate in RViz, then Approve Motion or Skip Pose"
                         : "Press Show Next Candidate";
            }
            if(phase_ == Phase::MOVE_TARGET) { return "Robot is moving to the approved target"; }
            if(phase_ == Phase::WAIT_STABLE) { return "Waiting for robot and ChArUco stability"; }
            if(phase_ == Phase::SAMPLE_PENDING) { return "Recording sample automatically"; }
            if(phase_ == Phase::RETURN_HOME)
            {
              return show_after_home_requested_
                         ? "Returning home; next candidate preview is queued"
                         : "Returning home; press Show Next Candidate now to queue its preview";
            }
            return status_text_;
          }),
      mc_rtc::gui::Label(
          "Recorded samples",
          [this]()
          {
            return std::to_string(acknowledged_sample_count_) + " / "
                   + std::to_string(target_samples_) + " (minimum "
                   + std::to_string(min_samples_) + ")";
          }),
      mc_rtc::gui::Label("Candidate", [this]() { return candidateDescription(); }),
      mc_rtc::gui::Label("Supervisor", [this]() { return supervisorDescription(); }),
      mc_rtc::gui::Button("Confirm Board Mount", [this]() { board_mount_confirmed_ = true; }),
      mc_rtc::gui::Button(
          "Show Next Candidate",
          [this]()
          {
            if(phase_ == Phase::WAIT_APPROVAL && !candidate_preview_visible_)
            {
              show_candidate_requested_ = true;
            }
            else if(phase_ == Phase::RETURN_HOME && !finish_after_home_)
            {
              show_after_home_requested_ = true;
              status_text_ =
                  "RETURN_HOME: next candidate preview queued; waiting to reach home";
            }
            else if(candidate_preview_visible_)
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: candidate is already visible; inspect it, then Approve or Skip");
            }
            else
            {
              if(phase_ == Phase::PREFLIGHT)
              {
                status_text_ =
                    "PREFLIGHT: choose ONE mode and Confirm Board Mount; then wait for Show Next Candidate";
              }
              mc_rtc::log::warning(
                  "HandEyeCalibration: the next candidate can only be shown while waiting at home");
            }
          }),
      mc_rtc::gui::Button("Approve Motion", [this]() { approve_requested_ = true; }),
      mc_rtc::gui::Button(
          "Skip Pose / Return Home",
          [this]()
          {
            if(phase_ == Phase::WAIT_APPROVAL || phase_ == Phase::MOVE_TARGET
               || phase_ == Phase::WAIT_STABLE
               || (phase_ == Phase::ERROR && cartesian_active_
                   && candidate_index_ < candidates_.size()))
            {
              skip_requested_ = true;
            }
            else
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: Skip Pose is available while previewing, moving, "
                  "waiting for stability, or recovering from a candidate error");
            }
          }),
      mc_rtc::gui::Button("Finish and Compute", [this]() { finish_requested_ = true; }),
      mc_rtc::gui::Button("Abort and Return Home", [this]() { abort_requested_ = true; }));

  ctl.gui()->addElement(
      {"HandEyeCalibration", "Setup"},
      mc_rtc::gui::ComboInput(
          "Run mode",
          {"Motion test", "Sample collection"},
          [this]() -> std::string { return dry_run_ ? "Motion test" : "Sample collection"; },
          [this](const std::string & mode)
          {
            if(phase_ != Phase::PREFLIGHT || candidate_index_ != 0
               || acknowledged_sample_count_ != 0)
            {
              status_text_ = "Mode unchanged: restart calibration to select another mode";
              mc_rtc::log::warning(
                  "HandEyeCalibration: mode can only change in fresh PREFLIGHT");
              return;
            }
            dry_run_ = mode != "Sample collection";
            status_text_ = dry_run_
                               ? "PREFLIGHT: MOTION TEST selected"
                               : "PREFLIGHT: SAMPLE COLLECTION selected; run a motion test first";
          }),
      mc_rtc::gui::Label("Board mount",
                         [this]()
                         {
                           std::ostringstream output;
                           output << (board_mount_confirmed_ ? "CONFIRMED" : "NOT CONFIRMED")
                                  << " | xyz=[" << board_mount_translation_.transpose()
                                  << "] m | rpy=[" << board_mount_rpy_.transpose() << "] rad";
                           return output.str();
                         }),
      mc_rtc::gui::Label(
          "Mount adjustment",
          []() -> std::string
          {
            return "Editable only during PREFLIGHT; coordinates are EE-local";
          }),
      mc_rtc::gui::ArrayInput(
          "Board center in EE (m)",
          {"X", "Y", "Z"},
          [this]() { return board_mount_translation_; },
          [this](const Eigen::Vector3d & value)
          {
            if(phase_ != Phase::PREFLIGHT || board_mount_confirmed_ || cartesian_active_
               || replay_mode_)
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: board center edit ignored outside editable PREFLIGHT");
              return;
            }
            if(!value.allFinite() || value.cwiseAbs().maxCoeff() > 0.6)
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: invalid board center {}; expected finite values within 0.6 m",
                  value.transpose());
              return;
            }
            board_mount_translation_ = value;
            status_text_ =
                "PREFLIGHT: board center updated; verify measured box before confirmation";
          }),
      mc_rtc::gui::ArrayInput(
          "Board orientation in EE (deg)",
          {"Roll", "Pitch", "Yaw"},
          [this]() -> Eigen::Vector3d { return board_mount_rpy_ * 180.0 / kPi; },
          [this](const Eigen::Vector3d & value_degrees)
          {
            if(phase_ != Phase::PREFLIGHT || board_mount_confirmed_ || cartesian_active_
               || replay_mode_)
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: board orientation edit ignored outside editable PREFLIGHT");
              return;
            }
            if(!value_degrees.allFinite()
               || value_degrees.cwiseAbs().maxCoeff() > 180.0)
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: invalid board RPY {}; expected finite degrees within +/-180",
                  value_degrees.transpose());
              return;
            }
            board_mount_rpy_ = value_degrees * kPi / 180.0;
            status_text_ =
                "PREFLIGHT: board orientation updated; verify measured box before confirmation";
          }));

  ctl.gui()->addElement(
      {"HandEyeCalibration", "Details"},
      mc_rtc::gui::Label("Sample storage", [this]() { return samples_path_; }),
      mc_rtc::gui::Label("Pose-bank storage", [this]() { return pose_bank_path_; }),
      mc_rtc::gui::Label(
          "Route",
          [this]()
          {
            return return_home_between_poses_
                       ? "target -> HOME -> next target"
                       : "target -> next target; HOME only at finish or abort";
          }));

  ctl.gui()->addElement(
      {"HandEyeCalibration", "Recovery"},
      mc_rtc::gui::Button("Retry Sample", [this]() { retry_requested_ = true; }),
      mc_rtc::gui::Button("Pause / Resume",
                          [this]()
                          {
                            if(!paused_)
                            {
                              paused_ = true;
                              pause_start_ = Clock::now();
                            }
                            else
                            {
                              phase_start_ += Clock::now() - pause_start_;
                              paused_ = false;
                            }
                          }));

  ctl.gui()->addElement(
      {"HandEyeCalibration", "RViz"},
      mc_rtc::gui::Transform(
          "DRAG Board Mount",
          [this, controller]()
          {
            return asPTransform(boardPose(measuredPose(*controller)));
          },
          [this, controller](const sva::PTransformd & desired_world_pose)
          {
            if(phase_ != Phase::PREFLIGHT || board_mount_confirmed_ || cartesian_active_
               || replay_mode_)
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: dragged board pose ignored outside editable PREFLIGHT");
              return;
            }

            const TargetPose measured_ee = measuredPose(*controller);
            TargetPose desired_board;
            desired_board.position = desired_world_pose.translation();
            desired_board.orientation =
                Eigen::Quaterniond(desired_world_pose.rotation().transpose());
            desired_board.orientation.normalize();

            const Eigen::Quaterniond ee_from_world = measured_ee.orientation.conjugate();
            const Eigen::Vector3d translation =
                ee_from_world * (desired_board.position - measured_ee.position);
            Eigen::Quaterniond ee_from_board =
                ee_from_world * desired_board.orientation;
            ee_from_board.normalize();
            const Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(
                ee_from_board.toRotationMatrix().transpose());

            if(!translation.allFinite() || translation.cwiseAbs().maxCoeff() > 0.6
               || !rpy.allFinite())
            {
              mc_rtc::log::warning(
                  "HandEyeCalibration: invalid dragged board mount ignored");
              return;
            }
            board_mount_translation_ = translation;
            board_mount_rpy_ = rpy;
            status_text_ =
                "PREFLIGHT: board mount dragged; verify box and numeric XYZ/RPY";
          }),
      mc_rtc::gui::Transform("Home EE", [this]() { return asPTransform(home_pose_); }),
      mc_rtc::gui::Transform(
          "Proposed EE",
          [this]()
          {
            return asPTransform(candidate_preview_visible_
                                        && candidate_index_ < candidates_.size()
                                    ? candidates_[candidate_index_].target
                                    : home_pose_);
          }),
      mc_rtc::gui::Transform("Measured EE",
                             [this, controller]()
                             { return asPTransform(measuredPose(*controller)); }),
      mc_rtc::gui::Transform(
          "Proposed board",
          [this]()
          {
            const TargetPose ee = candidate_preview_visible_
                                          && candidate_index_ < candidates_.size()
                                      ? candidates_[candidate_index_].target
                                      : home_pose_;
            return asPTransform(boardPose(ee));
          }),
      mc_rtc::gui::Transform("Measured board",
                             [this, controller]()
                             { return asPTransform(boardPose(measuredPose(*controller))); }),
      mc_rtc::gui::Polygon(
          "Proposed ChArUco plane",
          mc_rtc::gui::LineConfig(mc_rtc::gui::Color(1.0, 0.6, 0.0), 0.006),
          [this]()
          {
            const TargetPose ee = candidate_preview_visible_
                                          && candidate_index_ < candidates_.size()
                                      ? candidates_[candidate_index_].target
                                      : home_pose_;
            return boardPlaneOutline(boardPose(ee));
          }),
      mc_rtc::gui::Polygon(
          "Measured ChArUco plane",
          mc_rtc::gui::LineConfig(mc_rtc::gui::Color(0.0, 1.0, 1.0), 0.006),
          [this, controller]()
          {
            return boardPlaneOutline(boardPose(measuredPose(*controller)));
          }),
      mc_rtc::gui::Box(
          "Proposed backing safety box",
          [this]() { return board_box_size_; },
          [this]()
          {
            const TargetPose ee = candidate_preview_visible_
                                          && candidate_index_ < candidates_.size()
                                      ? candidates_[candidate_index_].target
                                      : home_pose_;
            return asPTransform(backingBoxPose(boardPose(ee)));
          },
          mc_rtc::gui::Color(1.0, 0.6, 0.0, 0.35)),
      mc_rtc::gui::Box(
          "Measured backing safety box",
          [this]() { return board_box_size_; },
          [this, controller]()
          {
            return asPTransform(backingBoxPose(boardPose(measuredPose(*controller))));
          },
          mc_rtc::gui::Color(0.0, 0.8, 1.0, 0.25)),
      mc_rtc::gui::Box(
          "Allowed workspace",
          [this]() { return workspace_max_ - workspace_min_; },
          [this]() -> sva::PTransformd
          {
            const Eigen::Vector3d center = 0.5 * (workspace_max_ + workspace_min_);
            return sva::PTransformd(center);
          },
          mc_rtc::gui::Color(0.2, 0.8, 0.2, 0.08)),
      mc_rtc::gui::Trajectory(
          "Proposed board sweep",
          mc_rtc::gui::LineConfig(mc_rtc::gui::Color::Yellow),
          [this]()
          {
            return candidate_preview_visible_ && candidate_index_ < candidates_.size()
                       ? candidates_[candidate_index_].board_path
                       : std::vector<Eigen::Vector3d>{};
          }),
      mc_rtc::gui::Trajectory(
          "Accepted samples",
          mc_rtc::gui::LineConfig(mc_rtc::gui::Color::Green),
          [this]() { return accepted_trajectory_; }));
}

void MyFirstFSMController_HandEyeCalibration::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  try
  {
  run_id_ = makeRunId();
  show_candidate_requested_ = false;
  show_after_home_requested_ = false;
  candidate_preview_visible_ = false;
  approve_requested_ = false;
  skip_requested_ = false;
  retry_requested_ = false;
  finish_requested_ = false;
  abort_requested_ = false;
  paused_ = false;
  accepted_.clear();
  accepted_trajectory_.clear();
  candidates_.clear();
  candidate_index_ = 0;
  tested_count_ = 0;
  skipped_count_ = 0;
  acknowledged_sample_count_ = 0;
  cartesian_active_ = false;
  stability_started_ = false;
  sample_request_active_ = false;
  finish_after_home_ = false;
  aborted_latched_ = false;
  {
    std::lock_guard<std::mutex> lock(ros_mutex_);
    supervisor_status_ = kinova_handeye_msgs::msg::SupervisorStatus();
    supervisor_status_time_ = Clock::time_point::min();
    sample_result_ready_ = false;
    motion_snapshot_ = MotionSnapshot();
  }

  if(board_box_size_.minCoeff() <= 0.0
     || (workspace_max_.array() <= workspace_min_.array()).any())
  {
    setPhase(Phase::ERROR, "invalid board size or workspace bounds in controller configuration");
    addGui(ctl);
    return;
  }

  constexpr const char * kHomePostureKey = "MyFirstFSMController::HomePosture";
  if(ctl.datastore().has(kHomePostureKey))
  {
    home_posture_ = ctl.datastore().get<std::vector<std::vector<double>>>(kHomePostureKey);
  }
  else
  {
    home_posture_ = ctl.robot().mbc().q;
    ctl.datastore().make<std::vector<std::vector<double>>>(kHomePostureKey, home_posture_);
  }
  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  if(!posture_task_)
  {
    setPhase(Phase::ERROR, "posture task unavailable");
    addGui(ctl);
    return;
  }
  arm_joint_names_.clear();
  saved_home_joints_.clear();
  for(size_t index = 1; index < ctl.robot().mbc().q.size(); ++index)
  {
    if(ctl.robot().mbc().q[index].empty()) { continue; }
    const std::string & name = ctl.robot().mb().joint(index).name();
    if(name.find("robotiq_85") != std::string::npos) { continue; }
    arm_joint_names_.push_back(name);
    const auto & real_q = ctl.realRobot().mbc().q;
    saved_home_joints_[name] =
        index < real_q.size() && !real_q[index].empty() ? real_q[index][0] : home_posture_[index][0];
  }
  posture_task_->selectActiveJoints(ctl.solver(), arm_joint_names_);
  posture_task_->posture(home_posture_);
  posture_task_->stiffness(posture_stiffness_);
  posture_task_->weight(posture_weight_);

  replay_mode_ = false;
  if(mode_config_ == "replay" || mode_config_ == "auto")
  {
    replay_mode_ = loadReplayPoseBank();
    if(mode_config_ == "replay" && !replay_mode_)
    {
      setPhase(Phase::ERROR, "replay requested but no complete compatible pose bank exists");
      addGui(ctl);
      return;
    }
  }
  if(replay_mode_)
  {
    double max_error = 0.0;
    if(!savedHomeMatches(ctl, max_error))
    {
      std::ostringstream output;
      output << "startup posture differs from saved home by " << max_error << " rad (limit "
             << replay_home_tolerance_rad_ << ")";
      setPhase(Phase::ERROR, output.str());
      addGui(ctl);
      return;
    }
  }

  if(!ctl.ensureRosExecutor())
  {
    setPhase(Phase::ERROR, "background ROS callback executor unavailable");
    addGui(ctl);
    return;
  }
  auto node = mc_rtc::ROSBridge::get_node_handle();
  if(!node)
  {
    setPhase(Phase::ERROR, "ROSBridge node unavailable");
    addGui(ctl);
    return;
  }
  motion_status_pub_ =
      node->create_publisher<kinova_handeye_msgs::msg::MotionStatus>(motion_status_topic_, 10);
  sample_result_sub_ = node->create_subscription<kinova_handeye_msgs::msg::SampleResult>(
      sample_result_topic_,
      10,
      [this](const kinova_handeye_msgs::msg::SampleResult::SharedPtr message)
      {
        std::lock_guard<std::mutex> lock(ros_mutex_);
        sample_result_ = *message;
        sample_result_ready_ = true;
      });
  supervisor_status_sub_ =
      node->create_subscription<kinova_handeye_msgs::msg::SupervisorStatus>(
          supervisor_status_topic_,
          10,
          [this](const kinova_handeye_msgs::msg::SupervisorStatus::SharedPtr message)
          {
            std::lock_guard<std::mutex> lock(ros_mutex_);
            supervisor_status_ = *message;
            supervisor_status_time_ = Clock::now();
          });
  motion_publish_timer_ = node->create_wall_timer(
      std::chrono::milliseconds(50), [this]() { publishMotionSnapshot(); });

  home_pose_ = measuredPose(ctl);
  commanded_pose_ = controlPose(ctl);
  addGui(ctl);
  setPhase(Phase::PREFLIGHT,
           "confirm the board mount in RViz; waiting for tracker, TF, and headless supervisor");
  refreshMotionSnapshot(ctl);
  }
  catch(const std::exception & error)
  {
    motion_publish_timer_.reset();
    sample_result_sub_.reset();
    supervisor_status_sub_.reset();
    motion_status_pub_.reset();
    cartesian_active_ = false;
    setPhase(Phase::ERROR, std::string("startup failed safely: ") + error.what());
    mc_rtc::log::error("HandEyeCalibration startup exception: {}", error.what());
    try
    {
      ctl.gui()->removeCategory({"HandEyeCalibration"});
      addGui(ctl);
    }
    catch(const std::exception & gui_error)
    {
      mc_rtc::log::error("HandEyeCalibration could not display its startup error: {}",
                         gui_error.what());
    }
  }
  catch(...)
  {
    motion_publish_timer_.reset();
    sample_result_sub_.reset();
    supervisor_status_sub_.reset();
    motion_status_pub_.reset();
    cartesian_active_ = false;
    setPhase(Phase::ERROR, "startup failed safely: unknown exception");
    mc_rtc::log::error("HandEyeCalibration startup failed with an unknown exception");
    try
    {
      ctl.gui()->removeCategory({"HandEyeCalibration"});
      addGui(ctl);
    }
    catch(...)
    {
      mc_rtc::log::error("HandEyeCalibration could not display its startup error");
    }
  }
}

bool MyFirstFSMController_HandEyeCalibration::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  processSampleResult(ctl);
  refreshMotionSnapshot(
      ctl,
      phase_ == Phase::WAIT_STABLE || phase_ == Phase::SAMPLE_PENDING,
      phase_ == Phase::SAMPLE_PENDING);

  if(finish_requested_)
  {
    finish_requested_ = false;
    if(dry_run_ || acknowledged_sample_count_ >= static_cast<size_t>(min_samples_))
    {
      finishCollection("operator requested computation");
    }
    else
    {
      mc_rtc::log::warning("HandEyeCalibration: need at least {} samples before finishing",
                           min_samples_);
    }
  }

  if(retry_requested_)
  {
    retry_requested_ = false;
    if(phase_ == Phase::ERROR && cartesian_active_ && candidate_index_ < candidates_.size())
    {
      sample_request_active_ = false;
      setPhase(Phase::WAIT_STABLE, "retry requested; rechecking robot and tracker stability");
    }
  }

  if(abort_requested_)
  {
    abort_requested_ = false;
    aborted_latched_ = true;
    paused_ = false;
    if(cartesian_active_) { beginReturnHome("abort requested", true); }
    else
    {
      output("DONE");
      return true;
    }
  }

  if(paused_)
  {
    if(cartesian_active_) { holdCurrentPose(ctl); }
    refreshMotionSnapshot(ctl);
    return false;
  }

  if(skip_requested_
     && (phase_ == Phase::MOVE_TARGET || phase_ == Phase::WAIT_STABLE
         || (phase_ == Phase::ERROR && cartesian_active_
             && candidate_index_ < candidates_.size())))
  {
    skip_requested_ = false;
    sample_request_active_ = false;
    ++skipped_count_;
    holdCurrentPose(ctl);
    if(return_home_between_poses_)
    {
      beginReturnHome(
          "operator skipped unreachable or unstable pose; returning home without a sample");
    }
    else
    {
      advanceCandidate(ctl);
    }
    refreshMotionSnapshot(ctl);
    return false;
  }

  if((phase_ == Phase::MOVE_TARGET || phase_ == Phase::RETURN_HOME)
     && phaseElapsed() > phase_timeout_s_)
  {
    holdCurrentPose(ctl);
    setPhase(Phase::ERROR, "motion timeout; inspect the robot and use Abort and Return Home");
    refreshMotionSnapshot(ctl);
    return false;
  }

  switch(phase_)
  {
    case Phase::PREFLIGHT:
    {
      if(!board_mount_confirmed_ || !homePostureReached(ctl)) { return false; }
      std::string reason;
      if(!supervisorReady(reason, !dry_run_)) { return false; }
      activateCartesianControl(ctl);
      if(!replay_mode_) { generateSuggestedCandidates(); }
      if(candidates_.empty())
      {
        setPhase(Phase::ERROR, "no calibration candidates available");
        return false;
      }
      setPhase(Phase::WAIT_APPROVAL,
               "preflight passed; press Show Next Candidate to reveal the first target");
      return false;
    }

    case Phase::WAIT_APPROVAL:
    {
      if(show_candidate_requested_)
      {
        show_candidate_requested_ = false;
        approve_requested_ = false;
        if(candidate_index_ >= candidates_.size())
        {
          finishCollection("candidate list complete");
          return false;
        }
        Candidate & candidate = candidates_[candidate_index_];
        evaluateCandidateSafety(candidate, measuredPose(ctl));
        candidate_preview_visible_ = true;
        status_text_ =
            "WAIT_APPROVAL: candidate shown; inspect RViz, then Approve Motion or Skip Pose";
        mc_rtc::log::info("HandEyeCalibration: showing {}", candidateDescription());
        refreshMotionSnapshot(ctl);
        return false;
      }
      if(skip_requested_)
      {
        skip_requested_ = false;
        ++skipped_count_;
        mc_rtc::log::warning("HandEyeCalibration: skipped {}", candidateDescription());
        advanceCandidate(ctl);
        return false;
      }
      if(!approve_requested_) { return false; }
      approve_requested_ = false;
      if(!candidate_preview_visible_)
      {
        status_text_ =
            "WAIT_APPROVAL: motion blocked; press Show Next Candidate before approval";
        mc_rtc::log::warning(
            "HandEyeCalibration: Approve Motion ignored until Show Next Candidate is pressed");
        return false;
      }
      if(candidate_index_ >= candidates_.size())
      {
        finishCollection("candidate list complete");
        return false;
      }
      Candidate & candidate = candidates_[candidate_index_];
      evaluateCandidateSafety(candidate, measuredPose(ctl));
      if(!candidate.safe)
      {
        status_text_ = "WAIT_APPROVAL: motion blocked: " + candidate.safety_detail;
        mc_rtc::log::error("HandEyeCalibration: motion blocked: {}", candidate.safety_detail);
        return false;
      }
      std::string reason;
      if(!supervisorReady(reason, !dry_run_))
      {
        mc_rtc::log::warning("HandEyeCalibration: motion blocked: {}", reason);
        return false;
      }
      commanded_pose_ = controlPose(ctl);
      setPhase(Phase::MOVE_TARGET, candidate.label);
      return false;
    }

    case Phase::MOVE_TARGET:
    {
      const TargetPose & target = candidates_[candidate_index_].target;
      stepToward(ctl, target, ctl.timeStep);
      if(poseReached(ctl, target))
      {
        holdCurrentPose(ctl);
        setPhase(Phase::WAIT_STABLE, "target reached; waiting for measured stability");
      }
      return false;
    }

    case Phase::WAIT_STABLE:
    {
      holdCurrentPose(ctl);
      std::string reason;
      const bool supervisor_ready = supervisorReady(reason, !dry_run_);
      const bool stable = robotStable(ctl);
      refreshMotionSnapshot(ctl, true, stable);
      if(!supervisor_ready || !stable)
      {
        if(phaseElapsed() > stability_timeout_s_)
        {
          const std::string detail =
              !supervisor_ready ? reason : "robot did not remain inside the stability limits";
          setPhase(Phase::ERROR,
                   "stability timeout: " + detail
                       + "; use Skip Pose / Return Home to continue");
        }
        return false;
      }
      if(dry_run_)
      {
        ++tested_count_;
        if(return_home_between_poses_)
        {
          beginReturnHome("motion-only target verified");
        }
        else
        {
          advanceCandidate(ctl);
        }
      }
      else
      {
        sample_request_active_ = true;
        setPhase(Phase::SAMPLE_PENDING, "headless supervisor is capturing the sample");
        refreshMotionSnapshot(ctl, true, true);
      }
      return false;
    }

    case Phase::SAMPLE_PENDING:
    {
      holdCurrentPose(ctl);
      refreshMotionSnapshot(ctl, true, true);
      if(phaseElapsed() > sample_timeout_s_)
      {
        sample_request_active_ = false;
        setPhase(Phase::ERROR, "sample acknowledgement timed out; use Retry Sample");
      }
      return false;
    }

    case Phase::RETURN_HOME:
    {
      stepToward(ctl, home_pose_, ctl.timeStep);
      // The Cartesian and posture objectives describe the same saved home
      // configuration. Keep both active so redundant joints cannot finish in
      // a different posture merely because the end effector reached home.
      if(posture_task_) { posture_task_->posture(home_posture_); }
      if(!homePoseReached(ctl) || !homePostureReached(ctl)) { return false; }
      commanded_pose_ = home_pose_;
      ee_task_->set_ef_pose(asPTransform(home_pose_));
      if(posture_task_) { posture_task_->posture(home_posture_); }
      if(!robotStable(ctl)) { return false; }
      if(finish_after_home_)
      {
        finish_after_home_ = false;
        savePoseBank(!dry_run_ && acknowledged_sample_count_ >= static_cast<size_t>(min_samples_));
        setPhase(Phase::COMPLETE,
                 dry_run_ ? "motion-only pass complete"
                          : "collection complete; supervisor computing official algorithms");
      }
      else
      {
        advanceCandidate(ctl);
      }
      return false;
    }

    case Phase::COMPLETE:
    {
      refreshMotionSnapshot(ctl, true, true);
      if(phaseElapsed() >= 1.0)
      {
        output("DONE");
        return true;
      }
      return false;
    }

    case Phase::ERROR:
      if(cartesian_active_) { holdCurrentPose(ctl); }
      return false;
  }
  return false;
}

void MyFirstFSMController_HandEyeCalibration::teardown(mc_control::fsm::Controller & ctl)
{
  if(motion_publish_timer_) { motion_publish_timer_->cancel(); }
  motion_publish_timer_.reset();
  sample_result_sub_.reset();
  supervisor_status_sub_.reset();
  motion_status_pub_.reset();
  ctl.gui()->removeCategory({"HandEyeCalibration"});
  if(posture_task_) { posture_task_->resetJointsSelector(ctl.solver()); }
  posture_task_.reset();
  if(ee_task_) { ctl.solver().removeTask(ee_task_); }
  ee_task_.reset();
}

EXPORT_SINGLE_STATE("MyFirstFSMController_HandEyeCalibration", MyFirstFSMController_HandEyeCalibration)
