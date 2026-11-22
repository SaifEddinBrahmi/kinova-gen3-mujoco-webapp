#include "MyFirstFSMController_CoManipulationAdmittance.h"

#include "../MyFirstFSMController.h"

#include <mc_rtc/DataStore.h>
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc_ros/ros.h>
#include <mc_tasks/EndEffectorTask.h>
#include <mc_tasks/PostureTask.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <vector>

void MyFirstFSMController_CoManipulationAdmittance::configure(
    const mc_rtc::Configuration & config)
{
  configuration_valid_ = true;
  configuration_error_.clear();

  config("admittance_backend", admittance_backend_);
  config("body", body_name_);
  config("force_sensor", force_sensor_name_);
  config("wrench_frame", wrench_frame_);
  config("wrench_sequence_key", wrench_sequence_key_);
  config("wrench_valid_key", wrench_valid_key_);
  config("start_topic", start_topic_);
  config("stop_topic", stop_topic_);
  config("reset_topic", reset_topic_);
  config("status_topic", status_topic_);
  config("go_home_topic", go_home_topic_);
  config("motion_allowed_topic", motion_allowed_topic_);
  config("payload_released_topic", payload_released_topic_);
  config("ee_stiffness", ee_stiffness_);
  config("ee_weight", ee_weight_);
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
  config("left_knuckle_joint", left_knuckle_joint_);
  config("right_knuckle_joint", right_knuckle_joint_);
  config("tare_duration_s", tare_duration_s_);
  config("tare_timeout_s", tare_timeout_s_);
  config("tare_force_std_max_n", tare_force_std_max_n_);
  config("tare_min_samples", tare_min_samples_);
  config("deadband_n", deadband_n_);
  config("velocity_gain_m_s_per_n", velocity_gain_);
  config("filter_cutoff_hz", filter_cutoff_hz_);
  config("max_speed_m_s", max_speed_m_s_);
  config("max_acceleration_m_s2", max_acceleration_m_s2_);
  config("max_displacement_m", max_displacement_m_);
  config("max_z_speed_m_s", max_z_speed_m_s_);
  config("max_z_acceleration_m_s2", max_z_acceleration_m_s2_);
  if(config.has("max_z_displacement_m"))
  {
    config("max_z_displacement_m", max_z_displacement_m_);
  }
  else
  {
    config("max_z_drift_m", max_z_displacement_m_);
  }
  config("max_orientation_drift_rad", max_orientation_drift_rad_);
  config("force_limit_n", force_limit_n_);
  config("torque_limit_nm", torque_limit_nm_);
  config("first_wrench_timeout_s", first_wrench_timeout_s_);
  config("wrench_timeout_s", wrench_timeout_s_);
  config("motion_allowed_timeout_s", motion_allowed_timeout_s_);
  config("start_handoff_delay_s", start_handoff_delay_s_);
  config("handoff_timeout_s", handoff_timeout_s_);
  config("payload_timeout_s", payload_timeout_s_);
  config("required_fresh_feedback_packets", required_fresh_feedback_packets_);
  config("low_level_sync_tolerance_rad", low_level_sync_tolerance_rad_);
  config("require_motion_allowed", require_motion_allowed_);
  config("frame_mapping_confirmed", frame_mapping_confirmed_);
  config("enable_z_admittance", enable_z_admittance_);
  config("enforce_supervisor_motion_limits",
         enforce_supervisor_motion_limits_);
  config("observation_only", observation_only_);
  config("enabled", enabled_);
  config("auto_start", auto_start_);
  config("require_payload_configuration", require_payload_configuration_);
  config("force_axis_sign", force_axis_sign_);

  if(admittance_backend_ != "custom_twist"
     && admittance_backend_ != "native_kortex")
  {
    invalidateConfiguration(
        "admittance_backend must be 'custom_twist' or 'native_kortex'");
  }
  if(admittance_backend_ == "custom_twist"
     && !enforce_supervisor_motion_limits_)
  {
    invalidateConfiguration(
        "custom_twist requires enforce_supervisor_motion_limits=true");
  }

  if(wrench_frame_ != "sensor" && wrench_frame_ != "base")
  {
    invalidateConfiguration("wrench_frame must be 'sensor' or 'base'");
  }
  if(body_name_.empty()) { invalidateConfiguration("body must not be empty"); }
  if(force_sensor_name_.empty())
  {
    invalidateConfiguration("force_sensor must not be empty");
  }
  if(!planar_admittance::positiveFinite(ee_stiffness_))
  {
    invalidateConfiguration("ee_stiffness must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(ee_weight_))
  {
    invalidateConfiguration("ee_weight must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(posture_stiffness_))
  {
    invalidateConfiguration("posture_stiffness must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(posture_weight_))
  {
    invalidateConfiguration("posture_weight must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(tare_duration_s_))
  {
    invalidateConfiguration("tare_duration_s must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(tare_timeout_s_)
     || tare_timeout_s_ < tare_duration_s_)
  {
    invalidateConfiguration(
        "tare_timeout_s must be finite and at least tare_duration_s");
  }
  if(!planar_admittance::positiveFinite(tare_force_std_max_n_))
  {
    invalidateConfiguration(
        "tare_force_std_max_n must be finite and positive");
  }
  if(tare_min_samples_ < 2)
  {
    invalidateConfiguration("tare_min_samples must be at least 2");
  }
  if(!planar_admittance::nonNegativeFinite(deadband_n_))
  {
    invalidateConfiguration("deadband_n must be finite and non-negative");
  }
  if(!planar_admittance::positiveFinite(velocity_gain_))
  {
    invalidateConfiguration(
        "velocity_gain_m_s_per_n must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(filter_cutoff_hz_))
  {
    invalidateConfiguration("filter_cutoff_hz must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(max_speed_m_s_))
  {
    invalidateConfiguration("max_speed_m_s must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(max_acceleration_m_s2_))
  {
    invalidateConfiguration(
        "max_acceleration_m_s2 must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(max_displacement_m_))
  {
    invalidateConfiguration(
        "max_displacement_m must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(max_z_speed_m_s_))
  {
    invalidateConfiguration("max_z_speed_m_s must be finite and positive");
  }
  if(max_z_speed_m_s_ > max_speed_m_s_)
  {
    invalidateConfiguration(
        "max_z_speed_m_s must not exceed max_speed_m_s");
  }
  if(!planar_admittance::positiveFinite(max_z_acceleration_m_s2_))
  {
    invalidateConfiguration(
        "max_z_acceleration_m_s2 must be finite and positive");
  }
  if(max_z_acceleration_m_s2_ > max_acceleration_m_s2_)
  {
    invalidateConfiguration(
        "max_z_acceleration_m_s2 must not exceed "
        "max_acceleration_m_s2");
  }
  if(!planar_admittance::positiveFinite(max_z_displacement_m_))
  {
    invalidateConfiguration(
        "max_z_displacement_m must be finite and positive");
  }
  if(max_z_displacement_m_ > max_displacement_m_)
  {
    invalidateConfiguration(
        "max_z_displacement_m must not exceed max_displacement_m");
  }
  if(!planar_admittance::positiveFinite(max_orientation_drift_rad_))
  {
    invalidateConfiguration(
        "max_orientation_drift_rad must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(force_limit_n_))
  {
    invalidateConfiguration("force_limit_n must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(torque_limit_nm_))
  {
    invalidateConfiguration("torque_limit_nm must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(first_wrench_timeout_s_)
     || first_wrench_timeout_s_ < wrench_timeout_s_)
  {
    invalidateConfiguration(
        "first_wrench_timeout_s must be finite and at least wrench_timeout_s");
  }
  if(!planar_admittance::positiveFinite(wrench_timeout_s_))
  {
    invalidateConfiguration("wrench_timeout_s must be finite and positive");
  }
  if(require_motion_allowed_
     && !planar_admittance::positiveFinite(motion_allowed_timeout_s_))
  {
    invalidateConfiguration(
        "motion_allowed_timeout_s must be finite and positive");
  }
  if(!std::isfinite(start_handoff_delay_s_)
     || start_handoff_delay_s_ < 0.0)
  {
    invalidateConfiguration(
        "start_handoff_delay_s must be finite and non-negative");
  }
  if(!planar_admittance::positiveFinite(handoff_timeout_s_))
  {
    invalidateConfiguration("handoff_timeout_s must be finite and positive");
  }
  if(!planar_admittance::positiveFinite(payload_timeout_s_))
  {
    invalidateConfiguration("payload_timeout_s must be finite and positive");
  }
  if(required_fresh_feedback_packets_ < 2)
  {
    invalidateConfiguration("required_fresh_feedback_packets must be at least 2");
  }
  if(!planar_admittance::positiveFinite(low_level_sync_tolerance_rad_))
  {
    invalidateConfiguration(
        "low_level_sync_tolerance_rad must be finite and positive");
  }
  if(deadband_n_ >= force_limit_n_)
  {
    invalidateConfiguration("deadband_n must be lower than force_limit_n");
  }
  if(!planar_admittance::validAxisSigns(force_axis_sign_))
  {
    invalidateConfiguration(
        "force_axis_sign entries must each be +1 or -1");
  }
}

void MyFirstFSMController_CoManipulationAdmittance::invalidateConfiguration(
    const std::string & reason)
{
  configuration_valid_ = false;
  frame_mapping_confirmed_ = false;
  if(configuration_error_.empty()) { configuration_error_ = reason; }
  mc_rtc::log::error(
      "CoManipulationAdmittance: invalid configuration: {}", reason);
}

bool MyFirstFSMController_CoManipulationAdmittance::usesNativeAdmittance() const
{
  return admittance_backend_ == "native_kortex";
}

bool MyFirstFSMController_CoManipulationAdmittance::configuredForHandoff(
    const mc_control::fsm::Controller & ctl,
    std::string & reason) const
{
  if(!enabled_)
  {
    reason = "high-level admittance is disabled in this profile";
    return false;
  }
  if(!configuration_valid_)
  {
    reason = "invalid configuration: " + configuration_error_;
    return false;
  }
  if(!ctl.realRobot().hasBody(body_name_))
  {
    reason = "body '" + body_name_ + "' is missing from the measured robot";
    return false;
  }
  if(!ee_task_)
  {
    reason = "Cartesian synchronization task is unavailable";
    return false;
  }
  if(!ctl.realRobot().hasForceSensor(force_sensor_name_))
  {
    reason = "force sensor '" + force_sensor_name_
             + "' is missing from the measured robot";
    return false;
  }
  if(!driverInterfacesAvailable(ctl))
  {
    reason = "mc_kortex high-level control interfaces for backend '"
             + admittance_backend_ + "' are unavailable";
    return false;
  }
  return true;
}

bool MyFirstFSMController_CoManipulationAdmittance::configuredForMotion(
    const mc_control::fsm::Controller & ctl,
    std::string & reason) const
{
  if(!configuredForHandoff(ctl, reason)) { return false; }
  if(observation_only_)
  {
    reason = "profile is observation-only";
    return false;
  }
  if(!frame_mapping_confirmed_)
  {
    reason = "force frame mapping is not confirmed in the controller profile";
    return false;
  }
  return true;
}

bool MyFirstFSMController_CoManipulationAdmittance::driverInterfacesAvailable(
    const mc_control::fsm::Controller & ctl) const
{
  const auto & datastore = ctl.datastore();
  const bool common = datastore.has(request_high_level_key_)
                      && datastore.has(request_stop_key_)
                      && datastore.has(request_low_level_key_)
                      && datastore.has(driver_state_key_)
                      && datastore.has(driver_ready_key_)
                      && datastore.has(driver_fault_key_)
                      && datastore.has(servoing_mode_key_)
                      && datastore.has(arm_state_key_)
                      && datastore.has(high_level_owned_key_)
                      && datastore.has(requested_twist_key_)
                      && datastore.has(transmitted_twist_key_)
                      && datastore.has(command_age_key_)
                      && datastore.has(gripper_target_key_);
  if(!common) { return false; }
  if(require_payload_configuration_)
  {
    const bool payload = datastore.has(request_payload_key_)
                         && datastore.has(request_payload_reset_key_)
                         && datastore.has(payload_state_key_)
                         && datastore.has(payload_configured_key_)
                         && datastore.has(payload_requested_mass_key_)
                         && datastore.has(payload_mass_key_)
                         && datastore.has(payload_com_key_)
                         && datastore.has(payload_requested_inertia_key_)
                         && datastore.has(payload_inertia_key_)
                         && datastore.has(payload_inertia_supported_key_)
                         && datastore.has(payload_fault_key_)
                         && datastore.has(payload_startup_nonzero_key_);
    if(!payload) { return false; }
  }
  if(usesNativeAdmittance())
  {
    return datastore.has(request_native_key_)
           && datastore.has(keepalive_key_)
           && datastore.has(native_active_key_)
           && datastore.has(native_pending_key_)
           && datastore.has(control_mode_key_);
  }
  return datastore.has(set_twist_key_);
}

std::int64_t MyFirstFSMController_CoManipulationAdmittance::nowNanoseconds()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             Clock::now().time_since_epoch())
      .count();
}

const char * MyFirstFSMController_CoManipulationAdmittance::phaseName(
    Phase phase)
{
  switch(phase)
  {
    case Phase::HOLD:
      return "HOLD";
    case Phase::APPLY_PAYLOAD:
      return "APPLY_PAYLOAD";
    case Phase::WAIT_PAYLOAD:
      return "WAIT_PAYLOAD";
    case Phase::REQUEST_HIGH_LEVEL:
      return "REQUEST_HIGH_LEVEL";
    case Phase::WAIT_HIGH_LEVEL:
      return "WAIT_HIGH_LEVEL";
    case Phase::WAIT_FRESH_FEEDBACK:
      return "WAIT_FRESH_FEEDBACK";
    case Phase::TARE:
      return "TARE";
    case Phase::REQUEST_NATIVE:
      return "REQUEST_NATIVE";
    case Phase::WAIT_NATIVE:
      return "WAIT_NATIVE";
    case Phase::ACTIVE:
      return "ACTIVE";
    case Phase::HOLD_HIGH_LEVEL:
      return "HOLD_HIGH_LEVEL";
    case Phase::REQUEST_LOW_LEVEL:
      return "REQUEST_LOW_LEVEL";
    case Phase::WAIT_LOW_LEVEL:
      return "WAIT_LOW_LEVEL";
    case Phase::ERROR:
      return "ERROR";
  }
  return "UNKNOWN";
}

void MyFirstFSMController_CoManipulationAdmittance::publishStatus()
{
  if(!status_pub_) { return; }
  std::ostringstream out;
  out << phaseName(phase_) << ": " << stop_reason_
      << " | safety=" << safety_state_
      << " | backend=" << admittance_backend_
      << " | driver=" << driver_state_
      << " | payload=" << payload_state_
      << " | payload_mass=" << payload_applied_mass_kg_
      << " | native_active="
      << (driver_native_active_ ? "true" : "false");
  if(!driver_fault_.empty()) { out << " | driver_fault=" << driver_fault_; }
  std_msgs::msg::String msg;
  msg.data = out.str();
  status_pub_->publish(msg);
}

void MyFirstFSMController_CoManipulationAdmittance::setPhase(
    Phase phase,
    const std::string & reason)
{
  phase_ = phase;
  phase_start_time_ = Clock::now();
  stop_reason_ = reason;
  status_publish_counter_ = 0;
  publishStatus();
  mc_rtc::log::info(
      "CoManipulationAdmittance: {} - {}", phaseName(phase_), reason);
}

void MyFirstFSMController_CoManipulationAdmittance::updateDriverStatus(
    mc_control::fsm::Controller & ctl)
{
  if(!driverInterfacesAvailable(ctl))
  {
    driver_state_ = "UNAVAILABLE";
    driver_ready_ = false;
    driver_high_level_owned_ = false;
    driver_native_active_ = false;
    driver_native_pending_ = false;
    control_mode_ = 0;
    driver_fault_.clear();
    return;
  }

  const auto & datastore = ctl.datastore();
  driver_state_ = datastore.get<std::string>(driver_state_key_);
  driver_ready_ = datastore.get<bool>(driver_ready_key_);
  driver_fault_ = datastore.get<std::string>(driver_fault_key_);
  servoing_mode_ = datastore.get<int>(servoing_mode_key_);
  arm_state_ = datastore.get<int>(arm_state_key_);
  driver_high_level_owned_ =
      datastore.get<bool>(high_level_owned_key_);
  if(datastore.has(native_active_key_))
  {
    driver_native_active_ = datastore.get<bool>(native_active_key_);
  }
  if(datastore.has(native_pending_key_))
  {
    driver_native_pending_ = datastore.get<bool>(native_pending_key_);
  }
  if(datastore.has(control_mode_key_))
  {
    control_mode_ = datastore.get<int>(control_mode_key_);
  }
  driver_requested_twist_ =
      datastore.get<Eigen::Vector3d>(requested_twist_key_);
  driver_transmitted_twist_ =
      datastore.get<Eigen::Vector3d>(transmitted_twist_key_);
  driver_command_age_s_ = datastore.get<double>(command_age_key_);
  driver_gripper_target_ = datastore.get<double>(gripper_target_key_);
  if(datastore.has(payload_state_key_))
  {
    payload_state_ = datastore.get<std::string>(payload_state_key_);
    driver_payload_configured_ = datastore.get<bool>(payload_configured_key_);
    payload_requested_mass_kg_ = datastore.get<double>(payload_requested_mass_key_);
    payload_applied_mass_kg_ = datastore.get<double>(payload_mass_key_);
    payload_applied_com_m_ = datastore.get<Eigen::Vector3d>(payload_com_key_);
    payload_applied_inertia_ = datastore.get<Eigen::Matrix3d>(payload_inertia_key_);
    payload_inertia_supported_ = datastore.get<bool>(payload_inertia_supported_key_);
    payload_fault_ = datastore.get<std::string>(payload_fault_key_);
    payload_startup_nonzero_ = datastore.get<bool>(payload_startup_nonzero_key_);
  }
}

bool MyFirstFSMController_CoManipulationAdmittance::requestHighLevel(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.datastore().has(request_high_level_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool>(request_high_level_key_);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: high-level request failed: {}",
        exception.what());
    return false;
  }
}

bool MyFirstFSMController_CoManipulationAdmittance::setDriverTwist(
    mc_control::fsm::Controller & ctl,
    const Eigen::Vector3d & velocity_xyz)
{
  if(!ctl.datastore().has(set_twist_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool, const Eigen::Vector3d &>(
        set_twist_key_, velocity_xyz);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: twist request failed: {}",
        exception.what());
    return false;
  }
}

bool MyFirstFSMController_CoManipulationAdmittance::requestNativeAdmittance(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.datastore().has(request_native_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool>(request_native_key_);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: native admittance request failed: {}",
        exception.what());
    return false;
  }
}

bool MyFirstFSMController_CoManipulationAdmittance::keepDriverAlive(
    mc_control::fsm::Controller & ctl)
{
  if(!usesNativeAdmittance())
  {
    return setDriverTwist(ctl, Eigen::Vector3d::Zero());
  }
  if(!ctl.datastore().has(keepalive_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool>(keepalive_key_);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: driver heartbeat failed: {}",
        exception.what());
    return false;
  }
}

bool MyFirstFSMController_CoManipulationAdmittance::requestDriverStop(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.datastore().has(request_stop_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool>(request_stop_key_);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: stop request failed: {}",
        exception.what());
    return false;
  }
}

bool MyFirstFSMController_CoManipulationAdmittance::requestLowLevel(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.datastore().has(request_low_level_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool>(request_low_level_key_);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: low-level request failed: {}",
        exception.what());
    return false;
  }
}

void MyFirstFSMController_CoManipulationAdmittance::updatePayloadSource(
    const mc_control::fsm::Controller & ctl)
{
  const auto & datastore = ctl.datastore();
  const bool available = datastore.has("GraspSequence::PayloadValid")
                         && datastore.has("GraspSequence::PayloadMass")
                         && datastore.has("GraspSequence::PayloadCoMTool")
                         && datastore.has("GraspSequence::PayloadInertiaTool");
  payload_source_valid_ = available
                          && datastore.get<bool>("GraspSequence::PayloadValid");
  if(!available) { return; }
  payload_source_mass_kg_ = datastore.get<double>("GraspSequence::PayloadMass");
  payload_source_com_tool_m_ =
      datastore.get<Eigen::Vector3d>("GraspSequence::PayloadCoMTool");
  payload_source_inertia_tool_ =
      datastore.get<Eigen::Matrix3d>("GraspSequence::PayloadInertiaTool");
}

bool MyFirstFSMController_CoManipulationAdmittance::payloadSourceReady(
    std::string & reason) const
{
  if(!require_payload_configuration_) { return true; }
  if(!payload_source_valid_)
  {
    reason = "waiting for a synchronized grasp payload";
    return false;
  }
  if(!std::isfinite(payload_source_mass_kg_) || payload_source_mass_kg_ <= 0.0)
  {
    reason = "payload mass must be measured and positive";
    return false;
  }
  if(!payload_source_com_tool_m_.allFinite()
     || !payload_source_inertia_tool_.allFinite()
     || payload_source_inertia_tool_.diagonal().minCoeff() <= 0.0)
  {
    reason = "payload COM or inertia is invalid";
    return false;
  }
  return true;
}

bool MyFirstFSMController_CoManipulationAdmittance::requestPayloadConfiguration(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.datastore().has(request_payload_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool,
                                double,
                                const Eigen::Vector3d &,
                                const Eigen::Matrix3d &>(
        request_payload_key_, payload_source_mass_kg_,
        payload_source_com_tool_m_, payload_source_inertia_tool_);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: payload request failed: {}",
        exception.what());
    return false;
  }
}

bool MyFirstFSMController_CoManipulationAdmittance::requestPayloadReset(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.datastore().has(request_payload_reset_key_)) { return false; }
  try
  {
    return ctl.datastore().call<bool>(request_payload_reset_key_);
  }
  catch(const std::exception & exception)
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: payload restoration request failed: {}",
        exception.what());
    return false;
  }
}

void MyFirstFSMController_CoManipulationAdmittance::synchronizeControlTarget(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.realRobot().hasBody(body_name_)) { return; }
  measured_pose_ = ctl.realRobot().bodyPosW(body_name_);
  if(ee_task_) { ee_task_->set_ef_pose(measured_pose_); }
}

double MyFirstFSMController_CoManipulationAdmittance::
    controlToMeasuredJointError(
        const mc_control::fsm::Controller & ctl) const
{
  const auto & control_robot = ctl.robot();
  const auto & measured_robot = ctl.realRobot();
  const auto & order = control_robot.refJointOrder();
  double maximum = 0.0;
  bool found_arm_joint = false;
  for(const auto & joint_name : order)
  {
    if(joint_name.find("robotiq_85_") != std::string::npos) { continue; }
    const int index = control_robot.jointIndexByName(joint_name);
    if(index < 0
       || index >= static_cast<int>(control_robot.mbc().q.size())
       || index >= static_cast<int>(measured_robot.mbc().q.size())
       || control_robot.mbc().q[static_cast<size_t>(index)].empty()
       || measured_robot.mbc().q[static_cast<size_t>(index)].empty())
    {
      continue;
    }
    const double delta = std::remainder(
        control_robot.mbc().q[static_cast<size_t>(index)][0]
            - measured_robot.mbc().q[static_cast<size_t>(index)][0],
        2.0 * 3.14159265358979323846);
    maximum = std::max(maximum, std::abs(delta));
    found_arm_joint = true;
  }
  return found_arm_joint ? maximum
                         : std::numeric_limits<double>::infinity();
}

double MyFirstFSMController_CoManipulationAdmittance::
    measuredOrientationDrift(
        const mc_control::fsm::Controller & ctl) const
{
  if(!ctl.realRobot().hasBody(body_name_))
  {
    return std::numeric_limits<double>::infinity();
  }
  Eigen::Quaterniond anchor(anchor_pose_.rotation().transpose());
  Eigen::Quaterniond measured(
      ctl.realRobot().bodyPosW(body_name_).rotation().transpose());
  anchor.normalize();
  measured.normalize();
  return anchor.angularDistance(measured);
}

bool MyFirstFSMController_CoManipulationAdmittance::beginHighLevel(
    mc_control::fsm::Controller & ctl,
    const std::string & reason)
{
  std::string rejection_reason;
  if(!configuredForHandoff(ctl, rejection_reason))
  {
    latchError(ctl, "high-level handoff rejected: " + rejection_reason);
    return false;
  }
  if(!safetyFresh())
  {
    latchError(
        ctl,
        "high-level handoff rejected: human-safety heartbeat is false, "
        "missing, or stale");
    return false;
  }
  synchronizeControlTarget(ctl);
  commanded_velocity_xyz_.setZero();
  fault_stop_request_sent_ = false;
  if(!requestHighLevel(ctl))
  {
    latchError(ctl, "mc_kortex rejected the high-level ownership request");
    return false;
  }
  low_level_request_sent_ = false;
  return_home_after_handback_ = false;
  setPhase(Phase::REQUEST_HIGH_LEVEL, reason);
  return true;
}

bool MyFirstFSMController_CoManipulationAdmittance::beginTare(
    mc_control::fsm::Controller & ctl,
    const std::string & reason)
{
  std::string rejection_reason;
  if(!configuredForHandoff(ctl, rejection_reason))
  {
    latchError(ctl, "tare rejected: " + rejection_reason);
    return false;
  }
  if(!observation_only_
     && !configuredForMotion(ctl, rejection_reason))
  {
    latchError(ctl, "tare rejected: " + rejection_reason);
    return false;
  }
  updateDriverStatus(ctl);
  if(!driver_ready_ || !driver_high_level_owned_)
  {
    latchError(ctl, "tare rejected: high-level Kortex control is not ready");
    return false;
  }
  synchronizeControlTarget(ctl);
  commanded_velocity_xyz_.setZero();
  if(!keepDriverAlive(ctl))
  {
    latchError(ctl, "tare rejected: zero-twist keepalive was not accepted");
    return false;
  }
  anchor_pose_ = measured_pose_;
  tare_statistics_.reset();
  latest_tare_force_std_.setZero();
  filtered_force_base_.setZero();
  effective_force_base_.setZero();
  residual_force_base_.setZero();
  tare_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
  residual_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
  if(ctl.datastore().has(wrench_sequence_key_))
  {
    last_wrench_sequence_ =
        ctl.datastore().get<std::uint64_t>(wrench_sequence_key_);
  }
  have_wrench_sample_ = false;
  last_wrench_time_ = Clock::time_point::min();
  safety_state_ = "waiting for tare data";
  setPhase(Phase::TARE, reason);
  return true;
}

void MyFirstFSMController_CoManipulationAdmittance::beginLowLevelReturn(
    mc_control::fsm::Controller & ctl,
    bool return_home,
    const std::string & reason)
{
  synchronizeControlTarget(ctl);
  commanded_velocity_xyz_.setZero();
  if(driver_ready_) { keepDriverAlive(ctl); }
  if(driver_high_level_owned_) { requestDriverStop(ctl); }
  return_home_after_handback_ = return_home;
  low_level_hold_reason_ = reason;
  low_level_request_sent_ = false;
  setPhase(Phase::REQUEST_LOW_LEVEL, reason);
}

void MyFirstFSMController_CoManipulationAdmittance::latchError(
    mc_control::fsm::Controller & ctl,
    const std::string & reason)
{
  synchronizeControlTarget(ctl);
  commanded_velocity_xyz_.setZero();
  if(driver_ready_) { keepDriverAlive(ctl); }
  fault_stop_request_sent_ = false;
  if(driver_high_level_owned_)
  {
    fault_stop_request_sent_ = requestDriverStop(ctl);
  }
  safety_state_ = "fault latched";
  setPhase(
      Phase::ERROR,
      reason
          + "; publish /co_manipulation/reset after correcting the cause");
  mc_rtc::log::error(
      "CoManipulationAdmittance: safety stop - {}", reason);
}

bool MyFirstFSMController_CoManipulationAdmittance::updateWrench(
    mc_control::fsm::Controller & ctl)
{
  if(!ctl.realRobot().hasForceSensor(force_sensor_name_))
  {
    safety_state_ = "force sensor unavailable";
    return false;
  }
  if(!ctl.datastore().has(wrench_valid_key_)
     || !ctl.datastore().has(wrench_sequence_key_))
  {
    safety_state_ = "wrench datastore unavailable";
    return false;
  }
  if(!ctl.datastore().get<bool>(wrench_valid_key_))
  {
    safety_state_ = "wrench invalid";
    return false;
  }

  const std::uint64_t sequence =
      ctl.datastore().get<std::uint64_t>(wrench_sequence_key_);
  if(sequence == last_wrench_sequence_) { return false; }

  const sva::ForceVecd wrench =
      ctl.realRobot().forceSensor(force_sensor_name_).wrench();
  if(!wrench.vector().allFinite())
  {
    safety_state_ = "wrench contains non-finite values";
    return false;
  }
  last_wrench_sequence_ = sequence;
  last_wrench_time_ = Clock::now();
  have_wrench_sample_ = true;
  raw_wrench_ = wrench;
  return true;
}

bool MyFirstFSMController_CoManipulationAdmittance::wrenchFresh() const
{
  if(!driver_high_level_owned_) { return false; }
  return planar_admittance::sampleFresh(
      have_wrench_sample_, wrenchAgeSeconds(), wrench_timeout_s_);
}

double MyFirstFSMController_CoManipulationAdmittance::wrenchAgeSeconds() const
{
  if(!have_wrench_sample_)
  {
    return std::numeric_limits<double>::infinity();
  }
  return std::max(
      0.0,
      std::chrono::duration<double>(Clock::now() - last_wrench_time_)
          .count());
}

bool MyFirstFSMController_CoManipulationAdmittance::safetyFresh() const
{
  if(!require_motion_allowed_) { return true; }
  if(!have_motion_allowed_.load() || !motion_allowed_.load()) { return false; }
  const std::int64_t age_ns =
      nowNanoseconds() - motion_allowed_time_ns_.load();
  return planar_admittance::sampleFresh(
      true,
      static_cast<double>(age_ns) * 1e-9,
      motion_allowed_timeout_s_);
}

bool MyFirstFSMController_CoManipulationAdmittance::checkRuntimeSafety(
    mc_control::fsm::Controller & ctl,
    bool require_fresh_wrench)
{
  updateDriverStatus(ctl);
  if(!driver_fault_.empty() || driver_state_ == "FAULT")
  {
    latchError(
        ctl,
        "mc_kortex translational-control fault: "
            + (driver_fault_.empty() ? driver_state_ : driver_fault_));
    return false;
  }
  if(!driver_ready_ || !driver_high_level_owned_)
  {
    latchError(ctl, "mc_kortex high-level control is not ready");
    return false;
  }
  if(require_fresh_wrench && !wrenchFresh())
  {
    safety_state_ = "supervised stop: external wrench data is stale";
    beginLowLevelReturn(
        ctl, false, "external wrench stale; returning to supervised low-level hold");
    return false;
  }
  if(!safetyFresh())
  {
    safety_state_ = "supervised stop: human-safety heartbeat is stale or blocked";
    beginLowLevelReturn(
        ctl, false,
        "human-safety heartbeat stale or blocked; returning to supervised low-level hold");
    return false;
  }
  if(observation_only_)
  {
    safety_state_ = "observation ready";
  }
  else if(usesNativeAdmittance() && !enforce_supervisor_motion_limits_)
  {
    safety_state_ = "ready; Kortex firmware limits active";
  }
  else
  {
    safety_state_ = "ready";
  }
  return true;
}

bool MyFirstFSMController_CoManipulationAdmittance::
    updateResidualAndPoseSafety(mc_control::fsm::Controller & ctl)
{
  residual_wrench_ = raw_wrench_ - tare_wrench_;
  residual_force_base_ =
      forceInBase(ctl, residual_wrench_.force());

  measured_pose_ = ctl.realRobot().bodyPosW(body_name_);
  const Eigen::Vector3d translation_displacement =
      measured_pose_.translation() - anchor_pose_.translation();
  const Eigen::Vector2d planar_displacement =
      translation_displacement.head<2>();
  measured_translation_displacement_m_ =
      translation_displacement.norm();
  measured_planar_displacement_m_ = planar_displacement.norm();
  measured_z_displacement_m_ =
      std::abs(translation_displacement.z());
  measured_orientation_drift_rad_ = measuredOrientationDrift(ctl);
  if(!enforce_supervisor_motion_limits_) { return true; }
  if(residual_wrench_.force().norm() > force_limit_n_)
  {
    latchError(ctl, "residual force exceeds limit");
    return false;
  }
  if(residual_wrench_.couple().norm() > torque_limit_nm_)
  {
    latchError(ctl, "residual torque exceeds limit");
    return false;
  }
  if(measured_translation_displacement_m_ > max_displacement_m_)
  {
    latchError(ctl, "measured translation displacement limit reached");
    return false;
  }
  if(measured_z_displacement_m_ > max_z_displacement_m_)
  {
    latchError(ctl, "measured Z displacement exceeds limit");
    return false;
  }
  if(measured_orientation_drift_rad_ > max_orientation_drift_rad_)
  {
    latchError(ctl, "measured orientation drift exceeds limit");
    return false;
  }
  return true;
}

Eigen::Vector3d MyFirstFSMController_CoManipulationAdmittance::forceInBase(
    const mc_control::fsm::Controller & ctl,
    const Eigen::Vector3d & sensor_force) const
{
  const Eigen::Vector3d signed_force =
      force_axis_sign_.cwiseProduct(sensor_force);
  if(wrench_frame_ == "base") { return signed_force; }
  const auto & sensor =
      ctl.realRobot().forceSensor(force_sensor_name_);
  const Eigen::Matrix3d sensor_rotation_in_base =
      sensor.X_0_f(ctl.realRobot()).rotation().transpose();
  return planar_admittance::sensorForceToBase(
      sensor_rotation_in_base, signed_force);
}

void MyFirstFSMController_CoManipulationAdmittance::start(
    mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  const std::string prefix = "Kortex::" + ctl.robot().name() + "::";
  if(wrench_sequence_key_.empty())
  {
    wrench_sequence_key_ = prefix + "ExternalWrenchSequence";
  }
  if(wrench_valid_key_.empty())
  {
    wrench_valid_key_ = prefix + "ExternalWrenchValid";
  }
  request_high_level_key_ = prefix + "RequestPlanarHighLevel";
  set_twist_key_ = prefix + "SetTranslationalTwist";
  request_native_key_ = prefix + "RequestNativeCartesianAdmittance";
  keepalive_key_ = prefix + "PlanarKeepAlive";
  request_stop_key_ = prefix + "RequestPlanarStop";
  request_low_level_key_ = prefix + "RequestLowLevel";
  request_payload_key_ = prefix + "RequestPayloadConfiguration";
  request_payload_reset_key_ = prefix + "RequestPayloadReset";
  driver_state_key_ = prefix + "PlanarControlState";
  driver_ready_key_ = prefix + "PlanarReady";
  driver_fault_key_ = prefix + "PlanarFault";
  servoing_mode_key_ = prefix + "ServoingMode";
  arm_state_key_ = prefix + "ArmState";
  high_level_owned_key_ = prefix + "PlanarHighLevelOwned";
  requested_twist_key_ = prefix + "TranslationalRequestedTwist";
  transmitted_twist_key_ = prefix + "TranslationalTransmittedTwist";
  command_age_key_ = prefix + "PlanarCommandAge";
  gripper_target_key_ = prefix + "PlanarGripperTarget";
  native_active_key_ = prefix + "NativeAdmittanceActive";
  native_pending_key_ = prefix + "NativeAdmittancePending";
  control_mode_key_ = prefix + "KortexControlMode";
  payload_state_key_ = prefix + "PayloadState";
  payload_configured_key_ = prefix + "PayloadConfigured";
  payload_requested_mass_key_ = prefix + "PayloadRequestedMass";
  payload_mass_key_ = prefix + "PayloadMass";
  payload_com_key_ = prefix + "PayloadCoM";
  payload_requested_inertia_key_ = prefix + "PayloadRequestedInertia";
  payload_inertia_key_ = prefix + "PayloadInertia";
  payload_inertia_supported_key_ = prefix + "PayloadInertiaSupported";
  payload_fault_key_ = prefix + "PayloadFault";
  payload_startup_nonzero_key_ = prefix + "PayloadStartupNonzero";

  measured_pose_ = sva::PTransformd::Identity();
  anchor_pose_ = measured_pose_;
  if(ctl.realRobot().hasBody(body_name_)
     && ctl.robot().hasBody(body_name_))
  {
    measured_pose_ = ctl.realRobot().bodyPosW(body_name_);
    anchor_pose_ = measured_pose_;
    ee_task_ = std::make_shared<mc_tasks::EndEffectorTask>(
        body_name_,
        ctl.robots(),
        ctl.robot().robotIndex(),
        ee_stiffness_,
        ee_weight_);
    ctl.solver().addTask(ee_task_);
    ee_task_->set_ef_pose(measured_pose_);
  }

  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  if(posture_task_ && ee_task_)
  {
    const auto & joint_index_by_name =
        ctl.robot().mb().jointIndexByName();
    const bool gripper_available =
        joint_index_by_name.count(left_knuckle_joint_) != 0
        && joint_index_by_name.count(right_knuckle_joint_) != 0;
    if(gripper_available)
    {
      posture_task_->selectActiveJoints(
          ctl.solver(),
          {left_knuckle_joint_, right_knuckle_joint_});
    }
    else
    {
      posture_task_->selectActiveJoints(ctl.solver(), {});
      mc_rtc::log::warning(
          "CoManipulationAdmittance: Robotiq joints are unavailable; "
          "posture task holds no joints");
    }
    posture_task_->stiffness(posture_stiffness_);
    posture_task_->weight(posture_weight_);
  }
  else if(!posture_task_)
  {
    mc_rtc::log::warning(
        "CoManipulationAdmittance: no posture task is available");
  }

  start_requested_.store(false);
  stop_requested_.store(false);
  reset_requested_.store(false);
  go_home_requested_.store(false);
  payload_released_requested_.store(false);
  have_motion_allowed_.store(false);
  motion_allowed_.store(false);
  motion_allowed_time_ns_.store(0);
  have_wrench_sample_ = false;
  last_wrench_sequence_ = 0;
  last_wrench_time_ = Clock::time_point::min();
  return_home_after_handback_ = false;
  payload_restore_in_progress_ = false;
  low_level_hold_reason_.clear();
  low_level_request_sent_ = false;
  fault_stop_request_sent_ = false;
  fresh_feedback_packets_ = 0;
  activation_transition_duration_s_ = 0.0;
  activation_start_time_ = Clock::now();
  updatePayloadSource(ctl);

  if(!ctl.ensureRosExecutor())
  {
    mc_rtc::log::error(
        "CoManipulationAdmittance: ROS callbacks are unavailable; "
        "topic commands and heartbeat cannot run");
  }
  auto nh = mc_rtc::ROSBridge::get_node_handle();
  if(nh)
  {
    status_pub_ =
        nh->create_publisher<std_msgs::msg::String>(status_topic_, 10);
    start_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        start_topic_,
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data) { start_requested_.store(true); }
        });
    stop_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        stop_topic_,
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data) { stop_requested_.store(true); }
        });
    reset_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        reset_topic_,
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data) { reset_requested_.store(true); }
        });
    go_home_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        go_home_topic_,
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data) { go_home_requested_.store(true); }
        });
    motion_allowed_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        motion_allowed_topic_,
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          have_motion_allowed_.store(true);
          motion_allowed_.store(msg->data);
          motion_allowed_time_ns_.store(nowNanoseconds());
        });
    payload_released_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        payload_released_topic_,
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data) { payload_released_requested_.store(true); }
        });
  }
  else
  {
    mc_rtc::log::warning(
        "CoManipulationAdmittance: ROS bridge is unavailable");
  }

  ctl.logger().addLogEntry(
      "co_manipulation_raw_wrench",
      this,
      [this]() { return raw_wrench_; });
  ctl.logger().addLogEntry(
      "co_manipulation_tare_wrench",
      this,
      [this]() { return tare_wrench_; });
  ctl.logger().addLogEntry(
      "co_manipulation_residual_wrench",
      this,
      [this]() { return residual_wrench_; });
  ctl.logger().addLogEntry(
      "co_manipulation_residual_force_base",
      this,
      [this]() { return residual_force_base_; });
  ctl.logger().addLogEntry(
      "co_manipulation_filtered_force_base",
      this,
      [this]() { return filtered_force_base_; });
  ctl.logger().addLogEntry(
      "co_manipulation_effective_force_base",
      this,
      [this]() { return effective_force_base_; });
  ctl.logger().addLogEntry(
      "co_manipulation_commanded_velocity_xy",
      this,
      [this]()
      {
        return Eigen::Vector2d(
            commanded_velocity_xyz_.x(), commanded_velocity_xyz_.y());
      });
  ctl.logger().addLogEntry(
      "co_manipulation_commanded_velocity_xyz",
      this,
      [this]() { return commanded_velocity_xyz_; });
  ctl.logger().addLogEntry(
      "co_manipulation_driver_transmitted_twist",
      this,
      [this]() { return driver_transmitted_twist_; });
  ctl.logger().addLogEntry(
      "co_manipulation_wrench_age_s",
      this,
      [this]() { return wrenchAgeSeconds(); });
  ctl.logger().addLogEntry(
      "co_manipulation_wrench_sequence",
      this,
      [this]() { return last_wrench_sequence_; });
  ctl.logger().addLogEntry(
      "co_manipulation_measured_pose",
      this,
      [this]() { return measured_pose_; });
  ctl.logger().addLogEntry(
      "co_manipulation_translation_displacement_m",
      this,
      [this]() { return measured_translation_displacement_m_; });
  ctl.logger().addLogEntry(
      "co_manipulation_planar_displacement_m",
      this,
      [this]() { return measured_planar_displacement_m_; });
  ctl.logger().addLogEntry(
      "co_manipulation_z_drift_m",
      this,
      [this]() { return measured_z_displacement_m_; });
  ctl.logger().addLogEntry(
      "co_manipulation_z_displacement_m",
      this,
      [this]() { return measured_z_displacement_m_; });
  ctl.logger().addLogEntry(
      "co_manipulation_orientation_drift_rad",
      this,
      [this]() { return measured_orientation_drift_rad_; });
  ctl.logger().addLogEntry(
      "co_manipulation_control_joint_error_rad",
      this,
      [this]() { return control_joint_error_rad_; });
  ctl.logger().addLogEntry(
      "co_manipulation_driver_state",
      this,
      [this]() { return driver_state_; });
  ctl.logger().addLogEntry(
      "co_manipulation_driver_fault",
      this,
      [this]() { return driver_fault_; });
  ctl.logger().addLogEntry(
      "co_manipulation_admittance_backend",
      this,
      [this]() { return admittance_backend_; });
  ctl.logger().addLogEntry(
      "co_manipulation_native_admittance_active",
      this,
      [this]() { return driver_native_active_; });
  ctl.logger().addLogEntry(
      "co_manipulation_supervisor_motion_limits_enabled",
      this,
      [this]() { return enforce_supervisor_motion_limits_; });
  ctl.logger().addLogEntry(
      "co_manipulation_kortex_control_mode",
      this,
      [this]() { return control_mode_; });
  ctl.logger().addLogEntry(
      "co_manipulation_safety_state",
      this,
      [this]() { return safety_state_; });
  ctl.logger().addLogEntry(
      "co_manipulation_stop_reason",
      this,
      [this]() { return stop_reason_; });
  ctl.logger().addLogEntry(
      "co_manipulation_payload_state",
      this,
      [this]() { return payload_state_; });
  ctl.logger().addLogEntry(
      "co_manipulation_payload_requested_mass_kg",
      this,
      [this]() { return payload_requested_mass_kg_; });
  ctl.logger().addLogEntry(
      "co_manipulation_payload_applied_mass_kg",
      this,
      [this]() { return payload_applied_mass_kg_; });
  ctl.logger().addLogEntry(
      "co_manipulation_payload_com_tool_m",
      this,
      [this]() { return payload_applied_com_m_; });
  ctl.logger().addLogEntry(
      "co_manipulation_payload_requested_inertia_kg_m2",
      this,
      [this]()
      {
        return std::vector<double>{payload_source_inertia_tool_(0, 0),
                                   payload_source_inertia_tool_(1, 1),
                                   payload_source_inertia_tool_(2, 2),
                                   payload_source_inertia_tool_(0, 1),
                                   payload_source_inertia_tool_(0, 2),
                                   payload_source_inertia_tool_(1, 2)};
      });
  ctl.logger().addLogEntry(
      "co_manipulation_activation_transition_duration_s",
      this,
      [this]() { return activation_transition_duration_s_; });

  ctl.gui()->addElement(
      {"Admittance Control"},
      mc_rtc::gui::Label(
          "Phase",
          [this]() { return std::string(phaseName(phase_)); }),
      mc_rtc::gui::Label(
          "Backend",
          [this]()
          {
            return usesNativeAdmittance()
                       ? std::string("Kortex native Cartesian")
                       : std::string("mc_rtc custom twist");
          }),
      mc_rtc::gui::Label(
          "Mode",
          [this]()
          {
            if(!enabled_) { return std::string("disabled"); }
            if(observation_only_) { return std::string("observation only"); }
            if(usesNativeAdmittance())
            {
              return std::string("firmware 6D hand guiding");
            }
            return enable_z_admittance_
                       ? std::string("XYZ translation")
                       : std::string("XY translation");
          }),
      mc_rtc::gui::Label(
          "Motion constraints",
          [this]()
          {
            if(usesNativeAdmittance()
               && !enforce_supervisor_motion_limits_)
            {
              return std::string(
                  "Kortex original: 0.5 m/s, 50 deg/s, 40 N, 15 Nm");
            }
            return std::string("mc_rtc supervisor profile");
          }),
      mc_rtc::gui::Label(
          "Compliant force axes",
          [this]()
          {
            if(usesNativeAdmittance())
            {
              return std::string("firmware Cartesian 6D");
            }
            return enable_z_admittance_ ? std::string("Fx, Fy, Fz")
                                        : std::string("Fx, Fy");
          }),
      mc_rtc::gui::Label(
          "Status",
          [this]() { return stop_reason_; }),
      mc_rtc::gui::Label(
          "Safety",
          [this]() { return safety_state_; }),
      mc_rtc::gui::Label(
          "Driver state",
          [this]() { return driver_state_; }),
      mc_rtc::gui::Label(
          "Driver fault",
          [this]()
          {
            return driver_fault_.empty() ? std::string("none")
                                         : driver_fault_;
          }),
      mc_rtc::gui::Label(
          "Servoing / arm state",
          [this]()
          {
            return std::to_string(servoing_mode_) + " / "
                   + std::to_string(arm_state_);
          }),
      mc_rtc::gui::Label(
          "Kortex control mode",
          [this]() { return std::to_string(control_mode_); }),
      mc_rtc::gui::Label(
          "Native admittance",
          [this]()
          {
            if(driver_native_active_) { return std::string("ACTIVE"); }
            if(driver_native_pending_) { return std::string("pending"); }
            return std::string("inactive");
          }),
      mc_rtc::gui::Label(
          "Payload state",
          [this]()
          {
            return payload_fault_.empty() ? payload_state_
                                          : payload_state_ + ": " + payload_fault_;
          }),
      mc_rtc::gui::Label(
          "Payload requested / applied [kg]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(6)
                << payload_source_mass_kg_ << " / " << payload_applied_mass_kg_;
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Payload requested / applied CoM [m]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(5)
                << payload_source_com_tool_m_.transpose() << " / "
                << payload_applied_com_m_.transpose();
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Payload inertia diag [kg m^2]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(7)
                << payload_source_inertia_tool_.diagonal().transpose();
            if(!payload_inertia_supported_) { out << " (logged only)"; }
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Activation transition [s]",
          [this]() { return std::to_string(activation_transition_duration_s_); }),
      mc_rtc::gui::Label(
          "High-level ownership",
          [this]()
          {
            return driver_high_level_owned_ ? std::string("yes")
                                            : std::string("no");
          }),
      mc_rtc::gui::Label(
          "Frame mapping",
          [this]()
          {
            return std::string(
                       frame_mapping_confirmed_ ? "confirmed, "
                                                : "NOT CONFIRMED, ")
                   + wrench_frame_ + " frame";
          }),
      mc_rtc::gui::Label(
          "Wrench fresh",
          [this]() { return wrenchFresh() ? "yes" : "no"; }),
      mc_rtc::gui::Label(
          "Wrench age [s]",
          [this]()
          {
            const double age = wrenchAgeSeconds();
            if(!std::isfinite(age)) { return std::string("no sample"); }
            std::ostringstream out;
            out << std::fixed << std::setprecision(4) << age;
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Wrench packet sequence",
          [this]() { return std::to_string(last_wrench_sequence_); }),
      mc_rtc::gui::Label(
          "Tare samples",
          [this]()
          {
            if(usesNativeAdmittance()) { return std::string("not applicable to native control"); }
            return std::to_string(tare_statistics_.count()) + " / "
                   + std::to_string(tare_min_samples_);
          }),
      mc_rtc::gui::Label(
          "Tare force std [N]",
          [this]()
          {
            if(usesNativeAdmittance()) { return std::string("not applicable to native control"); }
            std::ostringstream out;
            out << std::fixed << std::setprecision(2)
                << latest_tare_force_std_.transpose();
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Raw force [N]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(2)
                << raw_wrench_.force().transpose();
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Residual force [N]",
          [this]()
          {
            if(usesNativeAdmittance()) { return std::string("not applicable to native control"); }
            std::ostringstream out;
            out << std::fixed << std::setprecision(2)
                << residual_wrench_.force().transpose();
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Residual force in base [N]",
          [this]()
          {
            if(usesNativeAdmittance()) { return std::string("not applicable to native control"); }
            std::ostringstream out;
            out << std::fixed << std::setprecision(2)
                << residual_force_base_.transpose();
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Custom requested twist XYZ [m/s]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(4)
                << commanded_velocity_xyz_.transpose();
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Custom transmitted twist XYZ [m/s]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(4)
                << driver_transmitted_twist_.transpose();
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Command age [s]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(3)
                << driver_command_age_s_;
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Translation / XY / Z / rotation displacement",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(4)
                << measured_translation_displacement_m_ << " m / "
                << measured_planar_displacement_m_ << " m / "
                << measured_z_displacement_m_ << " m / "
                << measured_orientation_drift_rad_ << " rad";
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Control joint sync error [rad]",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(5)
                << control_joint_error_rad_;
            return out.str();
          }),
      mc_rtc::gui::Label(
          "Gripper target",
          [this]()
          {
            std::ostringstream out;
            out << std::fixed << std::setprecision(3)
                << driver_gripper_target_;
            return out.str();
          }),
      mc_rtc::gui::Button(
          "Start from Hold",
          [this]() { start_requested_.store(true); }),
      mc_rtc::gui::Button(
          "Stop",
          [this]() { stop_requested_.store(true); }),
      mc_rtc::gui::Button(
          "Reset Fault",
          [this]() { reset_requested_.store(true); }),
      mc_rtc::gui::Button(
          "Confirm Payload Released",
          [this]() { payload_released_requested_.store(true); }),
      mc_rtc::gui::Button(
          "Return Home",
          [this]() { go_home_requested_.store(true); }));

  updateDriverStatus(ctl);
  std::string rejection_reason;
  if(!configuredForHandoff(ctl, rejection_reason))
  {
    safety_state_ = "configuration hold";
    setPhase(Phase::ERROR, rejection_reason);
  }
  else
  {
    synchronizeControlTarget(ctl);
    safety_state_ = "low-level hold";
    setPhase(
        Phase::HOLD,
        observation_only_
            ? "observation commissioning hold; waiting for start"
            : (usesNativeAdmittance()
                   ? "native admittance hold; waiting for start and verified payload"
                   : "custom translational admittance hold; waiting for start"));
    if(auto_start_)
    {
      start_requested_.store(true);
      stop_reason_ =
          "automatic post-grasp high-level handoff requested; "
          "waiting for fresh heartbeat";
      safety_state_ = "waiting for fresh human-safety heartbeat";
      publishStatus();
    }
  }

  mc_rtc::log::info(
      "CoManipulationAdmittance: integrated Kortex high-level path; "
      "backend={}; custom_axes={}; observation_only={}; enabled={}",
      admittance_backend_,
      enable_z_admittance_ ? "XYZ" : "XY",
      observation_only_,
      enabled_);
}

bool MyFirstFSMController_CoManipulationAdmittance::run(
    mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);
  updateDriverStatus(ctl);
  updatePayloadSource(ctl);
  const bool new_wrench_sample = updateWrench(ctl);
  synchronizeControlTarget(ctl);
  control_joint_error_rad_ = controlToMeasuredJointError(ctl);
  const double phase_elapsed =
      std::chrono::duration<double>(Clock::now() - phase_start_time_)
          .count();

  if(++status_publish_counter_ >= 20)
  {
    status_publish_counter_ = 0;
    publishStatus();
  }

  if(payload_released_requested_.exchange(false))
  {
    if(driver_high_level_owned_ || driver_native_active_ || phase_ != Phase::HOLD)
    {
      stop_reason_ =
          "payload release rejected: disable admittance and restore low-level hold first";
      publishStatus();
    }
    else if(!safetyFresh())
    {
      stop_reason_ =
          "payload release confirmed; waiting for a fresh safety heartbeat before restoration";
      publishStatus();
    }
    else
    {
      payload_restore_in_progress_ = true;
      payload_source_valid_ = false;
      if(ctl.datastore().has("GraspSequence::PayloadValid"))
      {
        ctl.datastore().assign<bool>("GraspSequence::PayloadValid", false);
      }
      beginHighLevel(
          ctl,
          "object release confirmed; requesting single-level hold for payload restoration");
    }
  }

  if(go_home_requested_.exchange(false))
  {
    if(driver_high_level_owned_
       || driver_state_ == "HIGH_LEVEL_READY"
       || driver_state_ == "FAULT")
    {
      beginLowLevelReturn(ctl, true, "go-home requested");
    }
    else
    {
      setPhase(Phase::HOLD, "go-home requested from low-level hold");
      output("DONE");
      return true;
    }
  }

  if(stop_requested_.exchange(false))
  {
    commanded_velocity_xyz_.setZero();
    if(driver_high_level_owned_)
    {
      keepDriverAlive(ctl);
      requestDriverStop(ctl);
      safety_state_ = "operator high-level hold";
      setPhase(Phase::HOLD_HIGH_LEVEL, "operator stop");
    }
    else
    {
      safety_state_ = "operator low-level hold";
      setPhase(Phase::HOLD, "operator stop");
    }
  }

  if(reset_requested_.exchange(false))
  {
    commanded_velocity_xyz_.setZero();
    if(driver_high_level_owned_ || driver_state_ == "FAULT")
    {
      beginLowLevelReturn(
          ctl, false, "reset requested; returning ownership to low level");
    }
    else
    {
      driver_fault_.clear();
      fault_stop_request_sent_ = false;
      safety_state_ = "reset accepted; low-level hold";
      setPhase(Phase::HOLD, "reset accepted; waiting for start");
    }
  }

  if(start_requested_.exchange(false))
  {
    if(phase_ == Phase::HOLD)
    {
      std::string payload_reason;
      if(usesNativeAdmittance()
         && require_payload_configuration_
         && !payloadSourceReady(payload_reason))
      {
        start_requested_.store(true);
        stop_reason_ = "start requested; " + payload_reason;
        safety_state_ = "waiting for measured object payload";
      }
      else if(!usesNativeAdmittance()
              && phase_elapsed < start_handoff_delay_s_)
      {
        start_requested_.store(true);
        std::ostringstream out;
        out << "start requested; waiting "
            << std::fixed << std::setprecision(2)
            << (start_handoff_delay_s_ - phase_elapsed)
            << " s before high-level handoff";
        stop_reason_ = out.str();
        safety_state_ = "waiting for post-lift handoff delay";
      }
      else
      if(!safetyFresh())
      {
        start_requested_.store(true);
        stop_reason_ =
            "start requested; waiting for fresh human-safety heartbeat";
        safety_state_ = "waiting for fresh human-safety heartbeat";
      }
      else
      {
        activation_start_time_ = Clock::now();
        activation_transition_duration_s_ = 0.0;
        payload_restore_in_progress_ = false;
        beginHighLevel(
            ctl,
            usesNativeAdmittance() && require_payload_configuration_
                ? "verified payload source; requesting single-level hold before configuration"
                : "operator requested high-level handoff");
      }
    }
    else if(phase_ == Phase::HOLD_HIGH_LEVEL)
    {
      if(usesNativeAdmittance())
      {
        if(ctl.datastore().has(wrench_sequence_key_))
        {
          last_wrench_sequence_ =
              ctl.datastore().get<std::uint64_t>(wrench_sequence_key_);
        }
        have_wrench_sample_ = false;
        last_wrench_time_ = Clock::time_point::min();
        fresh_feedback_packets_ = 0;
        setPhase(
            Phase::WAIT_FRESH_FEEDBACK,
            "restart requested; waiting for fresh high-level feedback");
      }
      else
      {
        beginTare(ctl, "operator requested retare");
      }
    }
    else if(phase_ == Phase::ERROR)
    {
      mc_rtc::log::warning(
          "CoManipulationAdmittance: Start ignored while fault is latched; "
          "use Reset");
    }
  }

  switch(phase_)
  {
    case Phase::HOLD:
      commanded_velocity_xyz_.setZero();
      return false;

    case Phase::APPLY_PAYLOAD:
      setPhase(Phase::WAIT_PAYLOAD, "waiting for Kortex payload read-back");
      return false;

    case Phase::WAIT_PAYLOAD:
      commanded_velocity_xyz_.setZero();
      if(!keepDriverAlive(ctl))
      {
        latchError(ctl, "zero-motion keepalive failed during payload configuration");
        return false;
      }
      if(!checkRuntimeSafety(ctl, false)) { return false; }
      if(phase_elapsed > 0.10
         && (!payload_fault_.empty() || payload_state_ == "FAULT"))
      {
        safety_state_ = "payload configuration hold";
        const std::string failure =
            "payload operation failed: "
            + (payload_fault_.empty() ? payload_state_ : payload_fault_);
        payload_restore_in_progress_ = false;
        beginLowLevelReturn(ctl, false, failure);
        return false;
      }
      if(payload_restore_in_progress_ && !driver_payload_configured_
         && payload_state_ == "IDLE")
      {
        payload_restore_in_progress_ = false;
        beginLowLevelReturn(
            ctl, false, "previous payload restored after object release");
        return false;
      }
      if(driver_payload_configured_ && payload_state_ == "CONFIGURED")
      {
        if(payload_restore_in_progress_)
        {
          safety_state_ = "waiting for previous payload restoration";
          return false;
        }
        if(ctl.datastore().has(wrench_sequence_key_))
        {
          last_wrench_sequence_ =
              ctl.datastore().get<std::uint64_t>(wrench_sequence_key_);
        }
        have_wrench_sample_ = false;
        last_wrench_time_ = Clock::time_point::min();
        fresh_feedback_packets_ = 0;
        safety_state_ = "payload verified; waiting for fresh high-level feedback";
        setPhase(
            Phase::WAIT_FRESH_FEEDBACK,
            "payload verified in single-level hold; waiting for two new wrench packets");
        return false;
      }
      if(phase_elapsed > payload_timeout_s_)
      {
        safety_state_ = "payload configuration hold";
        payload_restore_in_progress_ = false;
        beginLowLevelReturn(
            ctl, false, "payload operation timed out; returning to low-level hold");
      }
      return false;

    case Phase::REQUEST_HIGH_LEVEL:
      setPhase(
          Phase::WAIT_HIGH_LEVEL,
          "waiting for mc_kortex single-level ownership");
      return false;

    case Phase::WAIT_HIGH_LEVEL:
      if(!safetyFresh())
      {
        latchError(
            ctl,
            "human-safety heartbeat became false, missing, or stale "
            "during high-level handoff");
        return false;
      }
      if(!driver_fault_.empty() || driver_state_ == "FAULT")
      {
        latchError(
            ctl,
            "mc_kortex high-level handoff failed: "
                + (driver_fault_.empty() ? driver_state_ : driver_fault_));
        return false;
      }
      if(driver_ready_ && driver_high_level_owned_)
      {
        if(!keepDriverAlive(ctl))
        {
          latchError(
              ctl,
              "high-level ownership acquired but zero-twist keepalive "
              "was rejected");
          return false;
        }
        if(usesNativeAdmittance())
        {
          if(payload_restore_in_progress_)
          {
            if(!requestPayloadReset(ctl))
            {
              payload_restore_in_progress_ = false;
              beginLowLevelReturn(
                  ctl, false, "previous payload restoration request was rejected");
              return false;
            }
            payload_state_ = "RESTORE_PENDING";
            payload_fault_.clear();
            setPhase(
                Phase::APPLY_PAYLOAD,
                "previous payload restoration queued in single-level hold");
          }
          else if(require_payload_configuration_)
          {
            if(!requestPayloadConfiguration(ctl))
            {
              beginLowLevelReturn(
                  ctl, false, "payload configuration request was rejected");
              return false;
            }
            payload_state_ = "APPLY_PENDING";
            payload_fault_.clear();
            setPhase(
                Phase::APPLY_PAYLOAD,
                "payload configuration queued in single-level hold");
          }
          else
          {
            if(ctl.datastore().has(wrench_sequence_key_))
            {
              last_wrench_sequence_ =
                  ctl.datastore().get<std::uint64_t>(wrench_sequence_key_);
            }
            have_wrench_sample_ = false;
            last_wrench_time_ = Clock::time_point::min();
            fresh_feedback_packets_ = 0;
            safety_state_ = "waiting for fresh high-level feedback";
            setPhase(
                Phase::WAIT_FRESH_FEEDBACK,
                "high-level ready; waiting for two new wrench packets");
          }
        }
        else
        {
          beginTare(
              ctl,
              observation_only_
                  ? "capturing stationary observation tare"
                  : "capturing stationary admittance tare");
        }
        return false;
      }
      if(phase_elapsed > handoff_timeout_s_)
      {
        latchError(ctl, "high-level handoff timed out");
      }
      return false;

    case Phase::WAIT_FRESH_FEEDBACK:
    {
      commanded_velocity_xyz_.setZero();
      if(!keepDriverAlive(ctl))
      {
        latchError(ctl, "native admittance heartbeat was rejected before activation");
        return false;
      }
      if(!checkRuntimeSafety(ctl, false)) { return false; }
      if(new_wrench_sample) { ++fresh_feedback_packets_; }
      safety_state_ =
          "fresh high-level feedback " + std::to_string(fresh_feedback_packets_)
          + "/" + std::to_string(required_fresh_feedback_packets_);
      if(fresh_feedback_packets_ >= required_fresh_feedback_packets_ && wrenchFresh())
      {
        anchor_pose_ = ctl.realRobot().bodyPosW(body_name_);
        measured_pose_ = anchor_pose_;
        tare_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
        residual_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
        if(observation_only_)
        {
          setPhase(
              Phase::HOLD_HIGH_LEVEL,
              "fresh feedback confirmed; observation-only high-level hold active");
          return false;
        }
        std::string rejection_reason;
        if(!configuredForMotion(ctl, rejection_reason))
        {
          latchError(ctl, "motion activation rejected: " + rejection_reason);
          return false;
        }
        if(!requestNativeAdmittance(ctl))
        {
          latchError(ctl, "mc_kortex rejected native admittance activation");
          return false;
        }
        setPhase(
            Phase::REQUEST_NATIVE,
            "fresh feedback confirmed; native Cartesian admittance requested");
        return false;
      }
      if(phase_elapsed > first_wrench_timeout_s_)
      {
        latchError(
            ctl,
            "fewer than " + std::to_string(required_fresh_feedback_packets_)
                + " fresh wrench packets arrived after high-level handoff");
      }
      return false;
    }

    case Phase::TARE:
    {
      commanded_velocity_xyz_.setZero();
      if(!keepDriverAlive(ctl))
      {
        latchError(ctl, "zero-twist keepalive failed during tare");
        return false;
      }
      if(!checkRuntimeSafety(ctl, false)) { return false; }
      if(!wrenchFresh())
      {
        safety_state_ = "waiting for first live high-level wrench sample";
        if(phase_elapsed > first_wrench_timeout_s_)
        {
          latchError(
              ctl,
              "no fresh external wrench arrived within "
                  + std::to_string(first_wrench_timeout_s_)
                  + " s after high-level handoff; last packet sequence="
                  + std::to_string(last_wrench_sequence_));
        }
        return false;
      }
      safety_state_ = "tare in progress";
      if(new_wrench_sample)
      {
        if(tare_statistics_.count() == 0)
        {
          phase_start_time_ = Clock::now();
        }
        tare_statistics_.add(raw_wrench_.vector());
      }
      if(phase_elapsed > tare_timeout_s_)
      {
        latchError(
            ctl,
            "tare timed out with "
                + std::to_string(tare_statistics_.count()) + "/"
                + std::to_string(tare_min_samples_) + " samples");
        return false;
      }
      if(!planar_admittance::tareCollectionComplete(
             phase_elapsed,
             tare_statistics_.count(),
             tare_duration_s_,
             static_cast<std::size_t>(tare_min_samples_)))
      {
        if(phase_elapsed >= tare_duration_s_)
        {
          safety_state_ =
              "tare waiting for samples "
              + std::to_string(tare_statistics_.count()) + "/"
              + std::to_string(tare_min_samples_);
        }
        return false;
      }
      const Eigen::Vector3d force_std =
          tare_statistics_.standardDeviation().tail<3>();
      latest_tare_force_std_ = force_std;
      if(force_std.maxCoeff() > tare_force_std_max_n_)
      {
        std::ostringstream reason;
        reason << "tare force standard deviation "
               << std::fixed << std::setprecision(2)
               << force_std.transpose()
               << " N exceeds limit "
               << tare_force_std_max_n_ << " N";
        latchError(
            ctl,
            reason.str());
        return false;
      }

      tare_wrench_ = sva::ForceVecd(tare_statistics_.mean());
      anchor_pose_ = ctl.realRobot().bodyPosW(body_name_);
      measured_pose_ = anchor_pose_;
      filtered_force_base_.setZero();
      effective_force_base_.setZero();
      residual_force_base_.setZero();
      commanded_velocity_xyz_.setZero();
      measured_translation_displacement_m_ = 0.0;
      measured_planar_displacement_m_ = 0.0;
      measured_z_displacement_m_ = 0.0;
      measured_orientation_drift_rad_ = 0.0;
      if(observation_only_)
      {
        safety_state_ = "observation ready; twist locked to zero";
        setPhase(
            Phase::HOLD_HIGH_LEVEL,
            "tare accepted; observation-only high-level hold active");
      }
      else
      {
        std::string rejection_reason;
        if(!configuredForMotion(ctl, rejection_reason))
        {
          latchError(
              ctl, "motion activation rejected: " + rejection_reason);
          return false;
        }
        setPhase(
            Phase::ACTIVE,
            enable_z_admittance_
                ? "tare accepted; custom XYZ translational admittance active"
                : "tare accepted; custom XY translational admittance active");
      }
      return false;
    }

    case Phase::REQUEST_NATIVE:
      setPhase(
          Phase::WAIT_NATIVE,
          "waiting for Kortex native Cartesian admittance confirmation");
      return false;

    case Phase::WAIT_NATIVE:
      if(!keepDriverAlive(ctl))
      {
        latchError(ctl, "native admittance heartbeat was rejected");
        return false;
      }
      if(!checkRuntimeSafety(ctl)) { return false; }
      if(driver_native_active_)
      {
        commanded_velocity_xyz_.setZero();
        residual_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
        residual_force_base_.setZero();
        filtered_force_base_.setZero();
        effective_force_base_.setZero();
        activation_transition_duration_s_ =
            std::chrono::duration<double>(Clock::now() - activation_start_time_).count();
        setPhase(
            Phase::ACTIVE,
            "Kortex native Cartesian admittance active; firmware owns 6D motion");
        return false;
      }
      if(phase_elapsed > handoff_timeout_s_)
      {
        latchError(ctl, "native Cartesian admittance activation timed out");
      }
      return false;

    case Phase::ACTIVE:
    {
      if(usesNativeAdmittance())
      {
        commanded_velocity_xyz_.setZero();
        if(!keepDriverAlive(ctl))
        {
          latchError(ctl, "native admittance heartbeat was rejected");
          return false;
        }
        if(!checkRuntimeSafety(ctl)) { return false; }
        if(!driver_native_active_)
        {
          latchError(
              ctl, "Kortex native Cartesian admittance became inactive");
          return false;
        }
        measured_pose_ = ctl.realRobot().bodyPosW(body_name_);
        residual_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
        residual_force_base_.setZero();
        filtered_force_base_.setZero();
        effective_force_base_.setZero();
        return false;
      }
      if(!checkRuntimeSafety(ctl)) { return false; }
      if(!updateResidualAndPoseSafety(ctl)) { return false; }

      const double dt = ctl.timeStep;
      Eigen::Vector3d force_for_motion = residual_force_base_;
      if(!enable_z_admittance_) { force_for_motion.z() = 0.0; }
      filtered_force_base_ = planar_admittance::lowPass(
          filtered_force_base_,
          force_for_motion,
          filter_cutoff_hz_,
          dt);
      effective_force_base_ = planar_admittance::radialDeadband(
          filtered_force_base_, deadband_n_);

      const Eigen::Vector3d desired_velocity =
          velocity_gain_ * effective_force_base_;
      commanded_velocity_xyz_ =
          planar_admittance::limitTranslationalVelocity(
              commanded_velocity_xyz_,
              desired_velocity,
              max_speed_m_s_,
              max_acceleration_m_s2_,
              max_z_speed_m_s_,
              max_z_acceleration_m_s2_,
              dt,
              enable_z_admittance_);

      if(!setDriverTwist(ctl, commanded_velocity_xyz_))
      {
        latchError(
            ctl, "mc_kortex rejected the translational twist command");
      }
      return false;
    }

    case Phase::HOLD_HIGH_LEVEL:
    {
      commanded_velocity_xyz_.setZero();
      if(!keepDriverAlive(ctl))
      {
        latchError(
            ctl, "zero-twist keepalive failed in high-level hold");
        return false;
      }
      if(!checkRuntimeSafety(ctl)) { return false; }
      if(!usesNativeAdmittance() && !updateResidualAndPoseSafety(ctl)) { return false; }
      filtered_force_base_ = residual_force_base_;
      if(!enable_z_admittance_) { filtered_force_base_.z() = 0.0; }
      effective_force_base_ = planar_admittance::radialDeadband(
          filtered_force_base_, deadband_n_);
      return false;
    }

    case Phase::REQUEST_LOW_LEVEL:
      commanded_velocity_xyz_.setZero();
      if(driver_ready_) { keepDriverAlive(ctl); }
      if(driver_high_level_owned_) { requestDriverStop(ctl); }
      setPhase(
          Phase::WAIT_LOW_LEVEL,
          "synchronizing mc_rtc command before low-level handback");
      return false;

    case Phase::WAIT_LOW_LEVEL:
      commanded_velocity_xyz_.setZero();
      if(driver_ready_) { keepDriverAlive(ctl); }
      if(driver_state_ == "LOW_LEVEL" && !driver_high_level_owned_)
      {
        low_level_request_sent_ = false;
        driver_fault_.clear();
        safety_state_ = "low-level ownership restored";
        if(return_home_after_handback_)
        {
          setPhase(
              Phase::HOLD,
              "low-level ownership restored; entering ReturnHome");
          output("DONE");
          return true;
        }
        const std::string hold_reason = low_level_hold_reason_.empty()
                                            ? "waiting for start"
                                            : low_level_hold_reason_;
        low_level_hold_reason_.clear();
        setPhase(
            Phase::HOLD,
            "low-level ownership restored; " + hold_reason);
        return false;
      }

      if(!low_level_request_sent_)
      {
        if(!driver_high_level_owned_)
        {
          low_level_request_sent_ = requestLowLevel(ctl);
        }
        else if(control_joint_error_rad_
                <= low_level_sync_tolerance_rad_)
        {
          requestDriverStop(ctl);
          low_level_request_sent_ = requestLowLevel(ctl);
        }
      }

      if(phase_elapsed > handoff_timeout_s_)
      {
        latchError(
            ctl,
            "low-level handback timed out; control joint sync error="
                + std::to_string(control_joint_error_rad_) + " rad");
      }
      return false;

    case Phase::ERROR:
      commanded_velocity_xyz_.setZero();
      if(driver_ready_) { keepDriverAlive(ctl); }
      if(driver_high_level_owned_ && !fault_stop_request_sent_)
      {
        fault_stop_request_sent_ = requestDriverStop(ctl);
      }
      return false;
  }

  return false;
}

void MyFirstFSMController_CoManipulationAdmittance::teardown(
    mc_control::fsm::Controller & ctl_)
{
  updateDriverStatus(ctl_);
  if(driver_high_level_owned_)
  {
    keepDriverAlive(ctl_);
    requestDriverStop(ctl_);
    requestLowLevel(ctl_);
  }
  start_sub_.reset();
  stop_sub_.reset();
  reset_sub_.reset();
  go_home_sub_.reset();
  motion_allowed_sub_.reset();
  payload_released_sub_.reset();
  status_pub_.reset();
  ctl_.gui()->removeCategory({"Admittance Control"});
  ctl_.logger().removeLogEntries(this);
  if(posture_task_) { posture_task_->resetJointsSelector(ctl_.solver()); }
  posture_task_.reset();
  if(ee_task_) { ctl_.solver().removeTask(ee_task_); }
  ee_task_.reset();
}

EXPORT_SINGLE_STATE(
    "MyFirstFSMController_CoManipulationAdmittance",
    MyFirstFSMController_CoManipulationAdmittance)
