#pragma once

#include "PlanarAdmittanceUtils.h"

#include <mc_control/fsm/State.h>

#include <Eigen/Core>
#include <SpaceVecAlg/SpaceVecAlg>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace mc_tasks
{
struct EndEffectorTask;
struct PostureTask;
}

struct MyFirstFSMController_CoManipulationAdmittance : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  enum class Phase
  {
    HOLD,
    APPLY_PAYLOAD,
    WAIT_PAYLOAD,
    REQUEST_HIGH_LEVEL,
    WAIT_HIGH_LEVEL,
    WAIT_FRESH_FEEDBACK,
    TARE,
    REQUEST_NATIVE,
    WAIT_NATIVE,
    ACTIVE,
    HOLD_HIGH_LEVEL,
    REQUEST_LOW_LEVEL,
    WAIT_LOW_LEVEL,
    ERROR
  };

  using Clock = std::chrono::steady_clock;

  static std::int64_t nowNanoseconds();
  static const char * phaseName(Phase phase);
  void setPhase(Phase phase, const std::string & reason);
  void publishStatus();
  void invalidateConfiguration(const std::string & reason);
  bool configuredForHandoff(const mc_control::fsm::Controller & ctl,
                            std::string & reason) const;
  bool configuredForMotion(const mc_control::fsm::Controller & ctl,
                           std::string & reason) const;
  bool driverInterfacesAvailable(const mc_control::fsm::Controller & ctl) const;
  void updateDriverStatus(mc_control::fsm::Controller & ctl);
  bool requestHighLevel(mc_control::fsm::Controller & ctl);
  bool requestNativeAdmittance(mc_control::fsm::Controller & ctl);
  bool keepDriverAlive(mc_control::fsm::Controller & ctl);
  bool setDriverTwist(mc_control::fsm::Controller & ctl,
                      const Eigen::Vector3d & velocity_xyz);
  bool requestDriverStop(mc_control::fsm::Controller & ctl);
  bool requestLowLevel(mc_control::fsm::Controller & ctl);
  bool requestPayloadConfiguration(mc_control::fsm::Controller & ctl);
  bool requestPayloadReset(mc_control::fsm::Controller & ctl);
  void updatePayloadSource(const mc_control::fsm::Controller & ctl);
  bool payloadSourceReady(std::string & reason) const;
  void synchronizeControlTarget(mc_control::fsm::Controller & ctl);
  double controlToMeasuredJointError(const mc_control::fsm::Controller & ctl) const;
  double measuredOrientationDrift(const mc_control::fsm::Controller & ctl) const;
  bool beginHighLevel(mc_control::fsm::Controller & ctl,
                      const std::string & reason);
  bool beginTare(mc_control::fsm::Controller & ctl,
                 const std::string & reason);
  void beginLowLevelReturn(mc_control::fsm::Controller & ctl,
                           bool return_home,
                           const std::string & reason);
  void latchError(mc_control::fsm::Controller & ctl,
                  const std::string & reason);
  bool updateWrench(mc_control::fsm::Controller & ctl);
  double wrenchAgeSeconds() const;
  bool wrenchFresh() const;
  bool safetyFresh() const;
  bool checkRuntimeSafety(mc_control::fsm::Controller & ctl,
                          bool require_fresh_wrench = true);
  bool updateResidualAndPoseSafety(mc_control::fsm::Controller & ctl);
  Eigen::Vector3d forceInBase(const mc_control::fsm::Controller & ctl,
                              const Eigen::Vector3d & sensor_force) const;
  bool usesNativeAdmittance() const;

  std::string body_name_ = "end_effector_link";
  std::string force_sensor_name_ = "EEForceSensor";
  std::string wrench_frame_ = "sensor";
  std::string wrench_sequence_key_;
  std::string wrench_valid_key_;
  std::string request_high_level_key_;
  std::string set_twist_key_;
  std::string request_native_key_;
  std::string keepalive_key_;
  std::string request_stop_key_;
  std::string request_low_level_key_;
  std::string request_payload_key_;
  std::string request_payload_reset_key_;
  std::string driver_state_key_;
  std::string driver_ready_key_;
  std::string driver_fault_key_;
  std::string servoing_mode_key_;
  std::string arm_state_key_;
  std::string high_level_owned_key_;
  std::string requested_twist_key_;
  std::string transmitted_twist_key_;
  std::string command_age_key_;
  std::string gripper_target_key_;
  std::string native_active_key_;
  std::string native_pending_key_;
  std::string control_mode_key_;
  std::string payload_state_key_;
  std::string payload_configured_key_;
  std::string payload_requested_mass_key_;
  std::string payload_mass_key_;
  std::string payload_com_key_;
  std::string payload_requested_inertia_key_;
  std::string payload_inertia_key_;
  std::string payload_inertia_supported_key_;
  std::string payload_fault_key_;
  std::string payload_startup_nonzero_key_;
  std::string start_topic_ = "/co_manipulation/start";
  std::string stop_topic_ = "/co_manipulation/stop";
  std::string reset_topic_ = "/co_manipulation/reset";
  std::string status_topic_ = "/co_manipulation/status";
  std::string go_home_topic_ = "/go_home";
  std::string motion_allowed_topic_ = "/grasp_safety/motion_allowed";
  std::string payload_released_topic_ = "/co_manipulation/payload_released";
  std::string left_knuckle_joint_ = "robotiq_85_left_knuckle_joint";
  std::string right_knuckle_joint_ = "robotiq_85_right_knuckle_joint";

  double ee_stiffness_ = 5.0;
  double ee_weight_ = 100.0;
  double posture_stiffness_ = 5.0;
  double posture_weight_ = 100.0;
  double tare_duration_s_ = 2.0;
  double tare_timeout_s_ = 10.0;
  double tare_force_std_max_n_ = 0.25;
  int tare_min_samples_ = 100;
  double deadband_n_ = 2.0;
  double velocity_gain_ = 0.004;
  double filter_cutoff_hz_ = 5.0;
  double max_speed_m_s_ = 0.003;
  double max_acceleration_m_s2_ = 0.02;
  double max_displacement_m_ = 0.005;
  double max_z_speed_m_s_ = 0.001;
  double max_z_acceleration_m_s2_ = 0.01;
  double max_z_displacement_m_ = 0.003;
  double max_orientation_drift_rad_ = 0.035;
  double force_limit_n_ = 8.0;
  double torque_limit_nm_ = 0.75;
  double first_wrench_timeout_s_ = 2.0;
  double wrench_timeout_s_ = 0.25;
  double motion_allowed_timeout_s_ = 0.5;
  double start_handoff_delay_s_ = 1.0;
  double handoff_timeout_s_ = 5.0;
  double payload_timeout_s_ = 5.0;
  double low_level_sync_tolerance_rad_ = 0.01;
  bool require_motion_allowed_ = true;
  bool frame_mapping_confirmed_ = false;
  bool enable_z_admittance_ = false;
  bool enforce_supervisor_motion_limits_ = true;
  bool observation_only_ = true;
  bool enabled_ = true;
  bool auto_start_ = false;
  bool require_payload_configuration_ = true;
  bool configuration_valid_ = true;
  std::string configuration_error_;
  std::string admittance_backend_ = "custom_twist";
  Eigen::Vector3d force_axis_sign_ = Eigen::Vector3d::Ones();

  std::shared_ptr<mc_tasks::EndEffectorTask> ee_task_;
  std::shared_ptr<mc_tasks::PostureTask> posture_task_;
  sva::PTransformd anchor_pose_;
  sva::PTransformd measured_pose_;
  sva::ForceVecd raw_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
  sva::ForceVecd tare_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
  sva::ForceVecd residual_wrench_ = sva::ForceVecd(Eigen::Vector6d::Zero());
  Eigen::Vector3d residual_force_base_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d filtered_force_base_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d effective_force_base_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d commanded_velocity_xyz_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d latest_tare_force_std_ = Eigen::Vector3d::Zero();
  planar_admittance::WrenchStatistics tare_statistics_;

  Phase phase_ = Phase::HOLD;
  std::string stop_reason_ = "not started";
  std::string safety_state_ = "initializing";
  std::string driver_state_ = "UNAVAILABLE";
  std::string driver_fault_;
  bool driver_ready_ = false;
  bool driver_high_level_owned_ = false;
  bool driver_native_active_ = false;
  bool driver_native_pending_ = false;
  int servoing_mode_ = 0;
  int arm_state_ = 0;
  int control_mode_ = 0;
  std::string payload_state_ = "UNKNOWN";
  std::string payload_fault_;
  bool driver_payload_configured_ = false;
  bool payload_startup_nonzero_ = false;
  bool payload_inertia_supported_ = false;
  bool payload_source_valid_ = false;
  double payload_source_mass_kg_ = 0.0;
  Eigen::Vector3d payload_source_com_tool_m_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d payload_source_inertia_tool_ = Eigen::Matrix3d::Zero();
  double payload_requested_mass_kg_ = 0.0;
  double payload_applied_mass_kg_ = 0.0;
  Eigen::Vector3d payload_applied_com_m_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d payload_applied_inertia_ = Eigen::Matrix3d::Zero();
  Eigen::Vector3d driver_requested_twist_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d driver_transmitted_twist_ = Eigen::Vector3d::Zero();
  double driver_command_age_s_ = 0.0;
  double driver_gripper_target_ = 0.0;
  double measured_translation_displacement_m_ = 0.0;
  double measured_planar_displacement_m_ = 0.0;
  double measured_z_displacement_m_ = 0.0;
  double measured_orientation_drift_rad_ = 0.0;
  double control_joint_error_rad_ = 0.0;
  bool return_home_after_handback_ = false;
  bool payload_restore_in_progress_ = false;
  std::string low_level_hold_reason_;
  bool low_level_request_sent_ = false;
  bool fault_stop_request_sent_ = false;
  Clock::time_point phase_start_time_ = Clock::now();
  Clock::time_point last_wrench_time_ = Clock::time_point::min();
  std::uint64_t last_wrench_sequence_ = 0;
  bool have_wrench_sample_ = false;
  int status_publish_counter_ = 0;
  int fresh_feedback_packets_ = 0;
  int required_fresh_feedback_packets_ = 2;
  double activation_transition_duration_s_ = 0.0;
  Clock::time_point activation_start_time_ = Clock::now();

  std::atomic<bool> start_requested_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> reset_requested_{false};
  std::atomic<bool> go_home_requested_{false};
  std::atomic<bool> payload_released_requested_{false};
  std::atomic<bool> have_motion_allowed_{false};
  std::atomic<bool> motion_allowed_{false};
  std::atomic<std::int64_t> motion_allowed_time_ns_{0};

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go_home_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_allowed_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr payload_released_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};
