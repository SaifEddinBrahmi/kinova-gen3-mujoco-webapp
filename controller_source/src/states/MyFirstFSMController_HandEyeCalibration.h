#pragma once

#include <mc_control/fsm/State.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <kinova_handeye_msgs/msg/motion_status.hpp>
#include <kinova_handeye_msgs/msg/sample_result.hpp>
#include <kinova_handeye_msgs/msg/supervisor_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace mc_tasks
{
struct EndEffectorTask;
struct PostureTask;
}

struct MyFirstFSMController_HandEyeCalibration : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  enum class Phase
  {
    PREFLIGHT,
    WAIT_APPROVAL,
    MOVE_TARGET,
    WAIT_STABLE,
    SAMPLE_PENDING,
    RETURN_HOME,
    COMPLETE,
    ERROR
  };

  struct TargetPose
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  };

  struct Candidate
  {
    std::string label;
    Eigen::Vector3d translation_offset = Eigen::Vector3d::Zero();
    Eigen::Vector3d rpy_offset = Eigen::Vector3d::Zero();
    TargetPose target;
    size_t suggestion_index = 0;
    bool safe = false;
    std::string safety_detail;
    std::vector<Eigen::Vector3d> board_path;
  };

  struct AcceptedPose
  {
    std::string label;
    size_t suggestion_index = 0;
    TargetPose pose;
  };

  struct MotionSnapshot
  {
    std::string run_id;
    uint32_t pose_index = 0;
    uint32_t pose_count = 0;
    std::string pose_label;
    std::string phase;
    TargetPose target;
    TargetPose measured;
    bool motion_test = false;
    bool target_reached = false;
    bool robot_stable = false;
    bool request_sample = false;
    bool paused = false;
    bool aborted = false;
  };

  using Clock = std::chrono::steady_clock;

  void setPhase(Phase phase, const std::string & detail);
  const char * phaseName(Phase phase) const;
  double phaseElapsed() const;
  void holdCurrentPose(mc_control::fsm::Controller & ctl);
  void updatePostureReference(mc_control::fsm::Controller & ctl);
  void stepToward(mc_control::fsm::Controller & ctl,
                  const TargetPose & target,
                  double time_step_s);
  bool poseReached(const mc_control::fsm::Controller & ctl, const TargetPose & target) const;
  bool homePoseReached(const mc_control::fsm::Controller & ctl) const;
  bool homePostureReached(const mc_control::fsm::Controller & ctl) const;
  bool robotStable(const mc_control::fsm::Controller & ctl);
  void activateCartesianControl(mc_control::fsm::Controller & ctl);
  void generateSuggestedCandidates();
  void evaluateCandidateSafety(Candidate & candidate, const TargetPose & path_start) const;
  bool poseInsideWorkspace(const TargetPose & ee_pose, std::string & reason) const;
  void advanceCandidate(mc_control::fsm::Controller & ctl);
  void beginReturnHome(const std::string & detail, bool finish_after_home = false);
  void finishCollection(const std::string & detail);
  void processSampleResult(mc_control::fsm::Controller & ctl);
  bool supervisorFresh() const;
  bool supervisorReady(std::string & reason, bool require_services = true) const;
  void refreshMotionSnapshot(const mc_control::fsm::Controller & ctl,
                             bool target_reached = false,
                             bool robot_stable = false);
  void publishMotionSnapshot();
  void savePoseBank(bool complete) const;
  bool loadReplayPoseBank();
  bool savedHomeMatches(const mc_control::fsm::Controller & ctl, double & max_error) const;
  TargetPose controlPose(const mc_control::fsm::Controller & ctl) const;
  TargetPose measuredPose(const mc_control::fsm::Controller & ctl) const;
  TargetPose backingBoxPose(const TargetPose & board_plane_pose) const;
  std::vector<Eigen::Vector3d> boardPlaneOutline(const TargetPose & board_plane_pose) const;
  TargetPose offsetPose(const TargetPose & home,
                        const Eigen::Vector3d & translation,
                        const Eigen::Vector3d & rpy) const;
  TargetPose boardPose(const TargetPose & ee_pose) const;
  TargetPose interpolatePose(const TargetPose & first, const TargetPose & second, double ratio) const;
  Eigen::Quaterniond rpyQuaternion(const Eigen::Vector3d & rpy) const;
  sva::PTransformd asPTransform(const TargetPose & pose) const;
  std::string candidateDescription() const;
  std::string progressDescription() const;
  std::string supervisorDescription() const;
  void addGui(mc_control::fsm::Controller & ctl);

  std::string body_name_ = "end_effector_link";
  std::string motion_status_topic_ = "/handeye_calibration/motion_status";
  std::string sample_result_topic_ = "/handeye_calibration/sample_result";
  std::string supervisor_status_topic_ = "/handeye_calibration/supervisor_status";
  std::string pose_bank_path_ =
      "/home/saif/devel/calibration/charuco/results/kinova_handeye_pose_bank.yaml";
  std::string samples_path_ =
      "/home/saif/devel/calibration/charuco/results/runs/latest/samples.json";
  std::string mode_config_ = "auto";

  double ee_stiffness_ = 5.0;
  double ee_weight_ = 100.0;
  double posture_stiffness_ = 3.0;
  double posture_weight_ = 100.0;
  double max_translation_speed_m_s_ = 0.01;
  double max_orientation_speed_rad_s_ = 0.087266463;
  double position_threshold_m_ = 0.005;
  double orientation_threshold_rad_ = 0.034906585;
  double home_position_threshold_m_ = 0.002;
  double home_orientation_threshold_rad_ = 0.01;
  double home_joint_threshold_rad_ = 0.005;
  double stability_position_m_ = 0.0005;
  double stability_orientation_rad_ = 0.003490659;
  double stability_joint_velocity_rad_s_ = 0.01;
  double stable_hold_s_ = 1.0;
  double stability_timeout_s_ = 15.0;
  double supervisor_max_age_s_ = 0.75;
  double phase_timeout_s_ = 90.0;
  double sample_timeout_s_ = 15.0;
  double replay_home_tolerance_rad_ = 0.05;
  int min_samples_ = 15;
  int target_samples_ = 20;
  bool dry_run_ = true;
  bool board_mount_confirmed_ = false;
  bool return_home_between_poses_ = true;

  Eigen::Vector3d board_mount_translation_ = Eigen::Vector3d(0.0, 0.0, 0.21);
  Eigen::Vector3d board_mount_rpy_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d board_box_size_ = Eigen::Vector3d(0.245, 0.175, 0.05);
  Eigen::Vector3d workspace_min_ = Eigen::Vector3d(-0.8, -0.8, 0.05);
  Eigen::Vector3d workspace_max_ = Eigen::Vector3d(0.8, 0.8, 1.2);
  double safety_margin_m_ = 0.03;
  int safety_path_samples_ = 40;
  double max_candidate_translation_step_m_ = 0.03;
  double max_candidate_orientation_step_rad_ = 0.610865238;

  std::shared_ptr<mc_tasks::EndEffectorTask> ee_task_;
  std::shared_ptr<mc_tasks::PostureTask> posture_task_;
  std::vector<std::vector<double>> home_posture_;
  std::map<std::string, double> saved_home_joints_;
  std::vector<std::string> arm_joint_names_;

  TargetPose home_pose_;
  TargetPose commanded_pose_;
  TargetPose stability_reference_;
  std::vector<Candidate> candidates_;
  std::vector<AcceptedPose> accepted_;
  std::vector<Eigen::Vector3d> accepted_trajectory_;
  size_t candidate_index_ = 0;
  size_t tested_count_ = 0;
  size_t skipped_count_ = 0;
  size_t acknowledged_sample_count_ = 0;

  Phase phase_ = Phase::PREFLIGHT;
  Clock::time_point phase_start_ = Clock::now();
  Clock::time_point stability_start_ = Clock::now();
  Clock::time_point pause_start_ = Clock::now();
  std::string status_text_ = "NOT_STARTED";
  std::string run_id_;
  bool stability_started_ = false;
  bool cartesian_active_ = false;
  bool show_candidate_requested_ = false;
  bool show_after_home_requested_ = false;
  bool candidate_preview_visible_ = false;
  bool approve_requested_ = false;
  bool skip_requested_ = false;
  bool retry_requested_ = false;
  bool finish_requested_ = false;
  bool abort_requested_ = false;
  bool paused_ = false;
  bool replay_mode_ = false;
  bool sample_request_active_ = false;
  bool finish_after_home_ = false;
  bool aborted_latched_ = false;

  mutable std::mutex ros_mutex_;
  kinova_handeye_msgs::msg::SupervisorStatus supervisor_status_;
  Clock::time_point supervisor_status_time_ = Clock::time_point::min();
  kinova_handeye_msgs::msg::SampleResult sample_result_;
  bool sample_result_ready_ = false;
  MotionSnapshot motion_snapshot_;

  rclcpp::Subscription<kinova_handeye_msgs::msg::SampleResult>::SharedPtr sample_result_sub_;
  rclcpp::Subscription<kinova_handeye_msgs::msg::SupervisorStatus>::SharedPtr supervisor_status_sub_;
  rclcpp::Publisher<kinova_handeye_msgs::msg::MotionStatus>::SharedPtr motion_status_pub_;
  rclcpp::TimerBase::SharedPtr motion_publish_timer_;
};
