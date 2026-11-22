#include "MyFirstFSMController_GoToCartesian.h"

#include "../MyFirstFSMController.h"

#include <mc_tasks/EndEffectorTask.h>
#include <mc_tasks/PostureTask.h>
#include <mc_rtc_ros/ros.h>

#include <algorithm>
#include <map>

void MyFirstFSMController_GoToCartesian::configure(const mc_rtc::Configuration & config)
{
  config("body", body_name_);
  config("topic", topic_);
  config("go_home_topic", go_home_topic_);
  config("stop_topic", stop_topic_);
  config("gripper_topic", gripper_topic_);
  config("reached_topic", reached_topic_);
  config("left_knuckle_joint", left_knuckle_joint_);
  config("right_knuckle_joint", right_knuckle_joint_);
  config("gripper_max_close_rad", gripper_max_close_rad_);
  config("ee_stiffness", ee_stiffness_);
  config("ee_weight", ee_weight_);
  config("posture_stiffness", posture_stiffness_);
  config("posture_weight", posture_weight_);
  config("max_target_step_m", max_target_step_m_);
  config("position_threshold_m", position_threshold_m_);
}

void MyFirstFSMController_GoToCartesian::publishReached(bool reached)
{
  if(!reached_pub_) { return; }
  std_msgs::msg::Bool msg;
  msg.data = reached;
  reached_pub_->publish(msg);
}

void MyFirstFSMController_GoToCartesian::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MyFirstFSMController &>(ctl_);

  // Snapshot current end-effector rotation (keep orientation fixed while translating)
  const sva::PTransformd & pose = ctl.robot().bodyPosW(body_name_);
  start_rot_ = pose.rotation();

    // Create and register the end-effector task
  ee_task_ = std::make_shared<mc_tasks::EndEffectorTask>(
      body_name_, ctl.robots(), ctl.robot().robotIndex(), ee_stiffness_, ee_weight_);
  ctl.solver().addTask(ee_task_);
  posture_task_ = ctl.getPostureTask(ctl.robot().name());
  arm_joint_names_.clear();
  const auto & joint_index_by_name = ctl.robot().mb().jointIndexByName();
  gripper_available_ = joint_index_by_name.count(left_knuckle_joint_) != 0
                       && joint_index_by_name.count(right_knuckle_joint_) != 0;
  for(size_t i = 1; i < ctl.robot().mbc().q.size(); ++i)
  {
    if(ctl.robot().mbc().q[i].empty()) { continue; }
    const auto & joint_name = ctl.robot().mb().joint(i).name();
    if(joint_name.find("robotiq_85") != std::string::npos) { continue; }
    arm_joint_names_.push_back(joint_name);
  }
  if(!posture_task_)
  {
    mc_rtc::log::warning("GoToCartesian: no posture task, gripper command will be ignored");
  }
  else
  {
    std::vector<std::string> active_joints = arm_joint_names_;
    if(gripper_available_)
    {
      active_joints.push_back(left_knuckle_joint_);
      active_joints.push_back(right_knuckle_joint_);
    }
    else
    {
      mc_rtc::log::info("GoToCartesian: no gripper joints found, gripper command disabled");
    }
    posture_task_->selectActiveJoints(ctl.solver(), active_joints);
    const auto & current_q = ctl.robot().mbc().q;
    std::map<std::string, std::vector<double>> hold_posture;
    for(size_t i = 1; i < current_q.size(); ++i)
    {
      if(current_q[i].empty()) { continue; }
      const auto & joint_name = ctl.robot().mb().joint(i).name();
      if(std::find(active_joints.begin(), active_joints.end(), joint_name) != active_joints.end())
      {
        hold_posture[joint_name] = current_q[i];
      }
    }
    posture_task_->target(hold_posture);
    posture_task_->stiffness(posture_stiffness_);
    posture_task_->weight(posture_weight_);
  }

  // Reset flags
  goal_received_ = false;
  goal_is_active_ = false;
  goal_reached_ = false;
  arm_posture_locked_ = false;
  go_home_ = false;
  stop_requested_ = false;
  gripper_cmd_received_ = false;
  gripper_cmd_ = 0.0;
  commanded_target_pos_ = pose.translation();
  log_counter_ = 0;

  auto nh = mc_rtc::ROSBridge::get_node_handle();
  if(nh)
  {
    reached_pub_ = nh->create_publisher<std_msgs::msg::Bool>(reached_topic_, 10);
    publishReached(true);

    // Subscribe to target position
    sub_ = nh->create_subscription<geometry_msgs::msg::Point>(
        topic_, 10,
        [this](const geometry_msgs::msg::Point::SharedPtr msg)
        {
          target_pos_ = Eigen::Vector3d(msg->x, msg->y, msg->z);
          goal_received_ = true;
          goal_reached_ = false; // reset so we move to the new target
          mc_rtc::log::info("GoToCartesian: new target ({:.3f}, {:.3f}, {:.3f})",
                            msg->x, msg->y, msg->z);
        });

    // Subscribe to go_home command
    go_home_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        go_home_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data)
          {
            go_home_ = true;
            mc_rtc::log::info("GoToCartesian: go_home received — returning to Initial");
          }
        });

    stop_sub_ = nh->create_subscription<std_msgs::msg::Bool>(
        stop_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
          if(msg->data)
          {
            stop_requested_ = true;
            mc_rtc::log::info("GoToCartesian: stop requested — holding current target");
          }
        });

    if(gripper_available_)
    {
      // Subscribe to gripper command: 0.0=open, 1.0=closed
      gripper_sub_ = nh->create_subscription<std_msgs::msg::Float64>(
          gripper_topic_, 10,
          [this](const std_msgs::msg::Float64::SharedPtr msg)
          {
            gripper_cmd_ = std::clamp(msg->data, 0.0, 1.0);
            gripper_cmd_received_ = true;
            mc_rtc::log::info("GoToCartesian: gripper cmd={:.3f} (0=open,1=closed)", gripper_cmd_);
          });

      mc_rtc::log::info("GoToCartesian: listening on '{}', '{}' and '{}'",
                        topic_, go_home_topic_, gripper_topic_);
    }
    else
    {
      mc_rtc::log::info("GoToCartesian: listening on '{}' and '{}'",
                        topic_, go_home_topic_);
    }
    mc_rtc::log::info("GoToCartesian: publishing reached state on '{}'", reached_topic_);
  }
  else
  {
    mc_rtc::log::warning("GoToCartesian: ROS not available");
  }
}

bool MyFirstFSMController_GoToCartesian::run(mc_control::fsm::Controller & ctl_)
{
  constexpr int kLogInterval = 200;            // log every 200 cycles (~1 s at 200 Hz)

  // Apply latest gripper command if any
  if(gripper_cmd_received_ && posture_task_ && gripper_available_)
  {
    gripper_cmd_received_ = false;
    const double left = gripper_cmd_ * gripper_max_close_rad_;
    const double right = -left;
    std::map<std::string, std::vector<double>> target;
    const auto & current_q = ctl_.robot().mbc().q;
    for(size_t i = 1; i < current_q.size(); ++i)
    {
      if(current_q[i].empty()) { continue; }
      const auto & joint_name = ctl_.robot().mb().joint(i).name();
      if(std::find(arm_joint_names_.begin(), arm_joint_names_.end(), joint_name) != arm_joint_names_.end())
      {
        target[joint_name] = current_q[i];
      }
    }
    target[left_knuckle_joint_] = {left};
    target[right_knuckle_joint_] = {right};
    posture_task_->target(target);
    mc_rtc::log::info("GoToCartesian: gripper target {}={:.3f} rad, {}={:.3f} rad",
                      left_knuckle_joint_, left, right_knuckle_joint_, right);
  }

  if(stop_requested_)
  {
    stop_requested_ = false;
    goal_is_active_ = false;
    goal_reached_ = true;
    commanded_target_pos_ = ctl_.robot().bodyPosW(body_name_).translation();
    ee_task_->set_ef_pose(ctl_.robot().bodyPosW(body_name_));
    publishReached(true);
    return false;
  }

  // /go_home received → transition back to Initial via ReturnHome
  if(go_home_)
  {
    publishReached(true);
    output("DONE");
    return true;
  }

  // New target received → start moving (even if already at another target)
  if(goal_received_)
  {
    goal_received_ = false;
    goal_is_active_ = true;
    publishReached(false);
    if(posture_task_ && arm_posture_locked_)
    {
      if(gripper_available_)
      {
        posture_task_->selectActiveJoints(ctl_.solver(), {left_knuckle_joint_, right_knuckle_joint_});
      }
      else
      {
        posture_task_->selectActiveJoints(ctl_.solver(), {});
      }
      posture_task_->stiffness(posture_stiffness_);
      posture_task_->weight(posture_weight_);
      arm_posture_locked_ = false;
    }
    // For each new goal, lock orientation to current EE orientation.
    start_rot_ = ctl_.robot().bodyPosW(body_name_).rotation();
    // Start from current commanded pose to avoid large command jumps.
    commanded_target_pos_ = ee_task_->get_ef_pose().translation();
  }

  // Waiting for first goal — hold still
  if(!goal_is_active_) { return false; }

  // Already at target — robot is frozen, just wait for new command
  if(goal_reached_) { return false; }

  // Smoothly move task target toward the desired target to limit speed.
  {
    const Eigen::Vector3d delta = target_pos_ - commanded_target_pos_;
    const double dn = delta.norm();
    if(dn > max_target_step_m_ && dn > 1e-9)
    {
      commanded_target_pos_ += (max_target_step_m_ / dn) * delta;
    }
    else
    {
      commanded_target_pos_ = target_pos_;
    }
    ee_task_->set_ef_pose(sva::PTransformd(start_rot_, commanded_target_pos_));
  }

  // Check if we've reached the target
  const Eigen::Vector3d actual_pos = ctl_.robot().bodyPosW(body_name_).translation();
  const double pos_err = (actual_pos - target_pos_).norm();

  // Periodic log so user can always see current vs target position
  if(++log_counter_ >= kLogInterval)
  {
    log_counter_ = 0;
    mc_rtc::log::info(
        "GoToCartesian: moving... err={:.4f} m\n"
        "  Target : ({:.4f}, {:.4f}, {:.4f})\n"
        "  Actual : ({:.4f}, {:.4f}, {:.4f})",
        pos_err,
        target_pos_.x(), target_pos_.y(), target_pos_.z(),
        actual_pos.x(), actual_pos.y(), actual_pos.z());
  }

  if(pos_err < position_threshold_m_)
  {
    // Freeze: reset task target to actual current pose so motion stops completely
    const sva::PTransformd current_pose = ctl_.robot().bodyPosW(body_name_);
    ee_task_->set_ef_pose(current_pose);
    if(posture_task_ && !arm_posture_locked_)
    {
      std::vector<std::string> active_joints = arm_joint_names_;
      if(gripper_available_)
      {
        active_joints.push_back(left_knuckle_joint_);
        active_joints.push_back(right_knuckle_joint_);
      }
      posture_task_->selectActiveJoints(ctl_.solver(), active_joints);

      std::map<std::string, std::vector<double>> hold_posture;
      const auto & current_q = ctl_.robot().mbc().q;
      for(size_t i = 1; i < current_q.size(); ++i)
      {
        if(current_q[i].empty()) { continue; }
        const auto & joint_name = ctl_.robot().mb().joint(i).name();
        bool is_arm_joint = std::find(arm_joint_names_.begin(), arm_joint_names_.end(), joint_name) != arm_joint_names_.end();
        bool is_gripper_joint = gripper_available_ && (joint_name == left_knuckle_joint_ || joint_name == right_knuckle_joint_);
        if(is_arm_joint || is_gripper_joint)
        {
          hold_posture[joint_name] = current_q[i];
        }
      }
      posture_task_->target(hold_posture);
      posture_task_->stiffness(posture_stiffness_);
      posture_task_->weight(posture_weight_);
      arm_posture_locked_ = true;
    }
    goal_reached_ = true;
    publishReached(true);
    log_counter_ = 0;
    mc_rtc::log::success(
        "GoToCartesian: REACHED (err={:.4f} m)\n"
        "  Target : ({:.4f}, {:.4f}, {:.4f})\n"
        "  Actual : ({:.4f}, {:.4f}, {:.4f})\n"
        "  Diff   : ({:.4f}, {:.4f}, {:.4f})",
        pos_err,
        target_pos_.x(), target_pos_.y(), target_pos_.z(),
        actual_pos.x(), actual_pos.y(), actual_pos.z(),
        actual_pos.x() - target_pos_.x(), actual_pos.y() - target_pos_.y(), actual_pos.z() - target_pos_.z());
  }

  return false;
}

void MyFirstFSMController_GoToCartesian::teardown(mc_control::fsm::Controller & ctl_)
{
  sub_.reset();
  go_home_sub_.reset();
  stop_sub_.reset();
  gripper_sub_.reset();
  reached_pub_.reset();
  if(posture_task_)
  {
    posture_task_->resetJointsSelector(ctl_.solver());
  }
  posture_task_.reset();
  if(ee_task_) { ctl_.solver().removeTask(ee_task_); }
  ee_task_.reset();
}

EXPORT_SINGLE_STATE("MyFirstFSMController_GoToCartesian", MyFirstFSMController_GoToCartesian)
