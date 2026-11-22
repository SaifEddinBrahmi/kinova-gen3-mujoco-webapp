#include "MyFirstFSMController.h"

#include <mc_rtc_ros/ros.h>

#include <algorithm>
#include <string>

MyFirstFSMController::MyFirstFSMController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  cycleCompleted(false);

  // Required by mc_kortex: allows the interface to track infinite joints
  // and prevent unintended full rotations.
  datastore().make_call("getPostureTask",
    [this]() -> mc_tasks::PostureTaskPtr { return getPostureTask(robot().name()); });

  mc_rtc::log::success("MyFirstFSMController init done ");
}

MyFirstFSMController::~MyFirstFSMController()
{
  stopRosExecutor();
}

bool MyFirstFSMController::ensureRosExecutor()
{
  std::lock_guard<std::mutex> lock(ros_executor_mutex_);
  if(ros_executor_) { return true; }
  auto node = mc_rtc::ROSBridge::get_node_handle();
  if(!node)
  {
    mc_rtc::log::error("MyFirstFSMController: ROSBridge node is unavailable");
    return false;
  }
  ros_node_ = node;
  webapp_joints_pub_ = ros_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/kinova_webapp/joints", 10);
  webapp_tcp_pub_ = ros_node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/kinova_webapp/tcp_pose", 10);
  webapp_gripper_pub_ = ros_node_->create_publisher<std_msgs::msg::Float64>(
      "/kinova_webapp/gripper", 10);
  ros_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  ros_executor_->add_node(ros_node_);
  ros_executor_thread_ = std::thread(
      [this]()
      {
        try
        {
          ros_executor_->spin();
        }
        catch(const std::exception & error)
        {
          mc_rtc::log::error("MyFirstFSMController: ROS callback executor stopped: {}", error.what());
        }
      });
  mc_rtc::log::success("MyFirstFSMController: ROS callbacks running outside the control thread");
  return true;
}

void MyFirstFSMController::stopRosExecutor()
{
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  {
    std::lock_guard<std::mutex> lock(ros_executor_mutex_);
    executor = ros_executor_;
  }
  if(executor) { executor->cancel(); }
  if(ros_executor_thread_.joinable()) { ros_executor_thread_.join(); }
  std::lock_guard<std::mutex> lock(ros_executor_mutex_);
  if(ros_executor_ && ros_node_) { ros_executor_->remove_node(ros_node_); }
  ros_executor_.reset();
  ros_node_.reset();
}

bool MyFirstFSMController::run()
{
  const bool result = mc_control::fsm::Controller::run();
  if(++webapp_publish_counter_ >= 10)
  {
    webapp_publish_counter_ = 0;
    publishWebappState();
  }
  return result;
}

void MyFirstFSMController::publishWebappState()
{
  if(!webapp_joints_pub_ || !webapp_tcp_pub_ || !webapp_gripper_pub_) { return; }

  std_msgs::msg::Float64MultiArray joints;
  joints.data.reserve(7);
  for(size_t index = 1; index < robot().mbc().q.size() && joints.data.size() < 7; ++index)
  {
    if(robot().mbc().q[index].empty()) { continue; }
    const auto & name = robot().mb().joint(index).name();
    if(name.find("robotiq_85") != std::string::npos) { continue; }
    joints.data.push_back(robot().mbc().q[index][0]);
  }
  if(joints.data.size() == 7) { webapp_joints_pub_->publish(joints); }

  const auto pose = robot().bodyPosW("end_effector_link");
  const Eigen::Quaterniond quaternion(pose.rotation().transpose());
  geometry_msgs::msg::PoseStamped tcp;
  tcp.header.frame_id = "control/kinova_with_gripper/base_link";
  tcp.header.stamp = ros_node_->get_clock()->now();
  tcp.pose.position.x = pose.translation().x();
  tcp.pose.position.y = pose.translation().y();
  tcp.pose.position.z = pose.translation().z();
  tcp.pose.orientation.w = quaternion.w();
  tcp.pose.orientation.x = quaternion.x();
  tcp.pose.orientation.y = quaternion.y();
  tcp.pose.orientation.z = quaternion.z();
  webapp_tcp_pub_->publish(tcp);

  std_msgs::msg::Float64 gripper;
  gripper.data = 0.0;
  const auto & joints_by_name = robot().mb().jointIndexByName();
  const auto left = joints_by_name.find("robotiq_85_left_knuckle_joint");
  if(left != joints_by_name.end() && !robot().mbc().q[left->second].empty())
  {
    const double normalized = robot().mbc().q[left->second][0] / 0.8;
    gripper.data = std::max(0.0, std::min(1.0, normalized));
  }
  webapp_gripper_pub_->publish(gripper);
}

void MyFirstFSMController::reset(const mc_control::ControllerResetData & reset_data)
{
  cycleCompleted(false);
  mc_control::fsm::Controller::reset(reset_data);

  // Ensure the posture task always has a valid non-empty posture so that
  // mc_kortex's computePostureTaskOffset() never accesses an empty vector.
  auto pt = getPostureTask(robot().name());
  if(pt && pt->posture().empty())
  {
    pt->posture(robot().mbc().q);
  }
  ensureRosExecutor();
}
