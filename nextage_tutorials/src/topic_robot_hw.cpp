#include <ros/ros.h>
#include <nextage_tutorials/topic_robot_hw.h>

#include <cstddef>
#include <ros/console.h>
#include <cmath>
#include <algorithm>

namespace nextage_tutorials
{

bool TopicRobotHW::init(ros::NodeHandle& root_nh,
                        ros::NodeHandle& robot_hw_nh)
{
  if (!robot_hw_nh.getParam("joints", joint_names_))
  {
    ROS_ERROR("Failed to load the 'joints' parameter.");
    return false;
  }

  if (joint_names_.empty())
  {
    ROS_ERROR("The 'joints' parameter must not be empty.");
    return false;
  }
  for (const std::string& name : joint_names_)
  {
    if (name.empty() ||
        std::count(joint_names_.begin(), joint_names_.end(), name) != 1)
    {
      ROS_ERROR("Configured joint names must be non-empty and unique.");
      return false;
    }
  }

  const std::size_t joint_count = joint_names_.size();

  positions_.assign(joint_count, 0.0);
  velocities_.assign(joint_count, 0.0);
  efforts_.assign(joint_count, 0.0);
  position_commands_.assign(joint_count, 0.0);
  command_active_.assign(joint_count, false);  

  for (std::size_t i = 0; i < joint_count; ++i)
  {
    hardware_interface::JointStateHandle state_handle(
        joint_names_[i],
        &positions_[i],
        &velocities_[i],
        &efforts_[i]);

    joint_state_interface_.registerHandle(state_handle);

    hardware_interface::JointHandle command_handle(
        state_handle,
        &position_commands_[i]);

    position_joint_interface_.registerHandle(command_handle);
  }

  registerInterface(&joint_state_interface_);
  registerInterface(&position_joint_interface_);

  std::string joint_states_topic;
  std::string joint_commands_topic;

  robot_hw_nh.param<std::string>(
      "joint_states_topic",
      joint_states_topic,
      "/joint_states");

  robot_hw_nh.param<std::string>(
      "joint_commands_topic",
      joint_commands_topic,
      "/admittance/joint_commands");

  robot_hw_nh.param<double>(
      "state_timeout",
      state_timeout_,
      0.25);

  if (!std::isfinite(state_timeout_) || state_timeout_ <= 0.0)
  {
    ROS_ERROR("The 'state_timeout' parameter must be finite and positive.");
    return false;
  }

  joint_state_subscriber_ = root_nh.subscribe(
      joint_states_topic,
      1,
      &TopicRobotHW::jointStateCallback,
      this);

  joint_command_publisher_ =
      root_nh.advertise<sensor_msgs::JointState>(
          joint_commands_topic,
          1);
  return true;
}

bool TopicRobotHW::waitForValidState(double timeout)
{
  if (!std::isfinite(timeout) || timeout <= 0.0)
  {
    ROS_ERROR("Startup state timeout must be finite and positive.");
    return false;
  }

  const ros::WallTime start = ros::WallTime::now();
  ros::WallRate rate(100.0);

  ROS_INFO("Waiting for a valid joint state.");

  while (ros::ok())
  {
    const double elapsed = (ros::WallTime::now() - start).toSec();

    if (elapsed >= timeout)
    {
      ROS_ERROR(
          "Timed out after %.2f seconds waiting for a valid joint state.",
          timeout);
      return false;
    }

    if (ros::Time::isValid())
    {
      read(ros::Time::now(), ros::Duration(0.0));

      if (state_initialized_ && state_valid_)
      {
        ROS_INFO("Received a valid joint state.");
        return true;
      }
    }

    rate.sleep();
  }

  return false;
}

void TopicRobotHW::jointStateCallback(
    const sensor_msgs::JointStateConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(joint_state_mutex_);
  latest_joint_state_ = msg;
}

void TopicRobotHW::read(const ros::Time& time,
                        const ros::Duration& period)
{
  state_valid_ = false;
  sensor_msgs::JointStateConstPtr msg;

  {
    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    msg = latest_joint_state_;
  }

  if (!msg)
  {
    return;
  }

  if (msg->name.empty() ||
      msg->position.size() != msg->name.size())
  {
    ROS_WARN_THROTTLE(
        1.0,
        "JointState must contain matching joint names and positions.");
    return;
  }

  if (msg->header.stamp.isZero())
  {
    ROS_WARN_THROTTLE(
        1.0,
        "JointState has no valid timestamp.");
    return;
  }

  const double age = (time - msg->header.stamp).toSec();

  if (age < 0.0 || age > state_timeout_)
  {
    ROS_WARN_THROTTLE(
        1.0,
        "JointState timestamp is outside the accepted time window.");
    return;
  }
  if ((!msg->velocity.empty() &&
       msg->velocity.size() != msg->name.size()) ||
      (!msg->effort.empty() &&
       msg->effort.size() != msg->name.size()))
  {
    ROS_WARN_THROTTLE(
        1.0,
        "JointState velocity and effort must be empty or match the joint names.");
    return;
  }

  if (msg->name != joint_names_)
  {
    ROS_WARN_THROTTLE(
        1.0,
        "JointState joint names or order do not match configured joints.");
    return;
  }

  for (std::size_t i = 0; i < joint_names_.size(); ++i)
  {
    if (!std::isfinite(msg->position[i]) ||
        (!msg->velocity.empty() &&
         !std::isfinite(msg->velocity[i])) ||
        (!msg->effort.empty() &&
         !std::isfinite(msg->effort[i])))
    {
      ROS_WARN_THROTTLE(
          1.0,
          "JointState contains a non-finite value.");
      return;
    }
  }

  for (std::size_t i = 0; i < joint_names_.size(); ++i)
  {
    positions_[i] = msg->position[i];

    velocities_[i] =
        msg->velocity.empty() ? 0.0 : msg->velocity[i];

    efforts_[i] =
        msg->effort.empty() ? 0.0 : msg->effort[i];
  }

  if (!state_initialized_)
  {
    std::copy(
        positions_.begin(),
        positions_.end(),
        position_commands_.begin());

    state_initialized_ = true;
  }

  state_valid_ = true;
}
void TopicRobotHW::doSwitch(
    const std::list<hardware_interface::ControllerInfo>& start_list,
    const std::list<hardware_interface::ControllerInfo>& stop_list)
{
  for (const auto& controller : stop_list)
  {
    for (const auto& claimed : controller.claimed_resources)
    {
      if (claimed.hardware_interface !=
          "hardware_interface::PositionJointInterface")
      {
        continue;
      }

      for (std::size_t i = 0; i < joint_names_.size(); ++i)
      {
        if (claimed.resources.count(joint_names_[i]) != 0)
        {
          command_active_[i] = false;
        }
      }
    }
  }

  for (const auto& controller : start_list)
  {
    for (const auto& claimed : controller.claimed_resources)
    {
      if (claimed.hardware_interface !=
          "hardware_interface::PositionJointInterface")
      {
        continue;
      }

      for (std::size_t i = 0; i < joint_names_.size(); ++i)
      {
        if (claimed.resources.count(joint_names_[i]) != 0)
        {
          position_commands_[i] = positions_[i];
          command_active_[i] = true;
        }
      }
    }
  }
}
void TopicRobotHW::write(const ros::Time& time,
                         const ros::Duration& period)
{
  if (!state_initialized_ || !state_valid_)
  {
    return;
  }

  sensor_msgs::JointState command;
  command.header.stamp = time;

  command.name.reserve(joint_names_.size());
  command.position.reserve(joint_names_.size());

  for (std::size_t i = 0; i < joint_names_.size(); ++i)
  {
    if (!command_active_[i])
    {
      continue;
    }

    if (!std::isfinite(position_commands_[i]))
    {
      ROS_WARN_THROTTLE(
          1.0,
          "Joint command contains a non-finite position.");
      return;
    }

    command.name.push_back(joint_names_[i]);
    command.position.push_back(position_commands_[i]);
  }

  if (command.name.empty())
  {
    return;
  }

  joint_command_publisher_.publish(command);
}

}  // namespace nextage_tutorials