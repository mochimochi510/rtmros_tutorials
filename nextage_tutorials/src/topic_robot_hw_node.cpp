#include <memory>

#include <ros/ros.h>
#include <ros_control_boilerplate/generic_hw_control_loop.h>

#include <nextage_tutorials/topic_robot_hw.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "topic_robot_hw");

  ros::NodeHandle root_nh;
  ros::NodeHandle robot_hw_nh("~");

  auto robot_hw =
      std::make_shared<nextage_tutorials::TopicRobotHW>();

  if (!robot_hw->init(root_nh, robot_hw_nh))
  {
    ROS_ERROR("Failed to initialize TopicRobotHW.");
    return 1;
  }

  double startup_state_timeout;
  robot_hw_nh.param<double>(
      "startup_state_timeout",
      startup_state_timeout,
      10.0);

  ros::AsyncSpinner spinner(2);
  spinner.start();

  if (!robot_hw->waitForValidState(startup_state_timeout))
  {
    ROS_ERROR("Cannot start the control loop without a valid joint state.");
    return 1;
  }

  ros_control_boilerplate::GenericHWControlLoop control_loop(
      root_nh,
      robot_hw);

  ROS_INFO("Starting the hardware control loop.");
  control_loop.run();

  spinner.stop();
  return 0;
}