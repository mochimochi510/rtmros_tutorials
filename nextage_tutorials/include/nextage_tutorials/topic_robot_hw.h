#pragma once

#include <hardware_interface/robot_hw.h>
#include <ros/node_handle.h>
#include <ros/time.h>
#include <ros/duration.h>
#include <string>
#include <vector>
#include <hardware_interface/joint_state_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <mutex>
#include <ros/publisher.h>
#include <ros/subscriber.h>
#include <sensor_msgs/JointState.h>
#include <list>
#include <hardware_interface/controller_info.h>


namespace nextage_tutorials
{

class TopicRobotHW : public hardware_interface::RobotHW
{
public:
  bool init(ros::NodeHandle& root_nh,
            ros::NodeHandle& robot_hw_nh) override;

  void read(const ros::Time& time,
            const ros::Duration& period) override;

  void write(const ros::Time& time,
             const ros::Duration& period) override;

  void doSwitch(
      const std::list<hardware_interface::ControllerInfo>& start_list,
      const std::list<hardware_interface::ControllerInfo>& stop_list) override;

  bool waitForValidState(double timeout);
        
private:
  std::vector<std::string> joint_names_;

  std::vector<double> positions_;
  std::vector<double> velocities_;
  std::vector<double> efforts_;
  std::vector<double> position_commands_;  
  std::vector<bool> command_active_;  

  hardware_interface::JointStateInterface joint_state_interface_;
  hardware_interface::PositionJointInterface position_joint_interface_;

  void jointStateCallback(const sensor_msgs::JointStateConstPtr& msg);

  ros::Subscriber joint_state_subscriber_;
  ros::Publisher joint_command_publisher_;

  sensor_msgs::JointStateConstPtr latest_joint_state_;
  std::mutex joint_state_mutex_;  

  double state_timeout_{0.25};  
  bool state_valid_{false};
  bool state_initialized_{false};  
};

}  // namespace nextage_tutorials