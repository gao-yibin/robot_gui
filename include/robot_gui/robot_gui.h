#pragma once

#include <string>
#define CVUI_IMPLEMENTATION
#include "robot_gui/cvui.h"
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>

#include "nav_msgs/Odometry.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include "std_msgs/String.h"
#include "std_srvs/Empty.h"
#include <geometry_msgs/Twist.h>
#include <std_srvs/Trigger.h>

class CVUIROSInterface {
public:
  CVUIROSInterface();

  void run();

private:
  // For Publisher ***********************************************
  ros::Publisher twist_pub_;
  geometry_msgs::Twist twist_msg;
  std::string twist_topic_name;
  float linear_velocity_step = 0.1;
  float angular_velocity_step = 0.1;

  // For Subscriber **********************************************
  // /robot_info Subscriber
  ros::Subscriber info_sub_;
  robotinfo_msgs::RobotInfo10Fields info_msgs;
  std::string info_topic_name;
  void
  info_Callback(const robotinfo_msgs::RobotInfo10Fields::ConstPtr &info_msg);

  // cooper_1/odom Subscriber
  ros::Subscriber nav_sub_;
  nav_msgs::Odometry odom_msgs;
  std::string nav_topic_name;
  void odom_Callback(const nav_msgs::Odometry::ConstPtr &msg);

  // For Service *************************************************
  ros::ServiceClient tracking_service_client;
  ros::ServiceClient reset_service_client;
  std_srvs::Trigger distance_srv_req;
  std_srvs::Empty reset_srv_req;
  std::string tracking_service;
  std::string reset_service;
  std::string last_service_call_msg;
  int service_call_counter = 0;

  // General Info for CVUI
  const std::string WINDOW_NAME = "AUX";
};