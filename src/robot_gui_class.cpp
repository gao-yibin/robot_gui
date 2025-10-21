#include "robot_gui/robot_gui.h"
//#include "robotinfo_msgs/RobotInfo10Fields.h"

CVUIROSInterface::CVUIROSInterface() {
  ros::NodeHandle nh;

  // Initializing the Publisher
  twist_topic_name = "cooper_1/cmd_vel";
  twist_pub_ = nh.advertise<geometry_msgs::Twist>(twist_topic_name, 10);

  // Initializing the Subscriber for General Information
  info_topic_name = "robot_info";
  info_sub_ = nh.subscribe<robotinfo_msgs::RobotInfo10Fields>(
      info_topic_name, 10, &CVUIROSInterface::info_Callback, this);

  // Initializing the Subscriber for Odomentary data
  nav_topic_name = "cooper_1/odom";
  nav_sub_ = nh.subscribe<nav_msgs::Odometry>(
      nav_topic_name, 2, &CVUIROSInterface::odom_Callback, this);

  // Initializing the Service Trigger
  tracking_service = "get_distance";
  tracking_service_client =
      nh.serviceClient<std_srvs::Trigger>(tracking_service);

  reset_service = "reset_distance";
  reset_service_client = nh.serviceClient<std_srvs::Empty>(reset_service);
}

// Callback Function for robot_info Subscriber
void CVUIROSInterface::info_Callback(
    const robotinfo_msgs::RobotInfo10Fields::ConstPtr &info_msg) {
  info_msgs = *info_msg;
}

// Callback Function for /cooper_1/odom Subscriber
void CVUIROSInterface::odom_Callback(
    const nav_msgs::Odometry::ConstPtr &odom_msg) {
  odom_msgs = *odom_msg;
}

void CVUIROSInterface::run() {
  cv::Mat frame = cv::Mat(340, 500, CV_8UC3);

  cv::namedWindow(WINDOW_NAME);
  cvui::init(WINDOW_NAME);

  while (ros::ok()) {
    // Clear the frame with a nice color
    frame = cv::Scalar(49, 52, 49);

    // Bottons ***************************************************************
    // Show a button at position x = 100, y = 20
    if (cvui::button(frame, 350, 230, 70, 30, "Forward")) {
      // The button was clicked, update the Twist message
      twist_msg.linear.x = twist_msg.linear.x + linear_velocity_step;
      twist_pub_.publish(twist_msg);
    }

    if (cvui::button(frame, 350, 260, 70, 30, "Stop")) {
      twist_msg.linear.x = 0.0;
      twist_msg.angular.z = 0.0;
      twist_pub_.publish(twist_msg);
    }

    if (cvui::button(frame, 280, 260, 70, 30, " Left ")) {
      twist_msg.angular.z = twist_msg.angular.z + angular_velocity_step;
      twist_pub_.publish(twist_msg);
    }

    if (cvui::button(frame, 420, 260, 70, 30, "Right")) {
      twist_msg.angular.z = twist_msg.angular.z - angular_velocity_step;
      twist_pub_.publish(twist_msg);
    }

    if (cvui::button(frame, 350, 290, 70, 30, "Reverse")) {
      twist_msg.linear.x = twist_msg.linear.x - linear_velocity_step;
      twist_pub_.publish(twist_msg);
    }

    // Windoes for /cmd_vel topic ********************************************
    cvui::window(frame, 20, 280, 120, 40, "Linear velocity:");
    cvui::printf(frame, 23, 305, 0.4, 0xff0000, "%.02f m/sec",
                 twist_msg.linear.x);

    // Create window at (320 60) with size 120x40 (width x height) and title
    cvui::window(frame, 140, 280, 120, 40, "Angular velocity:");
    // Show the current velocity inside the window
    cvui::printf(frame, 143, 305, 0.4, 0xff0000, "%.02f rad/sec",
                 twist_msg.angular.z);

    // Window for General Information ****************************************
    int y_position = 45;

    cvui::window(frame, 20, 20, 240, 220, "General Information");
    cvui::printf(frame, 23, y_position, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_01.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_02.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_03.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_04.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_05.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_06.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_07.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_08.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_09.c_str());
    cvui::printf(frame, 23, y_position += 20, 0.4, 0xffffff, "%s",
                 info_msgs.data_field_10.c_str());

    // Windows for /odom Topics **********************************************
    cvui::window(frame, 20, 240, 80, 40, "X");
    cvui::printf(frame, 25, 265, 0.4, 0xffffff, "%.02f",
                 odom_msgs.pose.pose.position.x);

    cvui::window(frame, 100, 240, 80, 40, "Y");
    cvui::printf(frame, 105, 265, 0.4, 0xffffff, "%.02f",
                 odom_msgs.pose.pose.position.y);

    cvui::window(frame, 180, 240, 80, 40, "Z");
    cvui::printf(frame, 185, 265, 0.4, 0xffffff, "%.02f",
                 odom_msgs.pose.pose.position.z);

    // Window for Distance Tracking Service **********************************
    cvui::window(frame, 280, 20, 210, 100, "Distance in m");

    // Tracking Service Button
    if (cvui::button(frame, 280, 140, 70, 60, "Call")) {
      // Send the request and wait for a response
      if (tracking_service_client.call(distance_srv_req)) {
        // Print the response message and return true
        ROS_DEBUG("Response message: %s",
                  distance_srv_req.response.message.c_str());
        // set latest service call status
        last_service_call_msg = distance_srv_req.response.message;
      } else {
        last_service_call_msg = "Service call failed.";
      }
    }

    // Reset Service Button
    if (cvui::button(frame, 420, 140, 70, 60, "Reset")) {
      // Send the request and wait for a response
      if (reset_service_client.call(reset_srv_req)) {
        // set latest service call status
        last_service_call_msg = "0";
      } else {
        last_service_call_msg = "Service call failed.";
      }
    }

    // Display the last response inside the window
    if (not last_service_call_msg.empty()) {
      cvui::printf(frame, 280, 40, 2, 0xffffff, "%s",
                   last_service_call_msg.c_str());
    }

    // Update cvui internal stuff
    cvui::update();

    // Show everything on the screen
    cv::imshow(WINDOW_NAME, frame);

    // Check if ESC key was pressed
    if (cv::waitKey(20) == 27) {
      break;
    }

    ros::spinOnce();
  }
}