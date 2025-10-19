#include "robot_gui/robot_gui.h"

int main(int argc, char **argv) {
  ros::init(argc, argv, "robot_gui_node");
  CVUIROSInterface robot_gui_interface;
  robot_gui_interface.run();
  return 0;
}