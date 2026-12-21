#include <ros/ros.h>
#include <ros/node_handle.h>
#include <string.h>

#include "canread_aidinsensor.hpp"

int main(int argc, char** argv)
{
  ros::init(argc, argv, "aidinsensor_read");
  ros::NodeHandle nh("~");

  // can port number and frequency should be inserted
  if (argc < 2) {ROS_ERROR("Can not find the frequency of thread");return 0;}

  double sampling_time = 1/std::stod(argv[1]);
  char* can_id = argv[2];
  CanReadAidinSensor ft_thread(can_id, nh, sampling_time);

  ROS_INFO("Aidin sensor read thread!!");
//  getchar();

  ft_thread.run();

  return 0;

}
