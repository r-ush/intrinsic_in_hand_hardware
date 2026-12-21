#ifndef CanReadAidinSensor_H
#define CanReadAidinSensor_H
#include <ros/ros.h>
#include <ros/node_handle.h>
#include <std_msgs/Float32MultiArray.h>
#include <geometry_msgs/WrenchStamped.h>
#include <std_srvs/Trigger.h>

#include <net/if.h>
#include <sys/time.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#include <fstream>
#include <string.h>

#define DEVICE_ID 0x01

#define FIELD_BIAS 0x02
#define FIELD_CONTINUOUS_MODE 0x03
#define FIELD_SAMPLE_RATE 0x05

#define BIAS_INITIAL_SET 0x01
#define BIAS_CLEAR       0x02

#define CONTINUOUS_MODE_GENERAL 0x01
#define CONTINUOUS_MODE_SPECIAL 0x02

class CanReadAidinSensor
{
private:
  ros::NodeHandle nh_;
  ros::Timer timer_;
  ros::Rate rate_;
  ros::Publisher ftsensor_pub_;
  ros::ServiceServer zeroset_srv_;

  int ms_;

  // can communication variables
  int s;
  char* can_name;
  struct sockaddr_can addr;
  struct ifreq ifr;
  struct can_frame rxframe;
  struct can_frame txframe;
  ros::Time time;
  time_t txcycle;
  int nbytes;
  unsigned char can_rawdata[2][8];

  // ftsensor values
  int bias_flag_{0};
  float wrench_[6];
  float wrench_bias_[6];

  time_t time_in_ms();

  // initialize CAN network setting
  void can_initialize();

public:
  CanReadAidinSensor(char* name, ros::NodeHandle nh, int ms);

  // read the ftsensor values
  void read_ftsensor();

  int CAN_data_send(unsigned char data0, unsigned char data1, unsigned char data2);
  int CAN_data_recv(unsigned char data0, unsigned char data1, unsigned char data2);
  void aidin_command_connection();
  void aidin_command_zeroset();

  // set the bias flag
  void set_bias();
  // publish the ftsensor values
  void publish_wrench(const ros::TimerEvent& event);
  bool zeroset_cb(std_srvs::Trigger::Request &req, std_srvs::Trigger::Response &res);

  void run();
};

#endif // CanReadAidinSensor_H
