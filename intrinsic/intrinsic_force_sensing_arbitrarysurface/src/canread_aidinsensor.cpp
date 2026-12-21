#include "canread_aidinsensor.hpp"

CanReadAidinSensor::CanReadAidinSensor(char* name, ros::NodeHandle nh, int ms)
  :nh_(nh),
  rate_(1000)
{
  can_name = name;
  ms_ = ms;

  timer_ = nh_.createTimer(ros::Duration(ms_), &CanReadAidinSensor::publish_wrench, this);
  ftsensor_pub_ = nh_.advertise<geometry_msgs::WrenchStamped>("/ftsensor/measured_value",10);
  zeroset_srv_ = nh_.advertiseService("/ftsensor/zeroset", &CanReadAidinSensor::zeroset_cb, this);

  can_initialize();
}

int CanReadAidinSensor::CAN_data_recv(unsigned char data0, unsigned char data1, unsigned char data2){
    txframe.data[0] = data0;
    txframe.data[1] = data1;
    txframe.data[2] = data2;
    if (write(s, &txframe, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
      perror("Write");
    }

    return recv(s, &rxframe, sizeof(struct can_frame), 0);
}

int CanReadAidinSensor::CAN_data_send(unsigned char data0, unsigned char data1, unsigned char data2){
    if(txcycle < time_in_ms()) {
        txcycle = time_in_ms() + 1;

        txframe.data[0] = data0;
        txframe.data[1] = data1;
        txframe.data[2] = data2;
        if (write(s, &txframe, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
            perror("Write");
        }
    }
    return send(s, &rxframe, sizeof(struct can_frame), 0);
}

void CanReadAidinSensor::can_initialize(){
  if ((s = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
    perror("Socket");
  }
  strcpy(ifr.ifr_name, can_name);
  ioctl(s, SIOCGIFINDEX, &ifr);

  memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    perror("Bind");
  }

  txframe.can_id = 0x102;
  txframe.can_dlc = 8;
  memcpy(txframe.data, "\000\000\000\000\000\000\000\000", 8);
  write(s, &txframe, sizeof(struct can_frame)) != sizeof(struct can_frame);
  txcycle = time_in_ms();

  int cnt = 0;
  while(cnt < 2000){
      aidin_command_connection();
      cnt++;
  }
  while(cnt >= 2000 && cnt < 2100){
    aidin_command_zeroset();
    cnt++;
  }
}

bool CanReadAidinSensor::zeroset_cb(std_srvs::Trigger::Request &req, std_srvs::Trigger::Response &res){
    ROS_INFO("Service request for zeroset!");
//    aidin_command_zeroset();
    set_bias();
    res.success = true;
    return true;
}

time_t CanReadAidinSensor::time_in_ms(){
  struct timeval tv = {0};

  gettimeofday(&tv, NULL);
  return (tv.tv_sec * 1000UL + tv.tv_usec / 1000UL);
}

// reading the ftsensor values
void CanReadAidinSensor::read_ftsensor(){
    if (CAN_data_recv(DEVICE_ID, FIELD_CONTINUOUS_MODE, 0x00) > 0) {
      for (int i = 0; i < rxframe.can_dlc; i++){
        can_rawdata[rxframe.can_id - 1][i] = (unsigned char)rxframe.data[i];
      }

      //ROS_INFO("ID : %d\n", rxframe.can_dlc);
      unsigned short data_recv[3];
      if(rxframe.can_id == 1){
          data_recv[0] = (unsigned short)can_rawdata[0][0]*256 + (unsigned short)can_rawdata[0][1] - 32767;
          data_recv[1] = (unsigned short)can_rawdata[0][2]*256 + (unsigned short)can_rawdata[0][3] - 32767;
          data_recv[2] = (unsigned short)can_rawdata[0][4]*256 + (unsigned short)can_rawdata[0][5] - 32767;

          if(bias_flag_ == 0){
            wrench_bias_[0] = (float)data_recv[0]/100 - 300;
            wrench_bias_[1] = (float)data_recv[1]/100 - 300;
            wrench_bias_[2] = (float)data_recv[2]/100 - 300;
            bias_flag_ = 1;
          }

          wrench_[0] = (float)data_recv[0]/100 - 300 - wrench_bias_[0];
          wrench_[1] = (float)data_recv[1]/100 - 300 - wrench_bias_[1];
          wrench_[2] = (float)data_recv[2]/100 - 300 - wrench_bias_[2];
      }
      else if (rxframe.can_id == 2) {
          data_recv[0] = (unsigned short)can_rawdata[1][0]*256 + (unsigned short)can_rawdata[1][1] - 32767;
          data_recv[1] = (unsigned short)can_rawdata[1][2]*256 + (unsigned short)can_rawdata[1][3] - 32767;
          data_recv[2] = (unsigned short)can_rawdata[1][4]*256 + (unsigned short)can_rawdata[1][5] - 32767;

          if(bias_flag_ == 1){
              wrench_bias_[3] = (float)data_recv[0]/500 - 50;
              wrench_bias_[4] = (float)data_recv[1]/500 - 50;
              wrench_bias_[5] = (float)data_recv[2]/500 - 50; //AFT-200
              bias_flag_ = 2;
          }

          wrench_[3] = (float)data_recv[0]/500 - 50 - wrench_bias_[3];
          wrench_[4] = (float)data_recv[1]/500 - 50 - wrench_bias_[4];
          wrench_[5] = (float)data_recv[2]/500 - 50 - wrench_bias_[5];
        }
        ROS_INFO("ID 0x01 : %.2f, %.2f, %.2f, %.3f, %.3f, %.3f\n", wrench_[0], wrench_[1], wrench_[2], wrench_[3], wrench_[4], wrench_[5]);
    }
}

void CanReadAidinSensor::set_bias(){
  bias_flag_ = 0;
}

void CanReadAidinSensor::aidin_command_zeroset(){
    CAN_data_send(DEVICE_ID, FIELD_BIAS, BIAS_INITIAL_SET);
}

void CanReadAidinSensor::aidin_command_connection(){
    CAN_data_send(DEVICE_ID, FIELD_CONTINUOUS_MODE, CONTINUOUS_MODE_SPECIAL);
}

void CanReadAidinSensor::publish_wrench(const ros::TimerEvent& event){
  geometry_msgs::WrenchStamped pub_data;
  pub_data.header.stamp = ros::Time::now();
  pub_data.wrench.force.x = wrench_[0];
  pub_data.wrench.force.y = wrench_[1];
  pub_data.wrench.force.z = wrench_[2];
  pub_data.wrench.torque.x = wrench_[3];
  pub_data.wrench.torque.y = wrench_[4];
  pub_data.wrench.torque.z = wrench_[5];

  ftsensor_pub_.publish(pub_data);
}

void CanReadAidinSensor::run(){
  while(ros::ok()){
    read_ftsensor();
    ros::spinOnce();
  }
}


