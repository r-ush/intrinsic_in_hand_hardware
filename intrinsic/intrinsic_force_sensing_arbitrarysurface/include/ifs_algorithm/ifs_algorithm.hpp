// Contact sensing code from DownJ 2020.11.17
// using characteristic of triangular mesh

#include <ros/ros.h>
#include <ros/node_handle.h>

#include "stl_loader.hpp"
#include <std_msgs/Float32MultiArray.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <sensor_msgs/PointCloud.h>
#include <geometry_msgs/Point32.h>
#include <visualization_msgs/Marker.h>
#include <vector>
#include <aidin_msgs/AidinFTSBase.h>
// include eigen
#ifndef EIGEN
#define EIGEN
#include "Eigen/Dense"
using namespace Eigen;
#endif

struct Wrench {float at[3];};
struct WrenchAxis{Wrench r0; Wrench f;};

inline void insert_wrench(Wrench &w, float x, float y, float z) {
    w.at[0] = x;    w.at[1] = y;    w.at[2] = z;
}

class IfsAlgorithm
{
private:
  ros::NodeHandle nh_;
  ros::Timer timer_;
  ros::Publisher cp_pub_;
  ros::Publisher arrow_pub_;
  ros::Subscriber ftsensor_sub_;
  ros::Publisher pointcloud_pub_;
  

  // loaded STL file class.
  StlLoader surface_shape_;

  sensor_msgs::PointCloud pc_data_;

  double threshold_{3.0};
  double ftread_cnt_min_{30};
  double ftvalue_lpf_{1.0};

  bool ft_measure_flag_{false};
  double force_norm{0.0};
  int cnt;

  geometry_msgs::PointStamped cp_pubdata_;
  std::vector<float> ft_value_;
  std::vector<float> cp_;
  std::vector<float> cp_temp;
  std::string filename;
  std::ofstream outFile;


  // get wrench axis by force sensor
  void get_WrenchAxis(std::vector<float> ft, WrenchAxis& out);

  // get closest surface triangle when first calculation.
  int get_ClosestSurface(WrenchAxis r);

  // get the distance between wrench axis and point.
  float get_DistanceLinePoint(WrenchAxis r, float x, float y, float z);

  // get the next triangle.
  // next triangle goes to the direction of previous contact point.
  int get_NextTriangle(int idx, std::vector<int>& vert_idx);

  // determine that surface contact wrench axis.
  bool is_SurfaceContact(int idx, WrenchAxis r, std::vector<int> &vert_idx, std::vector<float>& cp);

  //void ftsensor_cb(const geometry_msgs::WrenchStamped &msg);
  void ftsensor_cb(const aidin_msgs::AidinFTSBase &msg);

  bool first_draw_{true};

public:
  IfsAlgorithm(ros::NodeHandle nh);
  void run();

  // set the STL file and transformation matrix between STL file and sensor frame.
  bool set_ContactShape(const string& filename, Transformation pos);
  void set_threshold(double value);

  void draw_arrow(geometry_msgs::PointStamped cp, geometry_msgs::Wrench force);
  void delete_arrow(geometry_msgs::PointStamped cp, geometry_msgs::Wrench force);
  // calculate the contact point in sensor frame.
  std::vector<float> get_ContactPoint(std::vector<float> ft);

};

