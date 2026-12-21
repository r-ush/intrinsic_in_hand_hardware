#include "ifs_algorithm/ifs_algorithm.hpp"
#include <fstream>

IfsAlgorithm::IfsAlgorithm(ros::NodeHandle nh): nh_(nh){
  cp_pub_ = nh_.advertise<geometry_msgs::PointStamped>("/contactsensing/cp",100);
  arrow_pub_ = nh_.advertise<visualization_msgs::Marker>("/contactsensing/force_arrow", 100);
  ftsensor_sub_ = nh_.subscribe("/aidin_fts_interface/AFT_1/measured", 100, &IfsAlgorithm::ftsensor_cb, this);
  pointcloud_pub_ = nh_.advertise<sensor_msgs::PointCloud>("/mesh_pc", 100);

  ft_value_.resize(6);
  for (int i = 0; i < 6; i++) ft_value_[0] = 0.0;
  cp_.resize(3);
  if (!nh_.getParam("/filename", filename)){
    ROS_ERROR("Can't find filename!");
  }
  if (!nh_.getParam("/ftread_cnt_min", ftread_cnt_min_)){
    ROS_ERROR("Can't find cnt_max!");
  }
  if (!nh_.getParam("/ftvalue_lpf_coeff", ftvalue_lpf_)){
    ROS_ERROR("Can't find ftvalue_lpf_coeff!");
  }

  cnt = 0;

  cp_temp.resize(6);
  cp_temp[0] = 0.0;
  cp_temp[1] = 0.0;
  cp_temp[2] = 0.0;

  cp_pubdata_.header.frame_id = "base_link";
  outFile.open(filename);
}
void IfsAlgorithm::ftsensor_cb(const aidin_msgs::AidinFTSBase &msg){
  if(!ft_measure_flag_){

//    double lambda = 1.0;
     double lambda = ftvalue_lpf_;
    force_norm = sqrt(msg.wrench.force.x*msg.wrench.force.x+msg.wrench.force.y*msg.wrench.force.y+msg.wrench.force.z*msg.wrench.force.z);
    ft_value_[0] = lambda*msg.wrench.force.x + (1-lambda)*ft_value_[0];
    ft_value_[1] = lambda*msg.wrench.force.y + (1-lambda)*ft_value_[1];
    ft_value_[2] = lambda*msg.wrench.force.z + (1-lambda)*ft_value_[2];
    ft_value_[3] = lambda*msg.wrench.torque.x + (1-lambda)*ft_value_[3];
    ft_value_[4] = lambda*msg.wrench.torque.y + (1-lambda)*ft_value_[4];
    ft_value_[5] = lambda*msg.wrench.torque.z + (1-lambda)*ft_value_[5];

    // ROS_INFO("%lf, %lf, %lf, %lf, %lf, %lf", ft_value_[0], ft_value_[1], ft_value_[2], ft_value_[3], ft_value_[4], ft_value_[5]);
    ft_measure_flag_ = true;
  }
}

int IfsAlgorithm::get_ClosestSurface(WrenchAxis r){
  double min_val = INFINITY;
  double dist = 0;
  int idx = 0;

  float x, y, z;
  for(int i = 0; i < surface_shape_.get_Nvertex() ; i++)  {
    surface_shape_.get_Normal(i, x, y, z);

    if ((x * r.f.at[0] + y * r.f.at[1] + z * r.f.at[2]) < 0) {// force should act from outside.
      // calculate the distance between center point and wrench axis.
      surface_shape_.get_CenterPoint(i, x, y, z);

      dist = get_DistanceLinePoint(r, x, y, z);

      if(dist < min_val){min_val = dist; idx = i;}
    }
  }

  return idx;
}

float IfsAlgorithm::get_DistanceLinePoint(WrenchAxis r, float x, float y, float z){
  // find distance line and point.
  float p[3], dist[3], f_norm;

  f_norm = sqrt(r.f.at[0] * r.f.at[0] + r.f.at[1] * r.f.at[1] + r.f.at[2] * r.f.at[2]);
  p[0] = x - r.r0.at[0];  p[1] = y - r.r0.at[1];  p[2] = z - r.r0.at[2];
  dist[0] = r.f.at[1] * p[2] - r.f.at[2] * p[1];
  dist[1] = r.f.at[2] * p[0] - r.f.at[0] * p[2];
  dist[2] = r.f.at[0] * p[1] - r.f.at[1] * p[0];

  return sqrt(dist[0] * dist[0] + dist[1] * dist[1] + dist[2] * dist[2]) / f_norm;
}

bool IfsAlgorithm::set_ContactShape(const string& filename, Transformation pos){
  // set the STL file and transformation matrix.
  surface_shape_.STLImport(filename, pos);

  if(surface_shape_.get_Npoint()>0){
    pc_data_.header.frame_id = "base_link";
    for (int i = 0; i < surface_shape_.get_Npoint(); i++) {
        geometry_msgs::Point32 pt;
        float x, y, z;
        surface_shape_.get_Point(i, x, y, z);
        pt.x = x;
        pt.y = y;
        pt.z = z;
//        ROS_INFO("point %lf\t%lf\t%lf",x,y,z);
        pc_data_.points.push_back(pt);
    }
//    ROS_INFO("data size %d", data.points.size());
//    pointcloud_pub_.publish(data);
    ROS_INFO("pointcloud published!");
    return true;
  }
  else{
    ROS_ERROR("STLloader Error: can not find STL file");
    return false;
  }
}

void IfsAlgorithm::get_WrenchAxis(std::vector<float> ft, WrenchAxis &out){
  float f_norm = sqrt(ft[0] * ft[0] + ft[1] * ft[1] + ft[2] * ft[2]);

  // force
  insert_wrench(out.f, ft[0] / f_norm, ft[1] / f_norm, ft[2] / f_norm);

  // torque
  if (f_norm == 0)
    insert_wrench(out.r0, 0, 0, 0);
  else {
      insert_wrench(out.r0, (ft[1] * ft[5] - ft[2] * ft[4]) / (f_norm*f_norm),
          (ft[2] * ft[3] - ft[0] * ft[5]) / (f_norm*f_norm), (ft[0] * ft[4] - ft[1] * ft[3]) / (f_norm*f_norm));
  }

  // std::cout << "r0: " << out.r0.at[0] << ", " << out.r0.at[1] << ", " << out.r0.at[2] << std::endl;
  // std::cout << "f: " << out.f.at[0] << ", " << out.f.at[1] << ", " << out.f.at[2] << std::endl;
}

bool IfsAlgorithm::is_SurfaceContact(int idx, WrenchAxis r, std::vector<int>& vert_idx, std::vector<float>& cp)
{
  int f1, f2, f3;
  float* v1, * v2, * v3, * normal;
  v1 = new float[3]; v2 = new float[3]; v3 = new float[3]; normal = new float[3];

  // get all the vectors and normal vector.
  surface_shape_.get_TriangleIndex(idx, f1, f2, f3);
  surface_shape_.get_Triangle(idx, v1, v2, v3, normal);

  // calculate contact point
  float lambda = ((v1[0] * normal[0] + v1[1] * normal[1] + v1[2] * normal[2]) - (r.r0.at[0] * normal[0] + r.r0.at[1] * normal[1] + r.r0.at[2] * normal[2]))
      / (r.f.at[0] * normal[0] + r.f.at[1] * normal[1] + r.f.at[2] * normal[2]);

  float ctp[3], p1[3], p2[3], p3[3], l1[3], l2[3], l3[3];
  for(int i = 0; i < 3; i++){
    cp[i] = r.r0.at[i] + lambda * r.f.at[i];
    ctp[i] = (v1[i] + v2[i] + v3[i]) / 3;

    p1[i] = 0.5 * (v2[i] + v3[i]);
    p2[i] = 0.5 * (v1[i] + v3[i]);
    p3[i] = 0.5 * (v2[i] + v1[i]);

    // calculate the vector of triangle side
    l1[i] = v2[i] - v3[i];
    l2[i] = v1[i] - v3[i];
    l3[i] = v1[i] - v2[i];
  }

  float l1_norm = sqrt(l1[0] * l1[0] + l1[1] * l1[1] + l1[2] * l1[2]);
  float l2_norm = sqrt(l2[0] * l2[0] + l2[1] * l2[1] + l2[2] * l2[2]);
  float l3_norm = sqrt(l3[0] * l3[0] + l3[1] * l3[1] + l3[2] * l3[2]);

  for(int i = 0; i < 3; i++){
    l1[i] = l1[i] / l1_norm;
    l2[i] = l2[i] / l2_norm;
    l3[i] = l3[i] / l3_norm;
  }

  // the direction vector from ctp to p
  float n1[3], n2[3], n3[3];
  for(int i = 0; i < 3; i++){
    n1[i] = (ctp[i] - p1[i])
        - (l1[0] * (ctp[0] - p1[0]) + l1[1] * (ctp[1] - p1[1]) + l1[2] * (ctp[2] - p1[2])) * l1[i];
    n2[i] = (ctp[i] - p2[i])
        - (l2[0] * (ctp[0] - p2[0]) + l2[1] * (ctp[1] - p2[1]) + l2[2] * (ctp[2] - p2[2])) * l2[i];
    n3[i] = (ctp[i] - p3[i])
        - (l3[0] * (ctp[0] - p3[0]) + l3[1] * (ctp[1] - p3[1]) + l3[2] * (ctp[2] - p3[2])) * l3[i];
  }

  //
  int num_positive = 0;
  if ((n1[0] * (cp[0] - p1[0]) + n1[1] * (cp[1] - p1[1]) + n1[2] * (cp[2] - p1[2])) > 0) {
    vert_idx.push_back(f1);
    num_positive++;
  }

  if ((n2[0] * (cp[0] - p2[0]) + n2[1] * (cp[1] - p2[1]) + n2[2] * (cp[2] - p2[2])) > 0) {
    num_positive++;
    vert_idx.push_back(f2);
  }

  if ((n3[0] * (cp[0] - p3[0]) + n3[1] * (cp[1] - p3[1]) + n3[2] * (cp[2] - p3[2])) > 0) {
    num_positive++;
    vert_idx.push_back(f3);
  }

  if (num_positive == 3) return true;
  else return false;
}

int IfsAlgorithm::get_NextTriangle(int idx, std::vector<int>& vert_idx){
  int idx_next = idx;

  int f[3], f_idx[3];
  surface_shape_.get_TriangleIndex(idx, f_idx[0], f_idx[1], f_idx[2]);

  int count_vert = vert_idx.size();
  int size = surface_shape_.get_Nvertex();

  for (int i = 0 ; i < size; i++) {
    surface_shape_.get_TriangleIndex(i, f[0], f[1], f[2]);

    if(((f[0] == vert_idx[0])||(f[1] == vert_idx[0])||(f[2] == vert_idx[0]))&&(idx!=i)) {
        // when side in safe boundary is two
        if(count_vert == 2) {
            if ((f[0] == vert_idx[1]) || (f[1] == vert_idx[1]) || (f[2] == vert_idx[1])) {
                idx_next = i;
                break;
            }
        }
        // when side in safe boundary is one
        else if(count_vert == 1) {
            int count = 0;
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) {
                    if (f[j] == f_idx[k])
                        count++;
                }
            }
            if (count == 1) {
                idx_next = i;
                break;
            }
        }
    }
  }

  return idx_next;
}

std::vector<float> IfsAlgorithm::get_ContactPoint(std::vector<float> ft){
  bool bContact = false;
  std::vector<float> cp;
  cp.resize(3);
  int idx, iter = 0;

  if ((abs(ft[0]) + abs(ft[1]) + abs(ft[2]) + abs(ft[3]) + abs(ft[4]) + abs(ft[5])) == 0){
    cp[0] = 0.0;    cp[1] = 0.0;    cp[2] = 0.0;
  }
  else {
    WrenchAxis r;
    get_WrenchAxis(ft, r);
    idx = get_ClosestSurface(r);
    // std::cout << "idx: " << idx << std::endl;
    std::vector<int> vert_idx;
    while(!bContact) {
      bContact = is_SurfaceContact(idx, r, vert_idx, cp);
      // std::cout << "bContact: " << bContact << std::endl;
      // std::cout << "cp: " << cp[0] << ", " << cp[1] << ", " << cp[2] << std::endl;
      // std::cout << "vert_idx: " << vert_idx[0] << ", " << vert_idx[1] << ", " << vert_idx[2] << std::endl;

      if(!bContact) idx = get_NextTriangle(idx, vert_idx);
      // std::cout << "idx: " << idx << std::endl;
      iter++;

      if(iter > 100) {
        cp[0] = 0.0; cp[1] = 0.0; cp[2] = 0.0;
//        cout << "cannot find contact position in " << iter << "times.\n";
        break;
      }
    }

    /*if(bContact){
      cout << "find contact position in "<<iter << "times.\n";
    }*/
  }
  return cp;
}
void IfsAlgorithm::set_threshold(double value){
  threshold_ = value;
}

void IfsAlgorithm::draw_arrow(geometry_msgs::PointStamped cp, geometry_msgs::Wrench force){
  visualization_msgs::Marker arrow;

  if(first_draw_){
    arrow.action = visualization_msgs::Marker::MODIFY;
    first_draw_ = false;
  }

  else{
    arrow.action = visualization_msgs::Marker::MODIFY;
    arrow.header.frame_id = "base_link"; //마커의 이름
    arrow.ns = "contact_force"; //namespace, 이름
    arrow.type = visualization_msgs::Marker::ARROW;
    arrow.id = 0;

    std_msgs::ColorRGBA color;

    color.r = 1.0; color.g = 0.0; color.b = 0.0; color.a = 1.0;
    arrow.color = color;

    double length_ratio = 0.007; //복잡한 형상은 0.001, 로봇 링크는 0.005
    double mag = sqrt(force.force.x*force.force.x + force.force.y*force.force.y + force.force.z*force.force.z);

    arrow.scale.x = mag*length_ratio;
    arrow.scale.y = mag*length_ratio*0.1;
    arrow.scale.z = mag*length_ratio*0.1; 
    arrow.pose.position.x = cp.point.x - force.force.x*length_ratio;
    arrow.pose.position.y = cp.point.y - force.force.y*length_ratio;
    arrow.pose.position.z = cp.point.z - force.force.z*length_ratio;

  Eigen::Quaterniond quat;
  Eigen::Vector3d x(1.0, 0.0, 0.0);
  Eigen::Vector3d force_vec(force.force.x, force.force.y, force.force.z);

  force_vec = force_vec / force_vec.norm();

  quat = Eigen::Quaterniond().setFromTwoVectors(x, force_vec).toRotationMatrix();

  arrow.pose.orientation.w = quat.w();
  arrow.pose.orientation.x = quat.x();
  arrow.pose.orientation.y = quat.y();
  arrow.pose.orientation.z = quat.z();
  arrow_pub_.publish(arrow);

  }
}

void IfsAlgorithm::delete_arrow(geometry_msgs::PointStamped cp, geometry_msgs::Wrench force){
  visualization_msgs::Marker arrow;

  if(first_draw_){
    arrow.action = visualization_msgs::Marker::DELETE;
    first_draw_ = false;
  }

  else{
    arrow.action = visualization_msgs::Marker::DELETE;
    arrow.header.frame_id = "base_link"; //마커의 이름
    arrow.ns = "contact_force"; //namespace, 이름
    arrow.type = visualization_msgs::Marker::ARROW;
    arrow.id = 0;

    std_msgs::ColorRGBA color;

    color.r = 1.0; color.g = 0.0; color.b = 0.0; color.a = 1.0;
    arrow.color = color;

    double length_ratio = 0.01; //복잡한 형상은 0.001, 로봇 링크는 0.005
    double mag = sqrt(force.force.x*force.force.x + force.force.y*force.force.y + force.force.z*force.force.z);

    arrow.scale.x = mag*length_ratio;
    arrow.scale.y = mag*length_ratio*0.1;
    arrow.scale.z = mag*length_ratio*0.1; 
    arrow.pose.position.x = cp.point.x - force.force.x*length_ratio;
    arrow.pose.position.y = cp.point.y - force.force.y*length_ratio;
    arrow.pose.position.z = cp.point.z - force.force.z*length_ratio;

  Eigen::Quaterniond quat;
  Eigen::Vector3d x(1.0, 0.0, 0.0);
  Eigen::Vector3d force_vec(force.force.x, force.force.y, force.force.z);

  force_vec = force_vec / force_vec.norm();

  quat = Eigen::Quaterniond().setFromTwoVectors(x, force_vec).toRotationMatrix();

  arrow.pose.orientation.w = quat.w();
  arrow.pose.orientation.x = quat.x();
  arrow.pose.orientation.y = quat.y();
  arrow.pose.orientation.z = quat.z();
  arrow_pub_.publish(arrow);

  }
}

void IfsAlgorithm::run(){
    ros::Publisher vis_pub = nh_.advertise<visualization_msgs::Marker>( "visualization_marker", 1000 );

    while(ros::ok()) {
    pointcloud_pub_.publish(pc_data_);


    if(ft_measure_flag_){
        geometry_msgs::Wrench force_;
        ROS_INFO("force!! %lf, %lf",force_norm, threshold_);

        if(force_norm > threshold_){
            // ROS_INFO("force!! %lf, %d",force_norm, cnt);
            if(cnt > ftread_cnt_min_){
                // ROS_INFO("force!! %lf",force_norm);
                cp_ = get_ContactPoint(ft_value_);

                // ROS_INFO("cp: %lf\t%lf\t%lf",cp_[0],cp_[1],cp_[2]);
                double lambda = 1.0;
                if (cp_pubdata_.point.x == 0.0&&cp_pubdata_.point.y == 0.0&&cp_pubdata_.point.z == 0.0){
                    cp_pubdata_.point.x = cp_[0];
                    cp_pubdata_.point.y = cp_[1];
                    cp_pubdata_.point.z = cp_[2]+0.0005;
                }
                else{
                    if (cp_[0] == 0.0&&cp_[1] == 0.0&&cp_[2] == 0.0);
                    else{
                        cp_pubdata_.point.x = lambda*cp_[0] + (1-lambda)*cp_pubdata_.point.x;
                        cp_pubdata_.point.y = lambda*cp_[1] + (1-lambda)*cp_pubdata_.point.y;
                        cp_pubdata_.point.z = lambda*(cp_[2]+0.001) + (1-lambda)*cp_pubdata_.point.z;
                    }
                }
                force_.force.x = ft_value_[0];
                force_.force.y = ft_value_[1];
                force_.force.z = ft_value_[2];

//                          cout << "Cx = " << cp_pubdata.point.x << " Cy = " << cp_pubdata.point.y << " Cz = "  << cp_pubdata.point.z << endl;
//                          cout << "Fx = " << force_.force.x << " Fy = " << force_.force.y << " Fz = "  << force_.force.x << endl;


                draw_arrow(cp_pubdata_, force_);

                if(cp_[0] == 0.0 && cp_[1] == 0.0 && cp_[2] == 0.0){
                    delete_arrow(cp_pubdata_, force_);
                }
            }
            cnt++;

        // cp_pubdata.header.frame_id = "base_link";
          // cp_pub_.publish(cp_pubdata_);
        }
        else{
            cp_[0] = 0.0;
            cp_[1] = 0.0;
            cp_[2] = 0.0;
            cp_pubdata_.point.x = 1000.0;
            cp_pubdata_.point.y = 1000.0;
            cp_pubdata_.point.z = 1000.0;
            force_.force.x = 0.0;
            force_.force.y = 0.0;
            force_.force.z = 0.0;

            draw_arrow(cp_pubdata_, force_);
            cnt = 0;
        }

        cp_pub_.publish(cp_pubdata_);
        ft_measure_flag_ = false;


    }

// #ifdef LOG_DATA
//       {
//         outFile << ft_value_[0] << "\t";
//         outFile << ft_value_[1] << "\t";
//         outFile << ft_value_[2] << "\t";
//         outFile << ft_value_[3] << "\t";
//         outFile << ft_value_[4] << "\t";
//         outFile << ft_value_[5] << "\t";
//         outFile << cp_[0] << "\t";
//         outFile << cp_[1] << "\t";
//         outFile << cp_[2] << "\n"; //현재 위치
//       }
// #endif
    ros::spinOnce();
  }
}

