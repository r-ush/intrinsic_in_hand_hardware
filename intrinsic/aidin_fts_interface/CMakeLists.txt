cmake_minimum_required(VERSION 3.0.2)
project(aidin_fts_interface)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  actionlib
  std_msgs
  geometry_msgs
  sensor_msgs
  rospy
  aidin_msgs
)

catkin_package(
#  INCLUDE_DIRS include
 LIBRARIES aidin_task_handler
 CATKIN_DEPENDS actionlib sensor_msgs geometry_msgs rospy std_msgs aidin_msgs 
 DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  src/fts_communication/fts_communication_base.py
  src/fts_communication/fts_communication_eCAN.py
  src/fts_communication/fts_communication_ethernet.py
  src/fts_communication/fts_communication_ixxat_can.py
  src/fts_communication/fts_model_info.py
  src/fts_interface.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

