cmake_minimum_required(VERSION 2.8.3)
project(aidin_msgs)

find_package(catkin REQUIRED COMPONENTS 
  message_generation std_msgs geometry_msgs sensor_msgs actionlib_msgs)

add_message_files(FILES 
  AidinFTSBase.msg 
  AidinFTSExtended.msg 
  AidinRobotStates.msg
  CartesianTrajectoryPoint.msg 
  JointTrajectoryPoint.msg
)

add_service_files(FILES
  SetFTSZeroset.srv
  AddCartesianWaypoint.srv
  ExecuteTrajectoryPlanning.srv
)

add_action_files(FILES 
  TaskStepCartesian.action 
  TaskStepJoint.action 
)

generate_messages(DEPENDENCIES 
std_msgs geometry_msgs sensor_msgs actionlib_msgs)

catkin_package(CATKIN_DEPENDS message_runtime std_msgs geometry_msgs sensor_msgs actionlib_msgs)

