cmake_minimum_required(VERSION 3.0.2)
project(yasar_final_project)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  tf
)

add_message_files(
  FILES
  AwardLocations.msg
  RobotMsg.msg
)

add_service_files(
  FILES
  DetermineSettings.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs geometry_msgs rospy
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

# Python scriptlerini ve diğer dosyaları yüklemek için
install(DIRECTORY launch worlds config maps scripts
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
