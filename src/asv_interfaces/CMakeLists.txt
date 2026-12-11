cmake_minimum_required(VERSION 3.16)
project(asv_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Interfaces are added here as each subsystem is integrated (see docs/architecture).
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/InertialStatus.msg"
  "msg/StreamStatus.msg"
  "msg/CameraStatus.msg"
  "msg/GnssHeading.msg"
  "msg/GnssStatus.msg"
  "msg/AutopilotStatus.msg"
  "msg/TaskStatus.msg"
  "msg/MissionStatus.msg"
  "action/RunMission.action"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
