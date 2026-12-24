cmake_minimum_required(VERSION 3.16)
project(asv_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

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
  "msg/FeatureState.msg"
  "msg/FeatureStateArray.msg"
  "msg/Health.msg"
  "msg/SystemHealth.msg"
  "msg/Event.msg"
  "msg/Reference.msg"
  "msg/ControlStatus.msg"
  "msg/TrackedObject.msg"
  "msg/TrackedObjectArray.msg"
  "msg/ControlCommand.msg"
  "msg/GateStatus.msg"
  "msg/GuidanceStatus.msg"
  "msg/AutoHoldStatus.msg"
  "msg/NavigationSource.msg"
  "msg/NavigationStatus.msg"
  "srv/AcquireFeatures.srv"
  "srv/RenewLease.srv"
  "srv/ReleaseFeatures.srv"
  "action/RunMission.action"
  "action/HoldPosition.action"
  "action/FollowPath.action"
  DEPENDENCIES std_msgs geometry_msgs diagnostic_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
