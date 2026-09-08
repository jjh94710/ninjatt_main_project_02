cmake_minimum_required(VERSION 3.8)
project(ninjatt_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Detection.msg"
  "msg/DetectionArray.msg"
  "msg/ExtinguisherStatus.msg"
  "msg/InspectionReport.msg"
  "msg/MissionState.msg"
  "srv/TeachPoint.srv"
  "srv/GetLastReport.srv"
  "action/InspectPoint.action"
  "action/Patrol.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
