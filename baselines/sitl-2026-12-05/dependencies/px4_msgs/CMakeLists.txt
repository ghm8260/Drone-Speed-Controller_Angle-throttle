cmake_minimum_required(VERSION 3.8)
project(px4_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleAttitude.msg"
  "msg/VehicleLocalPosition.msg"
  "msg/VehicleStatus.msg"
  "msg/VehicleLandDetected.msg"
  "msg/VehicleAttitudeSetpoint.msg"
  "msg/OffboardControlMode.msg"
  "msg/VehicleCommand.msg"
  "msg/VehicleCommandAck.msg"
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
