cmake_minimum_required(VERSION 3.20)
project(cell_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/CanFrame.msg msg/Fault.msg msg/Health.msg
  action/MoveTo.action action/Grip.action action/PickPlace.action
  DEPENDENCIES builtin_interfaces geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
