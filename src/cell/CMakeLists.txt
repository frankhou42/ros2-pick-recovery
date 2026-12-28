cmake_minimum_required(VERSION 3.20)
project(cell CXX)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)
foreach(p ament_cmake cell_interfaces control_msgs geometry_msgs kdl_parser orocos_kdl_vendor
          orocos_kdl rclcpp rclcpp_action sensor_msgs std_msgs trajectory_msgs)
  find_package(${p} REQUIRED)
endforeach()
include_directories(include)

add_executable(can_bridge src/can_bridge.cpp)
ament_target_dependencies(can_bridge rclcpp cell_interfaces)
add_executable(health src/health.cpp)
ament_target_dependencies(health rclcpp cell_interfaces geometry_msgs)
add_executable(arm_server src/arm_server.cpp)
ament_target_dependencies(arm_server rclcpp rclcpp_action cell_interfaces control_msgs sensor_msgs
  std_msgs trajectory_msgs kdl_parser orocos_kdl)
add_executable(task src/task.cpp)
ament_target_dependencies(task rclcpp rclcpp_action cell_interfaces control_msgs geometry_msgs std_msgs)

install(TARGETS can_bridge health arm_server task DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/can_device.py scripts/cell_io.py scripts/fault_injector.py
  scripts/dashboard.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config urdf worlds web DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(monitor_test test/monitor_test.cpp)
endif()
ament_package()
