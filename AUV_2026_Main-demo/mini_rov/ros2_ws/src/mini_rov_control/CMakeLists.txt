cmake_minimum_required(VERSION 3.8)
project(mini_rov_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mini_rov_msgs REQUIRED)

add_library(mini_rov_control_components SHARED
  src/safety_supervisor_node.cpp
  src/pid_controller_node.cpp
  src/thruster_allocator_node.cpp
)
target_include_directories(mini_rov_control_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mini_rov_control_components Eigen3::Eigen)
ament_target_dependencies(mini_rov_control_components
  rclcpp rclcpp_components geometry_msgs sensor_msgs std_msgs mini_rov_msgs)

rclcpp_components_register_node(mini_rov_control_components
  PLUGIN "mini_rov_control::SafetySupervisorNode"
  EXECUTABLE safety_supervisor_node)
rclcpp_components_register_node(mini_rov_control_components
  PLUGIN "mini_rov_control::PidControllerNode"
  EXECUTABLE pid_controller_node)
rclcpp_components_register_node(mini_rov_control_components
  PLUGIN "mini_rov_control::ThrusterAllocatorNode"
  EXECUTABLE thruster_allocator_node)

install(TARGETS mini_rov_control_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_pid test/test_pid.cpp)
  target_include_directories(test_pid PRIVATE include)

  ament_add_gtest(test_allocation test/test_allocation.cpp)
  target_include_directories(test_allocation PRIVATE include)
  target_link_libraries(test_allocation Eigen3::Eigen)
endif()

ament_export_include_directories(include)
ament_export_libraries(mini_rov_control_components)
ament_export_dependencies(
  rclcpp rclcpp_components geometry_msgs sensor_msgs std_msgs mini_rov_msgs Eigen3)
ament_package()
