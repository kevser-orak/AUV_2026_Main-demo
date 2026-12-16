cmake_minimum_required(VERSION 3.8)
project(auv_hw_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Add executable
add_executable(hw_bridge_node src/hw_bridge_node.cpp)
target_include_directories(hw_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(hw_bridge_node
  rclcpp
  std_msgs
  sensor_msgs
)

# Install executable
install(TARGETS
  hw_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
