cmake_minimum_required(VERSION 3.8)
project(mini_rov_hw)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mini_rov_msgs REQUIRED)

# --- Protocol codec: a plain library so the gtest suite can link it without ROS ---
add_library(stm32_protocol SHARED src/stm32_protocol.cpp)
target_include_directories(stm32_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# --- Component library ---
add_library(mini_rov_hw_components SHARED
  src/serial_port.cpp
  src/i2c_bus.cpp
  src/stm32_bridge_node.cpp
  src/mpu9250_node.cpp
)
target_include_directories(mini_rov_hw_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mini_rov_hw_components stm32_protocol)
ament_target_dependencies(mini_rov_hw_components
  rclcpp rclcpp_components sensor_msgs geometry_msgs mini_rov_msgs)

rclcpp_components_register_node(mini_rov_hw_components
  PLUGIN "mini_rov_hw::Stm32BridgeNode"
  EXECUTABLE stm32_bridge_node)
rclcpp_components_register_node(mini_rov_hw_components
  PLUGIN "mini_rov_hw::Mpu9250Node"
  EXECUTABLE mpu9250_node)

install(TARGETS stm32_protocol mini_rov_hw_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Upstream copyright linter expects an Apache/BSD header block; we use MIT.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_stm32_protocol test/test_stm32_protocol.cpp)
  target_link_libraries(test_stm32_protocol stm32_protocol)

  ament_add_gtest(test_madgwick test/test_madgwick.cpp)
  target_include_directories(test_madgwick PRIVATE include)

  # Compile the REAL STM32F103 protocol source into a host test and run frames
  # through both implementations. Proves the two ends of the UART agree rather
  # than merely proving our side is self-consistent. Skipped (with a warning)
  # if the firmware tree is not checked out alongside the workspace.
  set(FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../stm32f103")
  if(EXISTS "${FIRMWARE_DIR}/Core/Src/comm_protocol.c")
    ament_add_gtest(test_firmware_interop
      test/test_firmware_interop.cpp
      "${FIRMWARE_DIR}/Core/Src/comm_protocol.c")
    target_include_directories(test_firmware_interop
      PRIVATE include "${FIRMWARE_DIR}/Core/Inc")
    target_link_libraries(test_firmware_interop stm32_protocol)
  else()
    message(WARNING
      "STM32F103 firmware not found at ${FIRMWARE_DIR}; "
      "skipping the Pi<->firmware protocol interop test.")
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(stm32_protocol mini_rov_hw_components)
ament_export_dependencies(rclcpp rclcpp_components sensor_msgs geometry_msgs mini_rov_msgs)
ament_package()
