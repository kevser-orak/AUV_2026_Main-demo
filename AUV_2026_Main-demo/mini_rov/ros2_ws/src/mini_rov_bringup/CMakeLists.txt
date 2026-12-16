cmake_minimum_required(VERSION 3.8)
project(mini_rov_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

# Tools are installed executable so they can be run with `ros2 run`.
install(PROGRAMS
  tools/stm32_simulator.py
  tools/keyboard_teleop.py
  tools/mini_rov_agent.py
  DESTINATION lib/${PROJECT_NAME})

# systemd units + sudoers template, referenced by scripts/install_services.sh.
install(DIRECTORY systemd
  DESTINATION share/${PROJECT_NAME})

# Also install them under share/ so launch files can locate them by path.
install(DIRECTORY tools
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # Pure-Python protocol tests for the simulator (fast, no ROS graph).
  ament_add_pytest_test(test_simulator_protocol test/test_simulator_protocol.py)
  ament_add_pytest_test(test_agent test/test_agent.py)

  # Full stack against the simulated STM32. Needs the whole graph to come up,
  # so it gets a generous timeout.
  add_launch_test(test/test_stack_integration.py TIMEOUT 180)
endif()

ament_package()
