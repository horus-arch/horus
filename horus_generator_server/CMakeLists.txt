cmake_minimum_required(VERSION 3.16)
project(horus_generator_server)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(control_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_generator_core REQUIRED)
find_package(horus_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

generate_parameter_library(generator_server_parameters parameters/generator_server_parameters.yaml)

add_library(horus_generator_server SHARED
  src/behavior_controllers.cpp src/device_hardware.cpp src/generator_server.cpp src/builtin_generators.cpp
  src/command_output.cpp src/switching_rules.cpp src/controller_chain.cpp)
target_include_directories(horus_generator_server PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_generator_server PUBLIC generator_server_parameters)
ament_target_dependencies(horus_generator_server PUBLIC
  control_msgs controller_manager_msgs diagnostic_msgs horus_common horus_generator_core horus_msgs lifecycle_msgs pluginlib rclcpp
  rclcpp_action rclcpp_components rclcpp_lifecycle sensor_msgs std_srvs trajectory_msgs)
horus_register_node(horus_generator_server
  PLUGIN "horus_generator_server::GeneratorServer"
  EXECUTABLE generator_server)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_generator_server generator_server_parameters
  EXPORT export_horus_generator_server
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_generator_server HAS_LIBRARY_TARGET)
ament_export_dependencies(
  control_msgs controller_manager_msgs diagnostic_msgs generate_parameter_library horus_generator_core horus_msgs
  lifecycle_msgs pluginlib
  rclcpp rclcpp_action rclcpp_components rclcpp_lifecycle sensor_msgs std_srvs trajectory_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_command_output test_switching_rules test_settings test_controller_chain)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} horus_generator_server)
  endforeach()

  # Isolated: other tests that run at the same time do not see this robot.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_ros_isolated_gtest(test_device_hardware test/test_device_hardware.cpp)
  target_link_libraries(test_device_hardware horus_generator_server)
  # The inputs of the behavior that runs, on the arm.
  add_launch_test(test/test_inputs.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 150)
  # A controller above the safety controller that no behavior names stops every movement.
  add_launch_test(test/test_unnamed.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 150)
  # A behavior switches on the controllers that it needs, above the safety controller, and only while it runs.
  add_launch_test(test/test_controllers.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 200)
  # The actuators on and off, a failure, a long stop and a server that starts again, on hardware that is inactive at
  # first.
  add_launch_test(test/test_actuators.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 300)
  foreach(hw loopback mujoco)
    add_launch_test(test/test_generator_server.py
      TARGET test_generator_server_${hw}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ARGS "hw:=${hw}"
      TIMEOUT 200)
  endforeach()
endif()

ament_package()
