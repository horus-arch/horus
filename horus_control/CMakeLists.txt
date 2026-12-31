cmake_minimum_required(VERSION 3.16)
project(horus_control)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(control_msgs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(horus_msgs REQUIRED)
find_package(human_msgs REQUIRED)
find_package(joint_limits REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)

generate_parameter_library(safety_controller_parameters parameters/safety_controller_parameters.yaml)
generate_parameter_library(fault_broadcaster_parameters parameters/fault_broadcaster_parameters.yaml)
generate_parameter_library(gravity_compensation_parameters parameters/gravity_compensation_parameters.yaml)
generate_parameter_library(
  inertial_sensor_broadcaster_parameters parameters/inertial_sensor_broadcaster_parameters.yaml)

add_library(horus_control SHARED
  src/broadcasters/fault_broadcaster.cpp
  src/broadcasters/inertial_sensor_broadcaster.cpp
  src/gravity_compensation/gravity_compensation.cpp
  src/gravity_compensation/gravity_model.cpp
  src/safety_controller/device_command.cpp
  src/safety_controller/safety_controller.cpp
  src/safety_controller/safety_state.cpp
  src/safety_controller/subject_limits.cpp
  src/safety_controller/reference_interfaces.cpp
  src/safety_controller/joint_monitor.cpp)
target_include_directories(horus_control PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_control PUBLIC
  fault_broadcaster_parameters gravity_compensation_parameters inertial_sensor_broadcaster_parameters
  safety_controller_parameters orocos-kdl)
ament_target_dependencies(horus_control PUBLIC
  control_msgs controller_interface diagnostic_msgs hardware_interface horus_msgs human_msgs joint_limits
  pluginlib rclcpp realtime_tools)
target_link_libraries(horus_control PRIVATE kdl_parser::kdl_parser)
pluginlib_export_plugin_description_file(controller_interface horus_control_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_control fault_broadcaster_parameters gravity_compensation_parameters
  inertial_sensor_broadcaster_parameters safety_controller_parameters EXPORT export_horus_control
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_control HAS_LIBRARY_TARGET)
ament_export_dependencies(control_msgs controller_interface diagnostic_msgs generate_parameter_library
  hardware_interface horus_msgs human_msgs joint_limits kdl_parser orocos_kdl_vendor pluginlib rclcpp
  realtime_tools)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_device_command test_safety_state test_reference_interfaces test_joint_monitor)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} horus_control)
  endforeach()
  ament_add_gtest(test_fault_status test/test_fault_status.cpp)
  target_link_libraries(test_fault_status horus_control)
  ament_add_gtest(test_broadcasters test/test_broadcasters.cpp)
  target_link_libraries(test_broadcasters horus_control)
  ament_add_gtest(test_rate test/test_rate.cpp)
  target_link_libraries(test_rate horus_control)
  ament_add_gtest(test_subject_limit test/test_subject_limit.cpp)
  target_link_libraries(test_subject_limit horus_control)
  ament_add_gtest(test_state_interfaces test/test_state_interfaces.cpp)
  target_link_libraries(test_state_interfaces horus_control)
  ament_add_gtest(test_loop test/test_loop.cpp)
  target_link_libraries(test_loop horus_control)
  ament_add_gtest(test_extra_torque test/test_extra_torque.cpp)
  target_link_libraries(test_extra_torque horus_control)
  ament_add_gtest(test_gravity_model test/test_gravity_model.cpp)
  target_link_libraries(test_gravity_model horus_control)

  # Isolated: other tests that run at the same time do not see this robot.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(hw loopback mujoco)
    add_launch_test(test/test_safety_controller.py
      TARGET test_safety_controller_${hw}
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ARGS "hw:=${hw}"
      TIMEOUT 120)
  endforeach()
  # A command that is not a joint, on the arm: everything with zero after a stop, and the stops again with keep.
  foreach(stop zero keep)
    add_launch_test(test/test_channel_${stop}.py
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      TIMEOUT 120)
  endforeach()
  add_launch_test(test/test_torque.py
    TARGET test_torque_mujoco
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    ARGS "hw:=mujoco"
    TIMEOUT 120)
  add_launch_test(test/test_gravity.py
    TARGET test_gravity_mujoco
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    ARGS "hw:=mujoco"
    TIMEOUT 120)
endif()

ament_package()
