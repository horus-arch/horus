cmake_minimum_required(VERSION 3.16)
project(horus_supervisor)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_bt REQUIRED)
find_package(horus_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)

generate_parameter_library(supervisor_node_parameters parameters/supervisor_node_parameters.yaml)

add_library(horus_supervisor SHARED
  src/calibration_monitor.cpp src/device_link.cpp src/device_switch.cpp src/devices.cpp
  src/mode_machine.cpp src/source_monitor.cpp src/supervisor_node.cpp)
target_include_directories(horus_supervisor PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_supervisor PUBLIC supervisor_node_parameters)
ament_target_dependencies(horus_supervisor PUBLIC
  diagnostic_msgs horus_bt horus_msgs rclcpp rclcpp_components std_msgs)
horus_register_node(horus_supervisor
  PLUGIN "horus_supervisor::SupervisorNode"
  EXECUTABLE supervisor)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_supervisor supervisor_node_parameters EXPORT export_horus_supervisor
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_supervisor HAS_LIBRARY_TARGET)
ament_export_dependencies(
  diagnostic_msgs generate_parameter_library horus_bt horus_msgs rclcpp rclcpp_components std_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_calibration_monitor test_device_switch test_mode_machine test_source_monitor)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} horus_supervisor)
    ament_target_dependencies(${name} horus_common)
  endforeach()
  # Isolated: they start a supervisor, which must not see a HORUS that
  # runs on this computer.
  find_package(ament_cmake_ros REQUIRED)
  foreach(name
      test_devices test_actuators test_protocols test_start test_supervisor_end test_switch_device)
    ament_add_ros_isolated_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} horus_supervisor)
    ament_target_dependencies(${name} horus_common)
  endforeach()
endif()

ament_package()
