cmake_minimum_required(VERSION 3.16)
project(horus_session)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

generate_parameter_library(recorder_node_parameters parameters/recorder_node_parameters.yaml)

add_library(session_recorder SHARED src/recorder_node.cpp)
target_include_directories(session_recorder PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(session_recorder PUBLIC recorder_node_parameters)
ament_target_dependencies(session_recorder PUBLIC
  rclcpp rclcpp_components rosbag2_cpp rosbag2_storage rosidl_typesupport_introspection_cpp
  std_msgs std_srvs)
horus_register_node(session_recorder
  PLUGIN "horus_session::RecorderNode"
  EXECUTABLE recorder)
install(TARGETS session_recorder recorder_node_parameters
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

generate_parameter_module(session_parameters parameters/session_parameters.yaml)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/session DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_topic_monitor test/test_topic_monitor.cpp)
  target_link_libraries(test_topic_monitor session_recorder)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_gtest(test_recorder_node test/test_recorder_node.cpp
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
  target_link_libraries(test_recorder_node session_recorder horus_common::horus_common)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_drivers test/test_drivers.py)
  ament_add_pytest_test(test_trial_recording test/test_trial_recording.py)
  ament_add_pytest_test(test_node_settings test/test_node_settings.py)
  ament_add_pytest_test(test_data_storage test/test_data_storage.py)

  # Isolated: other tests that run at the same time do not see these nodes.
  ament_add_pytest_test(test_session test/test_session.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 180)
endif()

ament_package()
