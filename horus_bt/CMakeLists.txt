cmake_minimum_required(VERSION 3.16)
project(horus_bt)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(behaviortree_cpp REQUIRED)
find_package(control_msgs REQUIRED)
find_package(horus_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

add_library(horus_bt SHARED
  src/calibration_client.cpp src/device_client.cpp src/tree_runner.cpp src/trigger_client.cpp)
target_include_directories(horus_bt PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
ament_target_dependencies(horus_bt PUBLIC
  behaviortree_cpp control_msgs horus_msgs rclcpp rclcpp_action sensor_msgs std_srvs)
target_link_libraries(horus_bt PRIVATE horus_common::horus_common tinyxml2::tinyxml2)

# The leaves of HORUS are a plugin, loaded like the ones of a study.
add_library(horus_bt_leaves SHARED
  plugins/action/calibrate.cpp plugins/action/execute_behavior.cpp plugins/action/send_trigger.cpp
  plugins/condition/at_pose.cpp plugins/leaf_settings.cpp plugins/register_leaves.cpp)
target_include_directories(horus_bt_leaves PRIVATE plugins)
target_compile_definitions(horus_bt_leaves PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(horus_bt_leaves PRIVATE horus_bt)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})
install(TARGETS horus_bt horus_bt_leaves EXPORT export_horus_bt
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_bt HAS_LIBRARY_TARGET)
ament_export_dependencies(
  behaviortree_cpp control_msgs horus_msgs rclcpp rclcpp_action sensor_msgs std_srvs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Isolated: it plays the generator server of a device, which a HORUS that runs on this computer has too.
  find_package(ament_cmake_ros REQUIRED)
  find_package(horus_common REQUIRED)
  ament_add_ros_isolated_gtest(test_tree_runner test/test_tree_runner.cpp
    APPEND_LIBRARY_DIRS "${CMAKE_CURRENT_BINARY_DIR}")
  target_link_libraries(test_tree_runner horus_bt)
  ament_target_dependencies(test_tree_runner horus_common)
endif()

ament_package()
