cmake_minimum_required(VERSION 3.16)
project(horus_generators)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(generate_parameter_library REQUIRED)
find_package(horus_generator_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

generate_parameter_library(guide_parameters parameters/guide_parameters.yaml)
generate_parameter_library(manual_parameters parameters/manual_parameters.yaml)
generate_parameter_library(pattern_parameters parameters/pattern_parameters.yaml)
generate_parameter_library(waypoints_parameters parameters/waypoints_parameters.yaml)

add_library(horus_generators SHARED
  src/command_settings.cpp src/cycle.cpp plugins/guide.cpp plugins/manual.cpp plugins/pattern.cpp plugins/waypoints.cpp)
target_include_directories(horus_generators PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(horus_generators PRIVATE
  guide_parameters manual_parameters pattern_parameters waypoints_parameters)
ament_target_dependencies(horus_generators PUBLIC horus_generator_core pluginlib rclcpp_lifecycle)
pluginlib_export_plugin_description_file(horus_generator_core horus_generators_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_generators
  guide_parameters manual_parameters pattern_parameters waypoints_parameters
  EXPORT export_horus_generators
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_generators HAS_LIBRARY_TARGET)
ament_export_dependencies(
  generate_parameter_library horus_generator_core pluginlib rclcpp_lifecycle)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cycle test/test_cycle.cpp)
  target_link_libraries(test_cycle horus_generators)
  ament_add_gtest(test_generators test/test_generators.cpp)
  target_link_libraries(test_generators horus_generators)
endif()

ament_package()
