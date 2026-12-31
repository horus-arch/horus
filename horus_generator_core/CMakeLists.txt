cmake_minimum_required(VERSION 3.16)
project(horus_generator_core)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

find_package(rclcpp_lifecycle REQUIRED)

add_library(horus_generator_core SHARED src/curve.cpp src/joint_path.cpp)
target_include_directories(horus_generator_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
ament_target_dependencies(horus_generator_core PUBLIC rclcpp_lifecycle)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS horus_generator_core EXPORT export_horus_generator_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_horus_generator_core HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp_lifecycle)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_curve test_joint_path)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} horus_generator_core)
  endforeach()
endif()

ament_package()
