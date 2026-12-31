cmake_minimum_required(VERSION 3.16)
project(horus_bringup)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

install(DIRECTORY launch setups trees DESTINATION share/${PROJECT_NAME})
# The launcher offers the setups of every package that says it has some: here the demos.
ament_index_register_resource(horus_setups)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
