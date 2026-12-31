# Common build defaults for HORUS packages. Call horus_package() near the top of a package
# CMakeLists (after project()) to get C++17, the standard warnings, a Release default, the
# compile database clang-tidy needs, and HORUS_RMW and HORUS_DISCOVERY_RANGE (the middleware that
# every test of the package runs with). It also installs which commit the package is built from.
set(_HORUS_CMAKE ${CMAKE_CURRENT_LIST_DIR})

macro(horus_package)
  # The middleware of HORUS, one place to change it. With the default of ROS 2 Jazzy (Fast DDS) a
  # program that joins the network can delay the messages of the others by more than 0.1 s, which
  # stops a device that moves. Cyclone DDS did not show that.
  set(HORUS_RMW rmw_cyclonedds_cpp)
  # The messages stay inside the computer. Sent through a network card, as ROS 2 does by default,
  # Cyclone DDS lost them when the computer was busy.
  set(HORUS_DISCOVERY_RANGE LOCALHOST)
  # At the end of the package's CMakeLists, when its tests exist.
  cmake_language(DEFER CALL _horus_test_environment)
  # Default to Release if the user picked nothing.
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  endif()
  if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
  endif()
  # Emit compile_commands.json so editors (clangd) and clang-tidy have a compilation database.
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wnull-dereference)
  endif()
  _horus_version()
endmacro()

# Registers a node of the library `target` as a component, and makes its executable, which runs it with
# the executor of HORUS (horus_common/executor.hpp):
#   horus_register_node(my_component PLUGIN "my_pkg::MyNode" EXECUTABLE my_node)
macro(horus_register_node target)
  cmake_parse_arguments(_HORUS_NODE "" "PLUGIN;EXECUTABLE" "" ${ARGN})
  find_package(rclcpp_components REQUIRED)
  rclcpp_components_register_node(${target}
    PLUGIN ${_HORUS_NODE_PLUGIN}
    EXECUTABLE ${_HORUS_NODE_EXECUTABLE}
    EXECUTOR horus_common::Executor)
  # The program that rclcpp_components writes knows only the executors of rclcpp.
  target_link_libraries(${_HORUS_NODE_EXECUTABLE} horus_common::horus_common)
  target_compile_options(${_HORUS_NODE_EXECUTABLE} PRIVATE "SHELL:-include horus_common/executor.hpp")
endmacro()

# Installs the version and the commit of the calling package as the resource `horus_version` of the
# ament index, where a setup reads it for its trials. At every build: a new commit does not configure
# a package again.
function(_horus_version)
  set(file ${CMAKE_CURRENT_BINARY_DIR}/horus_version/${PROJECT_NAME})
  add_custom_target(${PROJECT_NAME}_horus_version ALL
    COMMAND ${CMAKE_COMMAND} -DSOURCE=${CMAKE_CURRENT_SOURCE_DIR} -DFILE=${file}
      -P ${_HORUS_CMAKE}/horus_version.cmake
    VERBATIM)
  install(FILES ${file} DESTINATION share/ament_index/resource_index/horus_version)
endfunction()

# Makes every test of the calling package run with the middleware of HORUS.
function(_horus_test_environment)
  get_property(tests DIRECTORY PROPERTY TESTS)
  foreach(test IN LISTS tests)
    set_property(TEST ${test} APPEND PROPERTY ENVIRONMENT
      "RMW_IMPLEMENTATION=${HORUS_RMW}" "ROS_AUTOMATIC_DISCOVERY_RANGE=${HORUS_DISCOVERY_RANGE}")
  endforeach()
endfunction()
