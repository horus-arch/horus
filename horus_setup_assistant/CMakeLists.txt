cmake_minimum_required(VERSION 3.16)
project(horus_setup_assistant)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_new_device test/test_new_device.py)
endif()

ament_package()
