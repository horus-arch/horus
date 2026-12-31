cmake_minimum_required(VERSION 3.16)
project(horus_commander)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

ament_python_install_package(${PROJECT_NAME})
# In bin/, so that a terminal with the workspace finds `horus` by its name.
install(PROGRAMS scripts/horus DESTINATION bin)
install(PROGRAMS examples/two_speeds.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_marks test/test_marks.py)
  ament_add_pytest_test(test_outcome test/test_outcome.py)
  ament_add_pytest_test(test_recording test/test_recording.py)
  ament_add_pytest_test(test_reason test/test_reason.py)
  ament_add_pytest_test(test_switch test/test_switch.py)
  ament_add_pytest_test(test_work test/test_work.py)
endif()

ament_package()
