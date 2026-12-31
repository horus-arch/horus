cmake_minimum_required(VERSION 3.16)
project(horus_web)

find_package(ament_cmake REQUIRED)
find_package(horus_common REQUIRED)
horus_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/page_server DESTINATION lib/${PROJECT_NAME})

# The page is built with npm. Without npm the rest of HORUS still builds, and there is no page.
find_program(NPM npm)
set(work "${CMAKE_CURRENT_BINARY_DIR}/web")
set(out "${CMAKE_CURRENT_BINARY_DIR}/page")
if(NPM)
  file(GLOB_RECURSE sources CONFIGURE_DEPENDS web/src/* web/test/*)
  add_custom_command(
    OUTPUT "${out}/www/index.html" "${out}/page_check.cjs"
    COMMAND "${CMAKE_COMMAND}"
      "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/web" "-DWORK=${work}" "-DOUT=${out}" "-DNPM=${NPM}"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/build_page.cmake"
    DEPENDS ${sources} web/index.html web/package.json web/package-lock.json web/tsconfig.json
      web/vite.config.ts cmake/build_page.cmake
    COMMENT "Building the page of the operator with npm"
    VERBATIM)
  add_custom_target(page ALL DEPENDS "${out}/www/index.html" "${out}/page_check.cjs")
  install(DIRECTORY "${out}/www" DESTINATION share/${PROJECT_NAME})
  install(FILES "${out}/page_check.cjs" DESTINATION share/${PROJECT_NAME}/check)
else()
  message(WARNING "npm not found (sudo apt install npm): the page of the operator is not built")
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The libraries of the page, when they are installed in the source folder, are not ours to check.
  file(GLOB_RECURSE AMENT_LINT_AUTO_FILE_EXCLUDE web/node_modules/*)
  ament_lint_auto_find_test_dependencies()

  if(NPM)
    find_package(ament_cmake_test REQUIRED)
    set(result "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/page_unit.xunit.xml")
    ament_add_test(page_unit
      COMMAND "${NPM}" test -- --reporter=default --reporter=junit "--outputFile.junit=${result}"
      RESULT_FILE "${result}"
      WORKING_DIRECTORY "${work}"
      TIMEOUT 120)
  endif()
endif()

ament_package()
