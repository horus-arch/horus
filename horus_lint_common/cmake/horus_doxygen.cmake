# horus_doxygen(<dir> ...): add a test that fails when the C/C++ code in the folders lacks the
# Doxygen comments HORUS requires (see scripts/horus_doxygen).
function(horus_doxygen)
  find_program(horus_doxygen_DOXYGEN NAMES doxygen)
  if(NOT horus_doxygen_DOXYGEN)
    message(WARNING "doxygen not found (sudo apt install doxygen): skipping the horus_doxygen test")
    return()
  endif()
  set(result_file "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/horus_doxygen.xunit.xml")
  ament_add_test(
    horus_doxygen
    COMMAND "${horus_lint_common_DIR}/../scripts/horus_doxygen" --xunit-file "${result_file}" ${ARGN}
    OUTPUT_FILE "${CMAKE_BINARY_DIR}/horus_doxygen/horus_doxygen.txt"
    RESULT_FILE "${result_file}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )
  set_tests_properties(horus_doxygen PROPERTIES LABELS "horus_doxygen;linter")
endfunction()
