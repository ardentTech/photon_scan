cmake_minimum_required(VERSION 4.1 FATAL_ERROR)

add_executable(ctest_exe_utils test_utils.c)
target_link_libraries(ctest_exe_utils LINK_PUBLIC unity utils_lib)
add_test(NAME ctest_utils COMMAND ctest_exe_utils)
set_tests_properties(ctest_utils PROPERTIES PASS 0)