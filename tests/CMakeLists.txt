find_package(GTest REQUIRED)

function(omni_add_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE omni_core GTest::gtest GTest::gtest_main)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

omni_add_test(test_log)
