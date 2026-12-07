include(GoogleTest)

add_executable(hs_fsw_tests
  test_app.cpp
  test_msgs_golden.cpp
  test_msgs_wire.cpp)
target_include_directories(hs_fsw_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hs_fsw_tests PRIVATE hs_fsw_core hs_msgs GTest::gtest_main)
target_compile_definitions(hs_fsw_tests PRIVATE HS_REPO_ROOT="${HS_REPO_ROOT}")
hs_set_warnings(hs_fsw_tests)

gtest_discover_tests(hs_fsw_tests DISCOVERY_TIMEOUT 30 NO_PRETTY_TYPES)

# The executable must start and exit cleanly.
add_test(NAME hs_fsw.help COMMAND hs_fsw --help)
add_test(NAME hs_fsw.vehicle_config
  COMMAND hs_fsw --vehicle ${HS_REPO_ROOT}/config/vehicle.toml --dry-run)
