include(GoogleTest)

# Unit, integration and closed-loop tests.
add_executable(hs_fsw_tests
  test_abort_height.cpp
  test_app.cpp
  test_closed_loop.cpp
  test_commands.cpp
  test_config.cpp
  test_control.cpp
  test_estimator.cpp
  test_executive.cpp
  test_fault_monitor.cpp
  test_fdir.cpp
  test_flight_mode_machine.cpp
  test_legs.cpp
  test_guidance_socp.cpp
  test_guidance_pdg.cpp
  test_guidance_plan_worker.cpp
  test_guidance_planner_rules.cpp
  test_guidance_tracking.cpp
  test_land_at.cpp
  test_pdg_search.cpp
  test_linalg.cpp
  test_msgs_golden.cpp
  test_msgs_wire.cpp
  test_nav_filter.cpp
  test_nav_management.cpp
  test_replica.cpp
  test_udp_transport.cpp)
target_include_directories(hs_fsw_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hs_fsw_tests PRIVATE hs_fsw_core hs_msgs GTest::gtest_main
                                           tomlplusplus::tomlplusplus)
target_compile_definitions(hs_fsw_tests PRIVATE HS_REPO_ROOT="${HS_REPO_ROOT}")
hs_set_warnings(hs_fsw_tests)
gtest_discover_tests(hs_fsw_tests DISCOVERY_TIMEOUT 30 NO_PRETTY_TYPES)

# Allocation-counting test: replaces the global operator new, so it is its own binary.
add_executable(hs_fsw_alloc_test test_no_alloc.cpp)
target_include_directories(hs_fsw_alloc_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hs_fsw_alloc_test PRIVATE hs_fsw_core hs_msgs GTest::gtest_main)
target_compile_definitions(hs_fsw_alloc_test PRIVATE HS_REPO_ROOT="${HS_REPO_ROOT}")
hs_set_warnings(hs_fsw_alloc_test)
gtest_discover_tests(hs_fsw_alloc_test DISCOVERY_TIMEOUT 30 NO_PRETTY_TYPES)

# The executable must start and exit cleanly.
add_test(NAME hs_fsw.help COMMAND hs_fsw --help)
add_test(NAME hs_fsw_nav_replay.help COMMAND hs_fsw_nav_replay --help)
add_test(NAME hs_fsw.dry_run
  COMMAND hs_fsw --vehicle ${HS_REPO_ROOT}/config/vehicle.toml
                 --config ${HS_REPO_ROOT}/fsw/config/fsw.toml
                 --sequence ${HS_REPO_ROOT}/config/sequences/hover_demo.toml --dry-run)

# Stand-in simulator for fsw-only end-to-end runs over real UDP (see fake_sim.cpp).
add_executable(hs_fsw_fake_sim fake_sim.cpp)
set_target_properties(hs_fsw_fake_sim PROPERTIES OUTPUT_NAME hs-fsw-fake-sim)
target_include_directories(hs_fsw_fake_sim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hs_fsw_fake_sim PRIVATE hs_fsw_core hs_msgs)
hs_set_warnings(hs_fsw_fake_sim)

# Sensor-fault injection between hs-sim and hs-fsw for SIL runs (see fault_relay.cpp and
# sil_faults.py).
add_executable(hs_fsw_fault_relay fault_relay.cpp)
set_target_properties(hs_fsw_fault_relay PROPERTIES OUTPUT_NAME hs-fsw-fault-relay)
target_link_libraries(hs_fsw_fault_relay PRIVATE hs_msgs)
hs_set_warnings(hs_fsw_fault_relay)

add_test(NAME hs_fsw.sil_smoke
  COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/sil_smoke.sh $<TARGET_FILE:hs_fsw>
          $<TARGET_FILE:hs_fsw_fake_sim> ${HS_REPO_ROOT} "" --noise)
set_tests_properties(hs_fsw.sil_smoke PROPERTIES TIMEOUT 120)
