cmake_minimum_required(VERSION 3.25)

project(hoverslam_fsw
  VERSION 0.1.0
  DESCRIPTION "hoverslam flight software"
  LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

option(HS_BUILD_TESTS "Build the GoogleTest suite" ON)
option(HS_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer (with float-cast-overflow)" OFF)
option(HS_WERROR "Treat compiler warnings as errors" ON)
option(HS_TSAN "Build with ThreadSanitizer (the planner thread's handoff)" OFF)

include(cmake/Warnings.cmake)
include(cmake/Dependencies.cmake)

# No fused multiply-add contraction: the navigation filter must agree with the Rust and
# Python implementations to about 1e-9 (docs/nav.md section 8), which needs every product
# and sum rounded separately.
add_compile_options(-ffp-contract=off)

# float-cast-overflow: a float-to-integer conversion out of range is undefined, and GCC's
# `undefined` group does not include the check (Clang's does).
if(HS_SANITIZE)
  add_compile_options(-fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all
                      -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined,float-cast-overflow)
endif()
if(HS_TSAN)
  if(HS_SANITIZE)
    message(FATAL_ERROR "HS_TSAN and HS_SANITIZE cannot be combined")
  endif()
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
  add_link_options(-fsanitize=thread)
endif()

# Repository root, used to locate config/ and interface/ at build and test time.
get_filename_component(HS_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

# --- Generated message codecs (header-only, from tools/msggen) ---------------
add_library(hs_msgs INTERFACE)
add_library(hoverslam::msgs ALIAS hs_msgs)
target_include_directories(hs_msgs INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(hs_msgs INTERFACE cxx_std_20)

# --- Flight software core ------------------------------------------------------
add_library(hs_fsw_core STATIC
  src/app.cpp
  src/command_handler.cpp
  src/command_sequence.cpp
  src/config.cpp
  src/controllers.cpp
  src/cycle_stats.cpp
  src/estimator.cpp
  src/executive.cpp
  src/event_queue.cpp
  src/fault_monitor.cpp
  src/flight_computer.cpp
  src/flight_mode_machine.cpp
  src/abort_height.cpp
  src/guidance.cpp
  src/guidance/divert.cpp
  src/guidance/land_at.cpp
  src/guidance/pdg.cpp
  src/guidance/pdg_planner.cpp
  src/guidance/plan_worker.cpp
  src/guidance/tracker.cpp
  src/legs.cpp
  src/nav_estimator.cpp
  src/nav/management.cpp
  src/nav/nav_filter.cpp
  src/nav/replay_files.cpp
  src/nav/replay_tool.cpp
  src/replica.cpp
  src/udp_transport.cpp)
add_library(hoverslam::fsw_core ALIAS hs_fsw_core)
target_include_directories(hs_fsw_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
find_package(Threads REQUIRED)
target_link_libraries(hs_fsw_core
  PUBLIC hs_msgs Threads::Threads
  PRIVATE tomlplusplus::tomlplusplus)
hs_set_warnings(hs_fsw_core)

# --- Executable ----------------------------------------------------------------
add_executable(hs_fsw src/main.cpp)
set_target_properties(hs_fsw PROPERTIES OUTPUT_NAME hs-fsw)
target_link_libraries(hs_fsw PRIVATE hs_fsw_core)
hs_set_warnings(hs_fsw)

# Navigation replay tool (docs/nav.md section 10.3): the flight filter on a sensor log.
add_executable(hs_fsw_nav_replay src/nav/replay_main.cpp)
set_target_properties(hs_fsw_nav_replay PROPERTIES OUTPUT_NAME hs-fsw-nav-replay)
target_link_libraries(hs_fsw_nav_replay PRIVATE hs_fsw_core)
hs_set_warnings(hs_fsw_nav_replay)

# --- Tests ---------------------------------------------------------------------
if(HS_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
