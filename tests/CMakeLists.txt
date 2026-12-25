include(Catch)

add_executable(susp_tests
  test_cli.cpp
  test_dynamics.cpp
  test_loader.cpp
  test_mobility.cpp
  test_rolling.cpp
  test_sweep.cpp
  test_terrain.cpp
  test_vehicle.cpp)
target_link_libraries(susp_tests PRIVATE susp_cli susp_warnings Catch2::Catch2WithMain)
target_precompile_headers(susp_tests PRIVATE
  <Eigen/Dense> <yaml-cpp/yaml.h> <catch2/catch_approx.hpp> <catch2/catch_test_macros.hpp>
  <catch2/matchers/catch_matchers_string.hpp>)
target_compile_definitions(susp_tests PRIVATE SUSP_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data")
catch_discover_tests(susp_tests PROPERTIES TIMEOUT 120)

# Repeats the road tests of a real truck and compares them with its recordings.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME real_truck
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/validation/fed_alpha/compare.py
            --check --sim $<TARGET_FILE:susp_sim>)
  set_tests_properties(real_truck PROPERTIES PROCESSORS 4 TIMEOUT 600)
endif()

# Drives the viewer in a hidden window. Skipped on machines without a display.
if(SUSP_BUILD_VIEWER)
  add_executable(susp_viewer_tests test_viewer.cpp)
  target_link_libraries(susp_viewer_tests PRIVATE susp_viewer susp_warnings Catch2::Catch2WithMain)
  target_precompile_headers(susp_viewer_tests REUSE_FROM susp_tests)
  target_compile_definitions(susp_viewer_tests PRIVATE SUSP_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data")
  # One at a time: starting several windowed programs at once can stall macOS.
  catch_discover_tests(susp_viewer_tests PROPERTIES RESOURCE_LOCK display TIMEOUT 60)
endif()
