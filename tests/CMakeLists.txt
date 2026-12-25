include(Catch)

add_executable(susp_tests
  test_cli.cpp
  test_loader.cpp
  test_mobility.cpp
  test_sweep.cpp)
target_link_libraries(susp_tests PRIVATE susp_cli susp_warnings Catch2::Catch2WithMain)
target_precompile_headers(susp_tests PRIVATE
  <Eigen/Dense> <yaml-cpp/yaml.h> <catch2/catch_approx.hpp> <catch2/catch_test_macros.hpp>
  <catch2/matchers/catch_matchers_string.hpp>)
target_compile_definitions(susp_tests PRIVATE SUSP_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data")
catch_discover_tests(susp_tests)
