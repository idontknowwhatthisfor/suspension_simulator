cmake_minimum_required(VERSION 3.28)
project(susp_sim VERSION 0.1.0 LANGUAGES C CXX)

option(SUSP_BUILD_VIEWER "Build the 3D viewer (raylib)" ON)
option(SUSP_BUILD_TESTS "Build the tests (Catch2)" ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

include(cmake/Dependencies.cmake)
include(cmake/EmbedTemplates.cmake)

add_library(susp_warnings INTERFACE)
if(MSVC)
  target_compile_options(susp_warnings INTERFACE /W4)
else()
  target_compile_options(susp_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow)
endif()

# ---- Core: file formats, geometry and physics. No graphics. ------------------
susp_embed_templates(${CMAKE_BINARY_DIR}/generated/embedded_templates.cpp)
add_library(susp_core STATIC
  src/core/assembly.cpp
  src/core/constraint.cpp
  src/core/diagnostics.cpp
  src/core/driver.cpp
  src/core/forces.cpp
  src/core/ground.cpp
  src/core/kinematics.cpp
  src/core/mesh_file.cpp
  src/core/mobility.cpp
  src/core/rocks.cpp
  src/core/scenario.cpp
  src/core/simulation.cpp
  src/core/step_equations.cpp
  src/core/suspension_loader.cpp
  src/core/sweep.cpp
  src/core/system.cpp
  src/core/telemetry.cpp
  src/core/templates.cpp
  src/core/terrain.cpp
  src/core/terrain_loader.cpp
  src/core/tire.cpp
  src/core/vehicle_loader.cpp
  src/core/yaml_reader.cpp
  ${CMAKE_BINARY_DIR}/generated/embedded_templates.cpp)
target_include_directories(susp_core PUBLIC src)
target_link_libraries(susp_core PUBLIC susp_eigen yaml-cpp::yaml-cpp PRIVATE susp_warnings)
target_include_directories(susp_core SYSTEM PRIVATE ${raylib_SOURCE_DIR}/src/external)  # stb_image.h
# These headers are slow to parse, and nearly every file needs them.
target_precompile_headers(susp_core PRIVATE
  <Eigen/Dense> <yaml-cpp/yaml.h> <map> <memory> <optional> <string> <vector>)

# ---- The susp_sim program ----------------------------------------------------
add_library(susp_cli STATIC
  src/cli/args.cpp
  src/cli/check_command.cpp
  src/cli/input.cpp
  src/cli/menu_command.cpp
  src/cli/run_command.cpp
  src/cli/sweep_command.cpp
  src/cli/table.cpp
  src/cli/template_command.cpp)
target_link_libraries(susp_cli PUBLIC susp_core PRIVATE susp_warnings)
target_precompile_headers(susp_cli REUSE_FROM susp_core)

# ---- Viewer (optional) -------------------------------------------------------
if(SUSP_BUILD_VIEWER)
  add_library(susp_viewer STATIC
    src/viewer/body_art.cpp
    src/viewer/menu_view.cpp
    src/viewer/render.cpp
    src/viewer/run_view.cpp
    src/viewer/suspension_art.cpp
    src/viewer/sweep_view.cpp
    src/viewer/terrain_art.cpp
    src/viewer/ui.cpp
    src/viewer/window.cpp)
  target_link_libraries(susp_viewer PUBLIC susp_core raylib PRIVATE susp_warnings)
  target_precompile_headers(susp_viewer REUSE_FROM susp_core)
  target_link_libraries(susp_cli PRIVATE susp_viewer)
  target_compile_definitions(susp_cli PRIVATE SUSP_HAS_VIEWER)
endif()

add_executable(susp_sim src/cli/main.cpp)
target_link_libraries(susp_sim PRIVATE susp_cli susp_warnings)

# ---- Tests -------------------------------------------------------------------
if(SUSP_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
