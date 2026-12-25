# Third-party libraries, pinned by checksum so every build uses the same code.
include(FetchContent)

# Eigen: linear algebra. Header-only, so skip its own CMake project.
FetchContent_Declare(eigen
  URL https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz
  URL_HASH SHA256=e9c326dc8c05cd1e044c71f30f1b2e34a6161a3b6ecf445d56b53ff1669e3dec
  SOURCE_SUBDIR headers-only-no-cmake)

# yaml-cpp: reads the template files.
set(YAML_CPP_BUILD_CONTRIB OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(yaml-cpp
  URL https://github.com/jbeder/yaml-cpp/archive/refs/tags/yaml-cpp-0.9.0.tar.gz
  URL_HASH SHA256=25cb043240f828a8c51beb830569634bc7ac603978e0f69d6b63558dadefd49a
  SYSTEM EXCLUDE_FROM_ALL)

# raylib: the 3D viewer. The core library also uses the PNG reader bundled with
# it, so a build without the viewer still downloads raylib but does not compile it.
set(SUSP_RAYLIB_ARGS "")
if(SUSP_BUILD_VIEWER)
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(CUSTOMIZE_BUILD ON CACHE BOOL "" FORCE)
  set(USE_AUDIO OFF CACHE BOOL "" FORCE)
  set(SUPPORT_MODULE_RAUDIO OFF CACHE BOOL "" FORCE)
else()
  set(SUSP_RAYLIB_ARGS SOURCE_SUBDIR headers-only-no-cmake)
endif()
FetchContent_Declare(raylib
  URL https://github.com/raysan5/raylib/archive/refs/tags/6.2.tar.gz
  URL_HASH SHA256=df7a13129b1bec9e73a6962efff170beba310ee6eab8f94cd000b7316b4db5ee
  ${SUSP_RAYLIB_ARGS}
  SYSTEM EXCLUDE_FROM_ALL)

FetchContent_MakeAvailable(eigen yaml-cpp raylib)

add_library(susp_eigen INTERFACE)
target_include_directories(susp_eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})

if(SUSP_BUILD_TESTS)
  FetchContent_Declare(catch2
    URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.16.1.tar.gz
    URL_HASH SHA256=d16bd1b8b2364918bd472cb216394acb93bde6784890df0d91bccfb3f28d777d
    SYSTEM EXCLUDE_FROM_ALL)
  FetchContent_MakeAvailable(catch2)
  list(APPEND CMAKE_MODULE_PATH ${catch2_SOURCE_DIR}/extras)
endif()
