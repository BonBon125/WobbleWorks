cmake_minimum_required(VERSION 3.20)
project(WobbleWorks VERSION 1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(WOBBLE_BUILD_TESTS "Build headless physics tests" ON)

if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

# ---------------- raylib: graphics + audio + input ----------------
find_package(raylib 5.0 QUIET)
if(NOT raylib_FOUND)
  include(FetchContent)
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.25)
    set(WOBBLE_RAYLIB_TAG 5.5)
  else()
    set(WOBBLE_RAYLIB_TAG 5.0)   # raylib 5.5 needs CMake >= 3.25
  endif()
  message(STATUS "raylib not found on system -> fetching raylib ${WOBBLE_RAYLIB_TAG}")
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_X11 ON CACHE BOOL "" FORCE)
  FetchContent_Declare(raylib
    URL https://github.com/raysan5/raylib/archive/refs/tags/${WOBBLE_RAYLIB_TAG}.tar.gz)
  FetchContent_MakeAvailable(raylib)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(WOBBLE_WARNINGS -Wall -Wextra)
endif()

# ---------------- physics engine (pure C++, no deps) ----------------
add_library(wobble_physics STATIC
  src/physics/Shape.cpp
  src/physics/Body.cpp
  src/physics/Collision.cpp
  src/physics/Arbiter.cpp
  src/physics/Joints.cpp
  src/physics/World.cpp)
target_include_directories(wobble_physics PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_options(wobble_physics PRIVATE ${WOBBLE_WARNINGS})

# ---------------- the game ----------------
add_executable(wobbleworks
  src/main.cpp
  src/game/Audio.cpp
  src/game/Effects.cpp
  src/game/Renderer.cpp
  src/game/Blueprint.cpp
  src/game/Sandbox.cpp)
target_link_libraries(wobbleworks PRIVATE wobble_physics raylib)
target_compile_options(wobbleworks PRIVATE ${WOBBLE_WARNINGS})
if(UNIX AND NOT APPLE)
  target_link_libraries(wobbleworks PRIVATE m)
endif()

# ---------------- tests ----------------
if(WOBBLE_BUILD_TESTS)
  enable_testing()
  add_executable(physics_tests tests/physics_tests.cpp)
  target_link_libraries(physics_tests PRIVATE wobble_physics)
  add_test(NAME physics_tests COMMAND physics_tests)
endif()
