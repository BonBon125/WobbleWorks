cmake_minimum_required(VERSION 3.16)
project(PhysicsSandbox VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# --- SDL2: use the system package if present, otherwise fetch & build it ----
find_package(SDL2 QUIET)
if(SDL2_FOUND)
  message(STATUS "Using system SDL2 ${SDL2_VERSION}")
  if(TARGET SDL2::SDL2)
    set(SANDBOX_SDL_TARGET SDL2::SDL2)
  else()
    add_library(sandbox_sdl INTERFACE)
    target_include_directories(sandbox_sdl INTERFACE ${SDL2_INCLUDE_DIRS})
    target_link_libraries(sandbox_sdl INTERFACE ${SDL2_LIBRARIES})
    set(SANDBOX_SDL_TARGET sandbox_sdl)
  endif()
else()
  message(STATUS "System SDL2 not found -> downloading and building SDL2 (static)")
  include(FetchContent)
  set(SDL_SHARED OFF CACHE BOOL "" FORCE)
  set(SDL_STATIC ON  CACHE BOOL "" FORCE)
  set(SDL_TEST   OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(SDL2
    GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
    GIT_TAG        release-2.30.3
    GIT_SHALLOW    TRUE)
  FetchContent_MakeAvailable(SDL2)
  set(SANDBOX_SDL_TARGET SDL2::SDL2-static)
endif()

add_executable(sandbox
  src/main.cpp
  src/physics/Shape.cpp
  src/physics/Body.cpp
  src/physics/Collision.cpp
  src/physics/World.cpp
  src/render/Font.cpp
  src/render/Renderer.cpp
  src/render/Particles.cpp
  src/audio/Audio.cpp
  src/app/Toolbar.cpp
  src/app/Sandbox.cpp)

target_include_directories(sandbox PRIVATE src)
target_link_libraries(sandbox PRIVATE ${SANDBOX_SDL_TARGET})
target_compile_options(sandbox PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wno-unused-parameter>)
