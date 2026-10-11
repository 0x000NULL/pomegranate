cmake_minimum_required(VERSION 3.25)
project(ps2emu VERSION 0.6.1 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Executables land at the build root (build/<preset>/ps2emu, ps2emu_tests).
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

option(PS2EMU_SDL "Build the optional SDL3 windowed frontend" OFF)
option(PS2EMU_CHD "Build CHD image support (vendored libchdr)" ON)

include(cmake/strict.cmake)

# The SDL3 window (`ps2emu play`, src/frontend/sdl; DECISIONS #107) is only
# built with PS2EMU_SDL=ON - the `win`, `gui` and `check` presets; the
# headless release build stays the gate. SDL3::SDL3 is SDL's shared library
# where there is one (Windows: SDL3.dll) and else its static one (the Linux
# images build SDL3 from source, static only).
if(PS2EMU_SDL)
  find_package(SDL3 3.4 REQUIRED CONFIG)
endif()

add_subdirectory(third_party)
add_subdirectory(src)

enable_testing()
add_subdirectory(tests/unit)
