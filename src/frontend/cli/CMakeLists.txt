file(GLOB_RECURSE PS2EMU_CLI_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
add_executable(ps2emu ${PS2EMU_CLI_SOURCES})
target_include_directories(ps2emu PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ps2emu PRIVATE ps2emu_core ps2emu_ui)
ps2emu_strict(ps2emu)
# `ps2emu --version` (the release tag is v${PROJECT_VERSION}, DECISIONS #99).
target_compile_definitions(ps2emu PRIVATE PS2EMU_VERSION="${PROJECT_VERSION}")

# `ps2emu play` (SDL2 window) - PS2EMU_SDL=ON only (the `win` preset).
if(PS2EMU_SDL)
  file(GLOB_RECURSE PS2EMU_SDL_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/../sdl/*.cpp)
  target_sources(ps2emu PRIVATE ${PS2EMU_SDL_SOURCES})
  # SDL2::SDL2 only (no SDL2main, SDL_MAIN_HANDLED): main.cpp stays the
  # entry point and the exe a console program, so every CLI command keeps
  # its stdout/stderr.
  target_compile_definitions(ps2emu PRIVATE PS2EMU_HAVE_SDL=1 SDL_MAIN_HANDLED)
  target_link_libraries(ps2emu PRIVATE SDL2::SDL2)
endif()
