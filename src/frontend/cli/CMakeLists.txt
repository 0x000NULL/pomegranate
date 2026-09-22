add_executable(ps2emu main.cpp)
target_link_libraries(ps2emu PRIVATE ps2emu_core)
ps2emu_strict(ps2emu)
