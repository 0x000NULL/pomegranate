# Cross toolchain for the Windows ps2emu.exe (docker/win.Dockerfile). The
# posix thread model matches the Linux libstdc++ build; libgcc and libstdc++
# are linked statically, so the only runtime DLLs next to the exe are
# SDL3.dll and libwinpthread-1.dll (copied by `make win`).
set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_PROCESSOR x86_64)

set(PS2EMU_MINGW_TRIPLE x86_64-w64-mingw32)
set(CMAKE_C_COMPILER ${PS2EMU_MINGW_TRIPLE}-gcc-posix)
set(CMAKE_CXX_COMPILER ${PS2EMU_MINGW_TRIPLE}-g++-posix)
set(CMAKE_RC_COMPILER ${PS2EMU_MINGW_TRIPLE}-windres)

# SDL3's mingw development release is unpacked to /opt/sdl3 in the image.
set(CMAKE_FIND_ROOT_PATH /usr/${PS2EMU_MINGW_TRIPLE} /opt/sdl3)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# C99/C++ printf formats (%zu, %llu, PRIu64) instead of msvcrt's, so the
# -Wformat checks and the output match the Linux build.
set(CMAKE_C_FLAGS_INIT "-D__USE_MINGW_ANSI_STDIO=1")
set(CMAKE_CXX_FLAGS_INIT "-D__USE_MINGW_ANSI_STDIO=1")
set(CMAKE_EXE_LINKER_FLAGS_INIT "-static-libgcc -static-libstdc++")
