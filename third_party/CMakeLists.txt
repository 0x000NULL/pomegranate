# Vendored dependencies. Each is built with warnings off and exposed through
# SYSTEM include directories so -Werror in our own targets is unaffected.

# doctest (MIT) - single header
add_library(doctest INTERFACE)
target_include_directories(doctest SYSTEM INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/doctest)

# stb_image_write (public domain / MIT) - single header, one implementation TU
add_library(stb STATIC stb/stb_image_write_impl.c)
target_include_directories(stb SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/stb)
target_compile_options(stb PRIVATE -w)

# libchdr (BSD-3) with vendored lzma (PD), miniz (MIT), zstd (BSD), dr_flac (PD/MIT).
# Built as its shipped unity TU; upstream CMake files are not used (they need
# cmake_minimum_required < 3.5 which CMake 4 rejects). See UPSTREAM_COMMIT.
if(PS2EMU_CHD)
  add_library(chdr STATIC libchdr/unity.c libchdr/src/libchdr_codec_avhuff.c)
  target_include_directories(chdr SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/libchdr/include)
  target_compile_definitions(chdr PRIVATE
    WANT_RAW_DATA_SECTOR=1 WANT_SUBCODE=0 VERIFY_BLOCK_CRC=1 LOWRAM_TARGET=0
    Z7_ST ZSTD_DISABLE_ASM)
  target_compile_options(chdr PRIVATE -w)
endif()
