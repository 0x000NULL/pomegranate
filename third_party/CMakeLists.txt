# Vendored dependencies. Each is built with warnings off and exposed through
# SYSTEM include directories so -Werror in our own targets is unaffected.

# doctest (MIT) - single header
add_library(doctest INTERFACE)
target_include_directories(doctest SYSTEM INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/doctest)

# stb (public domain / MIT) - single headers, one implementation TU each:
# image_write (PNG out), truetype and image (PNG in) for the GUI (DECISIONS
# #94). No FMA contraction, so the GUI's goldens do not depend on the host.
add_library(stb STATIC stb/stb_image_write_impl.c stb/stb_truetype_impl.c stb/stb_image_impl.c)
target_include_directories(stb SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/stb)
target_compile_options(stb PRIVATE -w -ffp-contract=off)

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

# Vulkan-Headers (Apache-2.0 OR MIT) - the C headers only (M12, DECISIONS
# #111). Nothing links Vulkan: src/gpu/vk.cpp opens the loader at run time
# (VK_NO_PROTOTYPES). See Vulkan-Headers/UPSTREAM_COMMIT.
add_library(vulkan_headers INTERFACE)
target_include_directories(vulkan_headers SYSTEM INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/Vulkan-Headers/include)
