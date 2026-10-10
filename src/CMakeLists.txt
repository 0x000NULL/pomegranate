add_library(ps2emu_core STATIC)
target_include_directories(ps2emu_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
ps2emu_strict(ps2emu_core)
if(PS2EMU_CHD)
  target_link_libraries(ps2emu_core PUBLIC chdr)
  target_compile_definitions(ps2emu_core PUBLIC PS2EMU_HAVE_CHD=1)
endif()
target_link_libraries(ps2emu_core PUBLIC stb vulkan_headers ${CMAKE_DL_LIBS})

# M12 (DECISIONS #111): the GPU GS's compute shaders, GLSL -> SPIR-V at build
# time with glslangValidator (in both build images), each as a header
# <build>/shaders/<name>.spv.h holding `<name>_spv[]`, included by the code
# that creates the kernel.
find_program(GLSLANG_VALIDATOR glslangValidator REQUIRED)
file(GLOB PS2EMU_SHADERS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/gpu/shaders/*.comp)
file(GLOB PS2EMU_SHADER_INCLUDES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/gpu/shaders/*.glsl
     ${CMAKE_CURRENT_SOURCE_DIR}/gpu/shaders/*.h)
set(PS2EMU_SHADER_HEADERS)
foreach(src ${PS2EMU_SHADERS})
  get_filename_component(name ${src} NAME_WE)
  set(out ${CMAKE_BINARY_DIR}/shaders/${name}.spv.h)
  add_custom_command(OUTPUT ${out}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/shaders
    COMMAND ${GLSLANG_VALIDATOR} -V --target-env vulkan1.2 --quiet -I${CMAKE_CURRENT_SOURCE_DIR}/gpu/shaders
            --vn ${name}_spv -o ${out} ${src}
    DEPENDS ${src} ${PS2EMU_SHADER_INCLUDES}
    COMMENT "glslang ${name}.comp"
    VERBATIM)
  list(APPEND PS2EMU_SHADER_HEADERS ${out})
endforeach()
add_custom_target(ps2emu_shaders DEPENDS ${PS2EMU_SHADER_HEADERS})
add_dependencies(ps2emu_core ps2emu_shaders)
target_include_directories(ps2emu_core PUBLIC ${CMAKE_BINARY_DIR})

# Everything under src/ except frontend/ is the core library. Globbed with
# CONFIGURE_DEPENDS so parallel work on disjoint files never fights over a
# source list; a new file only needs to exist to be built.
file(GLOB_RECURSE PS2EMU_CORE_SOURCES CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/common/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/ee/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vu/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/gs/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/gpu/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/ipu/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/iop/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/sif/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/disc/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/machine/*.cpp
)
target_sources(ps2emu_core PRIVATE ${PS2EMU_CORE_SOURCES})
# GCC at -O3 without LTO (the `gui` preset) inlines EeDmac::src_step into a
# caller whose channel it cannot bound and reports eng_[10] (DECISIONS #141).
# Every channel index is < kChannels; a warning flag changes no code.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/ee/ee_dmac.cpp PROPERTIES COMPILE_OPTIONS -Wno-array-bounds)
endif()

add_subdirectory(ui)
add_subdirectory(frontend/cli)
