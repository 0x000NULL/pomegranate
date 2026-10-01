# The GUI library (DECISIONS #94): SDL-free, linked into the exe and the
# unit tests so every screen renders headlessly in `make check`.
file(GLOB_RECURSE PS2EMU_UI_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)

# Fonts and drawings embedded as byte arrays (cmake/embed.cmake).
file(GLOB PS2EMU_UI_ASSETS CONFIGURE_DEPENDS
  ${CMAKE_SOURCE_DIR}/assets/fonts/*.ttf
  ${CMAKE_SOURCE_DIR}/docs/gui/drawings/*.svg)
list(SORT PS2EMU_UI_ASSETS)
string(REPLACE ";" "|" PS2EMU_UI_ASSET_ARG "${PS2EMU_UI_ASSETS}")
set(PS2EMU_UI_GEN ${CMAKE_CURRENT_BINARY_DIR}/ui_assets.cpp)
add_custom_command(
  OUTPUT ${PS2EMU_UI_GEN}
  COMMAND ${CMAKE_COMMAND} -DOUT=${PS2EMU_UI_GEN} "-DFILES=${PS2EMU_UI_ASSET_ARG}"
          -P ${CMAKE_SOURCE_DIR}/cmake/embed.cmake
  DEPENDS ${PS2EMU_UI_ASSETS} ${CMAKE_SOURCE_DIR}/cmake/embed.cmake
  COMMENT "Embedding GUI fonts and drawings"
  VERBATIM)

add_library(ps2emu_ui STATIC ${PS2EMU_UI_SOURCES} ${PS2EMU_UI_GEN})
target_include_directories(ps2emu_ui PUBLIC ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(ps2emu_ui PUBLIC ps2emu_core stb)
ps2emu_strict(ps2emu_ui)
