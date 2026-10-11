file(GLOB PS2EMU_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
add_executable(ps2emu_tests ${PS2EMU_TEST_SOURCES})
target_include_directories(ps2emu_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ps2emu_tests PRIVATE ps2emu_core ps2emu_ui doctest)
ps2emu_strict(ps2emu_tests)

# Fast doctests (everything except the ELF-level runs and Vulkan).
add_test(NAME unit COMMAND ps2emu_tests --test-case-exclude=EE\ elf:*,IOP\ irx:*,GPU\ *)
# M12 (DECISIONS #111): the GPU tests, on whatever Vulkan device there is -
# Mesa's lavapipe in the build container. LeakSanitizer is off for them: the
# Vulkan driver keeps allocations past exit that are not ours.
add_test(NAME vulkan COMMAND ps2emu_tests --test-case=GPU\ *)
set_tests_properties(vulkan PROPERTIES LABELS vulkan ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
# ELF-level runs: own guest programs + ps2autotests (EE ELFs and IOP IRX
# modules), in-process Machine.
add_test(NAME elf COMMAND ps2emu_tests --test-case=EE\ elf:*,IOP\ irx:*)
set_tests_properties(elf PROPERTIES LABELS elf)
# The CLI end to end.
set(PS2EMU_MIPS_BIN ${CMAKE_SOURCE_DIR}/tests/mips/bin)
add_test(NAME elf_hello
         COMMAND ps2emu elf ${PS2EMU_MIPS_BIN}/ee_hello.elf --expect ${PS2EMU_MIPS_BIN}/ee_hello.expected --quiet)
set_tests_properties(elf_hello PROPERTIES LABELS cli)
# Two slots on one card file would corrupt it: refused (H1).
add_test(NAME cli_same_card
         COMMAND ps2emu run --boot-elf ${PS2EMU_MIPS_BIN}/ee_hello.elf --quiet
                 --mc1 ${CMAKE_CURRENT_BINARY_DIR}/same.ps2 --mc2 ${CMAKE_CURRENT_BINARY_DIR}/./same.ps2)
set_tests_properties(cli_same_card PROPERTIES LABELS cli PASS_REGULAR_EXPRESSION "cards 1 and 2 are the same file")
# A gate run with a ROM missing has not checked that game: it fails (H1).
add_test(NAME cli_regress_missing_rom
         COMMAND ps2emu regress ${CMAKE_SOURCE_DIR}/tests/regress --only SLUS-20666 --roms-dir ${CMAKE_CURRENT_BINARY_DIR}/no-roms)
set_tests_properties(cli_regress_missing_rom PROPERTIES LABELS cli WILL_FAIL TRUE)
# M11: the SDL window end to end (check preset only, which builds it), with
# SDL's dummy video and audio drivers: tests/ui/smoke.txt walks the screens.
if(PS2EMU_SDL)
  # M12 G6: no Vulkan driver either (the loader finds none), so the window's
  # Renderer probe sees a computer without a graphics card: the tests stay on
  # the software GS, and lavapipe's driver-side leaks never reach LSan.
  set(PS2EMU_GUI_TEST_ENV "SDL_VIDEODRIVER=dummy;SDL_AUDIODRIVER=dummy;VK_DRIVER_FILES=/nonexistent.json;VK_ICD_FILENAMES=/nonexistent.json")
  add_test(NAME gui_smoke
           COMMAND ps2emu play --boot-elf ${PS2EMU_MIPS_BIN}/ee_hello.elf --mute --quiet
                   --games ${CMAKE_SOURCE_DIR}/tests/ui/games --ui-script ${CMAKE_SOURCE_DIR}/tests/ui/smoke.txt)
  set_tests_properties(gui_smoke PROPERTIES LABELS gui
                       ENVIRONMENT "${PS2EMU_GUI_TEST_ENV}")

  # --data DIR and play --slot N (DECISIONS #101). gui_data starts empty; a
  # quick save lands in it, then --slot loads it back before the first
  # frame, an empty slot and a slot holding junk both boot fresh.
  set(GUI_DATA ${CMAKE_CURRENT_BINARY_DIR}/gui_data)
  set(GUI_DATA2 ${CMAKE_CURRENT_BINARY_DIR}/gui_data2)
  set(GUI_PLAY ps2emu play --boot-elf ${PS2EMU_MIPS_BIN}/ee_hello.elf --mute --quiet
               --games ${CMAKE_SOURCE_DIR}/tests/ui/games --data ${GUI_DATA})
  set(GUI_WAIT --ui-script ${CMAKE_SOURCE_DIR}/tests/ui/wait.txt)
  add_test(NAME gui_data_clean COMMAND ${CMAKE_COMMAND} -E rm -rf ${GUI_DATA} ${GUI_DATA2})
  add_test(NAME gui_data_save COMMAND ${GUI_PLAY} --ui-script ${CMAKE_SOURCE_DIR}/tests/ui/data_save.txt)
  add_test(NAME gui_data_files COMMAND ${CMAKE_COMMAND} -E cat ${GUI_DATA}/states/ee_hello.s0.toml)
  add_test(NAME gui_slot_junk
           COMMAND ${CMAKE_COMMAND} -E copy ${PS2EMU_MIPS_BIN}/ee_hello.expected ${GUI_DATA}/states/ee_hello.s8.state)
  add_test(NAME gui_slot_load COMMAND ${GUI_PLAY} --slot 0 ${GUI_WAIT})
  add_test(NAME gui_slot_empty COMMAND ${GUI_PLAY} --slot 7 ${GUI_WAIT})
  add_test(NAME gui_slot_bad COMMAND ${GUI_PLAY} --slot 8 ${GUI_WAIT})
  add_test(NAME gui_slot_no_game COMMAND ps2emu gui --slot 3)
  add_test(NAME gui_slot_range COMMAND ${GUI_PLAY} --slot 10)
  add_test(NAME gui_data_library
           COMMAND ps2emu --data ${GUI_DATA2} --mute --games ${CMAKE_SOURCE_DIR}/tests/ui/games ${GUI_WAIT})
  add_test(NAME gui_data_library_files COMMAND ${CMAKE_COMMAND} -E cat ${GUI_DATA2}/cache/library.tsv)
  set_tests_properties(gui_data_clean PROPERTIES FIXTURES_SETUP gui_data_empty)
  set_tests_properties(gui_data_save PROPERTIES FIXTURES_SETUP gui_data_saved FIXTURES_REQUIRED gui_data_empty)
  set_tests_properties(gui_slot_junk PROPERTIES FIXTURES_SETUP gui_data_junk FIXTURES_REQUIRED gui_data_saved)
  set_tests_properties(gui_data_library PROPERTIES FIXTURES_SETUP gui_data_lib FIXTURES_REQUIRED gui_data_empty)
  set_tests_properties(gui_data_files gui_slot_load gui_slot_empty PROPERTIES FIXTURES_REQUIRED gui_data_saved)
  set_tests_properties(gui_slot_bad PROPERTIES FIXTURES_REQUIRED "gui_data_saved;gui_data_junk")
  set_tests_properties(gui_data_library_files PROPERTIES FIXTURES_REQUIRED gui_data_lib)
  set_tests_properties(gui_slot_load PROPERTIES PASS_REGULAR_EXPRESSION "toast: SLOT 0 LOADED")
  set_tests_properties(gui_slot_empty PROPERTIES PASS_REGULAR_EXPRESSION "slot 7: no state at .*; starting from boot")
  set_tests_properties(gui_slot_bad PROPERTIES PASS_REGULAR_EXPRESSION "slot 8: can't load .*; starting from boot")
  set_tests_properties(gui_slot_no_game gui_slot_range PROPERTIES PASS_REGULAR_EXPRESSION "usage: ps2emu")
  # play --gs gpu on a computer with no usable graphics card: the game still
  # starts, on the software GS, and says so (H1).
  add_test(NAME gui_gpu_fallback COMMAND ${GUI_PLAY} --gs gpu ${GUI_WAIT})
  set_tests_properties(gui_gpu_fallback PROPERTIES LABELS gui FIXTURES_REQUIRED gui_data_empty ENVIRONMENT "${PS2EMU_GUI_TEST_ENV}"
                       PASS_REGULAR_EXPRESSION "toast: GRAPHICS CARD UNAVAILABLE; DRAWING IN SOFTWARE"
                       FAIL_REGULAR_EXPRESSION "Sanitizer|runtime error")
  # A pass regex ignores the exit code: catch sanitizer reports by their text.
  set_tests_properties(gui_slot_load gui_slot_empty gui_slot_bad gui_slot_no_game gui_slot_range
                       PROPERTIES FAIL_REGULAR_EXPRESSION "Sanitizer|runtime error")
  # --fullscreen (this run only, never saved) and --exit-on-quit (DECISIONS #102).
  set(GUI_DATA3 ${CMAKE_CURRENT_BINARY_DIR}/gui_data3)
  set(GUI_LIB ps2emu --data ${GUI_DATA3} --mute --games ${CMAKE_SOURCE_DIR}/tests/ui/games)
  add_test(NAME gui_data3_clean COMMAND ${CMAKE_COMMAND} -E rm -rf ${GUI_DATA3})
  add_test(NAME gui_fullscreen
           COMMAND ${GUI_LIB} --fullscreen --ui-script ${CMAKE_SOURCE_DIR}/tests/ui/fullscreen.txt)
  add_test(NAME gui_windowed COMMAND ${GUI_LIB} --ui-script ${CMAKE_SOURCE_DIR}/tests/ui/windowed.txt)
  add_test(NAME gui_exit_on_quit
           COMMAND ps2emu play --boot-elf ${PS2EMU_MIPS_BIN}/ee_hello.elf --mute --quiet --data ${GUI_DATA3}
                   --exit-on-quit --ui-script ${CMAKE_SOURCE_DIR}/tests/ui/exit_on_quit.txt)
  set_tests_properties(gui_data3_clean PROPERTIES FIXTURES_SETUP gui_data3_empty)
  set_tests_properties(gui_fullscreen PROPERTIES FIXTURES_SETUP gui_data3_full FIXTURES_REQUIRED gui_data3_empty)
  set_tests_properties(gui_windowed PROPERTIES FIXTURES_REQUIRED gui_data3_full)
  set_tests_properties(gui_exit_on_quit PROPERTIES FIXTURES_REQUIRED gui_data3_full)
  set_tests_properties(gui_data3_clean gui_fullscreen gui_windowed gui_exit_on_quit
                       PROPERTIES LABELS gui ENVIRONMENT "${PS2EMU_GUI_TEST_ENV}")

  set_tests_properties(gui_data_clean gui_data_save gui_data_files gui_slot_junk gui_slot_load gui_slot_empty
                       gui_slot_bad gui_slot_no_game gui_slot_range gui_data_library gui_data_library_files
                       PROPERTIES LABELS gui ENVIRONMENT "${PS2EMU_GUI_TEST_ENV}")
endif()
