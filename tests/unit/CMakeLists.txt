file(GLOB PS2EMU_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
add_executable(ps2emu_tests ${PS2EMU_TEST_SOURCES})
target_include_directories(ps2emu_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ps2emu_tests PRIVATE ps2emu_core ps2emu_ui doctest)
ps2emu_strict(ps2emu_tests)

# Fast doctests (everything except the ELF-level runs).
add_test(NAME unit COMMAND ps2emu_tests --test-case-exclude=EE\ elf:*,IOP\ irx:*)
# ELF-level runs: own guest programs + ps2autotests (EE ELFs and IOP IRX
# modules), in-process Machine.
add_test(NAME elf COMMAND ps2emu_tests --test-case=EE\ elf:*,IOP\ irx:*)
set_tests_properties(elf PROPERTIES LABELS elf)
# The CLI end to end.
set(PS2EMU_MIPS_BIN ${CMAKE_SOURCE_DIR}/tests/mips/bin)
add_test(NAME elf_hello
         COMMAND ps2emu elf ${PS2EMU_MIPS_BIN}/ee_hello.elf --expect ${PS2EMU_MIPS_BIN}/ee_hello.expected --quiet)
set_tests_properties(elf_hello PROPERTIES LABELS cli)
