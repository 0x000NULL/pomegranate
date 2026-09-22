add_executable(ps2emu_tests
  main.cpp
  smoke_test.cpp
  log_test.cpp
)
target_link_libraries(ps2emu_tests PRIVATE ps2emu_core doctest)
ps2emu_strict(ps2emu_tests)
add_test(NAME unit COMMAND ps2emu_tests)
