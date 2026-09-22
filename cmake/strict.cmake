# Per-target warning/codegen policy. Never set global flags: third_party code
# is compiled with -w and must not see -Werror.
#
# Floating point: the core wraps every guest float op in ps2float, which
# depends on the host NOT fusing (FMA), NOT reassociating, and NOT assuming a
# fixed rounding mode. Baseline x86-64 SSE2 only, no -march=native.
function(ps2emu_strict tgt)
  target_compile_options(${tgt} PRIVATE
    -Wall -Wextra -Werror -Wshadow -Wundef -Wcast-align
    -Wno-unused-function
    -ffp-contract=off -frounding-math -fno-fast-math
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
    $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
  )
  target_compile_definitions(${tgt} PRIVATE $<$<CONFIG:Debug>:PS2EMU_CHECK=1>)
endfunction()
