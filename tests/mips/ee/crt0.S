# Minimal freestanding EE startup: no kernel calls at all. The emulator's
# `ps2emu elf` runner loads PT_LOAD segments and jumps to _start with the
# HLE kernel present but unused by these tests (M1 needs only the CPU core).
#
#   - zero .bss with SQ (16 bytes per store)
#   - $gp = _gp, $sp = top of a static 16 KB stack in .bss
#   - call main(); write its return value to the debug exit port 0x1000FFF0
#   - spin forever (the emulator stops on the exit-port write)

    .set noat
    .set noreorder
    .text
    .align 2
    .globl _start
    .ent _start
_start:
    la      $2, _fbss
    la      $3, _end
1:  sltu    $1, $2, $3
    beq     $1, $0, 2f
    nop
    sq      $0, 0($2)
    j       1b
    addiu   $2, $2, 16
2:
    la      $gp, _gp
    la      $sp, _stack_top
    jal     main
    nop
    lui     $3, 0x1000
    ori     $3, $3, 0xFFF0
    sw      $2, 0($3)
3:  j       3b
    nop
    .end _start

    .section .bss
    .align 4
    .globl _stack_bottom
    .globl _stack_top
_stack_bottom:
    .space 16384
_stack_top:
