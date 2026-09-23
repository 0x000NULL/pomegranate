/* EE test-program layout: same base as retail ELFs (0x00100000). */
ENTRY(_start)

SECTIONS
{
    . = 0x00100000;
    .text : { *(.text .text.*) }
    .rodata ALIGN(16) : { *(.rodata .rodata.*) }
    .data ALIGN(16) : { *(.data .data.*) KEEP(*(.vutext .vudata)) }
    _gp = ALIGN(16) + 0x7ff0;
    .sdata ALIGN(16) : { *(.sdata .sdata.*) }
    _fbss = ALIGN(16);
    .sbss ALIGN(16) : { *(.sbss .sbss.*) }
    .bss ALIGN(16) : { *(.bss .bss.*) *(COMMON) }
    _end = ALIGN(16);
    /DISCARD/ : { *(.MIPS.abiflags) *(.reginfo) *(.comment) *(.pdr) *(.gnu.attributes) }
}
