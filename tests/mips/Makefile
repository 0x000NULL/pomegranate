# Freestanding EE/IOP test programs. Built inside the ps2dev/ps2dev container:
#   make mips            (from the repo root; runs this file in the container)
# Outputs are committed to bin/ so `make check` never needs the cross toolchain.
#
# Programs print through the EE SIO TX register (0x1000F180) and exit through
# the emulator-only debug port 0x1000FFF0 (32-bit write = exit code).

EE_CC     ?= mips64r5900el-ps2-elf-gcc
EE_OBJCOPY?= mips64r5900el-ps2-elf-objcopy
EE_STRIP  ?= mips64r5900el-ps2-elf-strip
IOP_CC    ?= mipsel-none-elf-gcc

EE_CFLAGS := -D_EE -O2 -G0 -Wall -Wextra -ffreestanding -nostdlib -fno-builtin \
             -fno-pic -mno-abicalls -mno-gpopt -fno-stack-protector
EE_LDFLAGS:= -nostdlib -T ee/link.ld -Wl,--gc-sections

EE_TESTS := hello syscalls_probe alu64 muldiv branch loadstore mmi fpu cop0 timer intc \
            threads sema sleep alarm setsyscall handlers
EE_ELFS  := $(addprefix bin/ee_,$(addsuffix .elf,$(EE_TESTS)))

IOP_STRIP ?= mipsel-none-elf-strip
IOP_FIXUP ?= iopfixup
IOP_CFLAGS := -D_IOP -fno-builtin -G0 -Os -Wall -msoft-float -mno-explicit-relocs \
              -I$(PS2SDK)/iop/include -I$(PS2SDK)/common/include -Iiop
IOP_LDFLAGS:= -T$(PS2SDK)/iop/startup/linkfile -nostdlib -dc -r

IOP_TESTS    := hello
IOP_IRXS     := $(addprefix bin/iop_,$(addsuffix .irx,$(IOP_TESTS)))
IOP_EXPECTED := $(addprefix bin/iop_,$(addsuffix .expected,$(IOP_TESTS)))

all: $(EE_ELFS) $(IOP_IRXS) $(IOP_EXPECTED)

bin/ee_%.elf: ee/%.c ee/crt0.S ee/link.ld ee/ps2test.h
	@mkdir -p bin
	$(EE_CC) $(EE_CFLAGS) $(EE_LDFLAGS) -o $@ ee/crt0.S $<
	$(EE_STRIP) --strip-all $@

# --- IOP modules (IRX) ------------------------------------------------------
# Built the way ps2sdk's samples/Makefile.iopglobal does: compile with the
# ps2sdk IOP headers, turn iop/imports.lst into an import-table object
# (irx_imports.h + the list, -fno-toplevel-reorder keeps the table contiguous),
# relocatable-link with the ps2sdk IOP linkfile, strip, then srxfixup (as
# iopfixup) converts the ELF into an IRX (e_type 0xFF80, .iopmod header).
# Intermediates live in obj/ and are deleted by make.
obj/iop/build-imports.c: iop/imports.lst iop/irx_imports.h
	@mkdir -p obj/iop
	printf '%s\n' '#include "irx_imports.h"' > $@
	cat $< >> $@

obj/iop/imports.o: obj/iop/build-imports.c
	$(IOP_CC) $(IOP_CFLAGS) -fno-toplevel-reorder -c $< -o $@

obj/iop/%.o: iop/%.c iop/irx_imports.h
	@mkdir -p obj/iop
	$(IOP_CC) $(IOP_CFLAGS) -c $< -o $@

obj/iop/%.notiopmod.elf: obj/iop/%.o obj/iop/imports.o
	$(IOP_CC) $(IOP_CFLAGS) $(IOP_LDFLAGS) -o $@ $^

obj/iop/%.stripped.elf: obj/iop/%.notiopmod.elf
	$(IOP_STRIP) --strip-unneeded --remove-section=.pdr --remove-section=.comment \
	    --remove-section=.mdebug.abi32 --remove-section=.gnu.attributes -o $@ $<

bin/iop_%.irx: obj/iop/%.stripped.elf
	@mkdir -p bin
	$(IOP_FIXUP) --rb --irx1 --allow-zero-text -o $@ $<

bin/iop_%.expected: iop/%.expected
	@mkdir -p bin
	cp $< $@

.INTERMEDIATE: obj/iop/build-imports.c obj/iop/imports.o \
               $(IOP_TESTS:%=obj/iop/%.o) $(IOP_TESTS:%=obj/iop/%.notiopmod.elf) \
               $(IOP_TESTS:%=obj/iop/%.stripped.elf)

clean:
	rm -f bin/*.elf bin/*.irx
	rm -rf obj

.PHONY: all clean
