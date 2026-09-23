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

all: $(EE_ELFS)

bin/ee_%.elf: ee/%.c ee/crt0.S ee/link.ld ee/ps2test.h
	@mkdir -p bin
	$(EE_CC) $(EE_CFLAGS) $(EE_LDFLAGS) -o $@ ee/crt0.S $<
	$(EE_STRIP) --strip-all $@

clean:
	rm -f bin/*.elf

.PHONY: all clean
