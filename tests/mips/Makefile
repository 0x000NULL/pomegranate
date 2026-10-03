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
            threads sema sleep alarm setsyscall handlers execps2
# M4: GS test programs (tests/golden/ENABLED; helpers in ee/gs_test.h).
EE_TESTS += gs_clear gs_tri gs_tex gs_clut gs_blend gs_fmt
EE_ELFS  := $(addprefix bin/ee_,$(addsuffix .elf,$(EE_TESTS)))

# M5: VU/VIF programs. Each ee/<name>.c links ee/<name>.vsm, assembled by the
# ps2dev image's dvp-as into .vudata (see ee/vu_test.h).
EE_DVP   ?= $(PS2DEV)/dvp/bin/dvp-as
VU_TESTS := vu0_micro vu1_cube vif_paths
VU_ELFS  := $(addprefix bin/ee_,$(addsuffix .elf,$(VU_TESTS)))

IOP_STRIP ?= mipsel-none-elf-strip
IOP_FIXUP ?= iopfixup
IOP_CFLAGS := -D_IOP -fno-builtin -G0 -Os -Wall -msoft-float -mno-explicit-relocs \
              -I$(PS2SDK)/iop/include -I$(PS2SDK)/common/include -Iiop
IOP_LDFLAGS:= -T$(PS2SDK)/iop/startup/linkfile -nostdlib -dc -r

IOP_TESTS    := hello threads intr
IOP_IRXS     := $(addprefix bin/iop_,$(addsuffix .irx,$(IOP_TESTS)))
IOP_EXPECTED := $(addprefix bin/iop_,$(addsuffix .expected,$(IOP_TESTS)))

all: $(EE_ELFS) $(VU_ELFS) $(IOP_IRXS) $(IOP_EXPECTED)

bin/ee_%.elf: ee/%.c ee/crt0.S ee/link.ld ee/ps2test.h ee/gs_test.h
	@mkdir -p bin
	$(EE_CC) $(EE_CFLAGS) $(EE_LDFLAGS) -o $@ ee/crt0.S $<
	$(EE_STRIP) --strip-all $@

obj/vu/%.o: ee/%.vsm
	@mkdir -p obj/vu
	$(EE_DVP) $< -o $@

$(VU_ELFS): bin/ee_%.elf: ee/%.c obj/vu/%.o ee/crt0.S ee/link.ld ee/ps2test.h ee/gs_test.h ee/vu_test.h
	@mkdir -p bin
	$(EE_CC) $(EE_CFLAGS) $(EE_LDFLAGS) -o $@ ee/crt0.S $< obj/vu/$*.o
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

# --- lane R: SIF RPC end to end ---------------------------------------------
# bin/iop_rpc_server.irx: an LLE RPC server (its own import list, so the shared
# imports.lst is untouched). bin/ee_sif_rpc.elf embeds it (bin2c) and drives it
# through ps2sdk's EE crt0/linkfile/libkernel, the way
# $(PS2SDK)/samples/Makefile.eeglobal links a program.
SIF_EE_CFLAGS := -D_EE -G0 -O2 -Wall -I$(PS2SDK)/ee/include -I$(PS2SDK)/common/include
SIF_EE_LDFLAGS:= -T$(PS2SDK)/ee/startup/linkfile -L$(PS2SDK)/ee/lib -Wl,-zmax-page-size=128 -Wl,-e,sif_rpc_entry

all: bin/iop_rpc_server.irx bin/iop_rpc_server.expected bin/ee_sif_rpc.elf

obj/iop/rpc_server-imports.c: iop/rpc_server.imports.lst iop/rpc_server_imports.h
	@mkdir -p obj/iop
	printf '%s\n' '#include "rpc_server_imports.h"' > $@
	cat $< >> $@

obj/iop/rpc_server-imports.o: obj/iop/rpc_server-imports.c
	$(IOP_CC) $(IOP_CFLAGS) -fno-toplevel-reorder -c $< -o $@

obj/iop/rpc_server.o: iop/rpc_server.c iop/rpc_server_imports.h
	@mkdir -p obj/iop
	$(IOP_CC) $(IOP_CFLAGS) -c $< -o $@

obj/iop/rpc_server.notiopmod.elf: obj/iop/rpc_server.o obj/iop/rpc_server-imports.o
	$(IOP_CC) $(IOP_CFLAGS) $(IOP_LDFLAGS) -o $@ $^

obj/ee/rpc_server_irx.c: bin/iop_rpc_server.irx
	@mkdir -p obj/ee
	$(PS2SDK)/bin/bin2c $< $@ rpc_server_irx

obj/ee/%.o: obj/ee/%.c
	$(EE_CC) $(SIF_EE_CFLAGS) -c $< -o $@

obj/ee/sif_rpc.o: ee/sif_rpc.c
	@mkdir -p obj/ee
	$(EE_CC) $(SIF_EE_CFLAGS) -c $< -o $@

bin/ee_sif_rpc.elf: obj/ee/sif_rpc.o obj/ee/rpc_server_irx.o
	@mkdir -p bin
	$(EE_CC) $(SIF_EE_LDFLAGS) -O2 -o $@ $^
	$(EE_STRIP) --strip-all $@

.INTERMEDIATE: obj/iop/rpc_server-imports.c obj/iop/rpc_server-imports.o obj/iop/rpc_server.o                obj/iop/rpc_server.notiopmod.elf obj/ee/rpc_server_irx.c obj/ee/rpc_server_irx.o obj/ee/sif_rpc.o

# --- M6: per-lane fragments -------------------------------------------------
# Each lane adds its programs in mk/<lane>.mk (adding them as prerequisites of
# `all`) so parallel lanes never edit this file. Build one target at a time
# when lanes share the container: make -C tests/mips bin/ee_<name>.elf
-include $(wildcard mk/*.mk)

clean:
	rm -f bin/*.elf bin/*.irx
	rm -rf obj

.PHONY: all clean
