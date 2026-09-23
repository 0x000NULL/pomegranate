# --- M6 lane P: pad / memory card through ps2sdk's own IOP drivers ----------
# bin/ee_pad_read.elf embeds $(PS2SDK)/iop/irx/sio2man.irx + padman.irx and
# reads a DualShock 2 through libpad; bin/ee_mc_nocard.elf embeds sio2man +
# mcman + mcserv and asks libmc for mcGetInfo on both (empty) slots. Linked
# like bin/ee_sif_rpc.elf (ps2sdk EE crt0/linkfile/libkernel, bin2c). The
# .expected files (and ee_pad_read.input, the pad script) are hand-written
# sources kept in bin/; nothing here generates them.
PAD_EE_LDFLAGS := -T$(PS2SDK)/ee/startup/linkfile -L$(PS2SDK)/ee/lib -Wl,-zmax-page-size=128 -Wl,-e,pad_test_entry

all: bin/ee_pad_read.elf bin/ee_mc_nocard.elf

obj/ee/pad_irx_%.c: $(PS2SDK)/iop/irx/%.irx
	@mkdir -p obj/ee
	$(PS2SDK)/bin/bin2c $< $@ $*_irx

obj/ee/pad_read.o: ee/pad_read.c ee/pad_sio.h
	@mkdir -p obj/ee
	$(EE_CC) $(SIF_EE_CFLAGS) -c $< -o $@

obj/ee/mc_nocard.o: ee/mc_nocard.c ee/pad_sio.h
	@mkdir -p obj/ee
	$(EE_CC) $(SIF_EE_CFLAGS) -c $< -o $@

bin/ee_pad_read.elf: obj/ee/pad_read.o obj/ee/pad_irx_sio2man.o obj/ee/pad_irx_padman.o
	@mkdir -p bin
	$(EE_CC) $(PAD_EE_LDFLAGS) -O2 -o $@ $^ -lpad
	$(EE_STRIP) --strip-all $@

bin/ee_mc_nocard.elf: obj/ee/mc_nocard.o obj/ee/pad_irx_sio2man.o obj/ee/pad_irx_mcman.o obj/ee/pad_irx_mcserv.o
	@mkdir -p bin
	$(EE_CC) $(PAD_EE_LDFLAGS) -O2 -o $@ $^ -lmc
	$(EE_STRIP) --strip-all $@

.INTERMEDIATE: obj/ee/pad_irx_sio2man.c obj/ee/pad_irx_padman.c obj/ee/pad_irx_mcman.c obj/ee/pad_irx_mcserv.c \
               obj/ee/pad_irx_sio2man.o obj/ee/pad_irx_padman.o obj/ee/pad_irx_mcman.o obj/ee/pad_irx_mcserv.o \
               obj/ee/pad_read.o obj/ee/mc_nocard.o
