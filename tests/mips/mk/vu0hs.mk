# M8 lane L4: COP2 interlock against a running VU0 micro program
# (QMTC2.I until the M bit, LQC2 / plain moves never wait, macro ops wait
# for the end). Links ee/vu0_handshake.vsm like the M5 VU programs:
#   make -C tests/mips bin/ee_vu0_handshake.elf
all: bin/ee_vu0_handshake.elf

bin/ee_vu0_handshake.elf: ee/vu0_handshake.c obj/vu/vu0_handshake.o ee/crt0.S ee/link.ld ee/ps2test.h ee/gs_test.h ee/vu_test.h
	@mkdir -p bin
	$(EE_CC) $(EE_CFLAGS) $(EE_LDFLAGS) -o $@ ee/crt0.S $< obj/vu/vu0_handshake.o
	$(EE_STRIP) --strip-all $@
