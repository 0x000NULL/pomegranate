# Lane S (M6): SPU2 test programs. Build one at a time:
#   make -C tests/mips bin/iop_spu_voice.irx bin/iop_spu_voice.expected
# The generic IOP rules (shared iop/imports.lst) build them.
SPU_IOP_TESTS := spu_voice

all: $(addprefix bin/iop_,$(addsuffix .irx,$(SPU_IOP_TESTS))) \
     $(addprefix bin/iop_,$(addsuffix .expected,$(SPU_IOP_TESTS)))
