# M10 lane L4: level 1 exception delivery (address error, break, TLB refill/
# invalid/modified) through SetVCommonHandler / SetVTLBRefillHandler.
# Built by the generic bin/ee_%.elf rule:
#   make -C tests/mips bin/ee_exceptions.elf
all: bin/ee_exceptions.elf
