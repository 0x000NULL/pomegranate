#!/bin/sh
# Disassemble EE RAM from a save state (triage helper, M6).
#   tools/sweep/eedis.sh <state file> <start hex> <end hex>
# Runs inside the ps2dev container: docker compose run --rm ps2dev sh tools/sweep/eedis.sh ...
# The state's "EEMM" section starts with the 32 MB of EE RAM right after its
# 12-byte header (tag, version, length; common/savestate.cpp).
set -e
state="$1"; start="$2"; end="$3"
ram=/tmp/eeram.bin
python3 - "$state" "$ram" <<'PY'
import sys
b = open(sys.argv[1], 'rb').read()
i = b.find(b'EEMM')
if i < 0:
    sys.exit('no EEMM section')
open(sys.argv[2], 'wb').write(b[i + 12:i + 12 + 32 * 1024 * 1024])
PY
mips64r5900el-ps2-elf-objdump -D -b binary -m mips:5900 -EL --start-address=0x"$start" --stop-address=0x"$end" "$ram" | tail -n +8
