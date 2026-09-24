#!/bin/sh
# M7 speed benchmark: Disgaea's first 3D scene (the scripted regress input).
#   tools/bench/disgaea3d.sh [ps2emu binary]      (Linux container or Git Bash + runs/win/ps2emu.exe)
# First run creates runs/bench/disgaea5400.state (boot -> frame 5400 with
# tests/regress/SLUS-20666/input.txt); then benches frames 5400..6000 from it.
# The title/dialog case benches frames 1..1800 from boot.
set -e
EMU=${1:-build/release/ps2emu}
ROM="roms/Disgaea - Hour of Darkness (USA).iso"
IN=tests/regress/SLUS-20666/input.txt
mkdir -p runs/bench
if [ ! -f runs/bench/disgaea5400.state ]; then
    "$EMU" bench "$ROM" --input "$IN" --frames 5400 --save-state runs/bench/disgaea5400.state > runs/bench/make5400.txt
fi
echo "== 3D scene (frames 5400-6000)"
"$EMU" bench "$ROM" --input "$IN" --load-state runs/bench/disgaea5400.state --frames 600
echo "== boot, card dialog, intro (frames 1-1800)"
"$EMU" bench "$ROM" --input "$IN" --frames 1800
