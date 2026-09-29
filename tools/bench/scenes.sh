#!/bin/sh
# M9 speed benchmark (Phase 2 §4 M9 exit, §2.7 gate): three 600-frame scenes.
#   tools/bench/scenes.sh [ps2emu binary] [scene...]
# Works in the Linux container (build/release/ps2emu) and from Git Bash with
# runs/win/ps2emu.exe. Scenes: disgaea, gow2, kh2 (default: all three).
#   disgaea  Disgaea's first 3D scene, frames 5400-6000 (the M7 scene)
#   gow2     God of War II, frames 1200-1800: the ledger's frame-1800 row
#   kh2      Kingdom Hearts II, frames 8200-8800: up to its T2 checkpoint
# The first run of a scene saves its start state under runs/bench/. Each
# scene is timed with --jit --gs-threads 6 (the gate) and --gs-threads 2
# (reference only). The gow2 and kh2 state_hash lines must equal their rows
# in tests/determinism/ledger.txt.
set -e
EMU=${1:-build/release/ps2emu}
[ $# -gt 0 ] && shift
SCENES=${*:-disgaea gow2 kh2}
mkdir -p runs/bench
TMP=runs/bench/tmp
mkdir -p "$TMP"

# scene <name> <rom> <input or -> <start frame> <frames> <fresh card: 0/1>
scene() {
    name=$1 rom="roms/$2" in=$3 start=$4 n=$5 card=$6
    opt=
    [ "$in" != - ] && opt="--input $in"
    # A fresh card per run: the state carries the card's contents, the file
    # is only the write-through target.
    [ "$card" = 1 ] && opt="$opt --mc1 $TMP/$name.ps2"
    st=runs/bench/$name$start.state
    if [ ! -f "$st" ]; then
        rm -f "$TMP/$name.ps2"
        "$EMU" bench "$rom" $opt --jit --gs-threads 6 --frames "$start" --save-state "$st" > "runs/bench/make-$name$start.txt"
    fi
    for g in 6 2; do
        rm -f "$TMP/$name.ps2"
        echo "== $name frames $start-$((start + n)), --jit --gs-threads $g"
        "$EMU" bench "$rom" $opt --load-state "$st" --frames "$n" --jit --gs-threads "$g"
    done
}

for s in $SCENES; do
    case $s in
        disgaea) scene disgaea "Disgaea - Hour of Darkness (USA).iso" tests/regress/SLUS-20666/input.txt 5400 600 0 ;;
        gow2) scene gow2 "God of War II .chd" - 1200 600 0 ;;
        kh2) scene kh2 "Kingdom Hearts II.chd" tests/regress/SLUS-21005/input.txt 8200 600 1 ;;
        *) echo "unknown scene $s" >&2; exit 2 ;;
    esac
done
