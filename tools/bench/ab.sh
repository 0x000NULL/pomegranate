#!/bin/sh
# M12 S-waves (DECISIONS #111): A/B two exes alternating on God of War II and
# KH2 from the bench start states (tools/bench/scenes.sh makes them; --jit, the
# GS as given), N rounds; prints fps/low1, the JIT compile line and the hash.
#   sh tools/bench/ab.sh A.exe B.exe [N=3] ["--gs null"]
A=${1:?exe A}; B=${2:?exe B}; N=${3:-3}; GS=${4:---gs-threads 6}
G="roms/God of War II .chd"
K="roms/Kingdom Hearts II.chd"
mkdir -p runs/bench/tmp
gow() { $1 bench "$G" --load-state runs/bench/gow21200.state --frames 600 --jit $GS; }
kh() {
    rm -f runs/bench/tmp/ab.ps2
    $1 bench "$K" --input tests/regress/SLUS-21005/input.txt --mc1 runs/bench/tmp/ab.ps2 \
        --load-state runs/bench/kh28200.state --frames 600 --jit $GS 2>/dev/null
}
pick() { grep -E "^fps|^low1|^jit:|^state_hash" | sed 's/ (evictions/ ev/; s/, stale.*dispatched.*//' | tr '\n' ' '; }
for i in $(seq 1 $N); do
    for e in "$A" "$B"; do
        echo "r$i gow2 $(basename $e): $(gow $e | pick)"
        echo "r$i kh2  $(basename $e): $(kh $e | pick)"
    done
done
