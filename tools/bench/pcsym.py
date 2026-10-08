# M12 S5: `bench --pc-sample FILE` on Windows -> the top functions per phase.
#   python tools/bench/pcsym.py runs/win/ps2emu.exe samples.txt [N]
# The samples are RVAs (pc_sample.cpp); the mingw image base is 0x140000000.
# `nm` (Strawberry's on this host) maps them to functions; "<jit code>" is
# generated code. Linux samples are file offsets: use addr2line there.
import bisect
import collections
import subprocess
import sys

exe, samples = sys.argv[1], sys.argv[2]
top = int(sys.argv[3]) if len(sys.argv) > 3 else 25
out = subprocess.run(['nm', '-C', '--defined-only', exe], capture_output=True, text=True).stdout
syms = []
for line in out.splitlines():
    parts = line.split(' ', 2)
    if len(parts) == 3 and parts[1] in 'tT':
        syms.append((int(parts[0], 16) - 0x140000000, parts[2][:110]))
syms.sort()
addrs = [a for a, _ in syms]
by_phase = collections.defaultdict(collections.Counter)
tot = collections.Counter()
for line in open(samples):
    off, ph = line.split()
    if off == 'jit':
        name = '<jit code>'
    else:
        i = bisect.bisect_right(addrs, int(off, 16)) - 1
        name = syms[i][1] if i >= 0 else '?'
    by_phase[ph][name] += 1
    tot[ph] += 1
n = sum(tot.values())
for ph in sorted(tot, key=lambda p: -tot[p]):
    print(f'== {ph} {tot[ph]} ({100 * tot[ph] / n:.1f}%)')
    for name, c in by_phase[ph].most_common(top):
        print(f'{c:7d} {100 * c / n:5.1f}%  {name}')
