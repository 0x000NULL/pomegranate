#!/usr/bin/env python3
"""Determinism ledger (M7): every speed change must reproduce these state
hashes bit for bit.

    python3 tools/bench/ledger.py --ps2emu build/release/ps2emu [--record] [--jobs 4] [--extra '--jit'] [--max-frames N]

tests/determinism/ledger.txt rows:  <rom file> | <input script or -> | <frames> | <state_hash or ?> [| mc1=fresh]
The optional fifth column boots with a freshly formatted memory card in slot 1
(`run --mc1` on a new temporary file; DECISIONS #73), as the regress dirs with
"mc1": "fresh" do.
Without --record, prints ok/FAIL per row and exits 1 on any mismatch. With
--record, rewrites the hashes (only when the change is intended - DECISIONS).
"""
import argparse
import concurrent.futures as cf
import os
import re
import subprocess
import sys
import tempfile

LEDGER = 'tests/determinism/ledger.txt'


def run_row(args, row):
    rom, inp, frames = row[0], row[1], row[2]
    cmd = [args.ps2emu, 'run', os.path.join(args.roms, rom), '--frames', frames, '--quiet', '--summary', '-']
    if inp != '-':
        cmd += ['--input', inp]
    cmd += args.extra.split()
    with tempfile.TemporaryDirectory() as tmp:
        if len(row) > 4 and row[4] == 'mc1=fresh':
            cmd += ['--mc1', os.path.join(tmp, 'mc1.ps2')]
        out = subprocess.run(cmd, capture_output=True, text=True).stdout
    m = re.search(r'^state_hash: ([0-9a-f]+)$', out, re.M)
    c = re.search(r'^last_frame: .* crc ([0-9a-f]+)$', out, re.M)
    return (m.group(1) if m else 'none'), (c.group(1) if c else 'none')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ps2emu', required=True)
    ap.add_argument('--roms', default='roms')
    ap.add_argument('--record', action='store_true')
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--extra', default='', help="extra run flags, e.g. '--jit' or '--gs-threads 4'")
    ap.add_argument('--max-frames', type=int, default=0,
                    help='only the rows of at most this many frames (the quick tier, DECISIONS #111); 0 = all')
    args = ap.parse_args()
    lines = open(LEDGER, encoding='utf-8').read().splitlines()
    rows = []
    skipped = 0
    for i, line in enumerate(lines):
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        parts = [p.strip() for p in line.split('|')]
        if args.max_frames and int(parts[2]) > args.max_frames:
            skipped += 1
            continue
        rows.append((i, parts))
    if skipped:
        print(f'ledger: {skipped} rows over {args.max_frames} frames skipped (quick tier)')
    with cf.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        results = list(ex.map(lambda r: run_row(args, r[1]), rows))
    bad = 0
    for (i, parts), (h, crc) in zip(rows, results):
        want = parts[3]
        name = f'{parts[0]} @{parts[2]}'
        if args.record:
            parts[3] = h
            lines[i] = ' | '.join(parts)
            print(f'{name}: recorded {h} (crc {crc})')
        elif want == h:
            print(f'{name}: ok {h}')
        else:
            print(f'{name}: FAIL {h}, ledger {want} (crc {crc})')
            bad += 1
    if args.record:
        missing = [f'{p[0]} @{p[2]}' for (_, p), (h, _) in zip(rows, results) if h == 'none']
        if missing:  # a missing ROM or a crashed run has no hash to record
            print(f'ledger: not recorded, no hash for {", ".join(missing)}')
            return 1
        open(LEDGER, 'w', encoding='utf-8', newline='\n').write('\n'.join(lines) + '\n')
    print(f'ledger: {len(rows) - bad}/{len(rows)} identical')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
