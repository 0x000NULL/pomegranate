#!/usr/bin/env python3
"""`make run ID=<serial>`: run one COMPAT row's ROM with its regress script.

    python3 tools/sweep/run_id.py --ps2emu build/release/ps2emu --id SLUS-21005
        [--frames 1800] [--dump-every 60] [--plain] [-- <extra ps2emu run flags>]

The image comes from tests/regress/<id>/checkpoints.json ("image"), else from
the boot id column of roms/MANIFEST.md. tests/regress/<id>/input.txt is
passed as --input when present. Long runs default to --jit --gs-threads 6
(the ledger proves them bit-identical, PS2EMU_PROMPT_PHASE2.md §1); --plain
uses the interpreter. Output: runs/run/<id>/latest.txt and frames/.
"""
import argparse
import json
import os
import re
import subprocess
import sys


def image_for(rom_id, roms, regress, manifest):
    cp = os.path.join(regress, rom_id, 'checkpoints.json')
    if os.path.exists(cp):
        with open(cp, encoding='utf-8') as f:
            img = json.load(f).get('image')
        if img:
            return os.path.join(roms, img)
    with open(manifest, encoding='utf-8') as f:
        for line in f:
            cells = [c.strip() for c in line.strip().strip('|').split('|')]
            if len(cells) >= 2 and cells[1] == rom_id:
                return os.path.join(roms, cells[0])
    return None


def main():
    argv = sys.argv[1:]
    extra = []
    if '--' in argv:
        i = argv.index('--')
        argv, extra = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser()
    ap.add_argument('--ps2emu', required=True)
    ap.add_argument('--id', required=True)
    ap.add_argument('--frames', type=int, default=1800)
    ap.add_argument('--dump-every', type=int, default=60)
    ap.add_argument('--plain', action='store_true')
    ap.add_argument('--roms', default='roms')
    ap.add_argument('--regress', default='tests/regress')
    ap.add_argument('--manifest', default='roms/MANIFEST.md')
    args = ap.parse_args(argv)

    if not re.match(r'^[A-Z]{4}-\d{5}', args.id):
        print(f'run: ID must be a serial like SLUS-20666, got {args.id!r}', file=sys.stderr)
        return 2
    img = image_for(args.id, args.roms, args.regress, args.manifest)
    if not img or not os.path.exists(img):
        print(f'run: no image for {args.id} (checkpoints.json / roms/MANIFEST.md)', file=sys.stderr)
        return 2
    out = os.path.join('runs', 'run', args.id)
    os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
    summary = os.path.join(out, 'latest.txt')
    if os.path.exists(summary):
        os.remove(summary)  # only this run's summary counts (a crash writes none)
    cmd = [args.ps2emu, 'run', img, '--frames', str(args.frames), '--summary', summary,
           '--dump-frames', os.path.join(out, 'frames'), '--dump-every', str(args.dump_every)]
    inp = os.path.join(args.regress, args.id, 'input.txt')
    if os.path.exists(inp):
        cmd += ['--input', inp]
    if not args.plain:
        cmd += ['--jit', '--gs-threads', '6']
    cmd += extra
    print(' '.join(cmd), flush=True)
    rc = subprocess.run(cmd).returncode
    print(f'ps2emu run exit code: {rc}')
    if os.path.exists(summary):
        with open(summary, encoding='utf-8', errors='replace') as f:
            sys.stdout.write(f.read())
    else:
        print('run: no summary (the run did not finish)')
    return rc


if __name__ == '__main__':
    sys.exit(main())
