#!/usr/bin/env python3
"""Boot every ROM headless and summarise how far each one gets (M6 sweep).

    python3 tools/sweep/sweep.py --ps2emu build/release/ps2emu --roms roms \
        --out runs/sweep --frames 1800 --jobs 6 [--only SUBSTR ...]

For each roms/*.chd|*.iso it runs
    ps2emu run <image> --frames N --summary <out>/<stem>/latest.txt \
        --dump-frames <out>/<stem>/frames --dump-every 300 --quiet
(stderr to <out>/<stem>/stderr.txt; a wall-clock timeout per ROM guards the
host only - the emulator itself never reads host time) and writes
<out>/SUMMARY.md: stop reason, exit code, frames reached, first non-black
frame, non-black frame count, last frame CRC, GS prims, IOP/EE progress,
unimplemented counters and the top stub lines.
"""
import argparse
import concurrent.futures as cf
import os
import re
import subprocess
import sys
import time


def safe_dir(image):
    """The run directory of an image: its stem, with anything odd as '_'."""
    stem = os.path.splitext(os.path.basename(image))[0].strip()
    return re.sub(r'[^A-Za-z0-9._-]+', '_', stem).strip('_')


def parse_summary(path):
    d = {}
    counters = []
    if not os.path.exists(path):
        return d, counters
    in_counters = False
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.rstrip('\n')
            m = re.match(r'^([a-z0-9_]+): ?(.*)$', line)
            if m and not line.startswith(' '):
                d.setdefault(m.group(1), m.group(2))
            if re.search(r'\b(STUB|UNIMPL|IMPORT-MISSING|IMPORT-UNIMPL|syscall)\b', line):
                counters.append(line.strip())
    return d, counters


def run_one(args, image):
    safe = safe_dir(image)
    out = os.path.join(args.out, safe)
    os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
    summary = os.path.join(out, 'latest.txt')
    if os.path.exists(summary):
        os.remove(summary)  # only this run's summary counts (a crash writes none)
    cmd = [args.ps2emu, 'run', image, '--frames', str(args.frames), '--summary', summary,
           '--dump-frames', os.path.join(out, 'frames'), '--dump-every', str(args.dump_every), '--quiet']
    t0 = time.time()
    with open(os.path.join(out, 'stderr.txt'), 'w') as err:
        try:
            rc = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=err, timeout=args.timeout).returncode
        except subprocess.TimeoutExpired:
            rc = 'timeout'
    dt = time.time() - t0
    d, counters = parse_summary(summary)
    return {'image': os.path.basename(image), 'dir': safe, 'rc': rc, 'secs': dt, 'sum': d, 'counters': counters}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ps2emu', required=True)
    ap.add_argument('--roms', default='roms')
    ap.add_argument('--out', default='runs/sweep')
    ap.add_argument('--frames', type=int, default=1800)
    ap.add_argument('--dump-every', type=int, default=300)
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--timeout', type=int, default=4 * 3600)
    ap.add_argument('--only', nargs='*', default=[])
    args = ap.parse_args()

    images = sorted(os.path.join(args.roms, f) for f in os.listdir(args.roms)
                    if f.lower().endswith(('.chd', '.iso')))
    if args.only:
        images = [i for i in images if any(s.lower() in i.lower() for s in args.only)]
    os.makedirs(args.out, exist_ok=True)
    results = []
    with cf.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = {ex.submit(run_one, args, i): i for i in images}
        for f in cf.as_completed(futs):
            r = f.result()
            results.append(r)
            s = r['sum']
            print(f"{r['image']}: rc={r['rc']} stop={s.get('stop','?')} frames={s.get('frames','?')} "
                  f"first_nonblack={s.get('first_nonblack_frame','?')} ({r['secs']:.0f}s)", flush=True)
    results.sort(key=lambda r: r['image'].lower())

    lines = ['# ROM sweep', '',
             f'`tools/sweep/sweep.py --frames {args.frames}`; one directory per ROM under this one '
             '(latest.txt summary, frames/ every %d, stderr.txt).' % args.dump_every, '',
             '| ROM | boot id | rc | stop | frames | first picture | non-black | last crc | prims | EE pc | IOP pc | unimpl syscalls | import missing/unimpl | secs |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in results:
        s = r['sum']
        prims = s.get('gs_prims', '')
        lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s/%s | %.0f |' % (
            r['image'], s.get('boot_id', '?'), r['rc'], s.get('stop', '?'), s.get('frames', '?'),
            s.get('first_nonblack_frame', '?'), s.get('frames_nonblack', '?'), s.get('last_frame', '?'),
            prims[:40], s.get('pc', '?'), s.get('iop_pc', '?'), s.get('unimplemented_syscalls', '?'),
            s.get('import_missing', '?'), s.get('import_unimpl', '?'), r['secs']))
    lines += ['', '## Counters per ROM (first 12 lines)', '']
    for r in results:
        lines.append(f"### {r['image']}")
        lines.append('```')
        lines += r['counters'][:12] or ['(none)']
        lines.append('```')
    with open(os.path.join(args.out, 'SUMMARY.md'), 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines) + '\n')
    print('wrote', os.path.join(args.out, 'SUMMARY.md'))


if __name__ == '__main__':
    sys.exit(main())
