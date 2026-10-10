#!/usr/bin/env python3
"""Parallel regress: one `ps2emu regress --only <id>` process per game.

    python3 tools/sweep/regress_par.py --ps2emu build/release/ps2emu
        [--regress tests/regress] [--roms roms] [--jobs 12] [--gs-threads 2]
        [--timeout 3600] [--plain] [--only ID ...] [--log-dir runs/regress] [--max-frames N]
        [--extra "--gs gpu --gs-verify"]

Games are independent machines, so running them side by side cannot change
any result; each gets its own log under --log-dir. --jit and the GS thread
count are proven equivalent to the interpreter by the ledger (Phase 2 §1);
--plain runs the interpreter. --extra appends regress flags (M12 G4: `--gs gpu`,
`--gs-verify`, whose per-game line is shown with the summary). A game that
exceeds --timeout seconds counts as a failure (a hang). Exit code 0 only if
every game passed.
"""
import argparse
import concurrent.futures as cf
import json
import os
import subprocess
import sys
import time


def run_one(args, gid):
    cmd = [args.ps2emu, 'regress', args.regress, '--roms-dir', args.roms, '--only', gid]
    if not args.plain:
        cmd += ['--jit', '--gs-threads', str(args.gs_threads)]
    cmd += args.extra.split()
    log = os.path.join(args.log_dir, gid + '.log')
    t0 = time.time()
    with open(log, 'w', encoding='utf-8') as f:
        try:
            rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, timeout=args.timeout).returncode
        except subprocess.TimeoutExpired:
            rc = 'timeout'
    summary = ''
    with open(log, encoding='utf-8', errors='replace') as f:
        lines = f.read().splitlines()
    fails = [l for l in lines if 'FAIL' in l or 'SKIP' in l]
    for l in lines:
        if l.startswith('regress:'):
            summary = l + summary
        elif 'gs_verify:' in l and 'FAIL' not in l:
            summary += ' |' + l.split(':', 1)[1]
    return gid, rc, time.time() - t0, summary, fails


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ps2emu', required=True)
    ap.add_argument('--regress', default='tests/regress')
    ap.add_argument('--roms', default='roms')
    ap.add_argument('--jobs', type=int, default=12)
    ap.add_argument('--gs-threads', type=int, default=2)
    ap.add_argument('--timeout', type=int, default=3600)
    ap.add_argument('--plain', action='store_true')
    ap.add_argument('--extra', default='', help="extra regress flags, e.g. '--gs gpu --gs-verify'")
    ap.add_argument('--only', nargs='*', default=[])
    ap.add_argument('--log-dir', default='runs/regress')
    ap.add_argument('--max-frames', type=int, default=0,
                    help='only the games whose last checkpoint is at most this frame '
                         '(the quick tier, DECISIONS #111); 0 = all')
    args = ap.parse_args()

    ids = sorted(d for d in os.listdir(args.regress)
                 if os.path.exists(os.path.join(args.regress, d, 'checkpoints.json')))
    if args.only:
        ids = [i for i in ids if i in args.only]
    if args.max_frames:
        def last_frame(gid):
            with open(os.path.join(args.regress, gid, 'checkpoints.json'), encoding='utf-8') as f:
                return max((c['frame'] for c in json.load(f).get('checkpoints', [])), default=0)
        kept = [i for i in ids if last_frame(i) <= args.max_frames]
        print(f'regress: {len(ids) - len(kept)} games past frame {args.max_frames} skipped (quick tier)')
        ids = kept
    if not ids:
        print('regress: no games selected', file=sys.stderr)
        return 1
    os.makedirs(args.log_dir, exist_ok=True)
    bad = 0
    with cf.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        for gid, rc, secs, summary, fails in ex.map(lambda g: run_one(args, g), ids):
            ok = rc == 0
            bad += 0 if ok else 1
            print(f'{gid}: {"ok" if ok else "FAIL"} rc={rc} {secs:.0f}s {summary}', flush=True)
            for l in fails[:6]:
                print('   ' + l)
    print(f'regress: {len(ids) - bad}/{len(ids)} games passed')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
