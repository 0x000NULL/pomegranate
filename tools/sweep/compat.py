#!/usr/bin/env python3
"""Regenerate COMPAT.md: one row per ROM, the Phase 2 compatibility table.

    python3 tools/sweep/compat.py [--manifest roms/MANIFEST.md] [--regress tests/regress]
        [--sweep runs/sweep] [--blockers BLOCKERS.md] [--out COMPAT.md]

Run by `make sweep` after sweep.py. Every column is derived except
`priority`, which is hand-edited in COMPAT.md and carried over on each
regeneration (PS2EMU_PROMPT_PHASE2.md §1, §3):

- id, title: roms/MANIFEST.md (boot id, file name without extension).
- priority: A (anchor), P1..Pn (playable targets), S (speed stress) or blank.
- tier target: A and P* -> T3, everything else -> T2 (T1 is the minimum).
- tier reached / frame: the highest "tier" tag on a checkpoint in
  tests/regress/<id>*/checkpoints.json (e.g. "tier": "T1") and the last frame
  carrying that tier; T0 when no checkpoint is tagged. A tier is only ever
  claimed from a regress checkpoint whose PNG was looked at.
- blocker: the first open BLOCKERS.md entry (### Bn.) that names the serial.
- commit: the last commit touching tests/regress/<id>* (blank without git).
- sweep: the last sweep result (first non-black frame, or the stop reason).
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys

DEFAULT_PRIORITY = {
    'SLUS-20666': 'A',   # Disgaea
    'SLUS-21005': 'P1',  # Kingdom Hearts II
    'SLUS-21230': 'P2',  # We Love Katamari
    'SLUS-21782': 'P3',  # Persona 4
    'SLUS-20312': 'P4',  # Final Fantasy X
    'SCUS-97481': 'S',   # God of War II
}
TIER_ORDER = {'T0': 0, 'T1': 1, 'T2': 2, 'T3': 3}


def read_manifest(path):
    roms = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            cells = [c.strip() for c in line.strip().strip('|').split('|')]
            if len(cells) < 3 or not re.match(r'^[A-Z]{4}-\d{5}$', cells[1]):
                continue
            title = re.sub(r'\.(chd|iso)$', '', cells[0], flags=re.I).strip()
            roms.append({'image': cells[0], 'id': cells[1], 'title': title})
    return roms


def read_priorities(path):
    pri = {}
    if not os.path.exists(path):
        return None
    with open(path, encoding='utf-8') as f:
        for line in f:
            cells = [c.strip() for c in line.strip().strip('|').split('|')]
            if len(cells) >= 3 and re.match(r'^[A-Z]{4}-\d{5}$', cells[0]):
                pri[cells[0]] = cells[2]
    return pri


def tier_reached(regress, rom_id):
    best, frame = 'T0', ''
    for cp in glob.glob(os.path.join(regress, rom_id + '*', 'checkpoints.json')):
        try:
            with open(cp, encoding='utf-8') as f:
                data = json.load(f)
        except (OSError, ValueError):
            continue
        for c in data.get('checkpoints', []):
            t = c.get('tier')
            if t not in TIER_ORDER:
                continue
            if TIER_ORDER[t] > TIER_ORDER[best] or (t == best and best != 'T0' and c['frame'] > int(frame or 0)):
                best, frame = t, str(c['frame'])
    return best, frame


def read_blockers(path):
    """(heading id, text) sections of the Open part of BLOCKERS.md."""
    if not os.path.exists(path):
        return []
    text = open(path, encoding='utf-8').read().split('## Resolved')[0]
    parts = re.split(r'^### (B\d+)\.', text, flags=re.M)
    return [(parts[i], parts[i + 1]) for i in range(1, len(parts) - 1, 2)]


def blocker_for(sections, rom_id):
    """The first open entry naming the serial (every entry lists its ROMs by serial)."""
    for bid, body in sections:
        if rom_id in body:
            return bid
    return ''


def last_commit(regress, rom_id):
    paths = glob.glob(os.path.join(regress, rom_id + '*'))
    if not paths:
        return ''
    try:
        out = subprocess.run(['git', 'log', '-1', '--format=%h', '--'] + paths,
                             capture_output=True, text=True, timeout=30)
        return out.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ''


def sweep_result(sweep, rom):
    stem = os.path.splitext(rom['image'])[0].strip()
    safe = re.sub(r'[^A-Za-z0-9._-]+', '_', stem).strip('_')
    path = os.path.join(sweep, safe, 'latest.txt')
    if not os.path.exists(path):
        return ''
    d = {}
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            m = re.match(r'^([a-z0-9_]+): ?(.*)$', line.rstrip('\n'))
            if m:
                d.setdefault(m.group(1), m.group(2))
    stop, frames = d.get('stop', '?'), d.get('frames', '?')
    first = d.get('first_nonblack_frame', '-1')
    pic = f'picture@{first}' if first not in ('-1', '') else 'black'
    return f'{pic}, {stop}@{frames}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--manifest', default='roms/MANIFEST.md')
    ap.add_argument('--regress', default='tests/regress')
    ap.add_argument('--sweep', default='runs/sweep')
    ap.add_argument('--blockers', default='BLOCKERS.md')
    ap.add_argument('--out', default='COMPAT.md')
    args = ap.parse_args()

    roms = read_manifest(args.manifest)
    old = read_priorities(args.out)
    sections = read_blockers(args.blockers)
    rows = []
    for r in roms:
        pri = old.get(r['id'], '') if old is not None else DEFAULT_PRIORITY.get(r['id'], '')
        target = 'T3' if pri == 'A' or pri.startswith('P') else 'T2'
        tier, frame = tier_reached(args.regress, r['id'])
        rows.append((r['id'], r['title'], pri, target, tier, frame, blocker_for(sections, r['id']),
                     last_commit(args.regress, r['id']), sweep_result(args.sweep, r)))

    def key(row):
        p = row[2]
        rank = {'A': 0, 'S': 99}.get(p, int(p[1:]) if re.match(r'^P\d+$', p) else 100)
        return (rank, -TIER_ORDER[row[4]], row[1].lower())

    rows.sort(key=key)
    counts = {t: sum(1 for x in rows if TIER_ORDER[x[4]] >= TIER_ORDER[t]) for t in ('T1', 'T2', 'T3')}
    lines = [
        '# COMPAT',
        '',
        'One row per ROM. Regenerated by `make sweep` (`tools/sweep/compat.py`); hand-edit only the',
        '**priority** column (A anchor, P1..Pn playable targets, S speed stress). Tiers',
        '(PS2EMU_PROMPT_PHASE2.md §3): T1 title/main menu, T2 the player has control (one scripted input',
        'changes the world, two checkpoints), T3 36,000 frames of scripted play past T2. A tier counts only',
        'from a `tests/regress/<id>/checkpoints.json` checkpoint tagged `"tier"` whose PNG was looked at.',
        '',
        f'**Totals:** {counts["T1"]}/{len(rows)} at T1 or better, {counts["T2"]}/{len(rows)} at T2 or better, '
        f'{counts["T3"]}/{len(rows)} at T3.',
        '',
        '| id | title | priority | tier target | tier reached | last checkpoint frame | blocker | commit | last sweep |',
        '|---|---|---|---|---|---|---|---|---|',
    ]
    for row in rows:
        lines.append('| ' + ' | '.join(row) + ' |')
    with open(args.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'wrote {args.out}: {len(rows)} ROMs, T1+ {counts["T1"]}, T2+ {counts["T2"]}, T3 {counts["T3"]}')


if __name__ == '__main__':
    sys.exit(main())
