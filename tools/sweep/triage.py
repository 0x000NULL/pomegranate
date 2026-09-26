#!/usr/bin/env python3
"""One compact block per ROM from a sweep directory (tools/sweep/sweep.py):
progress numbers, the last IOP events, the top counters, and (M8) the
hang-triage verdict line with its idle share and first hints.

    python3 tools/sweep/triage.py runs/sweep [--only SUBSTR]
"""
import os
import re
import sys


def main():
    root = sys.argv[1]
    only = sys.argv[3] if len(sys.argv) > 3 and sys.argv[2] == '--only' else ''
    for d in sorted(os.listdir(root)):
        p = os.path.join(root, d, 'latest.txt')
        if not os.path.exists(p) or (only and only.lower() not in d.lower()):
            continue
        text = open(p, encoding='utf-8', errors='replace').read().splitlines()
        kv = {}
        for line in text:
            m = re.match(r'^([a-z0-9_]+): ?(.*)$', line)
            if m:
                kv.setdefault(m.group(1), m.group(2))
        events, counters, lle = [], [], 0
        sect = None
        for line in text:
            if line.startswith('modules:'):
                sect = 'mod'
                continue
            if line.startswith('iop_events:'):
                sect = 'ev'
                continue
            if re.match(r'^[a-z_]+:', line) and not line.startswith(' '):
                sect = 'other'
            if sect == 'mod' and line.strip().endswith('lle'):
                lle += 1
            elif sect == 'ev' and line.startswith('  '):
                events.append(line.strip())
            if re.search(r'\b(STUB|UNIMPL|IMPORT-MISSING|IMPORT-UNIMPL|unimpl)\b', line):
                counters.append(line.strip())
        print(f"== {d} [{kv.get('boot_id','?')}] stop={kv.get('stop','?')} frames={kv.get('frames','?')} "
              f"pic={kv.get('first_nonblack_frame','?')} nonblack={kv.get('frames_nonblack','?')} "
              f"sectors={kv.get('cdvd_sectors_read','?')} opens={kv.get('fileio_opens','?')} binds={kv.get('rpc_binds','?')} "
              f"lle_mods={lle} ee_pc={kv.get('pc','?')} iop_pc={kv.get('iop_pc','?')} "
              f"idle={kv.get('idle_cycles','?')}/{kv.get('cycles','?')} prims={kv.get('gs_prims','?')}")
        for e in events[-4:]:
            print('   ev:', e[:150])
        for c in counters[:6]:
            print('   ct:', c[:150])
        # M8 hang triage (src/machine/triage.h): the verdict, the idle share
        # and the first few hints (unanswered RPCs, masked lines, ...).
        if 'triage' in kv:
            print(f"   triage: {kv['triage'][:300]}")
            if 'idle' in kv:
                print(f"   idle: {kv['idle']}")
            hints = [ln[len('triage_hint: '):] for ln in text if ln.startswith('triage_hint: ')]
            for h in hints[:4]:
                print('   hint:', h[:150])


if __name__ == '__main__':
    main()
