#!/usr/bin/env python3
"""Split a psdevwiki Special:Export XML dump into one raw-wikitext file per
page, plus INDEX.md (pages by category) and REDIRECTS.md.

    python tools/refs/psdevwiki_split.py docs/refs/psdevwiki/_export/*.xml
        [--out docs/refs/psdevwiki]

The dump is fetched by hand in a browser (see docs/refs/psdevwiki/README.md);
this script never touches the network. Wikitext is kept verbatim so register
tables and bit layouts stay exact and greppable.
"""
import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from datetime import date

BASE_URL = 'https://www.psdevwiki.com/ps2/'
BAD_CHARS = re.compile(r'[\\/:*?"<>|\x00-\x1f]')
CATEGORY = re.compile(r'\[\[\s*Category\s*:\s*([^\]|]+)', re.IGNORECASE)
REDIRECT = re.compile(r'^\s*#REDIRECT\s*\[\[([^\]|#]+)', re.IGNORECASE)
RESERVED = {'CON', 'PRN', 'AUX', 'NUL', *(f'COM{i}' for i in range(1, 10)),
            *(f'LPT{i}' for i in range(1, 10))}


def local(tag):
    """Strip the MediaWiki export namespace, e.g. '{http://...}page' -> 'page'."""
    return tag.rsplit('}', 1)[-1]


def child(elem, name):
    for c in elem:
        if local(c.tag) == name:
            return c
    return None


def text_of(elem, name):
    c = child(elem, name)
    return c.text or '' if c is not None else ''


def safe_name(title, taken):
    name = BAD_CHARS.sub('_', title.replace(' ', '_')).rstrip('. ') or '_'
    if name.split('.')[0].upper() in RESERVED:
        name = '_' + name
    base, n = name, 2
    while name.lower() in taken:
        name = f'{base}~{n}'
        n += 1
    taken.add(name.lower())
    return name


def read_pages(paths):
    """Yield (title, ns, revid, timestamp, wikitext, redirect_target)."""
    for path in paths:
        for _, elem in ET.iterparse(path, events=('end',)):
            if local(elem.tag) != 'page':
                continue
            title = text_of(elem, 'title')
            ns = text_of(elem, 'ns') or '0'
            rev = child(elem, 'revision')
            revid = text_of(rev, 'id') if rev is not None else ''
            ts = text_of(rev, 'timestamp') if rev is not None else ''
            body = text_of(rev, 'text') if rev is not None else ''
            red = child(elem, 'redirect')
            target = red.get('title') if red is not None else None
            if target is None:
                m = REDIRECT.match(body)
                target = m.group(1).strip() if m else None
            yield title, ns, revid, ts, body, target
            elem.clear()


def md_link(label, href):
    return f'[{label.replace("]", chr(92) + "]")}](<{href}>)'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('xml', nargs='+', help='Special:Export XML file(s)')
    ap.add_argument('--out', default='docs/refs/psdevwiki')
    args = ap.parse_args()

    pages_dir = os.path.join(args.out, 'pages')
    os.makedirs(pages_dir, exist_ok=True)
    today = date.today().isoformat()

    # Keep the newest revision of each title across all exports.
    latest, total = {}, 0
    for page in read_pages(args.xml):
        total += 1
        if page[0] not in latest or page[3] > latest[page[0]][3]:
            latest[page[0]] = page

    taken, names = set(), {}
    by_cat = defaultdict(list)
    redirects = []
    for title, ns, revid, ts, body, target in sorted(latest.values()):
        if target:
            redirects.append((title, target))
            continue
        name = names[title] = safe_name(title, taken)
        url = BASE_URL + title.replace(' ', '_')
        header = (f'<!-- psdevwiki reference copy (not tracked in git)\n'
                  f'title: {title}\nsource: {url}\nrevision: {revid}\n'
                  f'timestamp: {ts}\nsplit: {today}\n-->\n')
        with open(os.path.join(pages_dir, name + '.wiki'), 'w',
                  encoding='utf-8', newline='\n') as f:
            f.write(header + body.rstrip('\n') + '\n')
        cats = sorted({c.strip() for c in CATEGORY.findall(body)}) or ['(uncategorized)']
        for c in cats:
            by_cat[c].append((title, name))

    written = len(names)
    with open(os.path.join(args.out, 'INDEX.md'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(f'# psdevwiki PS2 - offline index\n\nSplit {today} from '
                f'{", ".join(os.path.basename(p) for p in args.xml)}. '
                f'{written} pages, {len(redirects)} redirects '
                f'([REDIRECTS.md](REDIRECTS.md)).\n')
        for cat in sorted(by_cat, key=lambda c: (c == '(uncategorized)', c.lower())):
            f.write(f'\n## {cat}\n\n')
            for title, name in sorted(by_cat[cat], key=lambda p: p[0].lower()):
                f.write(f'- {md_link(title, "pages/" + name + ".wiki")}\n')

    with open(os.path.join(args.out, 'REDIRECTS.md'), 'w', encoding='utf-8', newline='\n') as f:
        f.write('# psdevwiki PS2 - redirects\n\n| from | to |\n|---|---|\n')
        for src, dst in sorted(redirects, key=lambda r: r[0].lower()):
            dst_cell = (md_link(dst, 'pages/' + names[dst] + '.wiki')
                        if dst in names else dst)
            f.write(f'| {src.replace("|", chr(92) + "|")} | {dst_cell} |\n')

    print(f'{total} <page> elements: {written} pages written, '
          f'{len(redirects)} redirects, {total - len(latest)} '
          f'duplicates skipped -> {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
