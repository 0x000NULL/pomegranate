# psdevwiki PS2 - offline reference copy

A local copy of <https://www.psdevwiki.com/ps2/>, one of the sources the
clean-room rules allow (see `PS2EMU_PROMPT.md` §1). It is a reference copy
only. Everything in this directory except this README is gitignored, the same
way `roms/` is, because it is third-party content.

## Layout

| path | what |
|---|---|
| `_export/` | the Special:Export XML dump(s), saved by hand |
| `pages/<Title>.wiki` | raw wikitext, one file per page, with a header comment giving the source URL, revision and timestamp |
| `INDEX.md` | all pages grouped by `[[Category:...]]` |
| `REDIRECTS.md` | redirect titles and their targets |

The wikitext is kept verbatim, not converted to Markdown, so register tables
and bit layouts stay exact and can be grepped.

## Refreshing

The site is behind a Cloudflare challenge and its `robots.txt` disallows AI
crawlers, so the export is done by hand in a normal browser:

1. Open `https://www.psdevwiki.com/ps2/Special:AllPages` and copy the page
   titles (follow "Next page" if the list is paged).
2. Open `https://www.psdevwiki.com/ps2/Special:Export`, paste the titles one
   per line, tick **Include only the current revision**, and export.
3. Save the XML as `_export/psdevwiki-ps2-YYYY-MM-DD.xml`.
4. From the repo root, run:

   ```
   python tools/refs/psdevwiki_split.py docs/refs/psdevwiki/_export/*.xml
   ```

When several exports are passed, the newest revision of each title wins. Any
earlier `pages/` output is overwritten but not pruned, so delete `pages/`
first if titles have been renamed or removed on the wiki.
