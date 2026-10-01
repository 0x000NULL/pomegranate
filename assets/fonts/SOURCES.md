# Fonts (SIL Open Font License 1.1)

Static instances, because stb_truetype cannot select a variable-font axis
(docs/gui/DESIGN.md "Type"). Fetched 2026-10-01; the licence of each family
sits beside its files and ships with the app (DECISIONS #94).

| file | role | source |
|---|---|---|
| ArchivoExtraCondensed-Black.ttf | Display | github.com/Omnibus-Type/Archivo `fonts/ttf/` (master) |
| Archivo-SemiBold.ttf, Archivo-Bold.ttf | Interface, Label | same |
| SourceSerif4-Regular.ttf | Reading | github.com/adobe-fonts/source-serif `TTF/` (release) |
| IBMPlexMono-{Regular,Medium,SemiBold}.ttf | Data | github.com/google/fonts `ofl/ibmplexmono/` (main) |

Archivo's ExtraCondensed instance is width 62, the design's ~66 (DESIGN.md
allows the static instance).
