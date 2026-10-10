#!/bin/sh
# Release archives (DECISIONS #99), run in the build container from /work:
#   sh tools/release/package.sh <version> <linux ps2emu> <windows dir>
# <linux ps2emu> is a `make gui` binary (SDL3 linked in statically), <windows
# dir> what `make win` left in runs/win (ps2emu.exe, SDL3.dll,
# libwinpthread-1.dll; nothing else is taken from it). Writes
# runs/release/dist/ps2emu-<v>-{windows-x64.zip,linux-x64.tar.gz} and SHA256SUMS.
set -eu
V=$1
LIN=$2
WIN=$3
# A stale build must not ship under this version's name.
[ "$("$LIN" --version)" = "ps2emu $V" ] || { echo "package.sh: $LIN is not ps2emu $V" >&2; exit 1; }
grep -aqF "$V" "$WIN/ps2emu.exe" || { echo "package.sh: $WIN/ps2emu.exe is not $V" >&2; exit 1; }
OUT=runs/release/dist
rm -rf "$OUT"
mkdir -p "$OUT"

stage() {  # stage <dir> <platform>: README, notices and licenses
    mkdir -p "$1/licenses"
    sed -e "s/@VERSION@/$V/" -e "s/@PLATFORM@/$2/" tools/release/README.txt > "$1/README.txt"
    cp tools/release/THIRD-PARTY-NOTICES.txt "$1/"
    cp third_party/libchdr/LICENSE.txt "$1/licenses/libchdr-LICENSE.txt"
    cp third_party/libchdr/deps/lzma-26.02/LICENSE "$1/licenses/lzma-LICENSE"
    cp third_party/SDL_GameControllerDB/LICENSE "$1/licenses/SDL_GameControllerDB-LICENSE"
    cp third_party/Vulkan-Headers/LICENSE.md "$1/licenses/Vulkan-Headers-LICENSE.md"
    cp assets/fonts/Archivo-OFL.txt assets/fonts/IBMPlexMono-OFL.txt \
       assets/fonts/SourceSerif4-LICENSE.md "$1/licenses/"
}

L=$OUT/ps2emu-$V-linux-x64
stage "$L" "Linux x86-64"
cp "$LIN" "$L/ps2emu"
strip "$L/ps2emu"
chmod 755 "$L/ps2emu"
tar -C "$OUT" --owner=0 --group=0 -czf "$L.tar.gz" "ps2emu-$V-linux-x64"

W=$OUT/ps2emu-$V-windows-x64
stage "$W" "Windows x64"
cp tools/release/mingw-w64-copyright.txt "$W/licenses/mingw-w64-copyright.txt"
cp "$WIN/ps2emu.exe" "$WIN/SDL3.dll" "$WIN/libwinpthread-1.dll" "$W/"
python3 - "$OUT" "ps2emu-$V-windows-x64" <<'EOF'
import os, sys, zipfile
out, name = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(os.path.join(out, name + '.zip'), 'w', zipfile.ZIP_DEFLATED) as z:
    for root, _, files in os.walk(os.path.join(out, name)):
        for f in sorted(files):
            p = os.path.join(root, f)
            z.write(p, os.path.relpath(p, out))
EOF

cd "$OUT"
sha256sum "ps2emu-$V-windows-x64.zip" "ps2emu-$V-linux-x64.tar.gz" > SHA256SUMS
cat SHA256SUMS
