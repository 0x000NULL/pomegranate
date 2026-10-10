# Local patches to libchdr

The tree is upstream `rtissera/libchdr` at `UPSTREAM_COMMIT`, plus the
changes below (DECISIONS #143). Each is marked `ps2emu:` in the source.
Re-apply them, or drop the ones upstream has taken, on the next bump.

All of them reject crafted CHD files that crash the reader:

- `src/libchdr_chd.c` `hunk_read_into_memory`:
  - v5 `COMPRESSION_SELF` and v3/v4 `V34_MAP_ENTRY_TYPE_SELF_HUNK` must
    name an earlier hunk. A hunk that names itself, or a later one that
    names it back, recursed until the stack ran out.
  - v3/v4 `V34_MAP_ENTRY_TYPE_PARENT_HUNK` with no parent open returns
    `CHDERR_REQUIRES_PARENT`, as the v5 path does, instead of
    dereferencing NULL.
  - v3/v4 `V34_MAP_ENTRY_TYPE_MINI` needs `hunkbytes >= 8` for its
    8-byte pattern.
  - an unknown v5 map entry type is an error, not success with the
    output left untouched.
- `src/libchdr_codec_avhuff.c` `avhuff_codec_decompress`:
  - the output size is computed in 64 bits; `2 * width * height` wrapped
    in 32 bits, passed the size check, and the decoder then wrote far
    past the hunk buffer.
  - the input-size check includes the metadata bytes.
  - raw (tree-less) audio reads only the channel's declared bytes.
- `src/libchdr_codec_flac.c` `flac_codec_decompress`: `complen == 0` is an
  error (`complen - 1` wrapped).

ps2emu also refuses, before libchdr reads a hunk (`src/disc/image_chd.cpp`):
codecs no disc image uses (AVHuff above all), hunks over 1 MB, and more
than 99 tracks.
