# Toolchain

EE/IOP cross compilers come from the `ps2dev/ps2dev` Docker image (see `compose.yaml`, service `ps2dev`).

| Target | Compiler | Version |
|---|---|---|
| EE | `mips64r5900el-ps2-elf-gcc` | 15.2.0 |
| IOP | `mipsel-none-elf-gcc` | 15.2.0 |

`PS2DEV=/usr/local/ps2dev`, `PS2SDK=$PS2DEV/ps2sdk`. `make mips` rebuilds `tests/mips/bin/`.

Fallbacks in order: build ps2toolchain from source; in-repo instruction encoder for hand-assembled tests.
