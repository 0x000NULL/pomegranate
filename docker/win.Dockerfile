# Windows cross build of ps2emu.exe (M6, DECISIONS #57d): mingw-w64 (posix
# thread model) + SDL2's official mingw development release, pinned by
# version and sha256. `make win` on the host runs `make win` in here; the
# Linux `build` image stays the gate and is not derived from this one.
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        g++-mingw-w64-x86-64-posix gcc-mingw-w64-x86-64-posix binutils-mingw-w64-x86-64 \
        cmake ninja-build make ccache curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

ARG SDL2_VERSION=2.32.10
ARG SDL2_SHA256=83a5d74012311edc3c0d40ea6faecbe57ad692aa033fa5dc273cc937e3938ff2
RUN curl -fsSL -o /tmp/sdl2.tar.gz \
        https://github.com/libsdl-org/SDL/releases/download/release-${SDL2_VERSION}/SDL2-devel-${SDL2_VERSION}-mingw.tar.gz \
    && echo "${SDL2_SHA256}  /tmp/sdl2.tar.gz" | sha256sum -c - \
    && mkdir -p /tmp/sdl2 && tar xzf /tmp/sdl2.tar.gz -C /tmp/sdl2 \
    && mv /tmp/sdl2/SDL2-${SDL2_VERSION}/x86_64-w64-mingw32 /opt/sdl2 \
    && rm -rf /tmp/sdl2 /tmp/sdl2.tar.gz
ENV CCACHE_DIR=/root/.cache/ccache
WORKDIR /work
