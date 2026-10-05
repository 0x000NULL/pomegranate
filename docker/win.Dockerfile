# Windows cross build of ps2emu.exe (M6, DECISIONS #57d): mingw-w64 (posix
# thread model) + SDL3's official mingw development release (DECISIONS
# #107), pinned by version and sha256. `make win` on the host runs `make
# win` in here; the Linux `build` image stays the gate and is not derived
# from this one. The base image is pinned by digest (ubuntu:24.04, 2026-10-03).
# glslang-tools compiles the GPU GS's shaders (M12, DECISIONS #111); the exe
# opens vulkan-1.dll at run time, so nothing Vulkan is linked.
FROM ubuntu:24.04@sha256:534baea6a22c03a63003dbc8dbe78fe34bc0d7e595d9a9dc9834884ff530eb55
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        g++-mingw-w64-x86-64-posix gcc-mingw-w64-x86-64-posix binutils-mingw-w64-x86-64 \
        cmake ninja-build make ccache curl ca-certificates glslang-tools \
    && rm -rf /var/lib/apt/lists/*

ARG SDL3_VERSION=3.4.18
ARG SDL3_SHA256=049b9dd711e3fb3f8d84feb998dfec54a75e17cf539c4a80ff4d058d839771cf
RUN curl -fsSL -o /tmp/sdl3.tar.gz \
        https://github.com/libsdl-org/SDL/releases/download/release-${SDL3_VERSION}/SDL3-devel-${SDL3_VERSION}-mingw.tar.gz \
    && echo "${SDL3_SHA256}  /tmp/sdl3.tar.gz" | sha256sum -c - \
    && mkdir -p /tmp/sdl3 && tar xzf /tmp/sdl3.tar.gz -C /tmp/sdl3 \
    && mv /tmp/sdl3/SDL3-${SDL3_VERSION}/x86_64-w64-mingw32 /opt/sdl3 \
    && rm -rf /tmp/sdl3 /tmp/sdl3.tar.gz
ENV CCACHE_DIR=/root/.cache/ccache
WORKDIR /work
