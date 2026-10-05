# Linux build environment for ps2emu. All emulator builds and `make check`
# (ASan/UBSan) run here; the Windows host only drives docker compose. SDL3
# (DECISIONS #107; M11 #94): the check preset also builds the window, and its
# gui_smoke test drives it with SDL's dummy video and audio drivers. M12
# (DECISIONS #111): glslang-tools compiles the GPU GS's shaders; the Vulkan
# loader and Mesa's lavapipe (mesa-vulkan-drivers, a CPU Vulkan device) run
# the vulkan tests - there is no GPU in the container.
# The base image is pinned by digest (ubuntu:24.04, 2026-10-03).
FROM ubuntu:24.04@sha256:534baea6a22c03a63003dbc8dbe78fe34bc0d7e595d9a9dc9834884ff530eb55
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential g++-13 clang-18 lld-18 libclang-rt-18-dev cmake ninja-build make \
        python3 git ccache ca-certificates curl pkg-config \
        libasound2-dev libpulse-dev libpipewire-0.3-dev libdbus-1-dev libudev-dev \
        libx11-dev libxext-dev libxrandr-dev libxcursor-dev libxfixes-dev libxi-dev \
        libxss-dev libxtst-dev libxkbcommon-dev libwayland-dev wayland-protocols libdecor-0-dev \
        libdrm-dev libgbm-dev libegl-dev libgl-dev libgles-dev \
        glslang-tools libvulkan1 mesa-vulkan-drivers \
    && rm -rf /var/lib/apt/lists/* \
    && ln -sf /usr/bin/clang-18 /usr/local/bin/clang \
    && ln -sf /usr/bin/clang++-18 /usr/local/bin/clang++

# Ubuntu 24.04 has no SDL3 package: SDL's release tarball, pinned by version
# and sha256, built static only (its X11, Wayland and audio backends are
# loaded at run time, so the Linux ps2emu needs no SDL on the system).
ARG SDL3_VERSION=3.4.18
ARG SDL3_SHA256=9c75cf16330322c217dedd2e0609f1124f1b54b8633e763467b4684d0f4334a3
RUN curl -fsSL -o /tmp/sdl3.tar.gz \
        https://github.com/libsdl-org/SDL/releases/download/release-${SDL3_VERSION}/SDL3-${SDL3_VERSION}.tar.gz \
    && echo "${SDL3_SHA256}  /tmp/sdl3.tar.gz" | sha256sum -c - \
    && tar xzf /tmp/sdl3.tar.gz -C /tmp \
    && cmake -S /tmp/SDL3-${SDL3_VERSION} -B /tmp/sdl3-build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DSDL_SHARED=OFF -DSDL_STATIC=ON -DSDL_TESTS=OFF -DSDL_EXAMPLES=OFF \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DCMAKE_INSTALL_PREFIX=/usr/local \
    && ninja -C /tmp/sdl3-build install \
    && rm -rf /tmp/sdl3.tar.gz /tmp/SDL3-${SDL3_VERSION} /tmp/sdl3-build
ENV CCACHE_DIR=/root/.cache/ccache
WORKDIR /work
