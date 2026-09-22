# Linux build environment for ps2emu. All emulator builds and `make check`
# (ASan/UBSan) run here; the Windows host only drives docker compose.
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential g++-13 clang-18 lld-18 libclang-rt-18-dev cmake ninja-build make \
        python3 git ccache ca-certificates \
    && rm -rf /var/lib/apt/lists/* \
    && ln -sf /usr/bin/clang-18 /usr/local/bin/clang \
    && ln -sf /usr/bin/clang++-18 /usr/local/bin/clang++
ENV CCACHE_DIR=/root/.cache/ccache
WORKDIR /work
