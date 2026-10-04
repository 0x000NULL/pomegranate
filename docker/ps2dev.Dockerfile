# ps2dev cross toolchain plus GNU make (the upstream image ships none).
# Pinned by digest: the ps2dev/ps2dev:latest that built the committed
# tests/mips/bin (image of 2026-09-22).
FROM ps2dev/ps2dev:latest@sha256:79c24d3762f5cfeee0beabeacc94480fe580d379d3e48a0bfbac681a8895daf6
RUN apk add --no-cache make
WORKDIR /work
