# ps2dev cross toolchain plus GNU make (the upstream image ships none).
FROM ps2dev/ps2dev:latest
RUN apk add --no-cache make
WORKDIR /work
