# Linux amd64 build image for macOS hosts (Apple Silicon via colima + Rosetta).
# Put the extracted JieLi toolchain next to this file before building:
#   jieli-linux-toolchains-20260730.1/  (from https://pkgman.jieliapp.com/s/linux-toolchain)
# Wine runs the vendor Windows packers (lz4_packet.exe, isd_download.exe), see wine-shim.sh.
FROM --platform=linux/amd64 debian:bookworm-slim
RUN dpkg --add-architecture i386 && apt-get update && \
    apt-get install -y --no-install-recommends make coreutils python3 wine wine32:i386 && \
    rm -rf /var/lib/apt/lists/*
COPY jieli-linux-toolchains-20260730.1/ /opt/jieli/
ENV WINEDEBUG=-all WINEPREFIX=/opt/wineprefix
RUN wineboot -i >/dev/null 2>&1 || true; ls /opt/jieli/q32s/bin/clang
