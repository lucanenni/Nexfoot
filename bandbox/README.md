# BandBox mode: development kit

Everything needed to rebuild, test and keep working on the BandBox mode
described in [BANDBOX.md](../BANDBOX.md). The firmware sources live in
`apps/spp_and_le/examples/trans_data/` as usual; this folder holds the host
side.

| Path | What |
|---|---|
| `build-env/` | Linux amd64 build image and Wine shim for macOS hosts |
| `test/` | host test of `md400_bandbox.c` (no pedal, no amp) |
| [NOTES.md](NOTES.md) | design decisions, hardware findings and pitfalls |

## Build on macOS (Apple Silicon)

The JieLi toolchain is Linux/Windows only and the packers are Windows
programs, so the build runs in an amd64 container (colima with Rosetta).
One build takes about 8 minutes.

1. Get the toolchain `jieli-linux-toolchains-20260730.1.tar.xz` from
   https://pkgman.jieliapp.com/s/linux-toolchain and extract it next to
   `build-env/Dockerfile` (it must be extracted whole: `q32s/bin` links into
   `common/bin`).
2. Build the image and fetch the SDK:

   ```sh
   colima start
   docker build --platform linux/amd64 -t nexfoot-jl:q32s-20260730 bandbox/build-env
   python3 tools/nexfoot.py check
   python3 tools/nexfoot.py bootstrap
   ```

3. Put the shim on `PATH` as `wine` and build:

   ```sh
   mkdir -p /tmp/nfbin && cp bandbox/build-env/wine-shim.sh /tmp/nfbin/wine
   export NEXFOOT_WORKSPACE="$(cd .. && pwd)/.$(basename "$PWD")-work"
   PATH=/tmp/nfbin:$PATH python3 tools/nexfoot.py build \
     --container nexfoot-jl:q32s-20260730 --version 1.0.1-bandbox-devN
   python3 tools/nexfoot.py inspect dist/nexfoot-1.0.1-bandbox-devN.nexfoot
   ```

   Expect 15-16 compiler warnings, all present in the stock build.
   The heap left for the BLE stack is `_MALLOC_SIZE` in
   `<workspace>/build/sdk/cpu/bd19/tools/sdk.map`: check it after any change
   that adds static RAM (see NOTES.md).

4. Flash with the pedal in UBOOT (hold power for two seconds at startup):

   ```sh
   sudo env DYLD_FALLBACK_LIBRARY_PATH=/opt/homebrew/lib .venv/bin/python \
     tools/nexfoot.py update dist/nexfoot-1.0.1-bandbox-devN.nexfoot --yes
   ```

   `sudo` detaches the macOS mass-storage driver; libusb comes from Homebrew.
   The updater saves a full flash backup first. If "runtime USB did not
   return" appears, look at the display: a build that does not boot is
   replaced by flashing a known good package the same way.

## Host test

```sh
bandbox/test/run.sh <path to a bandbox-midi-bridge checkout>
```

The test compiles `md400_bandbox.c` with stubs for the SDK and the display,
plays the amp side and checks every frame against the reference builders in
[bandbox-midi-bridge](https://github.com/lucanenni/bandbox-midi-bridge)
(`bandbox.h`, `effects.h`): preset, tuner, level, heartbeat, effect detail
parsing and toggles, looper, page navigation. It prints `ALL OK` on success.
It covers logic only: timing, RAM and the BLE stack need the pedal.
