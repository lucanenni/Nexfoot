#!/bin/bash
# Put this on PATH as `wine`: `nexfoot.py build` calls wine for the vendor
# Windows packers; this runs them with Wine inside the build image, offline,
# with only the SDK stage mounted.
# NEXFOOT_WORKSPACE defaults to ../.<repo>-work, as in tools/nexfoot_paths.py.
STAGE="${NEXFOOT_STAGE:-${NEXFOOT_WORKSPACE:?set NEXFOOT_WORKSPACE or NEXFOOT_STAGE}/build/sdk}"
IMG="${NEXFOOT_IMAGE:-nexfoot-jl:q32s-20260730}"
args=(); for a in "$@"; do args+=("${a//$STAGE//workspace}"); done
wd="${PWD//$STAGE//workspace}"
exec docker run --rm --platform linux/amd64 --network none -e WINEDEBUG=-all \
  --mount type=bind,source="$STAGE",target=/workspace --workdir "$wd" "$IMG" wine "${args[@]}"
