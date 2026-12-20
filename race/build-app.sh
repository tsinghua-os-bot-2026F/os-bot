#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="${CARGO_HOME:-$HOME/.cargo}/bin:$PATH"
export AKARS_TOOLCHAIN_DIR="${AKARS_TOOLCHAIN_DIR:-$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0}"
case "${AKA_RACE_MODE:-p2}" in
    p2) export AKARS_OUTPUT_DIR="$PWD/race/build/app"; profile=08-p2; name=p2-race ;;
    p3) export AKARS_OUTPUT_DIR="$PWD/race/build/p3/app"
        export CARGO_TARGET_DIR="$HOME/.cache/akars-p3-race-target"
        profile=09-p3; name=p3-race ;;
    *) exit 2 ;;
esac
export CARGO_NET_OFFLINE=true AKARS_CACHE_SDK=1
export AKARS_BUILD_ROUTE_BENCH=0 AKARS_BUILD_REPLAY_TESTS=0
bash akars/scripts/race-cross.sh
# Use the selected profile each time, with a race-only top-level switch.
{ echo 'race_recovery = true'; cat "akars/profiles/$profile.toml"; } > "$AKARS_OUTPUT_DIR/$name.toml"
cd "$AKARS_OUTPUT_DIR"
sha256sum akars $name.toml > SHA256SUMS
