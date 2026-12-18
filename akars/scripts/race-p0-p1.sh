#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
    --replay) export AKARS_BUILD_REPLAY_TESTS=1 ;;
    '') ;;
    *) echo 'usage: race-p0-p1.sh [--replay]' >&2; exit 2 ;;
esac
export CARGO_NET_OFFLINE=true
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-race-target}"
export AKARS_OUTPUT_DIR="${AKARS_OUTPUT_DIR:-target/round6/p0-p1}"
export AKARS_TOOLCHAIN_DIR="${AKARS_TOOLCHAIN_DIR:-$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0}"
export AKARS_BUILD_ROUTE_BENCH=1
python3 -B scripts/check_p01.py
bash scripts/race-cross.sh
install -m 644 profiles/06-p0.toml profiles/07-p1.toml profiles/08-p2.toml "$AKARS_OUTPUT_DIR/"
install -m 755 scripts/p01-field.sh "$AKARS_OUTPUT_DIR/"
cd "$AKARS_OUTPUT_DIR"
sha256sum akars route_bench map_frames 06-p0.toml 07-p1.toml 08-p2.toml p01-field.sh > SHA256SUMS
sha256sum -c SHA256SUMS
