#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source <(tr -d '\r' < scripts/env.sh)
: "${AKARS_TOOLCHAIN_DIR:?set the extracted Xuantie directory}"
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$AKARS_CC"
export CC_riscv64gc_unknown_linux_musl="$AKARS_CC"
export AR_riscv64gc_unknown_linux_musl="$AKARS_AR"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-race-target}"
cache=$(mktemp -d)
trap 'rm -rf -- "$cache"' EXIT
output="${AKARS_OUTPUT_DIR:-target/race-handoff}"
mkdir -p "$cache/sdk" "$output"
export AKARS_TPU_SDK_DIR="$cache/sdk"
git -C toolchains/tpu-sdk-sg200x archive HEAD include lib | tar -xf - -C "$AKARS_TPU_SDK_DIR"
cargo +stable build --release --locked --target "$AKARS_TARGET" --bin akars
binary="$CARGO_TARGET_DIR/$AKARS_TARGET/release/akars"
readelf -h -l -d "$binary" | grep -E 'Machine:|interpreter:|NEEDED'
install -m 755 "$binary" "$output/akars"
sha256sum "$output/akars"
