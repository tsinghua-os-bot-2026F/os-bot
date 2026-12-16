#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="$HOME/.cargo/bin:$PATH"
export AKARS_TOOLCHAIN_DIR="${AKARS_TOOLCHAIN_DIR:-$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0}"
source <(tr -d '\r' < scripts/env.sh)
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-race-target}"
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$AKARS_CC"
export CC_riscv64gc_unknown_linux_musl="$AKARS_CC" AR_riscv64gc_unknown_linux_musl="$AKARS_AR"
sdk=$(mktemp -d)
trap 'rm -rf -- "$sdk"' EXIT
git -C toolchains/tpu-sdk-sg200x archive HEAD include lib | tar xf - -C "$sdk"
export AKARS_TPU_SDK_DIR="$sdk"
cargo +stable build --offline --release --locked --target "$AKARS_TARGET" --example board_view
mkdir -p target/camera-board
install -m 755 "$CARGO_TARGET_DIR/$AKARS_TARGET/release/examples/board_view" target/camera-board/board_view
(cd target/camera-board && sha256sum board_view > board_view.sha256)
