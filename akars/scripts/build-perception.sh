#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="$HOME/.cargo/bin:$PATH"
export AKARS_TOOLCHAIN_DIR="${AKARS_TOOLCHAIN_DIR:-$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0}"
source <(tr -d '\r' < scripts/env.sh)
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-race-target}"
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$AKARS_CC"
export CC_riscv64gc_unknown_linux_musl="$AKARS_CC"
export AR_riscv64gc_unknown_linux_musl="$AKARS_AR"
sdk=$(mktemp -d)
trap 'rm -rf -- "$sdk"' EXIT
git -C toolchains/tpu-sdk-sg200x archive HEAD include lib | tar xf - -C "$sdk"
export AKARS_TPU_SDK_DIR="$sdk"
cargo +stable build --offline --release --locked --target "$AKARS_TARGET" --bin akars --example perception_bench --example wheel_timeout
mkdir -p target/perception
release="$CARGO_TARGET_DIR/$AKARS_TARGET/release"
cp "$release/akars" "$release/examples/perception_bench" "$release/examples/wheel_timeout" target/perception/
if [[ ${PERCEPTION_BOARD_TESTS:-0} == 1 ]]; then
    cargo +stable test --offline --release --locked --target "$AKARS_TARGET" --lib --no-run --message-format=json-render-diagnostics > "$sdk/tests.jsonl"
    python3 - "$sdk/tests.jsonl" <<'PY'
import json
import shutil
import sys
with open(sys.argv[1]) as stream:
    binary, = [record["executable"] for line in stream if (record := json.loads(line)).get("executable") and record["profile"]["test"]]
shutil.copy(binary, "target/perception/board-tests")
PY
fi
