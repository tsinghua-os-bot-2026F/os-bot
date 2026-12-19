#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source <(tr -d '\r' < scripts/env.sh)
: "${AKARS_TOOLCHAIN_DIR:?set the extracted Xuantie directory}"
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$AKARS_CC"
export CC_riscv64gc_unknown_linux_musl="$AKARS_CC"
export AR_riscv64gc_unknown_linux_musl="$AKARS_AR"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-race-target}"
if [[ "${AKARS_CACHE_SDK:-0}" == 1 ]]; then
    # Stage on the same filesystem so concurrent uploads only see a complete SDK.
    mkdir -p "$CARGO_TARGET_DIR/akars-sdk"
    cache=$(mktemp -d "$CARGO_TARGET_DIR/akars-sdk/.stage.XXXXXX")
else
    cache=$(mktemp -d)
fi
trap 'rm -rf -- "$cache"' EXIT
output="${AKARS_OUTPUT_DIR:-target/race-handoff}"
mkdir -p "$output"
sdk_commit=$(git -C toolchains/tpu-sdk-sg200x rev-parse HEAD)
export AKARS_TPU_SDK_DIR="$cache/sdk"
# build.rs tracks the SDK path. A stable path avoids relinking on profile-only uploads.
if [[ "${AKARS_CACHE_SDK:-0}" == 1 ]]; then
    export AKARS_TPU_SDK_DIR="$CARGO_TARGET_DIR/akars-sdk/$sdk_commit"
fi
if [[ ! -d "$AKARS_TPU_SDK_DIR" ]]; then
    mkdir "$cache/sdk"
    git -C toolchains/tpu-sdk-sg200x archive "$sdk_commit" include lib | tar -xf - -C "$cache/sdk"
    if [[ "$AKARS_TPU_SDK_DIR" != "$cache/sdk" ]]; then
        mv -Tn "$cache/sdk" "$AKARS_TPU_SDK_DIR"
    fi
fi
cargo +stable build --release --locked --target "$AKARS_TARGET" --bin akars
if [[ "${AKARS_BUILD_ROUTE_BENCH:-0}" == 1 ]]; then
    cargo +stable build --release --locked --target "$AKARS_TARGET" --example route_bench --example map_frames --example encoder_latency
    for example in route_bench map_frames encoder_latency; do
        install -m 755 "$CARGO_TARGET_DIR/$AKARS_TARGET/release/examples/$example" "$output/$example"
    done
    (cd "$output" && sha256sum encoder_latency > encoder_latency.sha256)
fi
if [[ "${AKARS_BUILD_REPLAY_TESTS:-0}" == 1 ]]; then
    cargo +stable test --release --locked --target "$AKARS_TARGET" --no-run \
        --lib --test round6 --example map_frames --message-format=json-render-diagnostics > "$cache/artifacts.jsonl"
    replay="$output/replay"
    mkdir -p "$replay/akars/profiles" "$replay/docs/image-1"
    python3 - "$cache/artifacts.jsonl" "$replay/akars" <<'PY'
import json
import shutil
import sys
from pathlib import Path

tests = {('lib', 'akars'): 'test-p0', ('test', 'round6'): 'test-r6', ('example', 'map_frames'): 'test-images'}
with open(sys.argv[1], encoding='utf-8') as stream:
    for line in stream:
        artifact = json.loads(line)
        if artifact['reason'] != 'compiler-artifact' or not artifact['profile']['test'] or not artifact['executable']:
            continue
        target = artifact['target']
        output = tests.pop((target['kind'][0], target['name']), None)
        if output:
            shutil.copy(artifact['executable'], Path(sys.argv[2]) / output)
if tests:
    raise SystemExit(f'Missing test executables: {tests}')
PY
    cp profiles/{01-safe-baseline,04-map-observe,05-map-smart,06-p0,07-p1,08-p2,09-p3}.toml "$replay/akars/profiles/"
    cp --parents calibration/field-data/map-observe-20261213/field-{86137229,b0b4d4be}/static-samples.csv "$replay/akars/"
    cp ../docs/image-1/K{90,60,30,min}.jpg "$replay/docs/image-1/"
    (cd "$replay" && find akars docs -type f -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)
fi
binary="$CARGO_TARGET_DIR/$AKARS_TARGET/release/akars"
readelf -h -l -d "$binary" | grep -E 'Machine:|interpreter:|NEEDED'
install -m 755 "$binary" "$output/akars"
sha256sum "$output/akars"
