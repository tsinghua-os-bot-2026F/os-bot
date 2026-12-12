#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
"$HOME/.cargo/bin/rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="sg2002-camera-jpu-v3"' \
    tests/test-camera-recovery.rs -o .build-tools/test-camera-recovery
.build-tools/test-camera-recovery --nocapture --test-threads=1 | tee .build-tools/camera-v3-tests.log
grep -Fq 'cvi-camera jpu-v3: jpeg=2 aligned_256=1 retries=1 recovered=1' .build-tools/camera-v3-tests.log
bash tests/run-camera-fixtures.sh
