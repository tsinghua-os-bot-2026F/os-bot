#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
"$HOME/.cargo/bin/rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="sg2002-camera-jpu-v3"' \
    tests/test-camera-recovery.rs -o .build-tools/test-camera-recovery
.build-tools/test-camera-recovery --nocapture --test-threads=1 | tee .build-tools/camera-v3-tests.log
grep -Fq 'cvi-camera jpu-v3: jpeg=2 aligned_256=1 retries=1 recovered=1' .build-tools/camera-v3-tests.log
"$HOME/.cargo/bin/rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="sg2002-camera-jpu-v3"' --cfg 'feature="sg2002-camera-jpu-v3-r2"' \
    tests/test-camera-recovery.rs -o .build-tools/test-camera-recovery-r2
.build-tools/test-camera-recovery-r2 --nocapture --test-threads=1 | tee .build-tools/camera-r2-tests.log
grep -Fq 'cvi-camera jpu-v3-r2: jpeg=2 aligned_256=1 retries=1 recovered=1 jpeg_bytes=8219 same_fid=3 uvc_err=2' \
    .build-tools/camera-r2-tests.log
"$HOME/.cargo/bin/rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="sg2002-camera-jpu-v3"' --cfg 'feature="sg2002-camera-jpu-v3-r2"' \
    --cfg 'feature="sg2002-camera-jpu-v3-r3"' tests/test-camera-recovery.rs -o .build-tools/test-camera-recovery-r3
.build-tools/test-camera-recovery-r3 --nocapture --test-threads=1 | tee .build-tools/camera-r3-tests.log
grep -Fq 'cvi-camera jpu-v3-r3: jpeg=2 aligned_256=1 retries=1 recovered=1 jpeg_bytes=8219 same_fid=3 uvc_err=2' \
    .build-tools/camera-r3-tests.log
"$HOME/.cargo/bin/rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="sg2002-camera-jpu-v3"' --cfg 'feature="sg2002-camera-jpu-v3-r2"' \
    --cfg 'feature="sg2002-camera-jpu-v3-r3"' --cfg 'feature="sg2002-camera-jpu-v3-r4"' \
    tests/test-camera-recovery.rs -o .build-tools/test-camera-recovery-r4
.build-tools/test-camera-recovery-r4 --nocapture --test-threads=1 | tee .build-tools/camera-r4-tests.log
grep -Fq 'cvi-camera jpu-v3-r4: jpeg=2 aligned_256=1 retries=1 recovered=1 jpeg_bytes=8219 same_fid=3 uvc_err=2' \
    .build-tools/camera-r4-tests.log
bash tests/run-camera-fixtures.sh
