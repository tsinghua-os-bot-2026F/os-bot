#!/usr/bin/env bash
set -euo pipefail

python3 tests/prepare-camera-tests.py
rustc="$HOME/.cargo/bin/rustc"
"$rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    tests/test-camera-optimizations.rs -o .build-tools/test-camera-baseline
.build-tools/test-camera-baseline
"$rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="jpu-frame-buffer-reuse"' --cfg 'feature="uvc-eoi-on-boundary"' \
    tests/test-camera-optimizations.rs -o .build-tools/test-camera-optimizations
.build-tools/test-camera-optimizations
"$rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="jpu-frame-buffer-reuse"' --cfg 'feature="uvc-eoi-on-boundary"' \
    --cfg 'feature="uvc-soi-resync"' \
    tests/test-camera-optimizations.rs -o .build-tools/test-uvc-r2
.build-tools/test-uvc-r2 --test-threads=1
"$rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="jpu-frame-buffer-reuse"' --cfg 'feature="uvc-eoi-on-boundary"' \
    --cfg 'feature="uvc-soi-resync"' --cfg 'feature="uvc-packet-guard"' \
    tests/test-camera-optimizations.rs -o .build-tools/test-uvc-r4
.build-tools/test-uvc-r4 --test-threads=1
"$rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
    --cfg 'feature="jpu-stream-guard"' tests/test-jpu-stream.rs -o .build-tools/test-jpu-stream
.build-tools/test-jpu-stream

gcc -std=c11 -Wall -Wextra -Werror -O2 -Wl,--wrap=ioctl \
    camera-board-test/capture-bench.c tests/capture-bench-ioctl-mock.c \
    -o .build-tools/capture-bench-host
.build-tools/capture-bench-host 10 0 /dev/null > .build-tools/capture-bench-mock.csv
results="$(python3 camera-board-test/summarize-frames.py .build-tools/capture-bench-mock.csv)"
printf '%s\n' "$results"
grep -Fq 'success=4/10  longest_failure_burst=3  errno={5: 4, 90: 2}' <<< "$results"
