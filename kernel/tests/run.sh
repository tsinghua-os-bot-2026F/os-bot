#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p .build-tools
case "${1:-host}" in
    host)
        "$HOME/.cargo/bin/rustc" +nightly-2026-05-28 --edition 2024 --test -D warnings \
            tests/test-elf-records.rs -o .build-tools/elf-records
        .build-tools/elf-records
        python3 -B tests/test-compare-runs.py -v
        bash tests/check-autotest-host.sh
        python3 tests/check-jpu-wait.py
        bash tests/check-camera-v3.sh
        ;;
    mmio)
        bash tests/check-jpu-mmio.sh
        ;;
    storage)
        bash tests/check-storage.sh
        ;;
    r4)
        bash tests/check-r4.sh
        ;;
    qemu)
        image="${2:-camera-board-test/chenlongos-camera-autotest-v3.img}"
        bash tests/check-camera-csv-qemu.sh "$image" "${3:-jpu-v3}"
        bash tests/check-autotest-qemu.sh "$image"
        ;;
    *) echo 'Usage: bash tests/run.sh [host|mmio|storage|r4|qemu [image [variant]]]' >&2; exit 2 ;;
esac
