#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p .build-tools
case "${1:-host}" in
    host)
        python3 -B tests/test-compare-runs.py -v
        bash tests/check-autotest-host.sh
        python3 tests/check-jpu-wait.py
        bash tests/check-camera-v3.sh
        ;;
    qemu)
        image="${2:-camera-board-test/chenlongos-camera-autotest-v3.img}"
        bash tests/check-camera-csv-qemu.sh "$image" jpu-v3
        bash tests/check-autotest-qemu.sh "$image"
        ;;
    *) echo 'Usage: bash tests/run.sh [host|qemu [v3.img]]' >&2; exit 2 ;;
esac
