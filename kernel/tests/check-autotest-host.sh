#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
scratch=$(mktemp -d "$PWD/.build-tools/check-autotest.XXXXXX")
trap 'rm -rf "$scratch"' EXIT

cc -std=c11 -Wall -Wextra -Werror -O2 camera-board-test/camera-export.c -o "$scratch/export"
cc -std=c11 -Wall -Wextra -Werror -O2 camera-board-test/capture-bench.c \
    tests/capture-bench-ioctl-mock.c -Wl,--wrap=ioctl -o "$scratch/bench"
touch "$scratch/camera"
"$scratch/export" run 2 "$scratch/bench" 5 1 "$scratch/camera" > "$scratch/samples.csv"
test "$(wc -l < "$scratch/samples.csv")" -eq 6
"$scratch/export" put "$scratch/samples.csv" "$scratch/copied.csv"
cmp "$scratch/samples.csv" "$scratch/copied.csv"
"$scratch/export" put-nonempty "$scratch/samples.csv" "$scratch/photo"
cmp "$scratch/samples.csv" "$scratch/photo"
if "$scratch/export" put-nonempty "$scratch/camera" "$scratch/empty"; then exit 1; fi
"$scratch/export" run 780 /bin/true
rc=0
"$scratch/export" run 1 /bin/sleep 10 || rc=$?
test "$rc" -eq 124
sh -n camera-board-test/camera-autotest.sh
sh -n scripts/akars-field.sh
