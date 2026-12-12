#!/usr/bin/env bash
set -euo pipefail

variant="$1"
output_dir="${CAMERA_OUTPUT_DIR:-../sg2002-camera-builds}"
image=target/riscv64gc-unknown-linux-musl/release/starryos.uimg

test -s "$image"
header="$(mkimage -l "$image")"
printf '%s\n' "$header"
grep -Eq 'Load Address:[[:space:]]+0x80200000' <<< "$header"
grep -Eq 'Entry Point:[[:space:]]+0x80200000' <<< "$header"
grep -Eq 'Architecture:[[:space:]]+RISC-V' <<< "$header"
mkdir -p "$output_dir"
cp "$image" "$output_dir/starryos-$variant.uimg"
sha256sum "$output_dir/starryos-$variant.uimg"
