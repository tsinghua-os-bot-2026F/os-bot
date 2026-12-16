#!/usr/bin/env bash
set -euo pipefail
base=$(cd "$(dirname "$0")" && pwd)
kernel="$base/../../kernel"
work=$(realpath "${WS_C_BUILD:-$HOME/workstream-c}")
camera="$work/tgoskits/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera"
grep -q 'sg2002-camera-jpu-v3-r3' "$work/tgoskits/os/StarryOS/configs/board/aka-00-sg2002.toml"
export PATH="$HOME/.cargo/bin:$PATH"
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
cd "$scratch"
mkdir -p src/camera vendor .build-tools
cp -r "$kernel/tests" "$kernel/camera-board-test" .
cp -r "$kernel/src/jpu" "$kernel/src/elf" src/
cp "$camera/"{profile,recovery}.rs src/camera/
ln -s "$work/sg200x-bsp" vendor/sg200x-bsp
ln -s "$work/tgoskits" tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72
git apply --no-index --whitespace=error "$base/r3-fixtures.patch"
bash tests/run.sh host
bash tests/run.sh mmio
bash tests/run.sh storage
