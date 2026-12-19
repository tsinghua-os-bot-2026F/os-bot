#!/usr/bin/env bash
# Build a minimal AKA-00 full-card image that drives both wheels straight on boot.
# Run inside WSL Debian from anywhere; paths are derived from this script.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/.." && pwd)
base=${BASE_IMAGE:-"$repo/kernel/chenlongos-original-0.1.0.img"}
out=${OUT_DIR:-"$here/out"}
cc=${CC:-"$repo/kernel/.build-tools/riscv64-linux-musl-cross/bin/riscv64-linux-musl-gcc"}

mkdir -p "$out"
echo '=== 1. compile straight ==='
"$cc" -static -no-pie -Os -s -Wall -Wextra -march=rv64gc -mabi=lp64d \
    -o "$out/straight" "$here/straight.c"
file "$out/straight"
readelf -h "$out/straight" | grep -E 'Class:|Machine:|Type:'

echo '=== 2. extract rootfs ==='
python3 "$here/image.py" extract "$base" "$out/rootfs.img"
e2fsck -fn "$out/rootfs.img"

echo '=== 3. replace boot service and remove the unused app ==='
for path in /etc/init.d/starry-akars /root/akars /root/akars.toml \
            /root/yolov8n_tennis_v4.cvimodel; do
    debugfs -w -R "rm $path" "$out/rootfs.img" >/dev/null 2>&1 || true
done
debugfs -w -R "write $here/starry-akars /etc/init.d/starry-akars" "$out/rootfs.img" >/dev/null
debugfs -w -R 'set_inode_field /etc/init.d/starry-akars mode 0100755' "$out/rootfs.img" >/dev/null
debugfs -w -R "write $out/straight /root/straight" "$out/rootfs.img" >/dev/null
debugfs -w -R 'set_inode_field /root/straight mode 0100755' "$out/rootfs.img" >/dev/null

echo '=== 4. verify rootfs ==='
debugfs -R 'stat /root/straight' "$out/rootfs.img" 2>/dev/null | grep -E 'Type: regular|Mode: +0755'
debugfs -R 'stat /etc/init.d/starry-akars' "$out/rootfs.img" 2>/dev/null | grep -E 'Type: regular|Mode: +0755'
debugfs -R 'cat /etc/init.d/starry-akars' "$out/rootfs.img" 2>/dev/null | grep -F './straight'
if debugfs -R 'stat /root/akars' "$out/rootfs.img" 2>/dev/null | grep -q 'Inode:'; then
    echo 'old /root/akars still present' >&2
    exit 1
fi
e2fsck -fn "$out/rootfs.img"

echo '=== 5. assemble full-card image ==='
python3 "$here/image.py" inject "$base" "$out/rootfs.img" "$out/aka00-straight.img"
sha256sum "$out/aka00-straight.img" | tee "$out/aka00-straight.img.sha256"
echo '=== done ==='
