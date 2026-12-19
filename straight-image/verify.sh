#!/usr/bin/env bash
# Verify the assembled straight-line image without touching the base image.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/.." && pwd)
base=${BASE_IMAGE:-"$repo/kernel/chenlongos-original-0.1.0.img"}
out=${OUT_DIR:-"$here/out"}
img="$out/aka00-straight.img"

test -f "$img"
echo "=== sizes ==="
stat -c '%n %s bytes' "$base" "$img"

echo "=== boot prefix and disk tail unchanged ==="
cmp -n 63963136 "$base" "$img"
cmp -i 168820736:168820736 "$base" "$img"
echo 'prefix/tail: identical'

echo "=== extract and check rootfs ==="
python3 "$here/image.py" extract "$img" "$out/verify-rootfs.img"
e2fsck -fn "$out/verify-rootfs.img"
sha256sum "$out/rootfs.img" "$out/verify-rootfs.img"

echo "=== required files ==="
debugfs -R 'stat /root/straight' "$out/verify-rootfs.img" 2>/dev/null | grep -E 'Type: regular|Mode: +0755|Size:'
debugfs -R 'stat /etc/init.d/starry-akars' "$out/verify-rootfs.img" 2>/dev/null | grep -E 'Type: regular|Mode: +0755'
debugfs -R 'cat /etc/init.d/starry-akars' "$out/verify-rootfs.img" 2>/dev/null
debugfs -R 'ls -l /root' "$out/verify-rootfs.img" 2>/dev/null

echo "=== binary readback ==="
rm -f /tmp/straight.verify
debugfs -R 'dump /root/straight /tmp/straight.verify' "$out/verify-rootfs.img" >/dev/null 2>&1
cmp "$out/straight" /tmp/straight.verify
file /tmp/straight.verify
readelf -h /tmp/straight.verify | grep -E 'Class:|Type:|Machine:'

echo "=== app removed ==="
if debugfs -R 'stat /root/akars' "$out/verify-rootfs.img" 2>/dev/null | grep -q 'Inode:'; then
    echo 'ERROR: /root/akars still present' >&2
    exit 1
fi
if debugfs -R 'stat /root/yolov8n_tennis_v4.cvimodel' "$out/verify-rootfs.img" 2>/dev/null | grep -q 'Inode:'; then
    echo 'ERROR: model still present' >&2
    exit 1
fi
echo 'akars app/model absent'

echo "=== output hash ==="
sha256sum "$img"
echo '=== verified ==='
