#!/bin/sh
set -eu
img=${1:?usage: inspect_rootfs.sh IMAGE}
root=/tmp/osbot-rootfs.img
dd if="$img" of="$root" bs=1M skip=61 count=100 status=none
for p in /usr/bin/starry-run-case-tests /usr/bin/chenlongos-init /etc/init.d/chenlongos-akars /root/run.sh /etc/init.d/starry-pinmux /etc/init.d/starry-akars /etc/init.d/starry-sync; do
    echo "===== $p ====="
    debugfs -R "cat $p" "$root" 2>&1 | head -100 || true
done
echo "===== /root/akars.toml tail ====="
debugfs -R "cat /root/akars.toml" "$root" 2>&1 | tail -12
echo "===== /dev ====="
debugfs -R "ls -l /dev" "$root" 2>&1
echo "===== /etc/init.d ====="
debugfs -R "ls -l /etc/init.d" "$root" 2>&1
echo "===== /root ====="
debugfs -R "ls -l /root" "$root" 2>&1
echo "===== /etc ====="
debugfs -R "ls -l /etc" "$root" 2>&1
