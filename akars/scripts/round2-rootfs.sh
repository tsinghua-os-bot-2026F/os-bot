#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
artifact="$repo/target/round2/candidate"
base="$repo/../aka00-rootfs.img"
[[ -f "$base" && -f "$artifact/akars" && -f profiles/race-card.toml ]]
mkdir -p "$artifact"
tmp=$(mktemp -d "$artifact/.rootfs.XXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
image="$tmp/rootfs.img"
cp "$base" "$image"
repair=0
e2fsck -fy "$image" || repair=$?
[[ $repair == 0 || $repair == 1 ]]
src_hash=$(sha256sum "$base")
cp "$artifact/akars" "$tmp/akars"
cp profiles/race-card.toml "$tmp/akars.toml"
(cd "$tmp" && debugfs -w -f /dev/stdin rootfs.img <<'EOF'
rm /root/akars
write akars /root/akars
set_inode_field /root/akars mode 0100755
rm /root/akars.toml
write akars.toml /root/akars.toml
set_inode_field /root/akars.toml mode 0100644
dump /root/akars verify-bin
dump /root/akars.toml verify-config
EOF
)
cmp "$artifact/akars" "$tmp/verify-bin"
cmp profiles/race-card.toml "$tmp/verify-config"
debugfs -R 'stat /root/akars' "$image" 2>/dev/null | grep -E 'Mode: +0755'
e2fsck -fn "$image"
[[ "$(sha256sum "$base")" == "$src_hash" ]]
mv "$image" "$artifact/aka00-round2-p2.ext4"
cp profiles/race-card.toml "$artifact/akars.toml"
(cd "$artifact" && sha256sum akars akars.toml aka00-round2-p2.ext4 > SHA256SUMS && sha256sum -c SHA256SUMS)
