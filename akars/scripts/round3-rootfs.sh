#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
artifact="$repo/target/round3/candidate"
base="$repo/../aka00-rootfs.img"
model="$artifact/tennis512-raw.cvimodel"
[[ -f "$base" && -f "$artifact/akars" && -f "$model" ]]
[[ -f profiles/01-safe-baseline.toml && -f profiles/02-prelim-fast.toml && -f profiles/03-finals-10ball.toml ]]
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
cp profiles/01-safe-baseline.toml "$tmp/akars.toml"
cp profiles/01-safe-baseline.toml "$tmp/01-safe-baseline.toml"
cp profiles/02-prelim-fast.toml "$tmp/02-prelim-fast.toml"
cp profiles/03-finals-10ball.toml "$tmp/03-finals-10ball.toml"
cp "$model" "$tmp/tennis512-raw.cvimodel"

(cd "$tmp" && debugfs -w -f /dev/stdin rootfs.img <<'EOF'
rm /root/akars
write akars /root/akars
set_inode_field /root/akars mode 0100755
rm /root/akars.toml
write akars.toml /root/akars.toml
set_inode_field /root/akars.toml mode 0100644
mkdir /root/profiles
write 01-safe-baseline.toml /root/profiles/01-safe-baseline.toml
set_inode_field /root/profiles/01-safe-baseline.toml mode 0100644
write 02-prelim-fast.toml /root/profiles/02-prelim-fast.toml
set_inode_field /root/profiles/02-prelim-fast.toml mode 0100644
write 03-finals-10ball.toml /root/profiles/03-finals-10ball.toml
set_inode_field /root/profiles/03-finals-10ball.toml mode 0100644
write tennis512-raw.cvimodel /root/tennis512-raw.cvimodel
set_inode_field /root/tennis512-raw.cvimodel mode 0100644
dump /root/akars verify-bin
dump /root/akars.toml verify-config
dump /root/profiles/02-prelim-fast.toml verify-p2
dump /root/profiles/03-finals-10ball.toml verify-p3
dump /root/tennis512-raw.cvimodel verify-model
EOF
)

cmp "$artifact/akars" "$tmp/verify-bin"
cmp profiles/01-safe-baseline.toml "$tmp/verify-config"
cmp profiles/02-prelim-fast.toml "$tmp/verify-p2"
cmp profiles/03-finals-10ball.toml "$tmp/verify-p3"
cmp "$model" "$tmp/verify-model"
debugfs -R 'stat /root/akars' "$image" 2>/dev/null | grep -E 'Mode: +0755'
debugfs -R 'stat /root/yolov8n_tennis_v4.cvimodel' "$image" 2>/dev/null | grep -E 'Type: regular'
e2fsck -fn "$image"
[[ "$(sha256sum "$base")" == "$src_hash" ]]
mv "$image" "$artifact/aka00-round3-p2.ext4"
cp profiles/01-safe-baseline.toml "$artifact/akars.toml"
(cd "$artifact" && sha256sum akars akars.toml tennis512-raw.cvimodel aka00-round3-p2.ext4 > SHA256SUMS && sha256sum -c SHA256SUMS)
