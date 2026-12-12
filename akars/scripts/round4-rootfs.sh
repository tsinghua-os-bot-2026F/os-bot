#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
artifact="$repo/target/round4/candidate"
base="$repo/../aka00-rootfs.img"
m384="$repo/target/round4/model/cv181x-384x224/tennis384-raw.cvimodel"
m320="$repo/target/round4/model/cv181x-320x192/tennis320-raw.cvimodel"
m512="$repo/target/round3/candidate/tennis512-raw.cvimodel"
init_script="$repo/scripts/round4-chenlongos-akars.init"
switch_script="$repo/scripts/switch-mode.sh"

[[ -f "$base" && -f "$artifact/akars" && -f "$m384" && -f "$m320" && -f "$m512" ]]
[[ -f "$init_script" && -f "$switch_script" ]]
[[ -f profiles/01-safe-baseline.toml && -f profiles/02-prelim-fast.toml && -f profiles/03-finals-10ball.toml ]]

mkdir -p "$artifact"
cp "$m384" "$artifact/tennis384-raw.cvimodel"
cp "$m320" "$artifact/tennis320-raw.cvimodel"
cp "$m512" "$artifact/tennis512-raw.cvimodel"
cp "$switch_script" "$artifact/switch-mode.sh"
cp "$init_script" "$artifact/chenlongos-akars"
sed -i 's/\r$//' "$artifact/switch-mode.sh" "$artifact/chenlongos-akars"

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
cp "$artifact/tennis384-raw.cvimodel" "$tmp/tennis384-raw.cvimodel"
cp "$artifact/tennis320-raw.cvimodel" "$tmp/tennis320-raw.cvimodel"
cp "$artifact/tennis512-raw.cvimodel" "$tmp/tennis512-raw.cvimodel"
cp "$artifact/switch-mode.sh" "$tmp/switch-mode.sh"
cp "$artifact/chenlongos-akars" "$tmp/chenlongos-akars"
sed -i 's/\r$//' "$tmp/akars.toml" "$tmp/01-safe-baseline.toml" "$tmp/02-prelim-fast.toml" "$tmp/03-finals-10ball.toml"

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
write tennis384-raw.cvimodel /root/tennis384-raw.cvimodel
set_inode_field /root/tennis384-raw.cvimodel mode 0100644
write tennis320-raw.cvimodel /root/tennis320-raw.cvimodel
set_inode_field /root/tennis320-raw.cvimodel mode 0100644
write tennis512-raw.cvimodel /root/tennis512-raw.cvimodel
set_inode_field /root/tennis512-raw.cvimodel mode 0100644
symlink /root/active.cvimodel yolov8n_tennis_v4.cvimodel
write switch-mode.sh /root/switch-mode.sh
set_inode_field /root/switch-mode.sh mode 0100755
rm /etc/init.d/chenlongos-akars
write chenlongos-akars /etc/init.d/chenlongos-akars
set_inode_field /etc/init.d/chenlongos-akars mode 0100755
dump /root/akars verify-bin
dump /root/akars.toml verify-config
dump /root/profiles/02-prelim-fast.toml verify-p2
dump /root/profiles/03-finals-10ball.toml verify-p3
dump /root/tennis384-raw.cvimodel verify-m384
dump /root/tennis320-raw.cvimodel verify-m320
dump /root/tennis512-raw.cvimodel verify-m512
dump /root/switch-mode.sh verify-switch
dump /etc/init.d/chenlongos-akars verify-init
EOF
)

cmp "$artifact/akars" "$tmp/verify-bin"
cmp "$tmp/akars.toml" "$tmp/verify-config"
cmp "$tmp/02-prelim-fast.toml" "$tmp/verify-p2"
cmp "$tmp/03-finals-10ball.toml" "$tmp/verify-p3"
cmp "$artifact/tennis384-raw.cvimodel" "$tmp/verify-m384"
cmp "$artifact/tennis320-raw.cvimodel" "$tmp/verify-m320"
cmp "$artifact/tennis512-raw.cvimodel" "$tmp/verify-m512"
cmp "$artifact/switch-mode.sh" "$tmp/verify-switch"
cmp "$artifact/chenlongos-akars" "$tmp/verify-init"

debugfs -R 'stat /root/akars' "$image" 2>/dev/null | grep -E 'Mode: +0755'
debugfs -R 'stat /root/switch-mode.sh' "$image" 2>/dev/null | grep -E 'Mode: +0755'
debugfs -R 'stat /etc/init.d/chenlongos-akars' "$image" 2>/dev/null | grep -E 'Mode: +0755'
debugfs -R 'stat /root/yolov8n_tennis_v4.cvimodel' "$image" 2>/dev/null | grep -E 'Type: regular'
debugfs -R 'stat /root/active.cvimodel' "$image" 2>/dev/null | grep -E 'Type: symlink'
debugfs -R 'stat /root/active.cvimodel' "$image" 2>/dev/null | grep -F 'yolov8n_tennis_v4.cvimodel'
e2fsck -fn "$image"
[[ "$(sha256sum "$base")" == "$src_hash" ]]
mv "$image" "$artifact/aka00-round4-p2.ext4"
cp "$tmp/akars.toml" "$artifact/akars.toml"
echo "=== Round 4 ext4 rootfs verified ==="
debugfs -R 'stats' "$artifact/aka00-round4-p2.ext4" 2>/dev/null | grep -E 'Block count|Free blocks|Free inodes'
