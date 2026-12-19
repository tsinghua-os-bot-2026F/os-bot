#!/usr/bin/env bash
# Build on Linux/WSL. Only a verified whole-card file and its checksum are published.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
kernel="$repo/kernel"
base=$(realpath "${BASE_IMAGE:-$kernel/chenlongos-original-0.1.0.img}")
fit="$kernel/sg2002-camera-builds/starryos-sd-export-jpu-v3-r4.uimg"
out=$(realpath -m "${OUT_DIR:-$repo/delivery/aka00-straight}")
name=aka00-straight-3s.img
export PATH="$HOME/.cargo/bin:$kernel/.build-tools/usr/sbin:$PATH"
export LC_ALL=C
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cd "$work"

sh -n "$here/boot.sh"
if grep -q $'\r' "$here/boot.sh"; then echo 'boot.sh requires LF' >&2; exit 1; fi
rustc --edition=2021 --target riscv64gc-unknown-linux-musl -C linker=rust-lld \
    -C target-feature=+crt-static -C opt-level=s -C panic=abort -C strip=symbols \
    -D warnings "$here/main.rs" -o straight
file straight | grep 'RISC-V.*statically linked'

# Use the SD-export kernel so the stopped test can leave a Windows-readable log.
python3 "$kernel/scripts/make-akars-image.py" --base "$base" --kernel "$fit" --output stock.img
python3 "$kernel/scripts/verify-akars-image.py" stock.img --base "$base" --kernel "$fit"
python3 "$here/../image.py" extract stock.img root.ext4
hook=/usr/bin/starry-run-case-tests
unused=(/etc/init.d/starry-akars /root/akars /root/akars.toml /root/yolov8n_tennis_v4.cvimodel /root/AKA-00/aka-capp)
for path in "$hook" "${unused[@]}"; do
    debugfs -w -R "rm $path" root.ext4
done
cp "$here/boot.sh" boot.sh
for pair in "boot.sh $hook" "straight /root/straight"; do
    debugfs -w -R "write $pair" root.ext4
    debugfs -w -R "set_inode_field ${pair#* } mode 0100755" root.ext4
done
python3 "$here/../image.py" inject stock.img root.ext4 "$name"

# debugfs can report an error without setting its exit status. Check the final bytes.
python3 "$here/../image.py" extract "$name" check.ext4
cmp root.ext4 check.ext4
e2fsck -fn check.ext4
dd if="$name" of=boot.fat bs=1M skip=1 count=60 status=none
LD_LIBRARY_PATH="$kernel/.build-tools/usr/lib/x86_64-linux-gnu" fsck.fat -n boot.fat
for path in "$hook" /root/straight; do
    debugfs -R "stat $path" check.ext4 | grep -E 'Type: regular +Mode: +0755'
done
debugfs -R "cat $hook" check.ext4 | cmp "$here/boot.sh" -
debugfs -R 'cat /root/straight' check.ext4 | cmp straight -
for path in "${unused[@]}"; do
    debugfs -R "stat $path" check.ext4 2>&1 | grep -F 'File not found'
done
sha256sum "$name" >"$name.sha256"
mkdir -p "$out"
cp "$name" "$name.sha256" "$out/"
cp "$here/README.md" "$out/使用说明.md"
(cd "$out" && sha256sum -c "$name.sha256")
echo "$out/$name"
cat "$name.sha256"
