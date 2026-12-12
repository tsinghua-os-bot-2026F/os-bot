#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tools="$PWD/.build-tools"
export PATH="$tools/usr/bin:$tools/usr/sbin:$tools/riscv64-linux-musl-cross/bin:$PATH"
scratch=$(mktemp -d "$tools/check-camera-csv.XXXXXX")
trap 'rm -rf "$scratch"' EXIT
disk="$scratch/camera.img"
rootfs="$scratch/rootfs.ext4"
image=${1:-camera-board-test/chenlongos-camera-autotest-v2.img}
variant=${2:-}
cp "$image" "$disk"

# Keep the capture program, file export and guest filesystem real. Replace only
# the camera open and ioctl calls in the QEMU copy.
cat > "$scratch/mock-open.c" <<'EOF'
#include <fcntl.h>
int __real_open(const char *, int, ...);
int __wrap_open(const char *path, int flags, ...)
{
    (void)path;
    return __real_open("/dev/null", flags);
}
EOF
riscv64-linux-musl-gcc \
    -std=c11 -Os -Wall -Wextra -Werror -static -s camera-board-test/capture-bench.c \
    tests/capture-bench-ioctl-mock.c "$scratch/mock-open.c" \
    -Wl,--wrap=ioctl -Wl,--wrap=open -o "$scratch/capture-bench"
dd if="$disk" of="$rootfs" bs=1M skip=61 count=100 status=none
debugfs -w -R 'rm /root/capture-bench' "$rootfs"
debugfs -w -R "write $scratch/capture-bench /root/capture-bench" "$rootfs"
debugfs -w -R 'set_inode_field /root/capture-bench mode 0100755' "$rootfs"
if [ -n "${TEST_AUTORUN_HOOK:-}" ]; then
    debugfs -w -R 'rm /usr/bin/starry-run-case-tests' "$rootfs"
    debugfs -w -R "write $TEST_AUTORUN_HOOK /usr/bin/starry-run-case-tests" "$rootfs"
    debugfs -w -R 'set_inode_field /usr/bin/starry-run-case-tests mode 0100755' "$rootfs"
fi
dd if="$rootfs" of="$disk" bs=1M seek=61 conv=notrunc status=none

boot_log="$tools/camera-csv-qemu.log"
if ! timeout 60 qemu-system-riscv64 -machine virt -cpu thead-c906 -m 512M -nographic -no-reboot \
    -kernel "$tools/starryos-sd-export-qemu.bin" -append 'root=/dev/vda2 rw console=ttyS0,115200' \
    -device virtio-blk-pci,drive=disk0 -drive "if=none,id=disk0,format=raw,file=$disk" \
    > "$boot_log" 2>&1; then
    tail -60 "$boot_log" >&2
    exit 1
fi
read_boot() {
    LD_LIBRARY_PATH="$tools/usr/lib/x86_64-linux-gnu" mtype -i "$disk@@1048576" "::$1"
}
read_boot RUN0001/TEST.TXT
status=$(read_boot RUN0001/READY.TXT)
printf '%s\n' "$status"
if [ -n "$variant" ]; then
    read_boot RUN0001/START.TXT | grep -Fx "variant=$variant"
    grep -Fx "variant=$variant" <<< "$status"
fi
grep -qx 'csv_rows=1024' <<< "$status"
grep -qx 'csv_check_exit=0' <<< "$status"
grep -qx 'result=COMPLETE_WITH_ERRORS' <<< "$status"
read_boot RUN0001/FRAMES.CSV > "$tools/camera-csv-qemu.csv"
wc -cl "$tools/camera-csv-qemu.csv"
python3 -X utf8 camera-board-test/summarize-frames.py "$tools/camera-csv-qemu.csv"
test "$(wc -l < "$tools/camera-csv-qemu.csv")" -eq 1025
dd if="$disk" of="$scratch/boot.fat" bs=1M skip=1 count=60 status=none
fsck.fat -n "$scratch/boot.fat"
