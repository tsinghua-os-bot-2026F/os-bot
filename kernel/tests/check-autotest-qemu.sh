#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tools="$PWD/.build-tools"
export PATH="$tools/usr/bin:$tools/usr/sbin:$tools/riscv64-linux-musl-cross/bin:$PATH"
disk="$tools/autotest-qemu.img"
fat="$disk@@1048576"
boot_log="$tools/autotest-qemu.log"
cpu=${CAMERA_QEMU_CPU:-thead-c906}
cp "${1:-camera-board-test/chenlongos-camera-autotest-v2.img}" "$disk"

read_boot() { LD_LIBRARY_PATH="$tools/usr/lib/x86_64-linux-gnu" mtype -i "$fat" "::$1"; }
boot() {
    if ! timeout 60 qemu-system-riscv64 -machine virt -cpu "$cpu" -m 512M -nographic -no-reboot \
        -kernel "$tools/starryos-sd-export-qemu.bin" -append 'root=/dev/vda2 rw console=ttyS0,115200' \
        -device virtio-blk-pci,drive=disk0 -drive "if=none,id=disk0,format=raw,file=$disk" \
        > "$boot_log" 2>&1; then
        tail -100 "$boot_log" >&2
        return 1
    fi
    tail -18 "$boot_log"
}
check_no_camera() {
    read_boot "$1/READY.TXT" | tee "$tools/autotest-qemu-ready.txt" | grep -x 'result=CAPTURE_FAILED'
    read_boot "$1/FRAMES.CSV" | grep -x 'attempt,latency_ns,returned,errno'
    read_boot "$1/TEST.TXT" | grep 'cvi-usb-camera0'
    read_boot "$1/KERNEL.LOG" > "$tools/autotest-qemu-kernel.txt"
    grep -F '  mounting partition ' "$tools/autotest-qemu-kernel.txt"
    if read_boot "$1/UNMOUNT.TXT" >/dev/null 2>&1; then
        echo "BOOT did not unmount" >&2
        return 1
    fi
}
boot
check_no_camera RUN0001
boot
check_no_camera RUN0002
check_no_camera RUN0001
dd if="$disk" of="$tools/autotest-qemu.fat" bs=1M skip=1 count=60 status=none
fsck.fat -n "$tools/autotest-qemu.fat"
echo 'Verified FAT output survives shutdown and two boots keep separate run directories.'
