#!/usr/bin/env bash
# Exercise the real target binary, startup, failure paths and export in QEMU.
# The released image is opened read-only. Stock QEMU cannot run th.vsetvli
# from the card's xthead musl, so only a throwaway copy uses generic RV64 musl.
set -euo pipefail
image=$(realpath "${1:?pass an akars-selfcheck image}")
cd "$(dirname "$0")/.."
tools="$PWD/.build-tools"
export PATH="$tools/usr/bin:$tools/usr/sbin:$tools/riscv64-linux-musl-cross/bin:$PATH"
scratch=$(mktemp -d "$tools/r4-qemu.XXXXXX")
trap 'rm -rf "$scratch"' EXIT
disk="$scratch/disk.img"
root="$scratch/root.ext4"
[[ -f "$image" && $(stat -c%s "$image") == 171966464 ]]
cp "$image" "$disk"
dd if="$disk" of="$root" bs=1M skip=61 count=100 status=none
debugfs -R 'cat /usr/bin/starry-run-case-tests' "$root" 2>/dev/null >"$scratch/hook"
if cmp -s scripts/akars-field.sh "$scratch/hook"; then
    prefix=FLD
    log=CHECK60.LOG
    exit_field=check_exit
else
    cmp scripts/akars-selfcheck.sh "$scratch/hook"
    prefix=AKR
    log=AKARS.LOG
    exit_field=akars_exit
fi
libc=$(riscv64-linux-musl-gcc -print-file-name=libc.so)
test -f "$libc"
debugfs -w -R "rm /lib/libc.so" "$root"
debugfs -w -R "write \"$libc\" /lib/libc.so" "$root"
debugfs -w -R "set_inode_field /lib/libc.so mode 0100755" "$root"
debugfs -R 'cat /lib/libc.so' "$root" 2>/dev/null | cmp "$libc" -
e2fsck -fn "$root"
dd if="$root" of="$disk" bs=1M seek=61 conv=notrunc status=none

read_boot() {
    LD_LIBRARY_PATH="$tools/usr/lib/x86_64-linux-gnu" mtype -i "$disk@@1048576" "::$1"
}
for index in 1 2; do
    if ! timeout 60 qemu-system-riscv64 -machine virt -cpu thead-c906 -m 512M -nographic -no-reboot \
        -kernel "$tools/starryos-sd-export-qemu.bin" -append 'root=/dev/vda2 rw console=ttyS0,115200' \
        -device virtio-blk-pci,drive=disk0 -drive "if=none,id=disk0,format=raw,file=$disk" \
        >"$scratch/qemu.log" 2>&1; then
        tail -30 "$scratch/qemu.log"
        exit 1
    fi
    run=${prefix}000$index
    if [[ "$prefix" == FLD ]]; then
        read_boot "$run/HASH.LOG"
        read_boot "$run/AKARS.TOM" | cmp ../akars/profiles/01-safe-baseline.toml -
    fi
    read_boot "$run/$log" | tee "$scratch/$run.log"
    read_boot "$run/READY.TXT" | tee "$scratch/status"
    grep -Fxq 'result=FAILED' "$scratch/status"
    grep -Fxq "$exit_field=1" "$scratch/status"
    if [[ "$prefix" == FLD ]]; then
        grep -Fxq 'hash_exit=0' "$scratch/status"
        grep -Fxq 'soak_exit=SKIPPED' "$scratch/status"
        grep -Fxq 'vision_exit=SKIPPED' "$scratch/status"
    fi
    grep -Fxq 'snapshot_exit=0' "$scratch/status"
    grep -Fxq '[config] loaded /root/akars.toml' "$scratch/$run.log"
    grep -Fq 'TPU device /dev/cvi-tpu0 is missing' "$scratch/$run.log"
    grep -Fxq '[selfcheck] RESULT: 4 FAILURE(S)' "$scratch/$run.log"
    for device in cvi-usb-camera0 ttyS1 ttyS2; do
        grep -Fq "/dev/$device" "$scratch/$run.log"
    done
    read_boot "$run/KERNEL.LOG" > "$scratch/klog"
    if grep -Eq 'SIGILL|SIGABRT|kernel panic' "$scratch/klog" || \
        read_boot "$run/UNMOUNT.TXT" >/dev/null 2>&1; then
        exit 1
    fi
done
read_boot "${prefix}0001/$log" | cmp "$scratch/${prefix}0001.log" -
dd if="$disk" of="$scratch/fat" bs=1M skip=1 count=60 status=none
fsck.fat -n "$scratch/fat"
dd if="$disk" of="$root" bs=1M skip=61 count=100 status=none
# Shutdown syncs the live root. Replay the journal on this private extract
# before a read-only full scan, so skipped recovery cannot mask an issue.
e2fsck -p -E journal_only "$root"
e2fsck -fn "$root"
echo 'PASS: QEMU generic musl only. Two no-device failures reported and archived.'
