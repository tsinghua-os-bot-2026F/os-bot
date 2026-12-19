#!/usr/bin/env bash
# Run the real field hook, BusyBox, FAT exporter and manual service with
# synthetic command outputs. Only the scratch guest sees the fixture.
set -euo pipefail
image=$(realpath "$1")
cd "$(dirname "$0")/.."
tools="$PWD/.build-tools"
export PATH="$tools/usr/bin:$tools/usr/sbin:$tools/riscv64-linux-musl-cross/bin:$PATH"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
disk="$work/fixture.img"
root="$work/root.ext4"
hook=/usr/bin/starry-run-case-tests
[[ -f "$image" && $(stat -c%s "$image") == 171966464 ]]
cp "$image" "$disk"
dd if="$disk" of="$root" bs=1M skip=61 count=100 status=none
debugfs -R "cat $hook" "$root" 2>/dev/null | cmp scripts/akars-field.sh -
riscv64-linux-musl-gcc -std=c11 -Wall -Wextra -Werror -static -Os -s tests/field-fixture.c -o "$work/akars"
printf '#!/bin/ash\nexit 0\n' > "$work/pinmux"
debugfs -R 'cat /root/payload.sha256' "$root" 2>/dev/null |
    sed "1s/^[0-9a-f]*/$(sha256sum "$work/akars" | cut -d' ' -f1)/" > "$work/checksums"
replace() {
    debugfs -w -R "rm $1" "$root"
    debugfs -w -R "write \"$2\" $1" "$root"
    debugfs -w -R "set_inode_field $1 mode 0100755" "$root"
    debugfs -R "cat $1" "$root" 2>/dev/null | cmp "$2" -
}
replace /root/akars "$work/akars"
replace /etc/init.d/starry-pinmux "$work/pinmux"
replace /root/payload.sha256 "$work/checksums"
# Inject only the flags that a tester would put on BOOT. In manual mode
# exercise start/status/stop and verify SIGTERM reached the same process.
cat > "$work/manual" <<'EOF'
set -e
svc=/etc/init.d/chenlongos-akars
for i in 1 2 3; do
    trace=/tmp/T0$i.csv
    AKARS_TRACE="$trace" sh /root/run.sh
    sleep 1
    cat /root/akars-boot.log
    sh "$svc" status
    grep -Fxq ready "$trace"
    if sh /root/save-run.sh "T0$i"; then exit 1; fi
    sh "$svc" stop
    if sh "$svc" status; then exit 1; fi
    grep -Fxq stopped "$trace"
    sh /root/save-run.sh "T0$i"
    if sh /root/save-run.sh "T0$i"; then exit 1; fi
    echo "SIGNAL-OK $i"
done
exec sh /root/save-run.sh --poweroff
EOF
export LD_LIBRARY_PATH="$tools/usr/lib/x86_64-linux-gnu"
read_boot() { mtype -i "$disk@@1048576" "::$1"; }
diagnostics() {
    tail -28 "$work/guest.log"
    mdir -i "$disk@@1048576" "::$run/"
    read_boot "$run/HSV.LOG" || true
    read_boot "$run/DET0.LOG" || true
}
trap diagnostics ERR
for mode in standard long static manual; do
    flag=
    case "$mode" in
        standard) run=FLD0001; seconds=60 ;;
        long) run=FLD0002; seconds=600; flag=SOAK600.TXT ;;
        static) run=FLD0003; flag=STATIC.TXT ;;
        manual) flag=MANUAL.TXT ;;
    esac
    # Use an isolated copy of the unbooted ext4 on each pass.
    if [[ "$mode" == manual ]]; then
        sed '/^    exit 0$/r '"$work/manual" scripts/akars-field.sh > "$work/hook"
        sed -i '/^    exit 0$/d' "$work/hook"
        grep -q 'SIGNAL-OK' "$work/hook"
        replace "$hook" "$work/hook"
    fi
    if [[ -n "$flag" ]]; then
        echo "$mode" > "$work/marker"
        mcopy -i "$disk@@1048576" "$work/marker" "::$flag"
    fi
    dd if="$root" of="$disk" bs=1M seek=61 conv=notrunc status=none
    if ! timeout 35 qemu-system-riscv64 -machine virt -cpu thead-c906 -m 512M -nographic -no-reboot \
        -kernel "$tools/starryos-sd-export-qemu.bin" -append 'root=/dev/vda2 rw console=ttyS0,115200' \
        -device virtio-blk-pci,drive=disk0 -drive "if=none,id=disk0,format=raw,file=$disk" \
        >"$work/guest.log" 2>&1; then
        tail -45 "$work/guest.log"
        exit 1
    fi
    if [[ "$mode" == manual ]]; then
        grep -F 'SIGNAL-OK' "$work/guest.log"
        test "$(grep -c 'SIGNAL-OK' "$work/guest.log")" -eq 3
        for i in 1 2 3; do
            read_boot "T0$i/T0$i.CSV" | grep -Fxq stopped
            read_boot "T0$i/READY.TXT" | grep -Fxq 'result=ARCHIVED'
        done
        break
    fi
    read_boot "$run/READY.TXT" | tee "$work/status"
    grep -Fxq "mode=$mode" "$work/status"
    grep -Fxq 'review_warnings=0' "$work/status"
    if [[ "$mode" == static ]]; then
        grep -Fxq 'result=CAPTURED' "$work/status"
        grep -Fxq 'check_exit=SKIPPED' "$work/status"
    else
        grep -Fxq 'result=PASSED' "$work/status"
        read_boot "$run/SOAK$seconds.LOG" | grep -Fx "fixture_seconds=$seconds"
    fi
    for i in 0 1 2; do
        read_boot "$run/IMG$i.JPG" | grep -Fxq fixture-image
        read_boot "$run/BOX$i.JPG" | grep -Fxq fixture-annotated
        read_boot "$run/DET$i.LOG" | grep -Fq synthetic
    done
    if [[ -n "$flag" ]]; then mdel -i "$disk@@1048576" "::$flag"; fi
done
dd if="$disk" of="$work/boot.fat" bs=1M skip=1 count=60 status=none
fsck.fat -n "$work/boot.fat"
echo 'PASS: field fixture only. No real sensor, driving or timing measurements.'
