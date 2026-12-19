#!/bin/ash
# Single foreground check. No hunt daemon or encoder calibration pulse.
set -u
export LC_ALL=C
exporter=/root/camera-export
boot=
for part in /boot /partition; do
    if [ -d "$part" ] && [ -f "$part/starryos.uimg" ]; then
        boot=$part
        break
    fi
done
fail() {
    echo "AKARS-R4: $*" >&2
    exec "$exporter" poweroff
}
[ -n "$boot" ] || fail 'BOOT missing'
index=1
while [ "$index" -le 9999 ]; do
    run="$boot/$(printf 'AKR%04d' "$index")"
    if [ ! -e "$run" ]; then
        mkdir "$run" || fail 'cannot create run directory'
        break
    fi
    index=$((index+1))
done
[ "$index" -le 9999 ] || fail 'no free run directory'
stage=$(mktemp -d /tmp/akars.XXXXXX) || fail 'mktemp failed'
put() { "$exporter" put "$stage/$1" "$run/$1"; }
printf 'kernel=jpu-v3-r4\nprofile=01-safe-baseline\nframes=200\nmode=selfcheck\n' > "$stage/START.TXT"
put START.TXT || fail 'cannot publish START'
cd /root || fail 'cannot enter /root'
/etc/init.d/starry-pinmux > "$stage/PINMUX.LOG" 2>&1
pinmux=$?
"$exporter" run 180 /root/akars selfcheck /root/yolov8n_tennis_v4.cvimodel \
    --config /root/akars.toml --motor /dev/ttyS1 --arm /dev/ttyS2 --frames 200 \
    > "$stage/AKARS.LOG" 2>&1
rc=$?
"$exporter" snapshot > "$stage/KERNEL.LOG" 2>&1
snapshot=$?
result=FAILED
if [ "$rc" -eq 0 ] && [ "$pinmux" -eq 0 ] && grep -Fq 'RESULT: ALL CORE CHECKS PASSED' "$stage/AKARS.LOG"; then
    result=PASSED
elif [ "$rc" -eq 124 ]; then
    result=TIMED_OUT
fi
status=READY.TXT
[ "$snapshot" -eq 0 ] || status=ERROR.TXT
for file in PINMUX.LOG AKARS.LOG KERNEL.LOG; do
    put "$file" || status=ERROR.TXT
done
printf 'result=%s\nakars_exit=%s\npinmux_exit=%s\nsnapshot_exit=%s\n' \
    "$result" "$rc" "$pinmux" "$snapshot" > "$stage/$status"
put "$status" || fail 'cannot publish status'
echo "AKARS-R4 $result exit=$rc"
if ! "$exporter" unmount "$boot"; then
    echo 'BOOT unmount failed' > "$stage/UNMOUNT.TXT"
    put UNMOUNT.TXT
fi
exec "$exporter" poweroff
