#!/bin/ash
# Unattended, stationary field test. BOOT contains flags only, never commands.
set -u
export LC_ALL=C
exporter=/root/camera-export
model=/root/yolov8n_tennis_v4.cvimodel
boot=
for part in /boot /partition; do
    if [ -f "$part/starryos.uimg" ]; then
        boot=$part
        break
    fi
done
fail() {
    echo "FIELD: $*" >&2
    exec "$exporter" poweroff
}
[ -n "$boot" ] || fail 'BOOT missing'
cd /root || fail 'cannot enter /root'
if [ -f "$boot/MANUAL.TXT" ]; then
    /etc/init.d/starry-pinmux || fail 'pinmux failed'
    echo 'FIELD manual standby. No automatic test or motion.'
    exit 0
fi

mode=standard
soak=60
if [ -f "$boot/STATIC.TXT" ]; then
    mode=static
    soak=0
elif [ -f "$boot/SOAK600.TXT" ]; then
    mode=long
    soak=600
fi
index=1
while [ "$index" -le 9999 ]; do
    run="$boot/$(printf 'FLD%04d' "$index")"
    if [ ! -e "$run" ]; then
        mkdir "$run" || fail 'cannot create run directory'
        break
    fi
    index=$((index+1))
done
[ "$index" -le 9999 ] || fail 'no free run directory'
stage=$(mktemp -d /tmp/field.XXXXXX) || fail 'mktemp failed'
status=READY.TXT
put() {
    "$exporter" put "$stage/$1" "$run/$1" || status=ERROR.TXT
}
printf 'kernel=sd-export-jpu-v3-r4\nprofile=01-safe-baseline\nmode=%s\nsoak_secs=%s\n' \
    "$mode" "$soak" > "$stage/START.TXT"
put START.TXT
[ "$status" = READY.TXT ] || fail 'cannot publish START'

/bin/busybox sha256sum -c /root/payload.sha256 > "$stage/HASH.LOG" 2>&1
hash_rc=$?
put HASH.LOG
"$exporter" put /root/payload.sha256 "$run/HASH.TXT" || status=ERROR.TXT
"$exporter" put /root/akars.toml "$run/AKARS.TOM" || status=ERROR.TXT
pinmux=SKIPPED
check=SKIPPED
stress=SKIPPED
vision=SKIPPED
result=FAILED
review=0

# Collect diagnostics even when UART routing fails. A failed check cannot
# authorize a soak. No frame retry is allowed to hide an error.
healthy() {
    grep -Fq '[config] loaded /root/akars.toml' "$1" &&
    grep -q '640x360 .*connected=true' "$1" &&
    grep -q 'camera latency: .*failed=0 .*ge_1s=0 ' "$1" &&
    grep -q 'camera kernel diag: .* recov=0 jpu_reset=0 ' "$1" &&
    grep -Fq '[OK] TPU (' "$1" &&
    grep -Fq 'CMD_INIT acknowledged' "$1" &&
    grep -Fq 'PRAD servo2 pulse=' "$1" &&
    grep -Fxq '[selfcheck] RESULT: ALL CORE CHECKS PASSED' "$1"
}
check_log() {
    put "$1"
    if ! grep -q 'camera latency: .* over_250ms=0 ' "$stage/$1" ||
       ! grep -q 'camera kernel diag: .* invalid=0 ' "$stage/$1" ||
       grep -Fq '[WARN]' "$stage/$1"; then
        review=1
    fi
    healthy "$stage/$1"
}
photos() {
    "$exporter" run 60 /root/akars capture "$stage/IMG.jpg" --bucket --burst 3 \
        --interval-ms 250 > "$stage/HSV.LOG" 2>&1
    rc=$?
    put HSV.LOG
    [ "$rc" -eq 0 ] || return "$rc"
    grep -Fq 'burst complete: saved 3/3' "$stage/HSV.LOG" || return 1
    for i in 0 1 2; do
        src="$stage/IMG_000$i.jpg"
        # The guest may report st_size=0 on populated tmpfs files. Check
        # actual bytes in the exporter, just as for the annotated output.
        "$exporter" put-nonempty "$src" "$run/IMG$i.JPG" || { status=ERROR.TXT; return 1; }
        "$exporter" run 60 /root/akars detect "$model" "$src" --out "$stage/BOX$i.JPG" \
            > "$stage/DET$i.LOG" 2>&1
        rc=$?
        put "DET$i.LOG"
        [ "$rc" -eq 0 ] || return "$rc"
        "$exporter" put-nonempty "$stage/BOX$i.JPG" "$run/BOX$i.JPG" || { status=ERROR.TXT; return 1; }
    done
}

if [ "$hash_rc" -eq 0 ] && [ "$status" = READY.TXT ]; then
    if [ "$mode" != static ]; then
        /etc/init.d/starry-pinmux > "$stage/PINMUX.LOG" 2>&1
        pinmux=$?
        put PINMUX.LOG
        "$exporter" run 120 /root/akars selfcheck "$model" --frames 60 \
            > "$stage/CHECK60.LOG" 2>&1
        check=$?
        if check_log CHECK60.LOG && [ "$check" -eq 0 ] && [ "$pinmux" -eq 0 ] &&
           [ "$status" = READY.TXT ]; then
            "$exporter" run "$((soak+180))" /root/akars selfcheck "$model" \
                --frames 200 --soak-secs "$soak" > "$stage/SOAK$soak.LOG" 2>&1
            stress=$?
            if check_log "SOAK$soak.LOG" && [ "$stress" -eq 0 ]; then
                result=PASSED
            fi
        fi
    fi
    if [ "$mode" = static ] || [ "$result" = PASSED ]; then
        photos
        vision=$?
        if [ "$vision" -ne 0 ]; then
            result=FAILED
        elif [ "$mode" = static ]; then
            result=CAPTURED
        fi
    fi
fi
"$exporter" snapshot > "$stage/KERNEL.LOG" 2>&1
snapshot=$?
put KERNEL.LOG
[ "$snapshot" -eq 0 ] || status=ERROR.TXT
[ "$status" = READY.TXT ] || result=FAILED
for code in "$check" "$stress" "$vision"; do
    [ "$code" != 124 ] || result=TIMED_OUT
done
{
    printf 'mode=%s\nresult=%s\nreview_warnings=%s\n' "$mode" "$result" "$review"
    printf 'hash_exit=%s\npinmux_exit=%s\ncheck_exit=%s\n' "$hash_rc" "$pinmux" "$check"
    printf 'soak_exit=%s\nvision_exit=%s\nsnapshot_exit=%s\n' "$stress" "$vision" "$snapshot"
} > "$stage/$status"
"$exporter" put "$stage/$status" "$run/$status" || fail 'cannot publish status'
echo "FIELD $mode $result"
if ! "$exporter" unmount "$boot"; then
    echo 'BOOT unmount failed' > "$stage/UNMOUNT.TXT"
    put UNMOUNT.TXT
fi
exec "$exporter" poweroff
