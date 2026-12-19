#!/bin/sh

# Invoked synchronously by the StarryOS init hook.
set -u
export LC_ALL=C
bench=/root/capture-bench
exporter=/root/camera-export
attempts=1024
warmup=256
limit=180
error_file=/root/camera-autotest-error.txt

boot=
for mount in /boot /partition; do
    if [ -f "$mount/AUTOTEST.TAG" ]; then
        marker=$(tr -d '\r' < "$mount/AUTOTEST.TAG")
        variant=${marker#AKA-00-SG2002 camera }
        case "$variant" in
            profile-baseline|dma-reuse|uvc-eoi|jpu-v3|jpu-v3-r2|jpu-v3-r3|jpu-v3-r4)
                boot=$mount
                break
                ;;
        esac
    fi
done
if [ -z "$boot" ]; then
    echo 'BOOT FAT32 partition with a recognized AUTOTEST.TAG was not found.' > "$error_file"
    "$exporter" snapshot >> "$error_file" 2>&1
    exec "$exporter" poweroff
fi

index=1
while [ "$index" -le 9999 ]; do
    run="$boot/$(printf 'RUN%04d' "$index")"
    if [ ! -e "$run" ] && mkdir "$run" 2>/dev/null; then
        break
    fi
    if [ ! -e "$run" ]; then
        echo "Cannot create $run on BOOT." > "$error_file"
        exec "$exporter" poweroff
    fi
    index=$((index + 1))
done
if [ "$index" -gt 9999 ]; then
    echo 'All BOOT run directories are in use.' > "$error_file"
    exec "$exporter" poweroff
fi

stage=$(mktemp -d /tmp/camera-test.XXXXXX) || exit 1
put() { "$exporter" put "$stage/$1" "$run/$1"; }

finish() {
    if ! "$exporter" unmount "$boot" 2>> "$error_file"; then
        printf 'BOOT unmount failed. Files were flushed individually.\n' > "$stage/UNMOUNT.TXT"
        put UNMOUNT.TXT
    fi
    rm -rf "$stage"
    exec "$exporter" poweroff
}

printf 'variant=%s\nattempts=%s\nwarmup=%s\ntimeout_seconds=%s\n' \
    "$variant" "$attempts" "$warmup" "$limit" > "$stage/START.TXT"
if ! put START.TXT; then
    echo "Cannot persist $run/START.TXT." > "$error_file"
    finish
fi

"$exporter" snapshot > "$stage/KBOOT.LOG" 2> "$stage/TEST.TXT"
boot_log_rc=$?
put KBOOT.LOG || boot_log_rc=1

"$exporter" run "$limit" "$bench" "$attempts" "$warmup" > "$stage/FRAMES.CSV" 2>> "$stage/TEST.TXT"
bench_rc=$?
csv_rc=0
csv_rows=0
# StarryOS can report a stale size for redirected tmpfs files. Read the
# contents before deciding whether the capture program emitted a CSV.
if csv_lines=$(wc -l < "$stage/FRAMES.CSV"); then
    if [ "$csv_lines" -eq 0 ]; then
        printf 'attempt,latency_ns,returned,errno\n' > "$stage/FRAMES.CSV" || csv_rc=1
        csv_lines=1
    fi
    csv_rows=$((csv_lines - 1))
else
    csv_rc=1
fi
sampled=$(sed -n 's/^success=[0-9][0-9]*\/\([0-9][0-9]*\) warmup_errors=.*$/\1/p' "$stage/TEST.TXT")
if { [ -n "$sampled" ] || [ "$bench_rc" -eq 0 ]; } && [ "$sampled" != "$csv_rows" ]; then
    printf 'CSV row count mismatch (benchmark=%s, CSV=%s).\n' "$sampled" "$csv_rows" >> "$stage/TEST.TXT"
    csv_rc=1
fi

"$exporter" snapshot > "$stage/KERNEL.LOG" 2>> "$stage/TEST.TXT"
log_rc=$?
grep -Ei 'sg200x_bsp::(usb|jpu)|cvi[-_]camera|uvc|\[jpu\]' "$stage/KERNEL.LOG" > "$stage/CAMERA.LOG"
grep_rc=$?

case "$bench_rc" in
    0) result=COMPLETE
       if ! grep -qx "success=$attempts/$attempts warmup_errors=0/$warmup" "$stage/TEST.TXT"; then
           result=COMPLETE_WITH_ERRORS
       fi ;;
    3|124) result=TIMED_OUT ;;
    *) result=CAPTURE_FAILED ;;
esac
export_rc=0
for file in FRAMES.CSV KERNEL.LOG CAMERA.LOG TEST.TXT; do
    put "$file" || export_rc=1
done
if [ "$csv_rc" -eq 0 ] && [ "$export_rc" -eq 0 ]; then
    if ! published_lines=$(wc -l < "$run/FRAMES.CSV") || [ "$published_lines" != "$csv_lines" ]; then
        csv_rc=1
    fi
fi
status_file=READY.TXT
if [ "$export_rc" -ne 0 ] || [ "$csv_rc" -ne 0 ] || [ "$log_rc" -ne 0 ] || [ "$grep_rc" -gt 1 ]; then
    status_file=ERROR.TXT
fi
printf 'variant=%s\nresult=%s\nbench_exit=%s\ncsv_rows=%s\ncsv_check_exit=%s\nboot_log_exit=%s\nkernel_log_exit=%s\nexport_exit=%s\n' \
    "$variant" "$result" "$bench_rc" "$csv_rows" "$csv_rc" "$boot_log_rc" "$log_rc" "$export_rc" > "$stage/$status_file"
put "$status_file"
finish
