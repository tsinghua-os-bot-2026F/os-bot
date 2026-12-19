#!/bin/sh
# StarryOS invokes this file synchronously. /tmp is a fresh tmpfs each boot.
mkdir /tmp/straight-once || exit 0
log=/tmp/straight-once/result.txt
/root/straight </dev/null >"$log" 2>&1
rc=$?
echo "exit_code=$rc" >>"$log"
cat "$log"

# Only touch the SD card after the driver has closed the motor port.
for boot in /boot /partition; do
    [ -f "$boot/starryos.uimg" ] || continue
    n=1
    while [ "$n" -le 9999 ]; do
        path="$boot/$(printf 'STR%04d.TXT' "$n")"
        if [ ! -e "$path" ]; then
            cat "$log" >"$path" || exit 1
            sync
            umount "$boot" || echo "Could not unmount $boot" >&2
            exit "$rc"
        fi
        n=$((n + 1))
    done
done
echo "Cannot save test log to BOOT" >&2
exit 1
