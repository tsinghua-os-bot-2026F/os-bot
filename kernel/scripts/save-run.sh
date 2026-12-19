#!/bin/ash
# Save the stopped controller's last log and the matching tmpfs trace to BOOT.
set -eu
case "${1:-}" in
    T[0-9][0-9]|--poweroff) ;;
    *) echo 'Usage: sh /root/save-run.sh T01 | --poweroff' >&2; exit 2 ;;
esac
id=$1
if sh /etc/init.d/chenlongos-akars status; then
    echo 'Stop akars before archiving a run.' >&2
    exit 1
else
    [ "$?" -eq 1 ] || exit 1
fi
exporter=/root/camera-export
boot=
for part in /boot /partition; do
    if [ -f "$part/starryos.uimg" ]; then boot=$part; break; fi
done
[ -n "$boot" ] || exit 1
if [ "$id" = --poweroff ]; then
    cd /root
    "$exporter" unmount "$boot" || exit 1
    exec "$exporter" poweroff
fi
[ -f "/tmp/$id.csv" ] && [ -f /root/akars-boot.log ] || exit 1
run="$boot/$id"
[ ! -e "$run" ] || { echo "Already exists: $run" >&2; exit 1; }
mkdir "$run" || exit 1
stage=$(mktemp -d /tmp/save.XXXXXX)
sync
/bin/busybox sha256sum /root/akars /root/akars.toml /root/active.cvimodel \
    /root/akars-boot.log "/tmp/$id.csv" > "$stage/HASH.TXT"
save() { "$exporter" put-nonempty "$1" "$run/$2"; }
save "/tmp/$id.csv" "$id.CSV"
save /root/akars-boot.log AKARS.LOG
save /root/akars.toml AKARS.TOM
save "$stage/HASH.TXT" HASH.TXT
printf 'result=ARCHIVED\ntrial=%s\n' "$id" > "$stage/READY.TXT"
save "$stage/READY.TXT" READY.TXT
sync
echo "Archived $run"
