#!/bin/sh
set -eu
cd /root
[ -f /root/aka00-race-p0 ] && [ -f /tmp/race.log ] || exit 1
for name in race.log control.csv map.csv; do
    if [ -f "$name" ]; then
        /bin/mv -f "$name" "$name.prev"
    elif [ -f "$name.prev" ]; then
        /bin/busybox rm -f "$name.prev"
    fi
done
for name in race.log control.csv map.csv; do
    if [ -f "/tmp/$name" ]; then
        /bin/cat "/tmp/$name" > "/root/$name"
    fi
done
/bin/sync
echo '[race] saved'
