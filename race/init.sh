#!/bin/sh
export HOME=/root USER=root PATH=/bin:/usr/bin:/sbin:/usr/sbin
if cd /root && [ -f /root/aka00-race-p0 ] && [ -x /root/akars ] && [ -r /root/akars.toml ]; then
    model=/tmp/aka00-384-20411c19.cvimodel
    [ -s "$model" ] || model=/root/tennis384-raw.cvimodel
    if [ -s "$model" ]; then
        read -r uptime idle < /proc/uptime
        echo "[race] p0 start_uptime=$uptime model=$model" > /tmp/race.log
        export AKARS_TRACE=/tmp/control.csv AKARS_MAP_TRACE=/tmp/map.csv
        /usr/bin/timeout -s TERM 30 /root/akars hunt "$model" --config /root/akars.toml --motor /dev/ttyS1 --arm /dev/ttyS2 --stop-after-deposits 1 </dev/null >>/tmp/race.log 2>&1
        result=$?
        read -r uptime idle < /proc/uptime
        echo "[race] exit=$result end_uptime=$uptime" >>/tmp/race.log
        /bin/cat /proc/aka00_loader >>/tmp/race.log
        /bin/sh /usr/bin/chenlongos-init
        echo "[race] finished exit=$result"
    else
        echo '[race] missing model, idle'
    fi
else
    echo '[race] missing race files, idle'
fi
while :; do /bin/sleep 3600; done
