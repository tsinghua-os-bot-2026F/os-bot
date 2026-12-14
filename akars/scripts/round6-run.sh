#!/bin/sh
set -eu
umask 077
service=/etc/init.d/chenlongos-akars
pidfile=/run/akars.pid
log=/root/akars-boot.log

uptime_sec() {
    if [ -r /proc/uptime ]; then
        read -r up _rest </proc/uptime 2>/dev/null && [ -n "$up" ] && {
            printf '%s\n' "$up"
            return 0
        }
    fi
    echo 0
}

same_controller() {
    [ "$(cat "$pidfile" 2>/dev/null)" = "$controller" ] || return 1
    exe=$(readlink "/proc/$controller/exe" 2>/dev/null || true)
    case "$exe" in
        /root/akars|/tmp/akars-warm/akars) return 0 ;;
        *) return 1 ;;
    esac
}

ready() {
    grep -Fq "[hunt] ready pid=$controller first_control_frame=" "$log" && same_controller
}

stop_pending() {
    trap - INT TERM HUP
    if same_controller; then
        /bin/sh "$service" stop || echo '停车未确认，请立即检查车轮，必要时断电。' >&2
    fi
}

archive_live_trace() {
    meta=/tmp/akars-r6/active-run
    [ -r "$meta" ] || return 0
    tmp_dir=$(sed -n '1p' "$meta" 2>/dev/null || true)
    dst_dir=$(sed -n '2p' "$meta" 2>/dev/null || true)
    if [ -n "$tmp_dir" ] && [ -n "$dst_dir" ] && [ -d "$tmp_dir" ] && [ -d "$dst_dir" ]; then
        for f in map.csv control.csv; do
            [ -f "$tmp_dir/$f" ] && cp "$tmp_dir/$f" "$dst_dir/$f" || true
        done
        sync
        echo "已将实时轨迹归档至 $dst_dir"
    fi
    /bin/busybox rm -f "$meta" 2>/dev/null || rm -f "$meta" 2>/dev/null || true
}

case "${1:-start}" in
    stop)
        rc=0
        /bin/sh "$service" stop || rc=$?
        archive_live_trace
        exit "$rc"
        ;;
    status)
        if ! /bin/sh "$service" status >/dev/null 2>&1; then
            echo 'akars stopped'
            exit 1
        fi
        controller=$(cat "$pidfile")
        if ready; then
            echo "akars ready (pid=$controller)"
            exit 0
        fi
        echo "akars starting (pid=$controller)，首帧控制尚未确认。"
        exit 2
        ;;
    start) ;;
    *) echo 'Usage: sh /root/run.sh [start|status|stop]' >&2; exit 2 ;;
esac

if /bin/sh "$service" status >/dev/null 2>&1 || pidof akars >/dev/null || pidof capture-bench >/dev/null; then
    echo '已有程序在运行，未启动第二个控制器。' >&2
    exit 1
fi
cd /root
if [ ! -x ./akars ] || [ ! -r ./akars.toml ] || [ ! -r ./active.cvimodel ]; then
    echo '缺少程序、配置或模型。' >&2
    exit 1
fi
mkdir -p /root/r6/logs /tmp/akars-r6
folder=$(mktemp -d /root/r6/logs/hunt-XXXXXX)
tmp_folder=$(mktemp -d /tmp/akars-r6/hunt-XXXXXX)
cp ./akars.toml "$folder/akars.toml"
printf '%s\n%s\n' "$tmp_folder" "$folder" >/tmp/akars-r6/active-run
export AKARS_MAP_TRACE="$tmp_folder/map.csv"
export AKARS_TRACE="$tmp_folder/control.csv"
echo "本轮记录目录 $folder (实时流写入 $tmp_folder，停车后自动归档)"
echo '正在启动，车轮和机械臂可能随时动作。停车请在另一个终端执行 sh /root/run.sh stop'
t0_uptime=$(uptime_sec)
if ! /bin/sh "$service" start; then
    tail -n 30 "$log" >"$folder/startup.log"
    cat "$folder/startup.log" >&2
    exit 1
fi
controller=$(cat "$pidfile")
case "$controller" in ''|0*|1|*[!0-9]*) echo '启动 PID 异常，请检查小车。' >&2; exit 1 ;; esac
trap 'stop_pending; exit 1' INT TERM HUP
if sleep 0.05 2>/dev/null; then
    poll_sleep=0.2
    max_polls=150
else
    poll_sleep=1
    max_polls=30
fi
polls=0
while [ "$polls" -lt "$max_polls" ]; do
    if ready; then
        t1_uptime=$(uptime_sec)
        head -n 60 "$log" >"$folder/startup.log" || echo '启动日志副本写入失败。' >&2
        same_controller || break
        trap - INT TERM HUP
        echo "akars ready (pid=$controller, uptime=${t0_uptime}->${t1_uptime})，首帧控制已完成。"
        grep -F '[boot-timing]' "$log" 2>/dev/null || true
        echo '停车请执行 sh /root/run.sh stop，并确认车轮实际停止。'
        exit 0
    fi
    if [ ! -d "/proc/$controller" ] || [ "$(cat "$pidfile" 2>/dev/null)" != "$controller" ]; then
        break
    fi
    sleep "$poll_sleep"
    polls=$((polls + 1))
done
if same_controller; then
    echo '等待首帧控制超时，正在请求停车。' >&2
    stop_pending
else
    echo '本轮控制器在就绪前退出或已被停止。' >&2
fi
tail -n 40 "$log" >"$folder/startup.log"
cat "$folder/startup.log" >&2
exit 1
