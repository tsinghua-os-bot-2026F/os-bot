#!/bin/sh
# Invoked manually from Xshell through /tmp/p0.sh ... /tmp/p3.sh.
set -eu
umask 077
script=$(readlink -f "$0")
cd "${script%/*}"
if [ "${1:-}" = p2 ] && [ -f p2-fallback.toml ]; then
    if [ "$#" -ne 2 ]; then echo "用法：sh $0 p2 投放次数" >&2; exit 2; fi
    count=$2
    profile=p2-fallback.toml
else
    count=${1:-}
    if [ "$#" -ne 1 ]; then echo "用法：sh $0 投放次数" >&2; exit 2; fi
    set -- ??-p?.toml
    if [ "$#" -ne 1 ] || [ ! -f "$1" ]; then echo '配置文件缺失或不唯一。' >&2; exit 1; fi
    profile=$1
fi
case "$profile:$count" in
    ??-p0.toml:1|??-p[123].toml:[1-9]|??-p[123].toml:10|p2-fallback.toml:[1-9]|p2-fallback.toml:10) ;;
    *) echo 'P0 只接受 1，P1、P2、P3 接受 1 到 10。' >&2; exit 2 ;;
esac

lock=/tmp/akars-profile-running
if ! mkdir "$lock"; then echo '已有任务待启动或正在运行。' >&2; exit 1; fi
trap '/bin/busybox rmdir "$lock"' EXIT
mkdir in-use
trap '/bin/busybox rmdir in-use "$lock"' EXIT
idle() {
    if [ -d /tmp/aka00-p0-active ] || sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 ||
       pidof akars map_frames capture-bench grab-cal turn-cal speed-cal >/dev/null 2>&1; then
        echo '车辆正在使用中，取消启动。' >&2
        exit 1
    fi
}
idle
model=/root/active.cvimodel
if [ -s /tmp/aka00-384-20411c19.cvimodel ]; then
    model=$(sh /etc/init.d/chenlongos-akars model-path)
fi
duration=$((30 * count))
if [ "$profile" = 09-p3.toml ]; then
    # One opening survey plus a bounded, encoder-checked bypass.
    duration=$((duration + 55))
fi
if [ "$duration" -gt 180 ]; then duration=180; fi
folder=$(mktemp -d /tmp/akars-field-XXXXXX)
cp "$profile" "$folder/profile.toml"
export AKARS_TRACE="$folder/control.csv" AKARS_MAP_TRACE="$folder/map.csv" AKARS_FIELD_IMAGES="$folder"
echo "$profile，投放 $count 次，上限 $duration 秒。日志保存在 $folder。"
echo '10 秒后启动，请清空场地并给网线留出余量。按 Ctrl+C 可中断。'
sleep 10
idle
rc=0
timeout -s TERM "$duration" ./akars hunt "$model" --config "$folder/profile.toml" \
    --motor /dev/ttyS1 --arm /dev/ttyS2 --stop-after-deposits "$count" >"$folder/run.log" 2>&1 || rc=$?
tail -8 "$folder/run.log"
exit "$rc"
