#!/bin/sh
set -eu
umask 077
cd /root/r6
mode=${1:-wheels}
[ "$#" -le 1 ] || { echo '每次只接受一个采集模式。' >&2; exit 2; }
case "$mode" in
    status)
        ./akars map-check 04-map-observe.toml
        ./akars map-check 05-map-smart.toml
        sh /etc/init.d/chenlongos-akars status || true
        exit 0
        ;;
    turn-stop)
        for controller in $(pidof akars 2>/dev/null || true); do
            case "$controller" in ''|0*|1|*[!0-9]*) continue ;; esac
            if [ "$(readlink "/proc/$controller/exe" 2>/dev/null)" = /root/r6/turn-cal/akars ]; then
                kill -TERM "$controller"
                echo '已请求停止转向标定。请确认车轮实际停止，异常时立即断电。'
                exit 0
            fi
        done
        echo '未找到转向标定进程。请确认车轮实际静止。' >&2
        exit 1
        ;;
    turn-check) exec ./turn-cal/akars --check ;;
    wheels|ball|bucket|turns) ;;
    *) echo 'Usage: sh /root/r6/field.sh [wheels|ball|bucket|turns|turn-check|turn-stop|status]' >&2; exit 2 ;;
esac

idle() {
    if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 || pidof akars >/dev/null || pidof capture-bench >/dev/null; then
        echo '检测到其他程序正在使用小车。先结束其他测试并确认车轮静止。' >&2
        exit 1
    fi
}

idle
if [ "$mode" = turns ]; then
    [ -t 0 ] && [ -t 1 ] || { echo '转向标定需要交互终端。' >&2; exit 1; }
    ./turn-cal/akars --check
fi
mkdir -p /root/r6/logs /tmp/akars-r6
folder=$(mktemp -d "/root/r6/logs/$mode-XXXXXX")
echo "记录目录 $folder"
if [ "$mode" = turns ]; then
    exec ./turn-cal/akars --collect "$folder" 2>"$folder/motor.log"
fi
if [ "$mode" != wheels ]; then
    tmp_folder=$(mktemp -d "/tmp/akars-r6/$mode-XXXXXX")
    echo "实时缓存 $tmp_folder (采集结束后自动落盘到 $folder)"
    echo '保持小车和目标静止，采集 150 帧。'
    export AKARS_MAP_TARGET="$mode"
    export AKARS_MAP_TRACE="$tmp_folder/map.csv"
    export AKARS_MAP_SAMPLES="$tmp_folder/samples.csv"
    result=0
    ./akars map-observe /root/active.cvimodel --config 04-map-observe.toml --frames 150 >"$tmp_folder/run.log" 2>&1 || result=$?
    for f in map.csv samples.csv run.log; do
        [ -f "$tmp_folder/$f" ] && cp "$tmp_folder/$f" "$folder/$f"
    done
    /bin/busybox rm -rf "$tmp_folder" 2>/dev/null || rm -rf "$tmp_folder" 2>/dev/null || true
    [ -f "$folder/run.log" ] && tail -n 10 "$folder/run.log"
    sync
    echo "采集退出码 $result，记录目录 $folder"
    exit "$result"
fi

read_counts() {
    idle
    reply=$(./akars encoder-probe --no-init 2>>"$folder/run.log") || {
        tail -n 5 "$folder/run.log" >&2
        exit 1
    }
    echo "$reply" >>"$folder/run.log"
    case "$reply" in
        'reply=0x22 left='*' right='*) ;;
        *) echo "编码器回复异常 $reply" >&2; exit 1 ;;
    esac
    left=${reply#*left=}
    left=${left%% *}
    right=${reply##*right=}
    echo "左轮 $left  右轮 $right"
}

measure() {
    old_left=$left
    old_right=$right
    printf '%s，停稳后按回车 ' "$1"
    IFS= read -r answer
    read_counts
    delta_left=$((left - old_left))
    delta_right=$((right - old_right))
    if [ "$delta_left" -eq 0 ] || [ "$delta_right" -eq 0 ]; then
        echo '至少一侧计数未变化，已停止。请保留现场日志。' >&2
        exit 1
    fi
    printf '%s,%s,%s,%s\n' "$2" "$3" "$delta_left" "$delta_right" >>"$folder/wheels.csv"
}

straight_cm=80
straight_mm=$((straight_cm * 10))
echo '只读编码器，不会发电机或机械臂动作指令。请先确认轮子可以轻松手推，有阻力就停止。'
echo "以两驱动轮轴线中点为准，标出相距 $straight_cm cm 的 A、B 两点，在 B 处标好垂直线。"
echo '每一步都请实际对齐标记后再按回车。距离或角度不准时按 Ctrl+C 退出后重测。'
printf '将车放在 A 点，车头朝 B，停稳按回车 '
IFS= read -r answer
read_counts
echo 'distance_mm,angle_deg,left_ticks,right_ticks' >"$folder/wheels.csv"
measure "1/6 手推直行 $straight_cm cm 到 B" "$straight_mm" 0
measure "2/6 保持方向，后退 $straight_cm cm 回 A" "-$straight_mm" 0
measure "3/6 再次直行 $straight_cm cm 到 B" "$straight_mm" 0
measure '4/6 以轮轴中点为中心，原地向左转 90 度' 0 90
measure '5/6 原地向右转 90 度，恢复原朝向' 0 -90
measure '6/6 原地向左转 90 度' 0 90
sync
echo "轮系采集完成 $folder/wheels.csv"
