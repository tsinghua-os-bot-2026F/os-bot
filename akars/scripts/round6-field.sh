#!/bin/sh
set -eu
umask 077
cd /root/r6
mode=${1:-wheels}
[ "$#" -le 1 ] || [ "$mode" = turn-fit ] || { echo '每次只接受一个采集模式。' >&2; exit 2; }

turn_running() {
    case "$1" in ''|0*|1|*[!0-9]*) return 1 ;; esac
    [ "$(readlink "/proc/$1/exe" 2>/dev/null)" = /root/r6/turn-cal/akars ]
}

turn_folder() {
    run=${1:-$(cat turn-cal/latest 2>/dev/null || true)}
    case "$run" in
        turns-auto-??????) ;;
        *) echo '没有找到定时标定记录。' >&2; exit 1 ;;
    esac
    case "$run" in *[!a-zA-Z0-9-]*) echo '记录编号无效。' >&2; exit 1 ;; esac
    folder=/root/r6/logs/$run
    [ -d "$folder" ] || { echo '记录目录不存在。' >&2; exit 1; }
    echo "记录目录 $folder"
}

start_timed() {
    echo '定时标定共六段，左、右交替。断网后仍会转动，保持场地清空，准备随时断电。'
    setsid nohup ./turn-cal/akars --timed "$folder" </dev/null >"$folder/motor.log" 2>&1 &
    attempt=0
    while [ "$attempt" -lt 50 ]; do
        if [ -s "$folder/ready" ]; then
            worker=$(cat "$folder/ready")
            if turn_running "$worker"; then
                printf '%s\n' "${folder##*/}" >"$folder/latest"
                mv -f "$folder/latest" turn-cal/latest
                printf '%s\n' "$worker" >"$folder/start"
                echo '定时标定已启动。现在拔网线，30 秒后首次左转。每段停稳后再等 30 秒，第六段后结束。'
                echo '记录左、右、左、右、左、右六段各自转角。连线时取消用 sh /root/r6/field.sh turn-stop，离线异常立即断电。'
                return 0
            fi
        fi
        usleep 100000 2>/dev/null || sleep 0.1
        attempt=$((attempt + 1))
    done
    echo '未确认后台进程，未发送启动信号。' >&2
    tail -n 8 "$folder/motor.log" >&2
    return 1
}

case "$mode" in
    status)
        ./akars map-check 04-map-observe.toml
        ./akars map-check 05-map-smart.toml
        sh /etc/init.d/chenlongos-akars status || true
        exit 0
        ;;
    turn-stop)
        for controller in $(pidof akars 2>/dev/null || true); do
            if turn_running "$controller"; then
                kill -TERM "$controller"
                echo '已请求停止转向标定并取消后续动作。请确认车轮实际停止，异常时立即断电。'
                exit 0
            fi
        done
        echo '未找到转向标定进程。请确认车轮实际静止。' >&2
        exit 1
        ;;
    turn-check) exec ./turn-cal/akars --check ;;
    turn-status)
        turn_folder
        if [ -f "$folder/complete" ]; then
            echo '六段均已完成，可以用 turn-fit 录入角度。'
        elif turn_running "$(cat "$folder/ready" 2>/dev/null || true)"; then
            echo '定时标定进行中，仍会转动，请远离小车。'
        else
            echo '定时标定中断，记录不完整。'
        fi
        tail -n 6 "$folder/motor.log"
        cat "$folder/raw.csv"
        exit 0
        ;;
    wheels|ball|bucket|turns|turns-auto|turn-fit) ;;
    *) echo 'Usage: sh /root/r6/field.sh [wheels|ball|bucket|turns|turns-auto|turn-fit|turn-status|turn-check|turn-stop|status]' >&2; exit 2 ;;
esac

idle() {
    if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 || pidof akars >/dev/null || pidof capture-bench >/dev/null; then
        echo '检测到其他程序正在使用小车。先结束其他测试并确认车轮静止。' >&2
        exit 1
    fi
}

idle
if [ "$mode" = turn-fit ]; then
    shift
    case "${1:-}" in
        turns-auto-*) turn_folder "$1"; shift ;;
        *) turn_folder ;;
    esac
    [ -f "$folder/complete" ] || { echo '缺少六段完整记录，未计算。' >&2; exit 1; }
    if [ "$#" -eq 0 ]; then
        echo '仅计算轮距，车轮不会转动。按左、右、左、右、左、右顺序输入六个正数角度，空格分隔。'
        read -r first second third fourth fifth sixth
        set -- "$first" "$second" "$third" "$fourth" "$fifth" "$sixth"
    fi
    [ "$#" -eq 6 ] || { echo '需要六个实测角度。' >&2; exit 2; }
    output=$(mktemp -d "$folder/fit-XXXXXX")
    echo "计算目录 $output"
    exec ./turn-cal/akars --fit "$folder" "$output" "$@"
fi
if [ "$mode" = turns ]; then
    [ -t 0 ] && [ -t 1 ] || { echo '转向标定需要交互终端。' >&2; exit 1; }
fi
if [ "$mode" = turns ] || [ "$mode" = turns-auto ]; then
    ./turn-cal/akars --check
fi
mkdir -p /root/r6/logs /tmp/akars-r6
folder=$(mktemp -d "/root/r6/logs/$mode-XXXXXX")
echo "记录目录 $folder"
if [ "$mode" = turns-auto ]; then
    start_timed
    exit 0
fi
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
