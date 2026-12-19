#!/bin/sh
# Separate from turns. Never send speed, brake, configuration or arm commands.
set -eu
umask 077
cd /root/r6
case "$#" in 0) mode=read ;; 1) mode=$1 ;; *) exit 2 ;; esac
case "$mode" in read|init) ;; *) echo '用法：sh feedback.sh [read|init]' >&2; exit 2 ;; esac
[ -t 0 ] && [ -t 1 ] || { echo '请在车端交互终端运行。' >&2; exit 1; }

check_idle() {
    if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1; then
        echo '请先停止整车任务。' >&2
        exit 1
    fi
    sh ./field.sh turn-check
}

capture_wheel() {
    echo "准备测$1轮。按回车开始，输入 Q 回车退出。"
    IFS= read -r key || exit 1
    [ -z "$key" ] || exit 0
    check_idle
    echo "等 #000 显示后只轻转$1轮约四分之一圈，松手，等到 #049。有阻力就停。"
    file="$folder/$2.log"
    ./akars encoder-probe --no-init --watch --samples 50 --interval 200 2>&1 | tee "$file"
    awk -v label="$1" '
        /^#/ {
            if ($1 != sprintf("#%03d",n) || $2 != "reply=0x22" ||
                $3 !~ /^left=-?[0-9]+$/ || $4 !~ /^right=-?[0-9]+$/) { bad=1; next }
            l=substr($3,6)+0; r=substr($4,7)+0
            if (n==0) { l0=loL=hiL=l; r0=loR=hiR=r }
            if (l<loL) loL=l
            if (l>hiL) hiL=l
            if (r<loR) loR=r
            if (r>hiR) hiR=r
            n++
        }
        END {
            if (bad || n!=50) { print "采样不完整或回复异常，请保留日志，停止测试。"; exit 1 }
            printf "%s轮手转窗口  净变化 dL=%+.0f dR=%+.0f  范围跨度 spanL=%.0f spanR=%.0f\n",label,l-l0,r-r0,hiL-loL,hiR-loR
        }' "$file" >> "$folder/summary.txt" || { cat "$folder/summary.txt"; exit 1; }
    tail -n 1 "$folder/summary.txt"
}

check_idle
echo '两轮须牢固架空，确认无其他控制程序，随时能断电。测试期间禁止另开控制程序。'
if [ "$mode" = init ]; then
    echo '本次将发一次 CMD_INIT 改变底盘状态，不发轮速。先远离轮子，输入 INIT 回车确认，其他输入退出。'
    IFS= read -r key || exit 1
    [ "$key" = INIT ] || exit 0
    check_idle
else
    echo '本次只查询编码器，不发初始化指令。'
fi
mkdir -p logs
folder=$(mktemp -d "/root/r6/logs/feedback-$mode-XXXXXX")
echo "记录目录 $folder"
if [ "$mode" = init ]; then
    ./akars encoder-probe > "$folder/init.log" 2>&1 || { cat "$folder/init.log"; exit 1; }
    cat "$folder/init.log"
    grep -Fxq '[encoder] CMD_INIT ACK' "$folder/init.log" &&
        grep -q '^reply=0x22 left=' "$folder/init.log" || { echo '未确认初始化和计数回复，停止。'; exit 1; }
    echo '确认双轮完全静止且无异常后再继续。'
fi
capture_wheel 左 left
capture_wheel 右 right
echo "两次采样已结束，结果保存在 $folder/summary.txt"
cat "$folder/summary.txt"
