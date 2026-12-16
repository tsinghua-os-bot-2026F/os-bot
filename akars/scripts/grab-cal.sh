#!/bin/sh
# AKA-00 视觉 + 机械爪联调与抓球包络标定脚本（兼容 StarryOS / BusyBox sh）
#
# 四大模式（推荐按 1 -> 2 -> 3 -> 4 顺序联调）:
#   sh /root/r6/grab-cal/grab-cal.sh watch     # 1) 实时视觉瞄准标尺（车轮/机械臂均不动，直接读 dx 和 eff_area）
#   sh /root/r6/grab-cal/grab-cal.sh spot      # 2) 定点真值标定（摆球->采8帧->实抓->PRAD验球，自动算出 grab_area/offset）
#   sh /root/r6/grab-cal/grab-cal.sh trigger   # 3) 静态视觉触发联调（推球进门槛自动下爪抓起，车轮不动，统计命中率）
#   sh /root/r6/grab-cal/grab-cal.sh drive     # 4) 拔网线端到端闭环（自主开到球前->触发下爪->举球展示->自动退回）
#
# 辅助命令:
#   sh /root/r6/grab-cal/grab-cal.sh status [DIR]   # 接回网线查看 drive 联调报告与逐帧日志
#   sh /root/r6/grab-cal/grab-cal.sh stop           # 连线时紧急停止后台联调进程
#   sh /root/r6/grab-cal/grab-cal.sh check          # 仅检查进程占用与配置参数，不动硬件
#   sh /root/r6/grab-cal/grab-cal.sh analyze [DIR]  # 离线重算 spot 包络推荐配置
#
# 可选临时参数覆盖（不改 /root/akars.toml 即可试新阈值）:
#   GRAB_AREA=0.28 GRAB_AREA_MAX=0.46 GRAB_OFFSET_PX=35 GRAB_MARGIN=35 GRAB_WAIT_SEC=20

set -eu
umask 077

BIN="${GRAB_CAL_BIN:-/root/r6/grab-cal/grab-cal}"
LOG_ROOT="${GRAB_LOG_ROOT:-/root/r6/logs}"
CFG="${GRAB_CONFIG:-/root/akars.toml}"
MODEL="${GRAB_MODEL:-/root/active.cvimodel}"
CAM="${GRAB_CAMERA:-/dev/cvi-usb-camera0}"
MOTOR="${GRAB_MOTOR:-/dev/ttyS1}"
ARM="${GRAB_ARM:-/dev/ttyS2}"
CONF="${GRAB_CONF:-0.45}"
WAIT_SEC="${GRAB_WAIT_SEC:-15}"
DELAY_SEC="${GRAB_DELAY_SEC:-5}"
MODE="${1:-trigger}"
ARG2="${2:-}"

usage() {
    cat <<'EOF'
用法: sh grab-cal.sh [watch|spot|trigger|drive|status [DIR]|stop|check|analyze [DIR]]

核心联调模式:
  watch             实时视觉瞄准标尺（只归位机械臂、不动车轮不抓球，实时显示 dx/eff_area/阻塞原因）
  spot              定点真值标定（摆球->采8帧->实抓->PRAD验球->测完自动生成 [grab] 精确推荐块）
  trigger           静态视觉触发抓球联调（车轮不动，触发后弹提示倒计时 5 秒让你放稳撤手，重采 5 帧静态位置再下爪实抓）
  drive             拔网线全自动闭环（等15秒->自主追球->刹停触发下爪->举球2秒展示->自动倒退45cm）

辅助命令:
  status [DIR]      接回网线后查看 drive 联调状态、日志与 drive_summary.txt
  stop              向运行中的 grab-cal 发送停止信号
  check             仅核对进程占用与当前 [grab]/[arm] 配置，不动硬件
  analyze [DIR]     离线重算 spot_trials.csv 推荐参数

临时阈值覆盖示例（不修改配置文件直接验证）:
  GRAB_AREA=0.27 GRAB_OFFSET_PX=35 sh /root/r6/grab-cal/grab-cal.sh trigger
  GRAB_WAIT_SEC=25 GRAB_AREA=0.27 sh /root/r6/grab-cal/grab-cal.sh drive
EOF
}

if [ ! -x "$BIN" ]; then
    SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
    if [ -x "$SCRIPT_DIR/grab-cal" ]; then
        BIN="$SCRIPT_DIR/grab-cal"
    else
        echo "[错误] 找不到可执行程序: $BIN" >&2
        exit 1
    fi
fi

worker_alive() {
    case "${1:-}" in ''|0*|1|*[!0-9]*) return 1 ;; esac
    [ -d "/proc/$1" ]
}

check_idle() {
    if [ -x /etc/init.d/chenlongos-akars ]; then
        if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1; then
            echo "[错误] 检测到 chenlongos-akars 正在运行，请先执行: sh /etc/init.d/chenlongos-akars stop" >&2
            exit 1
        fi
    fi
    if pidof akars >/dev/null 2>&1 || pidof capture-bench >/dev/null 2>&1 || pidof speed-cal >/dev/null 2>&1 || pidof grab-cal >/dev/null 2>&1; then
        echo "[错误] 检测到其他控制程序正在占用硬件，请先停止" >&2
        exit 1
    fi
}

resolve_folder() {
    if [ -n "${1:-}" ]; then
        printf '%s\n' "$1"
    elif [ -f "$LOG_ROOT/grab-latest" ]; then
        cat "$LOG_ROOT/grab-latest"
    else
        echo "[错误] 未找到历史联调记录，请先运行 spot / trigger / drive 或指定目录" >&2
        exit 1
    fi
}

# Build common CLI arguments safely via positional parameters
set -- --config "$CFG" --model "$MODEL" --camera "$CAM" --motor "$MOTOR" --arm "$ARM" --conf "$CONF" --grab-delay-sec "$DELAY_SEC"
[ -n "${GRAB_AREA:-}" ] && set -- "$@" --grab-area "$GRAB_AREA"
[ -n "${GRAB_AREA_MAX:-}" ] && set -- "$@" --grab-area-max "$GRAB_AREA_MAX"
[ -n "${GRAB_OFFSET_PX:-}" ] && set -- "$@" --grab-offset-px "$GRAB_OFFSET_PX"
[ -n "${GRAB_MARGIN:-}" ] && set -- "$@" --center-margin "$GRAB_MARGIN"
[ -n "${GRAB_CONFIRM_MS:-}" ] && set -- "$@" --confirm-ms "$GRAB_CONFIRM_MS"
[ -n "${GRAB_LOWER_MS:-}" ] && set -- "$@" --lower-ms "$GRAB_LOWER_MS"
[ -n "${GRAB_CLOSE_MS:-}" ] && set -- "$@" --close-ms "$GRAB_CLOSE_MS"
[ -n "${GRAB_LIFT_MS:-}" ] && set -- "$@" --lift-ms "$GRAB_LIFT_MS"

case "$MODE" in
    -h|--help|help)
        usage
        exit 0
        ;;
    check)
        exec "$BIN" --check "$@"
        ;;
    stop)
        PIDS=$(pidof grab-cal 2>/dev/null || true)
        if [ -z "$PIDS" ]; then
            echo "未找到运行中的 grab-cal 进程。" >&2
            exit 1
        fi
        for p in $PIDS; do
            kill -TERM "$p" 2>/dev/null || true
        done
        echo "已向 grab-cal ($PIDS) 发送停止信号，请确认车轮与机械臂已静止。"
        exit 0
        ;;
    status)
        FOLDER=$(resolve_folder "$ARG2")
        echo "记录目录: $FOLDER"
        if [ -f "$FOLDER/complete" ]; then
            echo "状态: 【已完成】联调记录已落盘！"
        elif worker_alive "$(cat "$FOLDER/ready" 2>/dev/null || true)"; then
            echo "状态: 【运行中】小车仍在执行视觉联调，请远离车身！"
        else
            echo "状态: 【已结束或未完成】"
        fi
        if [ -f "$FOLDER/drive_summary.txt" ]; then
            echo ""
            cat "$FOLDER/drive_summary.txt"
        elif [ -f "$FOLDER/grab_recommendation.txt" ]; then
            echo ""
            cat "$FOLDER/grab_recommendation.txt"
        elif [ -f "$FOLDER/run.log" ]; then
            echo "--- 最近日志 (run.log) ---"
            tail -n 25 "$FOLDER/run.log"
        fi
        exit 0
        ;;
    analyze)
        FOLDER=$(resolve_folder "$ARG2")
        exec "$BIN" --analyze "$FOLDER"
        ;;
    watch)
        check_idle
        exec "$BIN" --watch "$@"
        ;;
    spot|trigger)
        check_idle
        "$BIN" --check "$@"
        mkdir -p "$LOG_ROOT"
        FOLDER=$(mktemp -d "$LOG_ROOT/grabcal-XXXXXX")
        printf '%s\n' "$FOLDER" > "$LOG_ROOT/grab-latest"
        sync
        echo "记录目录: $FOLDER"
        exec "$BIN" "--$MODE" "$FOLDER" "$@"
        ;;
    drive)
        check_idle
        "$BIN" --check "$@"
        mkdir -p "$LOG_ROOT"
        FOLDER=$(mktemp -d "$LOG_ROOT/grabdrive-XXXXXX")
        printf '%s\n' "$FOLDER" > "$LOG_ROOT/grab-latest"
        setsid nohup "$BIN" --drive "$FOLDER" --handshake --wait-sec "$WAIT_SEC" "$@" \
            </dev/null >"$FOLDER/run.log" 2>&1 &
        attempt=0
        while [ "$attempt" -lt 60 ]; do
            if [ -s "$FOLDER/ready" ]; then
                worker=$(cat "$FOLDER/ready")
                if worker_alive "$worker"; then
                    printf '%s\n' "$worker" > "$FOLDER/start"
                    sync
                    cat <<EOF

================================================================
  视觉+机械爪端到端闭环联调已就绪（pid=$worker），${WAIT_SEC} 秒后开跑！
  >>> 请立刻拔掉网线，在车正前 40~100 cm 放 1 颗网球并撤开 <<<
================================================================
预期流程（只抓球不找桶，全程约 15 秒）：
  1. 自动视觉对准并接近网球，刹停触发 grab_area 门槛
  2. 自动下爪实抓 + PRAD 验球：
     - 抓住：保持闭爪高举展示 2 秒 -> 轻放回地面松爪
     - 未抓到/未触发：夹爪大幅闪烁 3 次提示
  3. 自动倒退 ~45 cm 停稳落盘

结束后接回网线查看结果:
  sh /root/r6/grab-cal/grab-cal.sh status
================================================================
EOF
                    exit 0
                fi
            fi
            usleep 100000 2>/dev/null || sleep 0.1 2>/dev/null || sleep 1
            attempt=$((attempt + 1))
        done
        echo "[错误] 后台联调进程未完成握手：" >&2
        [ -f "$FOLDER/run.log" ] && tail -n 12 "$FOLDER/run.log" >&2
        exit 1
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac
