#!/bin/sh
# AKA-00 全自动一体标定脚本（机械臂时序/PRAD + 直线静摩擦 + 原地转向 + 中高速急刹往返）
# 兼容 StarryOS / BusyBox sh，默认「拔网线全自动模式」：启动前等待 30 秒。
#
# 常用命令（车端 SSH 执行）:
#   sh /root/r6/speed-cal/speed-cal.sh              # 默认 auto：启动后台全自动，30 秒后开跑，立即拔网线！
#   sh /root/r6/speed-cal/speed-cal.sh status       # 跑完接回网线后查看进度、日志与最终推荐配置
#   sh /root/r6/speed-cal/speed-cal.sh stop         # 连线时紧急停止后台标定进程
#   sh /root/r6/speed-cal/speed-cal.sh check        # 仅检查进程占用与机械臂配置，不动轮臂
#   sh /root/r6/speed-cal/speed-cal.sh analyze [D]  # 离线重算指定/最近一次记录的推荐参数
#
# 也可单独交互运行某一阶段:
#   sh /root/r6/speed-cal/speed-cal.sh arm | stiction | turn | cruise | all
#
# 可选环境变量:
#   SPEED_WAIT_SEC=30                   # 全自动启动前等待秒数（默认 30）
#   SPEED_CONFIG=/root/akars.toml       # 机械臂角度来源配置（默认 /root/akars.toml）
#   SPEED_PWMS="36,44,52,60,68,76,82"   # 直线中高速测试档位（硬上限 88）
#   SPEED_DIST_MM=460                   # 直线每档加速行程 mm（默认 460）
#   SPEED_DEV=/dev/ttyS1                # 底盘串口
#   SPEED_ARM_DEV=/dev/ttyS2            # 机械臂串口

set -eu
umask 077

BIN="${SPEED_CAL_BIN:-/root/r6/speed-cal/speed-cal}"
LOG_ROOT="${SPEED_LOG_ROOT:-/root/r6/logs}"
CFG="${SPEED_CONFIG:-/root/akars.toml}"
DEV="${SPEED_DEV:-/dev/ttyS1}"
ARM_DEV="${SPEED_ARM_DEV:-/dev/ttyS2}"
PWMS="${SPEED_PWMS:-36,44,52,60,68,76,82}"
DIST_MM="${SPEED_DIST_MM:-460}"
WAIT_SEC="${SPEED_WAIT_SEC:-30}"
MODE="${1:-auto}"

usage() {
    cat <<'EOF'
用法: sh speed-cal.sh [auto|status|stop|check|analyze [DIR]|arm|stiction|turn|cruise|all]

推荐拔网线一键全测（默认）:
  auto              后台全自动一次测完【机械臂 + 静摩擦 + 原地转向 + 中高速急刹往返】
                    启动前自动等待 30 秒供拔网线与清场，跑完自动生成 akars.toml 推荐块
  status [DIR]      接回网线后查看运行状态、尾部日志与 recommendation.txt 推荐表
  stop              向运行中的 speed-cal 发送 SIGTERM 紧急停止
  check             仅核对底盘占用与机械臂角度配置，不打开串口、不动车轮机械臂
  analyze [DIR]     仅离线重算推荐参数（默认取最近一次记录），不动车轮机械臂

分项交互模式（需保持 SSH 终端连接）:
  arm               仅测机械臂空载极限时序 + 70%预降 + 有球/空合 PRAD 堵转曲线
  stiction          仅测直线冷启动 / 倒退静摩擦 / 最低稳态爬行 PWM
  turn              仅测原地转向静摩擦 / 角速度(°/s, °/帧) / 刹车滑行角 / 打滑
  cruise            仅测中高速直线速度曲线 + 急刹滑行距离 + 减速度
  all               交互模式依次执行全部阶段
EOF
}

if [ ! -x "$BIN" ]; then
    SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
    if [ -x "$SCRIPT_DIR/speed-cal" ]; then
        BIN="$SCRIPT_DIR/speed-cal"
    else
        echo "[错误] 找不到可执行程序: $BIN" >&2
        echo "请先将交叉编译产物 speed-cal 放到 /root/r6/speed-cal/speed-cal (ext4分区) 并 chmod 755" >&2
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
    if pidof akars >/dev/null 2>&1 || pidof capture-bench >/dev/null 2>&1 || pidof speed-cal >/dev/null 2>&1; then
        echo "[错误] 检测到其他控制或采集程序正在占用底盘，请先停止" >&2
        exit 1
    fi
}

resolve_folder() {
    if [ -n "${1:-}" ]; then
        printf '%s\n' "$1"
    elif [ -f "$LOG_ROOT/speed-latest" ]; then
        cat "$LOG_ROOT/speed-latest"
    else
        echo "[错误] 未找到历史标定记录，请先运行 auto 或显式指定目录" >&2
        exit 1
    fi
}

case "$MODE" in
    -h|--help|help)
        usage
        exit 0
        ;;
    check)
        exec "$BIN" --check --config "$CFG" --wait-sec "$WAIT_SEC"
        ;;
    stop)
        PIDS=$(pidof speed-cal 2>/dev/null || true)
        if [ -z "$PIDS" ]; then
            echo "未找到运行中的 speed-cal 进程。请确认车轮和机械臂已静止。" >&2
            exit 1
        fi
        for p in $PIDS; do
            kill -TERM "$p" 2>/dev/null || true
        done
        echo "已向 speed-cal ($PIDS) 发送停止信号。请现场确认车轮与机械臂已静止，异常请断电。"
        exit 0
        ;;
    status)
        FOLDER=$(resolve_folder "${2:-}")
        echo "记录目录: $FOLDER"
        if [ -f "$FOLDER/complete" ]; then
            echo "状态: 【已完成】全部机械臂 + 底盘标定已落盘！"
        elif worker_alive "$(cat "$FOLDER/ready" 2>/dev/null || true)"; then
            echo "状态: 【运行中】小车仍在执行自动测试，请远离车身！"
        else
            echo "状态: 【已中断或未完成】请查看下方日志排查"
        fi
        if [ -f "$FOLDER/run.log" ]; then
            echo "--- 最近日志 (run.log) ---"
            tail -n 20 "$FOLDER/run.log"
        fi
        if [ -f "$FOLDER/recommendation.txt" ]; then
            echo ""
            cat "$FOLDER/recommendation.txt"
        fi
        exit 0
        ;;
    analyze)
        FOLDER=$(resolve_folder "${2:-}")
        exec "$BIN" --analyze "$FOLDER"
        ;;
    auto|timed|arm|stiction|turn|cruise|all)
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac

check_idle
"$BIN" --check --config "$CFG" --wait-sec "$WAIT_SEC"

mkdir -p "$LOG_ROOT"
FOLDER=$(mktemp -d "$LOG_ROOT/fullcal-XXXXXX")
printf '%s\n' "$FOLDER" > "$LOG_ROOT/speed-latest"
echo "记录目录: $FOLDER"
echo "配置文件: $CFG | 底盘: $DEV | 机械臂: $ARM_DEV"
echo "直线挡位: $PWMS | 每档加速行程: ${DIST_MM}mm"

if [ "$MODE" = "auto" ] || [ "$MODE" = "timed" ]; then
    setsid nohup "$BIN" --full-auto "$FOLDER" --handshake \
        --config "$CFG" --dev "$DEV" --arm-dev "$ARM_DEV" \
        --pwms "$PWMS" --dist-mm "$DIST_MM" --wait-sec "$WAIT_SEC" \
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
  全自动标定已就绪（pid=$worker），${WAIT_SEC} 秒后自动开始！
  >>> 请【立刻拔掉网线】并将小车放平、车前留足 >= 1.5m 空道 <<<
================================================================
完整时间线（全程约 3 分 30 秒，异常时直接断电）：
  0:00 ~ 0:${WAIT_SEC}   拔网线、放好车（此时车前先不要放球）
  阶段 1 (~25s)  机械臂空载极限时序 + 空合PRAD + 70%预降悬停2秒（车轮静止）
  [放球窗 15s]   夹爪大幅开合 2 次并静止等 15 秒 -> 可在车正前 11.5cm 放 1 颗网球
                 （不放球也会安全跑过空合，不影响后续测试）
  阶段 2 (~20s)  有球实抓 2 档 PRAD 堵转曲线（抓起后自动原地放回，车轮静止）
  [撤球窗 15s]   夹爪再次大幅开合 2 次并静止等 15 秒 -> 请把球拿走、清空前方 1.5m 赛道！
  阶段 3 (~25s)  底盘前进/倒退冷启动静摩擦 + 最低稳态爬行扫描（约 60cm 内）
  阶段 4 (~30s)  底盘原地左右转向静摩擦 + 角速度 + 刹车滑行角 + 打滑扫描
  [过渡停 10s]   准备进入中高速往返测试
  阶段 5 (~40s)  中高速直线 + 急刹滑行 + 两段闭环高速直线倒回起点（不累积前移）
  完成提示       夹爪大幅开合 3 次、自动 sync 落盘！

全部结束后接回网线执行:
  sh /root/r6/speed-cal/speed-cal.sh status
连线时如需中途取消:
  sh /root/r6/speed-cal/speed-cal.sh stop
================================================================
EOF
                exit 0
            fi
        fi
        usleep 100000 2>/dev/null || sleep 0.1 2>/dev/null || sleep 1
        attempt=$((attempt + 1))
    done
    echo "[错误] 后台标定进程未完成握手，未发送启动信号：" >&2
    [ -f "$FOLDER/run.log" ] && tail -n 12 "$FOLDER/run.log" >&2
    exit 1
fi

exec "$BIN" "--$MODE" "$FOLDER" \
    --config "$CFG" --dev "$DEV" --arm-dev "$ARM_DEV" \
    --pwms "$PWMS" --dist-mm "$DIST_MM"
