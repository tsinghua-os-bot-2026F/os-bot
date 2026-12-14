#!/bin/sh
# AKA-00 实车轮子转数与编码器标定脚本（兼容 StarryOS / BusyBox sh，零外部依赖）
#
# 用途：实测小车跑 60 cm / 120 cm / 180 cm（或自定义距离）时的左右轮编码器脉冲与转数，
#      反推等效轮径、每厘米脉冲数、左右轮差异，并输出 CSV（含 map_calibrate.py 兼容表）。
#
# 模式：
#   push   (默认) 推车标定：0 cm 起推，依次在 60 / 120 / 180 cm 停稳回车读数（最准、最安全）
#   drive         通电直行：按回车直行，到达 60 / 120 / 180 cm 标线按回车立即刹车并读数
#   watch         实时观测：持续显示累计脉冲、转数与估算距离（适合先手转 1 圈核对 PPR）
#
# 示例：
#   sh /tmp/measure_wheel_revs.sh push
#   sh /tmp/measure_wheel_revs.sh drive --pwm 35
#   sh /tmp/measure_wheel_revs.sh drive --pwm 40 --distances "60 120 180"
#   sh /tmp/measure_wheel_revs.sh watch

set -u

MODE="push"
DEV="/dev/ttyS1"
AKARS_BIN="${AKARS_BIN:-/root/akars}"
CONFIG_PATH="/root/akars.toml"
PPR=""
PWM_FREQ=""
PWM=32
LEFT_PWM=""
RIGHT_PWM=""
DISTANCES="60 120 180"
OUT_CSV="/tmp/wheel_revs.csv"
WHEELS_CSV="/tmp/wheels.csv"
KEEPALIVE_SLEEP="0.3"
SHORT_SLEEP="0.08"

UART_READY=0
DRIVING=0
SENDER_PID=""
RUNFLAG="/tmp/.wheel_drive_run.$$"
TRIAL_NO=0

usage() {
    cat <<'EOF'
用法: sh measure_wheel_revs.sh [push|drive|watch] [选项]

模式:
  push                  推车法（默认）：从 0cm 连续推到 60/120/180cm，停稳回车读数
  drive                 通电直行法：每档从 0cm 启动直行，到标线按回车立刻刹车读数
  watch                 实时显示累计脉冲与转数（可用于手转轮子 1 整圈核对 PPR）

选项:
  --dev DEV             电机串口（默认 /dev/ttyS1）
  --akars PATH          akars 可执行文件路径（默认 /root/akars）
  --config PATH         配置文件路径，用于读取默认 ppr/pwm_freq（默认 /root/akars.toml）
  --ppr N               手动指定每转脉冲数 PPR（默认从 akars.toml 读取，缺省 4680）
  --pwm N               drive 模式双轮 PWM 占空比 -80..80（默认 32；地面摩擦大可调 35~50）
  --left-pwm N          drive 模式左轮单独 PWM（默认同 --pwm）
  --right-pwm N         drive 模式右轮单独 PWM（默认同 --pwm）
  --distances "LIST"    目标距离列表，单位 cm（默认 "60 120 180"）
  --out PATH            详细结果 CSV 路径（默认 /tmp/wheel_revs.csv）
  --wheels-out PATH     map_calibrate.py 兼容 CSV（默认 /tmp/wheels.csv）
  -h, --help            显示本帮助
EOF
}

# 读取 akars.toml 中 [motor] 段的整数键值
read_toml_motor_int() {
    _tm_file="$1"
    _tm_key="$2"
    [ -r "$_tm_file" ] || return 1
    _tm_in_motor=0
    while IFS= read -r _tm_line || [ -n "$_tm_line" ]; do
        _tm_line="${_tm_line%%#*}"
        case "$_tm_line" in
            *'[motor]'*) _tm_in_motor=1; continue ;;
            *'['*']'*) _tm_in_motor=0; continue ;;
        esac
        if [ "$_tm_in_motor" -eq 1 ]; then
            case "$_tm_line" in
                *"$_tm_key"*"="*)
                    _tm_lhs="${_tm_line%%=*}"
                    _tm_lhs=$(printf '%s' "$_tm_lhs" | tr -d ' \t\r')
                    if [ "$_tm_lhs" = "$_tm_key" ]; then
                        _tm_val="${_tm_line#*=}"
                        _tm_val=$(printf '%s' "$_tm_val" | tr -d ' \t\r')
                        case "$_tm_val" in
                            ''|*[!0-9]*) return 1 ;;
                            *) printf '%s' "$_tm_val"; return 0 ;;
                        esac
                    fi
                    ;;
            esac
        fi
    done < "$_tm_file"
    return 1
}

if [ $# -gt 0 ]; then
    case "$1" in
        push|drive|watch)
            MODE="$1"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
    esac
fi

while [ $# -gt 0 ]; do
    case "$1" in
        --dev) DEV="$2"; shift 2 ;;
        --akars) AKARS_BIN="$2"; shift 2 ;;
        --config) CONFIG_PATH="$2"; shift 2 ;;
        --ppr) PPR="$2"; shift 2 ;;
        --pwm) PWM="$2"; shift 2 ;;
        --left-pwm) LEFT_PWM="$2"; shift 2 ;;
        --right-pwm) RIGHT_PWM="$2"; shift 2 ;;
        --distances) DISTANCES="$2"; shift 2 ;;
        --out) OUT_CSV="$2"; shift 2 ;;
        --wheels-out) WHEELS_CSV="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo "[错误] 未知参数: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [ -z "$PPR" ]; then
    PPR=$(read_toml_motor_int "$CONFIG_PATH" "ppr" 2>/dev/null || echo "4680")
fi
if [ -z "$PWM_FREQ" ]; then
    PWM_FREQ=$(read_toml_motor_int "$CONFIG_PATH" "pwm_freq" 2>/dev/null || echo "20000")
fi
[ -n "$LEFT_PWM" ] || LEFT_PWM="$PWM"
[ -n "$RIGHT_PWM" ] || RIGHT_PWM="$PWM"

is_uint() {
    case "$1" in
        ''|*[!0-9]*) return 1 ;;
        *) return 0 ;;
    esac
}

is_int() {
    case "${1#-}" in
        ''|*[!0-9]*) return 1 ;;
        *) return 0 ;;
    esac
}

if ! is_uint "$PPR" || [ "$PPR" -le 0 ]; then
    echo "[错误] 无效 --ppr: $PPR" >&2
    exit 2
fi
if ! is_int "$LEFT_PWM" || ! is_int "$RIGHT_PWM"; then
    echo "[错误] 无效 PWM: left=$LEFT_PWM right=$RIGHT_PWM" >&2
    exit 2
fi
if [ "$LEFT_PWM" -lt -80 ] || [ "$LEFT_PWM" -gt 80 ] || [ "$RIGHT_PWM" -lt -80 ] || [ "$RIGHT_PWM" -gt 80 ]; then
    echo "[错误] 安全限制：PWM 必须在 -80..80 之间（当前 left=$LEFT_PWM right=$RIGHT_PWM）" >&2
    exit 2
fi

if ! sleep 0.05 2>/dev/null; then
    KEEPALIVE_SLEEP="1"
    SHORT_SLEEP=""
fi

abs_val() {
    if [ "$1" -lt 0 ]; then
        printf '%s' "$(( -$1 ))"
    else
        printf '%s' "$1"
    fi
}

# 格式化定点数：fmt_fixed <scaled_int> <decimals: 2 或 3>
fmt_fixed() {
    _ff_n="$1"
    _ff_dec="$2"
    _ff_sign=""
    if [ "$_ff_n" -lt 0 ]; then
        _ff_sign="-"
        _ff_n=$(( -_ff_n ))
    fi
    if [ "$_ff_dec" -eq 3 ]; then
        printf '%s%d.%03d' "$_ff_sign" "$(( _ff_n / 1000 ))" "$(( _ff_n % 1000 ))"
    else
        printf '%s%d.%02d' "$_ff_sign" "$(( _ff_n / 100 ))" "$(( _ff_n % 100 ))"
    fi
}

# 将厘米字符串（如 60, 61.5, -60.2）转为整数毫米
cm_to_mm() {
    _cm_s=$(printf '%s' "$1" | tr -d ' \t\r')
    _cm_sign=1
    case "$_cm_s" in
        -*)
            _cm_sign=-1
            _cm_s="${_cm_s#-}"
            ;;
        +*)
            _cm_s="${_cm_s#+}"
            ;;
    esac
    case "$_cm_s" in
        *.*.*) return 1 ;;
        *.*)
            _cm_int="${_cm_s%%.*}"
            _cm_frac="${_cm_s#*.}"
            [ -n "$_cm_int" ] || _cm_int=0
            is_uint "$_cm_int" || return 1
            [ -n "$_cm_frac" ] || _cm_frac=0
            is_uint "$_cm_frac" || return 1
            _cm_d1=$(printf '%s' "$_cm_frac" | cut -c1)
            _cm_mm=$(( _cm_int * 10 + _cm_d1 ))
            ;;
        *)
            is_uint "$_cm_s" || return 1
            _cm_mm=$(( _cm_s * 10 ))
            ;;
    esac
    printf '%s' "$(( _cm_sign * _cm_mm ))"
    return 0
}

# 底层串口协议帧（使用 POSIX 八进制转义 + %b，避免任何字节被当作 printf 格式符）
send_brake() {
    [ -w "$DEV" ] || return 0
    # motor 0: AA 55 12 01 00 13 | motor 1: AA 55 12 01 01 12
    printf '%b' '\0252\0125\0022\0001\0000\0023\0252\0125\0022\0001\0001\0022' >> "$DEV" 2>/dev/null || true
}

send_stop() {
    [ -w "$DEV" ] || return 0
    # motor 0: AA 55 11 01 00 10 | motor 1: AA 55 11 01 01 11
    printf '%b' '\0252\0125\0021\0001\0000\0020\0252\0125\0021\0001\0001\0021' >> "$DEV" 2>/dev/null || true
}

send_config() {
    _sc_p_hi=$(( (PPR >> 8) & 255 ))
    _sc_p_lo=$(( PPR & 255 ))
    _sc_f_hi=$(( (PWM_FREQ >> 8) & 255 ))
    _sc_f_lo=$(( PWM_FREQ & 255 ))
    _sc_chk=$(( 2 ^ 4 ^ _sc_p_hi ^ _sc_p_lo ^ _sc_f_hi ^ _sc_f_lo ))
    _sc_oct=$(printf '\\0252\\0125\\0002\\0004\\0%03o\\0%03o\\0%03o\\0%03o\\0%03o' \
        "$_sc_p_hi" "$_sc_p_lo" "$_sc_f_hi" "$_sc_f_lo" "$_sc_chk")
    printf '%b' "$_sc_oct" >> "$DEV"
}

encode_speed_octal() {
    _es_id="$1"
    _es_pwm="$2"
    if [ "$_es_pwm" -lt 0 ]; then
        _es_u16=$(( 65536 + _es_pwm ))
    else
        _es_u16="$_es_pwm"
    fi
    _es_hi=$(( (_es_u16 >> 8) & 255 ))
    _es_lo=$(( _es_u16 & 255 ))
    _es_chk=$(( 16 ^ 3 ^ _es_id ^ _es_hi ^ _es_lo ))
    printf '\\0252\\0125\\0020\\0003\\0%03o\\0%03o\\0%03o\\0%03o' "$_es_id" "$_es_hi" "$_es_lo" "$_es_chk"
}

send_speeds() {
    _ss_o0=$(encode_speed_octal 0 "$1")
    _ss_o1=$(encode_speed_octal 1 "$2")
    printf '%b' "${_ss_o0}${_ss_o1}" >> "$DEV"
}

# StarryOS Tty 未实现 TCFLSH，但在 akars 打开过串口后 termios 为 VMIN=0 VTIME=0，
# dd 读取空缓冲会立即返回 EOF，不会阻塞，可彻底清掉残留 ACK / 0x22 帧。
drain_rx() {
    [ "$UART_READY" -eq 1 ] || return 0
    [ -c "$DEV" ] || return 0
    dd if="$DEV" of=/dev/null bs=256 count=32 2>/dev/null || true
}

stop_driving_now() {
    rm -f "$RUNFLAG"
    if [ -n "$SENDER_PID" ]; then
        kill "$SENDER_PID" 2>/dev/null || true
        wait "$SENDER_PID" 2>/dev/null || true
        SENDER_PID=""
    fi
    if [ "$DRIVING" -eq 1 ]; then
        send_brake
        [ -n "$SHORT_SLEEP" ] && sleep "$SHORT_SLEEP" 2>/dev/null || true
        send_brake
        DRIVING=0
    fi
}

cleanup() {
    stop_driving_now
    if [ "$MODE" = "drive" ] && [ "$UART_READY" -eq 1 ]; then
        send_stop
    fi
}

trap cleanup INT TERM HUP EXIT

check_idle() {
    if [ -x /etc/init.d/chenlongos-akars ]; then
        if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1; then
            echo "[错误] 检测到 chenlongos-akars 服务正在运行，请先执行: sh /etc/init.d/chenlongos-akars stop" >&2
            exit 1
        fi
    fi
    if command -v pidof >/dev/null 2>&1; then
        _ci_pids=$(pidof akars 2>/dev/null || true)
        if [ -n "$_ci_pids" ]; then
            echo "[错误] 检测到已有 akars 进程在运行 (pid=$_ci_pids)，请先停止它再测编码器" >&2
            exit 1
        fi
    fi
    if [ ! -x "$AKARS_BIN" ]; then
        echo "[错误] 找不到可执行文件: $AKARS_BIN" >&2
        exit 1
    fi
}

# 单次读取编码器（不重置计数），结果写入 ENC_L / ENC_R
read_encoder_once() {
    _re_flag="${1:---no-init}"
    if [ "$_re_flag" = "init" ]; then
        _re_out=$("$AKARS_BIN" encoder-probe "$DEV" 2>/dev/null) || return 1
    else
        _re_out=$("$AKARS_BIN" encoder-probe "$DEV" --no-init 2>/dev/null) || return 1
    fi
    ENC_L=""
    ENC_R=""
    for _re_tok in $_re_out; do
        case "$_re_tok" in
            left=*) ENC_L="${_re_tok#left=}" ;;
            right=*) ENC_R="${_re_tok#right=}" ;;
        esac
    done
    is_int "$ENC_L" && is_int "$ENC_R"
}

# 停稳读数：先清 RX 残留，再连续读两次确认静止且一致（|差| <= 2 ticks）
read_stable_encoder() {
    drain_rx
    _rse_prev_l=""
    _rse_prev_r=""
    _rse_try=0
    while [ "$_rse_try" -lt 10 ]; do
        _rse_try=$(( _rse_try + 1 ))
        if read_encoder_once "--no-init"; then
            if [ -n "$_rse_prev_l" ]; then
                _rse_dl=$(abs_val "$(( ENC_L - _rse_prev_l ))")
                _rse_dr=$(abs_val "$(( ENC_R - _rse_prev_r ))")
                if [ "$_rse_dl" -le 2 ] && [ "$_rse_dr" -le 2 ]; then
                    return 0
                fi
            fi
            _rse_prev_l="$ENC_L"
            _rse_prev_r="$ENC_R"
        else
            drain_rx
        fi
        [ -n "$SHORT_SLEEP" ] && sleep "$SHORT_SLEEP" 2>/dev/null || true
    done
    echo "[错误] 连续 10 次未能读到稳定的编码器数据，请检查串口 $DEV 和供电" >&2
    return 1
}

init_uart() {
    echo "[初始化] 正在初始化 $DEV 并检查 ESP32 编码器通信 (PPR=$PPR, PWM_FREQ=$PWM_FREQ)..."
    if ! read_encoder_once "init"; then
        echo "[警告] 带 CMD_INIT 首次探测失败，重试一次..." >&2
        if ! read_encoder_once "init"; then
            echo "[错误] 无法从 $DEV 读取编码器，请确认串口连接且无其他程序占用" >&2
            exit 1
        fi
    fi
    UART_READY=1
    [ -n "$SHORT_SLEEP" ] && sleep "$SHORT_SLEEP" 2>/dev/null || true
    drain_rx
    if [ "$MODE" = "drive" ]; then
        send_config
        [ -n "$SHORT_SLEEP" ] && sleep "$SHORT_SLEEP" 2>/dev/null || true
        send_stop
        [ -n "$SHORT_SLEEP" ] && sleep "$SHORT_SLEEP" 2>/dev/null || true
        drain_rx
    else
        send_stop
        [ -n "$SHORT_SLEEP" ] && sleep "$SHORT_SLEEP" 2>/dev/null || true
        drain_rx
    fi
}

init_csv_files() {
    if [ ! -f "$OUT_CSV" ]; then
        echo "trial,mode,target_cm,actual_mm,left_pwm,right_pwm,ppr,dL_ticks,dR_ticks,avg_abs_ticks,rev_L,rev_R,rev_avg,ticks_per_cm,rev_per_m,equiv_diam_mm,lr_ratio" > "$OUT_CSV"
    fi
    if [ ! -f "$WHEELS_CSV" ]; then
        echo "distance_mm,angle_deg,left_ticks,right_ticks" > "$WHEELS_CSV"
    fi
}

record_measurement() {
    _rm_tag="$1"
    _rm_target_cm="$2"
    _rm_actual_mm="$3"
    _rm_dl="$4"
    _rm_dr="$5"
    _rm_lpwm="$6"
    _rm_rpwm="$7"

    _rm_abs_l=$(abs_val "$_rm_dl")
    _rm_abs_r=$(abs_val "$_rm_dr")
    _rm_avg_abs=$(( (_rm_abs_l + _rm_abs_r + 1) / 2 ))
    _rm_abs_mm=$(abs_val "$_rm_actual_mm")

    _rm_rev_l_m=$(( _rm_dl * 1000 / PPR ))
    _rm_rev_r_m=$(( _rm_dr * 1000 / PPR ))
    _rm_rev_avg_m=$(( _rm_avg_abs * 1000 / PPR ))

    _rm_rev_l_s=$(fmt_fixed "$_rm_rev_l_m" 3)
    _rm_rev_r_s=$(fmt_fixed "$_rm_rev_r_m" 3)
    _rm_rev_avg_s=$(fmt_fixed "$_rm_rev_avg_m" 3)

    if [ "$_rm_abs_mm" -gt 0 ]; then
        _rm_tpc_x100=$(( (_rm_avg_abs * 1000 + _rm_abs_mm / 2) / _rm_abs_mm ))
        _rm_rpm_x1000=$(( (_rm_rev_avg_m * 1000 + _rm_abs_mm / 2) / _rm_abs_mm ))
        _rm_tpc_s=$(fmt_fixed "$_rm_tpc_x100" 2)
        _rm_rpm_s=$(fmt_fixed "$_rm_rpm_x1000" 3)
    else
        _rm_tpc_s="0.00"
        _rm_rpm_s="0.000"
    fi

    if [ "$_rm_avg_abs" -gt 0 ] && [ "$_rm_abs_mm" -gt 0 ]; then
        # 周长(mm*100) = actual_mm * 100 * PPR / avg_abs_ticks；直径 = 周长 * 113 / 355 (精度 <0.01mm)
        _rm_circ_x100=$(( (_rm_abs_mm * 100 * PPR + _rm_avg_abs / 2) / _rm_avg_abs ))
        _rm_diam_x100=$(( (_rm_circ_x100 * 113 + 177) / 355 ))
        _rm_diam_s=$(fmt_fixed "$_rm_diam_x100" 2)
    else
        _rm_diam_s="0.00"
    fi

    if [ "$_rm_abs_r" -gt 0 ]; then
        _rm_lr_x1000=$(( (_rm_abs_l * 1000 + _rm_abs_r / 2) / _rm_abs_r ))
        _rm_lr_s=$(fmt_fixed "$_rm_lr_x1000" 3)
    else
        _rm_lr_s="0.000"
    fi

    _rm_actual_cm_s=$(fmt_fixed "$(( _rm_actual_mm * 10 ))" 2)
    echo "----------------------------------------------------------------"
    printf '[%s] 实测距离=%s cm (%d mm)\n' "$_rm_tag" "$_rm_actual_cm_s" "$_rm_actual_mm"
    printf '  编码器脉冲: dL=%d  dR=%d  平均|d|=%d ticks\n' "$_rm_dl" "$_rm_dr" "$_rm_avg_abs"
    printf '  车轮转数  : 左=%s 圈  右=%s 圈  平均=%s 圈  (按 PPR=%d)\n' "$_rm_rev_l_s" "$_rm_rev_r_s" "$_rm_rev_avg_s" "$PPR"
    printf '  标定参数  : %s ticks/cm | %s 圈/米 | 等效轮径=%s mm | |L/R|=%s\n' "$_rm_tpc_s" "$_rm_rpm_s" "$_rm_diam_s" "$_rm_lr_s"
    if [ "$_rm_abs_l" -lt 20 ] || [ "$_rm_abs_r" -lt 20 ]; then
        echo "  [警告] 至少一侧脉冲变化过小，请检查编码器接线或车轮是否打滑/未转！"
    fi
    echo "----------------------------------------------------------------"

    if [ "$_rm_tag" != "分段增量" ]; then
        TRIAL_NO=$(( TRIAL_NO + 1 ))
        printf '%d,%s,%s,%d,%d,%d,%d,%d,%d,%d,%s,%s,%s,%s,%s,%s,%s\n' \
            "$TRIAL_NO" "$MODE" "$_rm_target_cm" "$_rm_actual_mm" "$_rm_lpwm" "$_rm_rpwm" "$PPR" \
            "$_rm_dl" "$_rm_dr" "$_rm_avg_abs" "$_rm_rev_l_s" "$_rm_rev_r_s" "$_rm_rev_avg_s" \
            "$_rm_tpc_s" "$_rm_rpm_s" "$_rm_diam_s" "$_rm_lr_s" >> "$OUT_CSV"
        printf '%d,0,%d,%d\n' "$_rm_actual_mm" "$_rm_dl" "$_rm_dr" >> "$WHEELS_CSV"
    fi
}

run_push_mode() {
    echo "================================================================"
    echo "  模式: 推车法 (push) | 目标刻度: $DISTANCES cm | PPR=$PPR"
    echo "  结果将写入: $OUT_CSV 和 $WHEELS_CSV"
    echo "================================================================"
    echo "提示：在地面贴好 0 / 60 / 120 / 180 cm 标线，用同一车身参考点对准标线。"

    _pm_round=1
    while :; do
        echo ""
        printf '>>> [第 %d 轮] 请将小车摆在 0 cm 起点停稳，按回车记录起点 (输入 q 结束): ' "$_pm_round"
        read -r _pm_ans || break
        [ "$_pm_ans" = "q" ] || [ "$_pm_ans" = "Q" ] && break

        read_stable_encoder || exit 1
        _pm_l0="$ENC_L"
        _pm_r0="$ENC_R"
        _pm_prev_l="$_pm_l0"
        _pm_prev_r="$_pm_r0"
        _pm_prev_mm=0
        printf '[起点 0cm] L0=%d  R0=%d\n' "$_pm_l0" "$_pm_r0"

        for _pm_dist in $DISTANCES; do
            printf '请将小车沿直线推到 %s cm 标线停稳，按回车读数 (也可输入实际 cm 如 60.5，s 跳过，q 结束): ' "$_pm_dist"
            read -r _pm_input || return 0
            case "$_pm_input" in
                q|Q) return 0 ;;
                s|S) continue ;;
                '') _pm_cm_str="$_pm_dist" ;;
                *) _pm_cm_str="$_pm_input" ;;
            esac
            _pm_mm=$(cm_to_mm "$_pm_cm_str") || { echo "[警告] 无效距离 '$_pm_cm_str'，跳过该点"; continue; }

            read_stable_encoder || exit 1
            _pm_dl=$(( ENC_L - _pm_l0 ))
            _pm_dr=$(( ENC_R - _pm_r0 ))
            record_measurement "累计 0->${_pm_cm_str}cm" "$_pm_dist" "$_pm_mm" "$_pm_dl" "$_pm_dr" 0 0

            if [ "$_pm_prev_mm" -ne 0 ]; then
                _pm_seg_mm=$(( _pm_mm - _pm_prev_mm ))
                _pm_seg_dl=$(( ENC_L - _pm_prev_l ))
                _pm_seg_dr=$(( ENC_R - _pm_prev_r ))
                if [ "$_pm_seg_mm" -ne 0 ]; then
                    record_measurement "分段增量" "$_pm_dist" "$_pm_seg_mm" "$_pm_seg_dl" "$_pm_seg_dr" 0 0
                fi
            fi
            _pm_prev_l="$ENC_L"
            _pm_prev_r="$ENC_R"
            _pm_prev_mm="$_pm_mm"
        done

        _pm_round=$(( _pm_round + 1 ))
    done
}

run_drive_mode() {
    echo "================================================================"
    echo "  模式: 通电直行法 (drive) | 目标: $DISTANCES cm"
    echo "  PWM: 左=$LEFT_PWM 右=$RIGHT_PWM | PPR=$PPR"
    echo "  结果将写入: $OUT_CSV 和 $WHEELS_CSV"
    echo "================================================================"
    echo "【安全提醒】请留足网线余量、清空前方赛道，并安排一人随时准备切电；"
    echo "           行驶中按【回车】立刻刹车，或按 Ctrl+C 急停。"

    for _dm_dist in $DISTANCES; do
        while :; do
            echo ""
            printf '>>> [目标 %s cm] 请将小车摆在 0 cm 起点，按回车开始直行 (p 改PWM / s 跳过 / q 退出): ' "$_dm_dist"
            read -r _dm_cmd || return 0
            case "$_dm_cmd" in
                q|Q) return 0 ;;
                s|S) break ;;
                p|P)
                    printf '输入新 PWM (-80..80，当前 左=%d 右=%d，可填单个值或"左 右"): ' "$LEFT_PWM" "$RIGHT_PWM"
                    read -r _dm_np1 _dm_np2 || return 0
                    [ -n "${_dm_np2:-}" ] || _dm_np2="$_dm_np1"
                    if is_int "$_dm_np1" && is_int "$_dm_np2" && [ "$_dm_np1" -ge -80 ] && [ "$_dm_np1" -le 80 ] && [ "$_dm_np2" -ge -80 ] && [ "$_dm_np2" -le 80 ]; then
                        LEFT_PWM="$_dm_np1"
                        RIGHT_PWM="$_dm_np2"
                        echo "[已更新] 左=$LEFT_PWM 右=$RIGHT_PWM"
                    else
                        echo "[警告] 无效 PWM，保持原值"
                    fi
                    continue
                    ;;
            esac

            read_stable_encoder || exit 1
            _dm_l0="$ENC_L"
            _dm_r0="$ENC_R"
            printf '[起点] L0=%d R0=%d -> 启动直行...\n' "$_dm_l0" "$_dm_r0"

            : > "$RUNFLAG"
            DRIVING=1
            send_speeds "$LEFT_PWM" "$RIGHT_PWM" 2>/dev/null || true
            (
                while [ -f "$RUNFLAG" ]; do
                    sleep "$KEEPALIVE_SLEEP" 2>/dev/null || sleep 1
                    [ -f "$RUNFLAG" ] || break
                    send_speeds "$LEFT_PWM" "$RIGHT_PWM" 2>/dev/null || true
                done
            ) &
            SENDER_PID=$!

            printf '>>> 正在行驶 (PWM L=%d R=%d)，到达 %s cm 标线时立刻按【回车】刹车: ' "$LEFT_PWM" "$RIGHT_PWM" "$_dm_dist"
            read -r _dm_stop_enter || true

            stop_driving_now
            sleep 0.4 2>/dev/null || sleep 1
            send_stop
            [ -n "$SHORT_SLEEP" ] && sleep "$SHORT_SLEEP" 2>/dev/null || true

            read_stable_encoder || exit 1
            _dm_dl=$(( ENC_L - _dm_l0 ))
            _dm_dr=$(( ENC_R - _dm_r0 ))
            printf '[已停稳] L1=%d R1=%d (dL=%d dR=%d)\n' "$ENC_L" "$ENC_R" "$_dm_dl" "$_dm_dr"

            _dm_retry=0
            while :; do
                printf '请输入卷尺实测净距离(cm) [直接回车默认 %s，r 重测本档，s 丢弃]: ' "$_dm_dist"
                read -r _dm_meas || return 0
                case "$_dm_meas" in
                    r|R) _dm_mm=""; _dm_retry=1; break ;;
                    s|S) _dm_mm=""; break ;;
                    '') _dm_cm_str="$_dm_dist" ;;
                    *) _dm_cm_str="$_dm_meas" ;;
                esac
                if _dm_mm=$(cm_to_mm "$_dm_cm_str"); then
                    break
                fi
                echo "[警告] 请输入数字，例如 60 或 61.5"
            done

            if [ "$_dm_retry" -eq 1 ]; then
                continue
            fi
            if [ -n "$_dm_mm" ]; then
                record_measurement "直行 ${_dm_cm_str}cm" "$_dm_dist" "$_dm_mm" "$_dm_dl" "$_dm_dr" "$LEFT_PWM" "$RIGHT_PWM"
            fi
            break
        done
    done
}

run_watch_mode() {
    echo "================================================================"
    echo "  模式: 实时观测 (watch) | PPR=$PPR | 按 Ctrl+C 退出"
    echo "  提示：架空车轮后用手将单个车轮精确转满 1 圈，看 dL/dR 是否等于 $PPR"
    echo "================================================================"
    read_stable_encoder || exit 1
    _wm_l0="$ENC_L"
    _wm_r0="$ENC_R"
    printf '[零点] L0=%d R0=%d\n' "$_wm_l0" "$_wm_r0"
    while :; do
        drain_rx
        if read_encoder_once "--no-init"; then
            _wm_dl=$(( ENC_L - _wm_l0 ))
            _wm_dr=$(( ENC_R - _wm_r0 ))
            _wm_rl=$(fmt_fixed "$(( _wm_dl * 1000 / PPR ))" 3)
            _wm_rr=$(fmt_fixed "$(( _wm_dr * 1000 / PPR ))" 3)
            printf 'L=%-8d R=%-8d | dL=%-8d (%s 圈)  dR=%-8d (%s 圈)\n' \
                "$ENC_L" "$ENC_R" "$_wm_dl" "$_wm_rl" "$_wm_dr" "$_wm_rr"
        else
            echo "[警告] 读取超时，重试..."
        fi
        sleep 0.2 2>/dev/null || sleep 1
    done
}

check_idle
init_uart

case "$MODE" in
    push)
        init_csv_files
        run_push_mode
        ;;
    drive)
        init_csv_files
        run_drive_mode
        ;;
    watch)
        run_watch_mode
        ;;
esac

if [ "$MODE" != "watch" ] && [ -f "$OUT_CSV" ]; then
    echo ""
    echo "=== 本次数据汇总 ($OUT_CSV) ==="
    cat "$OUT_CSV"
    sync 2>/dev/null || true
fi
