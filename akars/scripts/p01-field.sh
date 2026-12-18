#!/bin/sh
set -eu
umask 077
cd "$(dirname "$0")"
mode=${1:-check}
case "$mode" in
    check|grip|lag|lag-link|lag-left|lag-right|lag-verify|observe-p0|observe-p1|observe-p2|run-p0|run-p1|run-p2) ;;
    *) echo '用法 sh p01-field.sh [check|lag|lag-link|observe-p0|observe-p1|observe-p2|run-p0|run-p1|run-p2 次数]，自动转向请使用 p01-auto-lag.ps1。' >&2; exit 2 ;;
esac
limit=1
if [ "$mode" = run-p2 ]; then
    [ "$#" -eq 2 ] || exit 2
    case "$2" in
        [1-9]|10) limit=$2 ;;
        *) echo 'P2 双红桶投放次数应为 1 到 10。' >&2; exit 2 ;;
    esac
elif [ "$mode" = run-p1 ]; then
    limit=${2-10}
    case "$limit" in
        2|3|10) ;;
        *) echo '多球试跑次数仅支持 2、3 或 10。' >&2; exit 2 ;;
    esac
    [ "$#" -le 2 ] || exit 2
elif [ "$mode" = lag-left ] || [ "$mode" = lag-right ] || [ "$mode" = lag-verify ]; then
    [ "$#" -eq 2 ] && [ "$2" = --drive ] || exit 2
else
    [ "$#" -le 1 ] || exit 2
fi
sha256sum -c SHA256SUMS
model=/root/active.cvimodel
test -r "$model"
for profile in 06-p0.toml 07-p1.toml 08-p2.toml; do
    result=$(./akars map-check "$profile" 2>&1) || { echo "$result" >&2; exit 1; }
    echo "$profile $result"
    case "$result" in *'smart_ready=false assist_ready=true'*) ;; *) exit 1 ;; esac
done
idle() {
    if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 || pidof akars map_frames capture-bench grab-cal turn-cal speed-cal >/dev/null 2>&1; then
        echo '有进程正在使用车辆设备，取消本次操作。' >&2
        exit 1
    fi
}
idle
if [ "$mode" = check ]; then
    echo '检查通过，未启动运动或采集。'
    exit 0
fi
if [ "$mode" = lag-link ]; then
    exec ./akars lag-link
fi
if [ -s /tmp/aka00-384-20411c19.cvimodel ]; then
    model=$(sh /etc/init.d/chenlongos-akars model-path)
    test -r "$model"
fi
case "$mode" in
    *-p2) profile=08-p2.toml ;;
    *-p1|lag-verify|grip) profile=07-p1.toml ;;
    *) profile=06-p0.toml ;;
esac
if [ "$mode" = grip ]; then
    folder=$(mktemp -d /tmp/akars-grip-XXXXXX)
    cp "$profile" "$folder/profile.toml"
    cp SHA256SUMS "$folder/BUILD"
    echo "夹爪标定请使用电脑 16 号脚本。临时记录 $folder"
    exec ./akars grip-cal "$model" "$profile" "$folder"
fi
folder=$(mktemp -d /tmp/akars-field-XXXXXX)
echo "本次日志保存在 $folder ，关机前请导出。"
cp "$profile" "$folder/profile.toml"
export AKARS_MAP_TRACE="$folder/map.csv"
{
    echo "[field] mode=$mode profile=$profile model=$model"
    if [ -r SHA256SUMS ]; then
        while read -r digest name; do
            case "$name" in
                akars|"$profile") echo "[field] sha256=$digest file=$name" ;;
            esac
        done < SHA256SUMS
    fi
} >"$folder/run.log"
run_logged() {
    result=0
    "$@" >>"$folder/run.log" 2>&1 || result=$?
    echo "[field] exit_code=$result" >>"$folder/run.log"
    if [ "$result" -ne 0 ]; then
        tail -18 "$folder/run.log"
        exit "$result"
    fi
}
case "$mode" in
    lag-left|lag-right|lag-verify)
        sweep=${mode#lag-}
        export AKARS_MAP_SAMPLES="$folder/samples.csv" AKARS_MAP_TARGET=bucket
        echo "自动转向 $sweep 。保持场地无人、手离开车轮、网线宽松，准备随时断电。"
        idle
        run_logged timeout -s TERM 32 ./akars lag-turn "$model" "$profile" "$sweep" --drive
        tail -8 "$folder/run.log"
        grep -Fq '[lag] stationary, BRAKE and STOP sent' "$folder/run.log" || exit 1
        grep -Fq '[lag] complete sweep=' "$folder/run.log" || exit 1
        grep -Eq '^\[observe\] usable_frames=[0-9]+ skipped=0 encoder_errors=0 resets=0$' "$folder/run.log" || exit 1
        ;;
    lag|observe-*)
        frames=120
        if [ "$mode" = observe-p2 ]; then
            export AKARS_MAP_TARGET=bucket
            echo 'P2 双红桶观察，仅采集图像和编码器，预测选桶。'
        fi
        if [ "$mode" = lag ]; then
            frames=260
            export AKARS_MAP_TARGET=bucket
            echo '仅采集图像和编码器。固定红桶，手动让车身绕轮轴中点小角度往返转动，让桶留在画面内。'
        fi
        export AKARS_MAP_SAMPLES="$folder/samples.csv"
        run_logged ./akars map-observe "$model" --config "$profile" --frames "$frames"
        tail -5 "$folder/run.log"
        ;;
    run-*)
        duration=$((30 * limit))
        if [ "$duration" -gt 180 ]; then duration=180; fi
        echo "实车运动测试 $mode ，完成 $limit 次投放流程后停车，上限 $duration 秒，10 秒后启动。请清空场地，留出线缆余量，随时准备断电停车。"
        sleep 10
        idle
        export AKARS_TRACE="$folder/control.csv" AKARS_FIELD_IMAGES="$folder"
        run_logged timeout -s TERM "$duration" ./akars hunt "$model" --config "$profile" --motor /dev/ttyS1 --arm /dev/ttyS2 --stop-after-deposits "$limit"
        tail -8 "$folder/run.log"
        grep -Fq '[hunt] BRAKE and STOP requested' "$folder/run.log" || exit 1
        if grep -Fq 'reason=search_exhausted' "$folder/run.log"; then
            echo '本轮搜索结束，未确认可追踪的球，已发停车指令。请核实停车并保留现场日志和画面。' >&2
            exit 1
        fi
        if grep -Fq '[hunt] stopping reason=' "$folder/run.log"; then
            grep -F '[hunt] stopping reason=' "$folder/run.log"
            echo '控制器已请求停车，请确认车轮停止，检查夹爪和前方障碍，关机前保留本次日志。' >&2
            exit 1
        fi
        if grep -Eq '\[hunt\] (deposit|retreat) aborted' "$folder/run.log"; then
            echo '未能确认停稳或安全退桶。请检查现场和日志，确认机械臂状态。' >&2
            exit 1
        fi
        grep -Fq "[hunt] deposit sequence complete count=$limit " "$folder/run.log" || {
            echo '测试中止或超时，未完成预定次数的投放流程。' >&2
            exit 1
        }
        echo "已完成 $limit 次投放动作。请用现场视频核实实际入桶数。"
        ;;
esac
