#!/bin/sh
# Run a single P0 measurement from an isolated /tmp package.
set -eu
umask 077
cd "$(dirname "$0")"
pkg=$(pwd)
lock=/tmp/aka00-p0-active
model=/tmp/aka00-384-20411c19.cvimodel
[ -r "$model" ] || model=/root/active.cvimodel
now() { read -r sec rest < /proc/uptime; echo "${sec%%.*}"; }
idle() {
    if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 ||
       pidof akars map_frames capture-bench grab-cal turn-cal speed-cal >/dev/null 2>&1; then
        echo "controller busy" >&2
        return 1
    fi
}
check() {
    sha256sum -c SHA256SUMS
    echo "20411c19cbff6f2cb1db656fac98dc8be8c9ad06b9f77839e9eca35885f5ba98  $model" | sha256sum -c -
    test -c /dev/cvi-usb-camera0 && test -c /dev/ttyS1 && test -c /dev/ttyS2 || exit 2
    idle
    result=$(./akars map-check 06-p0.toml 2>&1) || { echo "$result"; exit 2; }
    echo "$result"
    case "$result" in *'smart_ready=false assist_ready=true'*) ;; *) exit 2 ;; esac
    for app in nohup setsid sha256sum timeout pidof; do command -v "$app" >/dev/null; done
}
case "${1:-}" in
    check) check; [ ! -d "$lock" ] || { echo "pending P0 job"; exit 3; }; exit 0 ;;
    launch|worker) ;;
    *) exit 2 ;;
esac
[ "$#" -eq 4 ] || exit 2
mode=$2
delay=$3
case "$mode:$delay" in
    observe:4|observe:45|base:45|base:60|base:90|pickup:45|pickup:60|pickup:90|bucket:45|bucket:60|bucket:90) ;;
    *) exit 2 ;;
esac
case "$4" in ''|*[!a-zA-Z0-9_-]*) exit 2 ;; esac
job="$pkg/run-$4"
if [ "$1" = launch ]; then
    check
    mkdir "$job"
    mkdir "$lock" || { echo "already armed" >&2; exit 3; }
    echo "$job" >"$lock/owner"
    cp 06-p0.toml "$job/profile.toml"
    cp SHA256SUMS "$job/BUILD"
    echo "$mode" >"$job/mode"
    echo "$delay" >"$job/delay"
    # The worker gets no SSH file descriptors, terminal, or parent session.
    setsid nohup /bin/sh "$pkg/p0-board.sh" worker "$mode" "$delay" "$4" </dev/null >"$job/worker.log" 2>&1 &
    tries=0
    while [ ! -f "$job/armed" ] && [ "$tries" -lt 6 ]; do
        sleep 1
        tries=$((tries+1))
    done
    if [ ! -f "$job/armed" ]; then
        echo "No acknowledgement. Inspect $job before retry." >&2
        exit 4
    fi
    echo "ARMED $job $(cat "$job/armed") $(now)"
    echo "$4" > "$job/start"
    exit 0
fi
trap '' HUP
id=$4
[ "$(cat "$lock/owner")" = "$job" ] && [ "$(cat "$job/mode")" = "$mode" ] &&
    [ "$(cat "$job/delay")" = "$delay" ] || exit 3
mkdir "$job/once"
finish() {
    rc=$?
    trap - EXIT
    set +e
    echo "$rc" > "$job/exit_code"
    echo "$(now)" > "$job/finished"
    cd "$job" || exit 1
    set -- BUILD mode delay profile.toml armed finished exit_code
    for f in running run.log control.csv commands.csv motion.csv map.csv samples.csv far_*.jpg; do
        if [ -f "$f" ]; then set -- "$@" "$f"; fi
    done
    sha256sum "$@" > DIGEST
    if [ "$(cat "$lock/owner")" = "$job" ]; then
        unlink "$lock/owner" && /bin/busybox rmdir "$lock"
    fi
    echo "$rc" > DONE
    exit "$rc"
}
trap finish EXIT
echo "$(now)" >"$job/armed"
tries=0
while [ ! -f "$job/start" ]; do
    [ "$tries" -lt 12 ] || exit 4
    sleep 1
    tries=$((tries+1))
done
[ "$(cat "$job/start")" = "$id" ] || exit 4
sleep "$delay"
idle
[ ! -e "$job/cancel" ] || exit 5
sha256sum -c SHA256SUMS
echo "$(sha256sum 06-p0.toml | cut -d ' ' -f 1)  $job/profile.toml" | sha256sum -c -
echo "$(now)" >"$job/running"
export AKARS_MAP_TRACE="$job/map.csv"
if [ "${AKARS_P0_REVIEW:-0}" = 1 ]; then
    export AKARS_P0_REVIEW_DIR="$job"
fi
rc=0
if [ "$mode" = observe ]; then
    export AKARS_MAP_SAMPLES="$job/samples.csv"
    timeout -s TERM 24 ./akars map-observe "$model" --config "$job/profile.toml" --frames 36 >"$job/run.log" 2>&1 || rc=$?
    [ "$rc" -eq 0 ] || exit "$rc"
    grep -q 'usable_frames=' "$job/run.log"
else
    export AKARS_P0_TRIAL="$mode" AKARS_P0_MOTION="$job/motion.csv"
    export AKARS_TRACE="$job/control.csv" AKARS_COMMAND_TRACE="$job/commands.csv"
    timeout -s TERM 30 ./akars hunt "$model" --config "$job/profile.toml" \
        --motor /dev/ttyS1 --arm /dev/ttyS2 --stop-after-deposits 1 >"$job/run.log" 2>&1 || rc=$?
    [ "$rc" -eq 0 ] || exit "$rc"
    grep -Fq '[hunt] BRAKE and STOP requested' "$job/run.log" || exit 6
    grep -Fq '[hunt-summary] reason=deposit_limit' "$job/run.log" || exit 7
    grep -Fq '[p0] motion_rows=' "$job/run.log" || exit 8
    grep -Fq 'deposit sequence complete count=1 ' "$job/run.log" || exit 9
fi
