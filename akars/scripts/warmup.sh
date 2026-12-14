#!/bin/sh
# Pre-warm akars binary, active cvimodel, TPU shared libraries, and USB UVC camera
# into RAM (/tmp/akars-warm + kernel session cache) before a match starts.
# Zero ext4 writes: all staging and logs live under /tmp.
#
# Usage: sh /root/warmup.sh [--model-only] [--no-camera] [--force]
set -eu
umask 077

AKARS_HOME="${AKARS_HOME:-/root}"
WARM_DIR="${AKARS_WARM_DIR:-/tmp/akars-warm}"
MODEL_ONLY=0
NO_CAMERA=0
FORCE=0

for arg in "$@"; do
    case "$arg" in
        --model-only) MODEL_ONLY=1 ;;
        --no-camera) NO_CAMERA=1 ;;
        --force) FORCE=1 ;;
        -h|--help)
            echo "Usage: $0 [--model-only] [--no-camera] [--force]"
            exit 0
            ;;
        *)
            echo "Unknown option: $arg" >&2
            exit 2
            ;;
    esac
done

uptime_sec() {
    if [ -r /proc/uptime ]; then
        read -r up _rest </proc/uptime 2>/dev/null && [ -n "$up" ] && {
            printf '%s\n' "$up"
            return 0
        }
    fi
    echo 0
}

safe_rm() {
    /bin/busybox rm -f "$@" 2>/dev/null || rm -f "$@" 2>/dev/null || true
}

file_stamp() {
    # Metadata-only stamp (size + mtime) via ls -lL in pure POSIX sh: avoids SD reads and awk.
    # shellcheck disable=SC2046
    set -- $(ls -lL "$1" 2>/dev/null || true)
    [ "$#" -ge 8 ] && printf '%s:%s:%s:%s\n' "$5" "$6" "$7" "$8"
}

resolve_model() {
    if [ -n "${AKARS_MODEL:-}" ] && [ -r "$AKARS_MODEL" ]; then
        printf '%s\n' "$AKARS_MODEL"
    elif [ -r "$AKARS_HOME/active.cvimodel" ]; then
        printf '%s\n' "$AKARS_HOME/active.cvimodel"
    elif [ -r "$AKARS_HOME/tennis384-raw.cvimodel" ]; then
        printf '%s\n' "$AKARS_HOME/tennis384-raw.cvimodel"
    else
        printf '%s\n' "$AKARS_HOME/yolov8n_tennis_v4.cvimodel"
    fi
}

t0=$(uptime_sec)
mkdir -p "$WARM_DIR"
LOG="$WARM_DIR/warmup.log"

# Bail out cleanly if /tmp has less than 8 MiB free (keep SD fallback intact).
if command -v df >/dev/null 2>&1; then
    avail_kb=$(df -k /tmp 2>/dev/null | {
        read -r _hdr && read -r _fs _tot _used avail _rest && printf '%s\n' "$avail"
    } || true)
    case "$avail_kb" in
        ''|*[!0-9]*) ;;
        *)
            if [ "$avail_kb" -lt 8192 ]; then
                echo "[warmup] skip RAM staging: /tmp avail=${avail_kb}KB < 8192KB" >"$LOG"
                exit 0
            fi
            ;;
    esac
fi

MODEL=$(resolve_model)
staged_bin=skip
staged_model=skip

if [ "$MODEL_ONLY" -eq 0 ] && [ -x "$AKARS_HOME/akars" ]; then
    bin_stamp=$(file_stamp "$AKARS_HOME/akars" || true)
    cur_bin_stamp=$(cat "$WARM_DIR/bin.meta" 2>/dev/null || true)
    if [ "$FORCE" -eq 1 ] || [ ! -x "$WARM_DIR/akars" ] || [ -z "$bin_stamp" ] || [ "$bin_stamp" != "$cur_bin_stamp" ]; then
        cp "$AKARS_HOME/akars" "$WARM_DIR/akars.tmp"
        chmod 755 "$WARM_DIR/akars.tmp"
        mv -f "$WARM_DIR/akars.tmp" "$WARM_DIR/akars"
        printf '%s\n' "$bin_stamp" >"$WARM_DIR/bin.meta"
        staged_bin=copied
    else
        staged_bin=cached
    fi
fi

if [ -r "$MODEL" ]; then
    model_stamp=$(file_stamp "$MODEL" || true)
    cur_model_stamp=$(cat "$WARM_DIR/model.meta" 2>/dev/null || true)
    if [ "$FORCE" -eq 1 ] || [ ! -r "$WARM_DIR/active.cvimodel" ] || [ -z "$model_stamp" ] || [ "$model_stamp" != "$cur_model_stamp" ]; then
        cp "$MODEL" "$WARM_DIR/active.cvimodel.tmp"
        mv -f "$WARM_DIR/active.cvimodel.tmp" "$WARM_DIR/active.cvimodel"
        printf '%s\n' "$model_stamp" >"$WARM_DIR/model.meta"
        staged_model=copied
    else
        staged_model=cached
    fi
else
    safe_rm "$WARM_DIR/active.cvimodel" "$WARM_DIR/model.meta"
fi

if [ "$MODEL_ONLY" -eq 1 ]; then
    t1=$(uptime_sec)
    echo "[warmup] model-only uptime=${t0}->${t1} model=$MODEL($staged_model)" >>"$LOG"
    exit 0
fi

# Warm TPU runtime shared libraries into kernel page cache (skip symlinks to avoid double SD reads).
for lib in /lib/libcviruntime.so* /lib/libcvikernel.so* /lib/libcnpy.so* /lib/libcvimath.so* /lib/libz.so* /lib/libgcc_s.so*; do
    [ -f "$lib" ] && [ ! -L "$lib" ] && cat "$lib" >/dev/null 2>&1 || true
done

cam_status=skipped
if [ "$NO_CAMERA" -eq 0 ]; then
    if /bin/sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 || pidof akars >/dev/null 2>&1; then
        cam_status=busy
    else
        WARM_BIN="$AKARS_HOME/akars"
        [ -x "$WARM_DIR/akars" ] && WARM_BIN="$WARM_DIR/akars"
        if "$WARM_BIN" camera-warm --config "$AKARS_HOME/akars.toml" --prepare >>"$LOG" 2>&1; then
            cam_status=ok
        else
            cam_status=warn
        fi
    fi
fi

t1=$(uptime_sec)
summary="[warmup] done uptime=${t0}->${t1} bin=$staged_bin model=$MODEL($staged_model) camera=$cam_status"
echo "$summary" >>"$LOG"
echo "$summary"
