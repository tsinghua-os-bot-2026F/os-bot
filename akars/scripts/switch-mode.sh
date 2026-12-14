#!/bin/sh
# One-command competition mode switcher installed at /root/switch-mode.sh.
# Usage: /root/switch-mode.sh <safe|prelim384|prelim320|prelim512|finals384|finals320|finals512|model384|model320|model512|modelv4|status> [--restart]
set -eu

MODE="${1:-status}"
ACTION="${2:-}"
ROOT="/root"
PROFILES="$ROOT/profiles"

show_status() {
    echo "=== akars active mode ==="
    ls -l "$ROOT/active.cvimodel" 2>/dev/null || echo "active.cvimodel: (missing)"
    head -n 2 "$ROOT/akars.toml" 2>/dev/null || echo "akars.toml: (missing)"
}

refresh_warm_model() {
    /bin/busybox rm -f /tmp/akars-warm/model.meta 2>/dev/null || rm -f /tmp/akars-warm/model.meta 2>/dev/null || true
    if [ -x "$ROOT/warmup.sh" ]; then
        /bin/sh "$ROOT/warmup.sh" --model-only || true
    fi
}

apply_model_only() {
    MODEL="$1"
    if [ ! -f "$ROOT/$MODEL" ]; then
        echo "missing model: $ROOT/$MODEL" >&2
        exit 1
    fi
    ln -sfn "$MODEL" "$ROOT/active.cvimodel.tmp"
    mv -f "$ROOT/active.cvimodel.tmp" "$ROOT/active.cvimodel"
    sync
    refresh_warm_model
    echo "[switch-mode] switched active model to $MODEL (kept existing akars.toml)"
    show_status
    if [ "$ACTION" = "--restart" ] && [ -x /etc/init.d/chenlongos-akars ]; then
        /etc/init.d/chenlongos-akars restart
        /etc/init.d/chenlongos-akars status || true
    fi
}

apply_mode() {
    PROFILE="$1"
    MODEL="$2"
    if [ ! -f "$PROFILES/$PROFILE" ]; then
        echo "missing profile: $PROFILES/$PROFILE" >&2
        exit 1
    fi
    if [ ! -f "$ROOT/$MODEL" ]; then
        echo "missing model: $ROOT/$MODEL" >&2
        exit 1
    fi
    cp "$PROFILES/$PROFILE" "$ROOT/akars.toml.tmp"
    mv "$ROOT/akars.toml.tmp" "$ROOT/akars.toml"
    ln -sfn "$MODEL" "$ROOT/active.cvimodel.tmp"
    mv -f "$ROOT/active.cvimodel.tmp" "$ROOT/active.cvimodel"
    sync
    refresh_warm_model
    echo "[switch-mode] switched to $MODE ($PROFILE + $MODEL)"
    show_status
    if [ "$ACTION" = "--restart" ] && [ -x /etc/init.d/chenlongos-akars ]; then
        /etc/init.d/chenlongos-akars restart
        /etc/init.d/chenlongos-akars status || true
    else
        echo "Restart service: /etc/init.d/chenlongos-akars restart"
    fi
}

case "$MODE" in
    safe)
        apply_mode "01-safe-baseline.toml" "yolov8n_tennis_v4.cvimodel"
        ;;
    prelim384)
        apply_mode "02-prelim-fast.toml" "tennis384-raw.cvimodel"
        ;;
    prelim320)
        apply_mode "02-prelim-fast.toml" "tennis320-raw.cvimodel"
        ;;
    prelim512)
        apply_mode "02-prelim-fast.toml" "tennis512-raw.cvimodel"
        ;;
    finals384)
        apply_mode "03-finals-10ball.toml" "tennis384-raw.cvimodel"
        ;;
    finals320)
        apply_mode "03-finals-10ball.toml" "tennis320-raw.cvimodel"
        ;;
    finals512)
        apply_mode "03-finals-10ball.toml" "tennis512-raw.cvimodel"
        ;;
    model384)
        apply_model_only "tennis384-raw.cvimodel"
        ;;
    model320)
        apply_model_only "tennis320-raw.cvimodel"
        ;;
    model512)
        apply_model_only "tennis512-raw.cvimodel"
        ;;
    modelv4)
        apply_model_only "yolov8n_tennis_v4.cvimodel"
        ;;
    status)
        show_status
        ;;
    *)
        echo "Usage: $0 <safe|prelim384|prelim320|prelim512|finals384|finals320|finals512|model384|model320|model512|modelv4|status> [--restart]" >&2
        exit 2
        ;;
esac
