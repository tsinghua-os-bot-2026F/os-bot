#!/bin/ash
# One-command competition mode switcher installed at /root/switch-mode.sh.
# Usage: /root/switch-mode.sh <safe|prelim384|prelim320|prelim512|finals384|finals320|finals512|status> [--restart]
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
    status)
        show_status
        ;;
    *)
        echo "Usage: $0 <safe|prelim384|prelim320|prelim512|finals384|finals320|finals512|status> [--restart]" >&2
        exit 2
        ;;
esac
