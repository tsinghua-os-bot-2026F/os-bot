#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export AKA_RACE_MODE="${1:-p2}"
[[ $AKA_RACE_MODE == p2 || $AKA_RACE_MODE == p3 ]] || exit 2
python3 -IB race/package.py --check-base
mkdir -p race/build
exec 8>race/build/build.lock
flock -n 8 || { echo '已有比赛版构建在运行。'; exit 1; }
# WSL --exec from 00-重新构建.cmd skips the login shell's Cargo setup.
export PATH="${CARGO_HOME:-$HOME/.cargo}/bin:$PATH"
export CARGO_BUILD_JOBS=5
bash race/build-app.sh
bash kernel/build.sh race
WS_C_BUILD="$HOME/.cache/aka00-race-race" bash kernel/verify/check-r3.sh
bash kernel/build.sh race-qemu
python3 -IBu race/package.py
python3 -IBu kernel/verify/check_xthead.py
python3 -IBu race/test.py
