#!/usr/bin/env bash
set -euo pipefail
work=${WS_C_BUILD:-$HOME/workstream-c}
export PATH="$work/tools/usr/bin:$PATH"
export LD_LIBRARY_PATH="$work/tools/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
image=${1:?specify starryos.uimg}
header=$(mkimage -l "$image")
printf '%s\n' "$header"
grep -Eq 'Load Address: +0x80200000' <<<"$header"
grep -Eq 'Entry Point: +0x80200000' <<<"$header"
grep -q 'Architecture: RISC-V' <<<"$header"
grep -q 'Hash algo:    sha256' <<<"$header"
expected=$(awk '/Hash value:/ {print $3}' <<<"$header")
size=$(stat -c %s "$image")
(( size > 10000000 && size < 20000000 ))
payload=$(mktemp)
trap 'rm -f -- "$payload"' EXIT
dumpimage -T flat_dt -p 0 -o "$payload" "$image" >/dev/null
actual=$(sha256sum "$payload")
[[ ${actual%% *} == "$expected" ]]
printf 'Verified kernel payload: %s\n' "$expected"
