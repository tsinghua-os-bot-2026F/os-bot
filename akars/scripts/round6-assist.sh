#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-map-r6-target}"
export CARGO_NET_OFFLINE=true
export AKARS_OUTPUT_DIR=target/round6/assist-05
profile=profiles/05-map-smart.toml

python3 - "$profile" <<'PY'
import json
import math
import statistics
import sys
import tomllib
from pathlib import Path

def check(condition, message):
    if not condition:
        raise SystemExit(message)

def record(name):
    return json.loads((Path('calibration') / name).read_text(encoding='utf-8'))

cfg = tomllib.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))
vehicle = record('aka00-20261213.json')
wheels = vehicle['wheel_check']
turns = record(wheels['turn_source'])
fit = turns['fit_for_assist']
scale = record(wheels['source'])['straight_fit']['shared_mm_per_tick']
chassis = cfg['chassis']
check(turns['excluded_steps'] == [1] and [row[0] for row in turns['samples']] == [2, 3, 4, 5, 6],
      'Expected only steps 2 through 6 of the field run')
check(scale == turns['mm_per_tick'] and math.isclose(
    math.pi * chassis['wheel_diameter_mm'] / cfg['motor']['ppr'], scale, rel_tol=1e-6),
    'Encoder distance scale mismatch')
bases = []
for step, direction, angle, left, right, duration, expected in turns['samples']:
    check(direction == ('L' if angle > 0 else 'R') and 60 <= abs(angle) <= 150, f'Bad turn {step}')
    ticks = right * chassis['encoder_right_sign'] - left * chassis['encoder_left_sign']
    base = ticks * scale / math.radians(angle)
    check(round(base, 4) == expected, f'Wheel base mismatch at turn {step}')
    bases.append(base)
median = statistics.median(bases)
spread = max(abs(base / median - 1) for base in bases) * 100
check(round(median, 4) == fit['median_mm'] == wheels['wheel_base_mm'] == chassis['wheel_base_mm']
      and round(spread, 4) == fit['max_deviation_pct'] and spread <= fit['allowed_deviation_pct'],
      'Inconsistent turn calibration')
expected_camera = {**vehicle['measured']['camera'], **vehicle['estimates']['camera'],
                   **vehicle['estimates']['bucket_apparent_size'],
                   'ball_diameter_mm': vehicle['measured']['ball_diameter_mm']}
for key, value in expected_camera.items():
    check(cfg['camera'][key] == value, f'Camera mismatch for {key}')
print(f'05 assist, {len(bases)} turns, base {median:.4f} mm, max deviation {spread:.4f}%')
PY

cargo +stable build --locked --offline --bin akars
result=$("$CARGO_TARGET_DIR/debug/akars" map-check "$profile" 2>&1) || { echo "$result" >&2; exit 1; }
echo "$result"
[[ "$result" == *'smart_ready=false assist_ready=true'* ]]
cargo +stable test --locked --offline --quiet assist_
bash scripts/race-cross.sh
install -m 644 "$profile" "$AKARS_OUTPUT_DIR/05-map-smart.toml"
(
    cd "$AKARS_OUTPUT_DIR"
    sha256sum akars 05-map-smart.toml > SHA256SUMS
    sha256sum -c SHA256SUMS
    tar -czf ../assist-05.tar.gz akars 05-map-smart.toml SHA256SUMS
)
sha256sum target/round6/assist-05.tar.gz
