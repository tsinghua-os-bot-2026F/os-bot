#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
samples=("$repo"/target/race-samples/*.jpg)
[[ -f "${samples[0]}" ]]
mkdir -p target/race-handoff
report="$repo/target/race-handoff"
base=$(mktemp -d)
trap 'rm -rf -- "$base"' EXIT
git archive 20822289 | tar xf - -C "$base"
mkdir -p "$base/examples"
cp examples/race_bench.rs "$base/examples/"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-race-target}"
original_target="$CARGO_TARGET_DIR-baseline-20822289"
(cd "$base" && CARGO_TARGET_DIR="$original_target" cargo +stable rustc --release --locked --example race_bench -- --cfg race_baseline)
cp "$original_target/release/examples/race_bench" "$base/baseline"
cargo +stable build --release --locked --example race_bench
for round in 1 2 3; do
  "$base/baseline" "${samples[@]}" | tee "$report/baseline-$round.txt"
  "$CARGO_TARGET_DIR/release/examples/race_bench" "${samples[@]}" | tee "$report/candidate-$round.txt"
  diff <(sed -n '/^checksum=/p; /^tensor_fnv64=/p' "$report/baseline-$round.txt") <(sed -n '/^checksum=/p; /^tensor_fnv64=/p' "$report/candidate-$round.txt")
done
