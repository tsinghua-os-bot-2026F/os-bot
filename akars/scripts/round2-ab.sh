#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
report="$repo/target/round2/bench"
mkdir -p "$report"
samples=("$repo"/target/race-samples/*.jpg)
[[ -f "${samples[0]}" ]]
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
tar xf target/round2/baseline/source.tar.gz -C "$tmp"
cp examples/round2_bench.rs "$tmp/examples/"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/akars-race-target}"
base_target="$CARGO_TARGET_DIR-round1"
(cd "$tmp" && CARGO_TARGET_DIR="$base_target" cargo +stable rustc --locked --release --example round2_bench -- --cfg round_one)
cargo +stable build --locked --release --example round2_bench
for round in 1 2 3; do
  order=(r1 r2)
  if [[ $round == 2 ]]; then order=(r2 r1); fi
  for version in "${order[@]}"; do
    bin="$CARGO_TARGET_DIR/release/examples/round2_bench"
    if [[ $version == r1 ]]; then bin="$base_target/release/examples/round2_bench"; fi
    "$bin" "${samples[@]}" > "$report/$version-$round.txt"
  done
  diff <(grep -E '^(sample|result)' "$report/r1-$round.txt") <(grep -E '^(sample|result)' "$report/r2-$round.txt")
done
