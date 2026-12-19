#!/usr/bin/env bash
# Exercise the actual TPU worker and the actual ext4 volume in RAM only.
set -euo pipefail
cd "$(dirname "$0")/.."
tg="$PWD/tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72"
python3 -B tests/check-r4-abi.py
base=.build-tools/chenlongos-0.1.0.img
echo "fa6af9e723714eda1065e06be6feff5455d02f45f9b90f082987564723098640  $base" | sha256sum -c -
scratch=$(mktemp -d "$PWD/.build-tools/r4-tests.XXXXXX")
trap 'rm -rf "$scratch"' EXIT
cp -r "$tg/drivers/tpu/sg2002-tpu/src/tpu" "$scratch/tpu"
cp tests/test-r4-{tdma,replay}.rs "$scratch/"
cat > "$scratch/Cargo.toml" <<EOF
[package]
name = "r4-driver-regression"
version = "0.1.0"
edition = "2024"
[workspace]
[[bin]]
name = "tdma"
path = "test-r4-tdma.rs"
[[bin]]
name = "replay"
path = "test-r4-replay.rs"
[dependencies]
ax-kspin = { path = "$tg/components/kspin", features = ["host-test"] }
rsext4 = { path = "$tg/components/rsext4" }
log = "=0.4.33"
bitflags = "=2.13.0"
EOF
cargo +nightly-2026-05-28 build --offline --manifest-path "$scratch/Cargo.toml" --target-dir "$scratch/target"
"$scratch/target/debug/tdma"
"$scratch/target/debug/replay" "$base"
(cd "$tg" && cargo test --offline --locked -p rdif-serial --lib)
