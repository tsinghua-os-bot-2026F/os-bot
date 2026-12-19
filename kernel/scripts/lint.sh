#!/usr/bin/env bash
# Run after a board build has generated the target config.
set -euo pipefail
source "$(dirname "$0")/build.sh"
export AX_ARCH=riscv64 AX_LOG=info AX_TARGET=riscv64gc-unknown-none-elf
export CARGO_UNSTABLE_JSON_TARGET_SPEC=true
export AR_riscv64gc_unknown_linux_musl=riscv64-linux-musl-ar
export CC_riscv64gc_unknown_linux_musl=riscv64-linux-musl-cc
export CXX_riscv64gc_unknown_linux_musl=riscv64-linux-musl-g++
export CFLAGS_riscv64gc_unknown_linux_musl="-march=rv64gc -mabi=lp64d -mcmodel=medany"
export CXXFLAGS_riscv64gc_unknown_linux_musl="$CFLAGS_riscv64gc_unknown_linux_musl"
# Use the board build's dependency versions without rewriting the vendor lockfile.
lint_dir="$tools_dir/v3-bsp-lint"
mkdir -p "$lint_dir"
cp Cargo.lock "$lint_dir/Cargo.lock"
cp ../vendor/sg200x-bsp/Cargo.toml "$lint_dir/Cargo.toml"
printf '\n[lib]\npath = "%s"\n' "$(realpath ../vendor/sg200x-bsp/src/lib.rs)" >> "$lint_dir/Cargo.toml"
cargo clippy --offline --manifest-path "$lint_dir/Cargo.toml" \
    --features jpu-stream-guard,uvc-packet-guard --no-deps --target riscv64gc-unknown-none-elf \
    --release
env "BINDGEN_EXTRA_CLANG_ARGS_riscv64gc-unknown-linux-musl=$bindgen_args" \
    cargo clippy --offline --no-deps --config tmp/axbuild/std/config-riscv64gc-unknown-linux-musl-dynamic.toml \
    -p starryos -p starry-kernel --lib --bin starryos --target scripts/targets/std/pie/riscv64gc-unknown-linux-musl.json \
    -Z unstable-options -Z json-target-spec --release \
    --features ax-driver/cvsd,ax-driver/serial,ax-std/smp,ax-std/std-compat,axplat-dyn/thead-mae,starryos/smp,starry-kernel/sg2002-camera-jpu-v3-r4,starry-kernel/sg2002-camera-sd-export
