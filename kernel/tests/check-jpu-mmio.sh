#!/usr/bin/env bash
# Test private JPU paths against RAM-backed registers, without modifying the BSP.
set -euo pipefail
cd "$(dirname "$0")/.."
scratch=$(mktemp -d "$PWD/.build-tools/jpu-mmio.XXXXXX")
trap 'rm -rf "$scratch"' EXIT
cp -r vendor/sg200x-bsp/src/jpu "$scratch/jpu"
cp tests/test-jpu-mmio.rs "$scratch/jpu/mmio_tests.rs"
printf '\n#[cfg(test)] #[path = "mmio_tests.rs"] mod mmio_tests;\n' >> "$scratch/jpu/decoder.rs"
cat > "$scratch/lib.rs" <<'EOF'
pub mod jpu;
pub mod soc { pub const TOP_BASE: usize = 0; }
pub mod utils {
    pub mod cache {
        use std::cell::Cell;
        thread_local! { pub static CLEAN: Cell<usize> = const { Cell::new(0) }; }
        pub fn dcache_clean_range(_: usize, len: usize) { CLEAN.set(len); }
        pub fn dcache_invalidate_range(_: usize, _: usize) {}
    }
}
EOF
cat > "$scratch/Cargo.toml" <<'EOF'
[package]
name = "jpu-mmio-test"
version = "0.1.0"
edition = "2024"
[workspace]
[lib]
path = "lib.rs"
[features]
default = ["jpu-bounded-wait", "jpu-stream-guard", "jpu-frame-buffer-reuse"]
jpu-bounded-wait = []
jpu-stream-guard = []
jpu-frame-buffer-reuse = []
[dependencies]
tock-registers = "=0.10.1"
log = "=0.4.33"
EOF
# The BSP's static JPU pool is accessed under one camera lock in production.
"$HOME/.cargo/bin/cargo" +nightly-2026-05-28 test --offline --lib \
    --manifest-path "$scratch/Cargo.toml" -- --test-threads=1
