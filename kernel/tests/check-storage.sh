#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tg="$PWD/tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72"
export PATH="$HOME/.cargo/bin:$PATH"
scratch=$(mktemp -d "$PWD/.build-tools/storage-tests.XXXXXX")
trap 'rm -rf "$scratch"' EXIT
cp "$tg/os/arceos/modules/axdma/src/dma.rs" "$scratch/"
cp "$tg/os/arceos/modules/axmm/src/dma_pages.rs" "$scratch/"
cp tests/test-storage-dma.rs "$scratch/lib.rs"
cat > "$scratch/Cargo.toml" <<EOF
[package]
name = "storage-dma-tests"
version = "0.1.0"
edition = "2024"
[workspace]
[lib]
path = "lib.rs"
[features]
sg2002-dma = []
[dependencies]
ax-allocator = { path = "$tg/memory/axallocator", features = ["slab"] }
ax-memory-addr = { path = "$tg/memory/memory_addr" }
ax-page-table-entry = { path = "$tg/memory/page_table_entry" }
ax-errno = { path = "$tg/components/axerrno" }
log = "=0.4.33"
EOF
cargo +nightly-2026-05-28 test --offline --lib --manifest-path "$scratch/Cargo.toml"
(cd "$tg" && cargo test --offline --locked -p rsext4 --lib)
python3 -B tests/check-jbd2-replay.py
