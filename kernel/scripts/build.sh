#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root/tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72"
tools_dir="$root/.build-tools"
mkdir -p "$tools_dir"
export PATH="$tools_dir/usr/bin:$tools_dir/riscv64-linux-musl-cross/bin:$HOME/.cargo/bin:$PATH"
export LD_LIBRARY_PATH="$tools_dir/usr/lib/x86_64-linux-gnu"
export PKG_CONFIG_PATH="$tools_dir/usr/lib/x86_64-linux-gnu/pkgconfig"
if [[ -d "$tools_dir/usr/lib/x86_64-linux-gnu/pkgconfig" ]]; then
    export PKG_CONFIG_SYSROOT_DIR="$tools_dir"
fi
if [[ -d "$tools_dir/usr/lib/llvm-19/lib/clang/19" ]]; then
    export LIBCLANG_PATH="$tools_dir/usr/lib/x86_64-linux-gnu"
    clang_resource="$tools_dir/usr/lib/llvm-19/lib/clang/19"
else
    clang_resource="$(clang-19 -print-resource-dir)"
    export LIBCLANG_PATH="${LIBCLANG_PATH:-/usr/lib/llvm-19/lib}"
fi
export BINDGEN_EXTRA_CLANG_ARGS="-resource-dir=$clang_resource"
export CC_riscv64gc_unknown_none_elf=riscv64-linux-musl-gcc
export AR_riscv64gc_unknown_none_elf=riscv64-linux-musl-ar
export GIT_TERMINAL_PROMPT=0
export CARGO_BUILD_JOBS=6

sysroot="$(riscv64-linux-musl-gcc -print-sysroot)"
bindgen_args="--target=riscv64-linux-musl --sysroot=$sysroot -march=rv64gc -mabi=lp64d -mcmodel=medany -resource-dir=$clang_resource"
xtask=(env "BINDGEN_EXTRA_CLANG_ARGS_riscv64gc-unknown-linux-musl=$bindgen_args" cargo xtask)
board_config=os/StarryOS/configs/board/aka-00-sg2002.toml
if [[ "$0" == "${BASH_SOURCE[0]}" && "$#" -eq 0 ]]; then
    set -- sd-export-jpu-v3-r4 jpu-v3-r4
fi
for variant in "$@"; do
    if [[ "$variant" == sd-export-qemu ]]; then
        config="$tools_dir/qemu-camera-export.toml"
        cat > "$config" <<'EOF'
features = ["starry-kernel/boot-log-export", "ax-driver/serial", "ax-driver/virtio-blk"]
log = "Info"
target = "riscv64gc-unknown-none-elf"
EOF
        "${xtask[@]}" starry build --config "$config"
        cp target/riscv64gc-unknown-linux-musl/release/starryos.bin "$tools_dir/starryos-sd-export-qemu.bin"
        continue
    fi
    case "$variant" in
        lab-baseline) feature=sg2002-camera-profile ;;
        dma-reuse|sd-export-dma-reuse) feature=sg2002-camera-dma-reuse ;;
        uvc-eoi|sd-export-uvc-eoi) feature=sg2002-camera-uvc-eoi ;;
        jpu-v3|sd-export-jpu-v3) feature=sg2002-camera-jpu-v3 ;;
        jpu-v3-r2|sd-export-jpu-v3-r2) feature=sg2002-camera-jpu-v3-r2 ;;
        jpu-v3-r3|sd-export-jpu-v3-r3) feature=sg2002-camera-jpu-v3-r3 ;;
        jpu-v3-r4|sd-export-jpu-v3-r4) feature=sg2002-camera-jpu-v3-r4 ;;
        sd-export) feature=sg2002-camera-sd-export ;;
        *) printf 'Unknown variant: %s\n' "$variant" >&2; exit 2 ;;
    esac
    config_dir="$tools_dir/$variant-config"
    mkdir -p "$config_dir"
    config="$config_dir/aka-00-sg2002.toml"
    cp "${board_config%.toml}.its" "$config_dir/"
    sed "s|starry-kernel/sg2002\"|starry-kernel/$feature\"|" "$board_config" > "$config"
    if [[ "$variant" == sd-export-* ]]; then
        sed -i '/^features = \[/a\  "starry-kernel/sg2002-camera-sd-export",' "$config"
    fi
    "${xtask[@]}" starry build --config "$config"
    bash "$root/scripts/verify-camera-image.sh" "$variant"
done
