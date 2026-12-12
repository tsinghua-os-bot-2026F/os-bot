#!/usr/bin/env bash
set -euo pipefail
base=$(cd "$(dirname "$0")" && pwd)
stage=${1:-phase0}
case $stage in phase0|c1|c2a|c2b) ;; *) exit 2 ;; esac
out="$base/out/$stage"
work=${WS_C_BUILD:-$HOME/workstream-c}
mkdir -p "$work" "$out"
export PATH="$work/tools/usr/bin:$HOME/.cargo/bin:$PATH"
export LD_LIBRARY_PATH="$work/tools/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
if [[ -d $work/tools/usr/lib/llvm-21 ]]; then
    export LIBCLANG_PATH="$work/tools/usr/lib/x86_64-linux-gnu"
    export CLANG_PATH="$work/tools/usr/bin/clang-21"
fi
if ! command -v riscv64-linux-musl-cc >/dev/null && [[ -n ${AKARS_TOOLCHAIN_DIR:-} ]]; then
    mkdir -p "$work/cross"
    for tool in cc gcc ar ranlib objcopy; do
        binary=${tool/#cc/gcc}
        ln -sfn "$AKARS_TOOLCHAIN_DIR/bin/riscv64-unknown-linux-musl-$binary" "$work/cross/riscv64-linux-musl-$tool"
    done
    export PATH="$work/cross:$PATH"
fi
command -v mkimage
command -v dumpimage
command -v dtc
exec 9>"$work/build.lock"
flock -n 9 || exit 1
for repo in tgoskits sg200x-bsp; do
    case $repo in
        tgoskits) rev=88d98bd140358a947dc5baab2d6feb69e27b8e72 ;;
        sg200x-bsp) rev=222ae7d8ec7da98bd3b393b8528ac7310b1508ae ;;
    esac
    src="$work/$repo"
    mkdir -p "$src"
    [[ ! -e $src/.git && $(realpath "$src") != $(realpath "$base/$repo") ]] || exit 1
    case $repo in
        tgoskits) rm -rf "$src/os/StarryOS/kernel/src" "$src/Cargo.toml" "$src/Cargo.lock" ;;
        sg200x-bsp) rm -rf "$src/src" "$src/Cargo.toml" "$src/Cargo.lock" ;;
    esac
    git -C "$base/$repo" archive "$rev" | tar -xmf - -C "$src"
    (cd "$src" && git apply --whitespace=error "$base/patches/$stage-$repo.patch")
done
cd "$work/tgoskits"
cargo starry defconfig aka-00-sg2002
cargo starry build
image=target/riscv64gc-unknown-linux-musl/release/starryos.uimg
bash "$base/verify-fit.sh" "$image" | tee "$out/fit.txt"
install -m 644 "$image" "$out/starryos.uimg"
cd "$out"
sha256sum starryos.uimg | tee SHA256SUMS
