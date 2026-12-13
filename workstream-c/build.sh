#!/usr/bin/env bash
set -euo pipefail
base=$(cd "$(dirname "$0")" && pwd)
stage=${1:-phase0}
case $stage in
    phase0|c1|c2a|c2b) profile=$stage ;;
    wired|wired-qemu|wired-r3) profile=phase0 ;;
    *) exit 2 ;;
esac
out="$base/out/$stage"
work=${WS_C_BUILD:-$HOME/workstream-c}
mkdir -p "$work" "$out"
export PATH="$work/tools/usr/bin:$work/cross:$HOME/.cargo/bin:$PATH"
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
        tgoskits)
            rm -rf "$src/os/StarryOS/kernel/src" "$src/Cargo.toml" "$src/Cargo.lock"
            rm -f "$src/drivers/ax-driver/src/net/cvitek.rs" "$src/os/StarryOS/configs/board/aka-00-sg2002-wired.toml"
            ;;
        sg200x-bsp) rm -rf "$src/src" "$src/Cargo.toml" "$src/Cargo.lock" ;;
    esac
    git -C "$base/$repo" archive "$rev" | tar -xmf - -C "$src"
    (cd "$src" && git apply --whitespace=error "$base/patches/$profile-$repo.patch")
    (cd "$src" && git apply --whitespace=error "$base/patches/storage-$repo.patch")
    if [[ $stage == wired* ]]; then
        (cd "$src" && git apply --whitespace=error "$base/patches/wired-$repo.patch")
    fi
done
cd "$work/tgoskits"
git apply --whitespace=error "$base/patches/storage-sd.patch"
git apply --whitespace=error "$base/patches/storage-dtime.patch"
if [[ $stage == wired-r3 ]]; then
    kernel="$base/../kernel"
    bsp="$work/sg200x-bsp"
    camera=os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera
    ext4=components/rsext4/src
    (cd "$bsp" && git apply --whitespace=error --exclude=src/usb/class/uvc.rs "$kernel/patches/sg200x-bsp.patch")
    install -Dm644 "$kernel/src/jpu/wait.rs" "$bsp/src/jpu/wait.rs"
    (cd "$bsp" && git apply --whitespace=error "$base/patches/r3-sg200x-bsp.patch")
    install -Dm644 -t "$camera" "$kernel/src/camera/"{profile,recovery}.rs
    install -Dm644 "$kernel/src/storage/dma_pages.rs" os/arceos/modules/axmm/src/dma_pages.rs
    install -Dm644 "$kernel/src/storage/journal_format.rs" "$ext4/jbd2/journal_format.rs"
    install -Dm644 "$kernel/src/storage/journal_tests.rs" "$ext4/blockdev/journal_tests.rs"
    git apply --whitespace=error "$base/patches/r3-tgoskits.patch"
fi
if [[ $stage == wired* ]]; then
    if [[ $stage == wired-qemu ]]; then
        cargo starry build --config "$base/verify/wired-qemu.toml" --arch riscv64
        install -m644 target/riscv64gc-unknown-linux-musl/release/starryos.bin "$out/starryos.bin"
        (cd "$out" && sha256sum starryos.bin | tee SHA256SUMS)
        exit 0
    fi
    board=os/StarryOS/configs/board/aka-00-sg2002
    if [[ $stage == wired-r3 ]]; then
        sed 's|starry-kernel/sg2002"|starry-kernel/sg2002-camera-jpu-v3-r3"|' "$board-wired.toml" > "$board.toml"
    else
        install -m644 "$board-wired.toml" "$board.toml"
    fi
fi
cargo starry defconfig aka-00-sg2002
cargo starry build
image=target/riscv64gc-unknown-linux-musl/release/starryos.uimg
grep -aqF 'mode=poll-single' "$image"
grep -aqF 'SDHCI FIFO timeout' "$image"
if [[ $stage == wired* ]]; then
    for required in 'wired12' 'cvitek,ethernet' 'aka00_eth'; do
        grep -aqF "$required" "$image"
    done
elif grep -aqF 'wired12' "$image"; then
    echo 'Unexpected wired driver in offline image' >&2
    exit 1
fi
if [[ $stage == wired-r3 ]]; then
    grep -aqF 'cvi-camera jpu-v3-' "$image"
fi
if grep -aqE 'AKA00-Debug|aka00_wifi_boot|wlan0 device registered|SDIO1 HW init' "$image"; then
    echo 'Unexpected radio driver in offline image' >&2
    exit 1
fi
bash "$base/verify-fit.sh" "$image" | tee "$out/fit.txt"
python3 -IB "$base/verify/check_storage.py" "$work" --image "$image" --elf "${image%.uimg}" | tee "$out/storage.txt"
install -m 644 "$image" "$out/starryos.uimg"
if [[ $stage == wired* ]]; then
    install -m644 "${image%.uimg}" "$out/starryos.elf"
    (cd "$out" && sha256sum starryos.elf > starryos.elf.sha256)
fi
cd "$out"
sha256sum starryos.uimg | tee SHA256SUMS
if [[ $stage == wired ]]; then
    python3 -IB "$base/../card-tools/wired.py" boot
fi
