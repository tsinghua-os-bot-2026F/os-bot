#!/usr/bin/env bash
set -euo pipefail
base=$(cd "$(dirname "$0")" && pwd)
stage=${1:-wired-feedback}
feedback=false
if [[ $stage == wired-feedback ]]; then
    stage=wired-hybrid
    feedback=true
fi
case $stage in
    wired|wired-qemu|wired-r3|wired-hybrid|wired-hybrid-qemu|race|race-qemu) ;;
    *) echo "Unknown kernel target: $stage" >&2; exit 2 ;;
esac
out="$base/out/$stage"
work=${WS_C_BUILD:-$HOME/workstream-c}
if $feedback; then
    out="$base/out/wired-feedback"
    work=${WS_C_BUILD:-$HOME/.cache/aka00-wired-feedback}
    mkdir -p "$work"
    if [[ ! -e $work/tools ]]; then ln -s "$HOME/workstream-c/tools" "$work/tools"; fi
    export AKARS_TOOLCHAIN_DIR="${AKARS_TOOLCHAIN_DIR:-$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0}"
    export CARGO_NET_OFFLINE=true
fi
model="$base/../akars/models/tennis384-raw.cvimodel"
if [[ $stage == race* ]]; then
    case "${AKA_RACE_MODE:-p2}" in
        p2) out="$base/../race/build/$stage" ;;
        p3) out="$base/../race/build/p3/$stage" ;;
        *) echo 'Unknown competition profile' >&2; exit 2 ;;
    esac
    work="$HOME/.cache/aka00-race-$stage"
    mkdir -p "$work"
    [[ ! -L $work && ! -L $work/tgoskits && ! -L $work/sg200x-bsp ]]
    if [[ ! -e $work/tools ]]; then ln -s "$HOME/workstream-c/tools" "$work/tools"; fi
    export WS_C_BUILD="$work"
    export AKARS_TOOLCHAIN_DIR="${AKARS_TOOLCHAIN_DIR:-$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0}"
    export CARGO_NET_OFFLINE=true
fi
if [[ $stage == wired-hybrid* || $stage == race* ]]; then
    (cd "$base/../akars" && sha256sum -c "$base/src/boot/model.sha256")
fi
mkdir -p "$work" "$out"
work=$(realpath "$work")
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
cache=${AKA00_SOURCE_CACHE:-$HOME/aka-kernel-build/.build-tools}
for repo in tgoskits sg200x-bsp; do
    archive=$(python3 -IB "$base/scripts/prepare.py" --cache "$cache" --source "$repo")
    src="$work/$repo"
    mkdir -p "$src"
    [[ ! -L $src && ! -e $src/.git ]] || exit 1
    if git -C "$src" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        echo 'WS_C_BUILD must be outside a Git checkout' >&2
        exit 1
    fi
    case $repo in
        tgoskits)
            rm -rf "$src/os/StarryOS/kernel/src" "$src/Cargo.toml" "$src/Cargo.lock"
            rm -f "$src/drivers/ax-driver/src/net/cvitek.rs" "$src/os/StarryOS/configs/board/aka-00-sg2002-wired.toml"
            rm -f "$src/components/axcpu/src/riscv/xthead.rs"
            ;;
        sg200x-bsp) rm -rf "$src/src" "$src/Cargo.toml" "$src/Cargo.lock" ;;
    esac
    tar -xzmf "$archive" --strip-components=1 -C "$src"
    camera_profile=phase0
    if { $feedback || [[ $stage == race ]]; } && [[ $repo == sg200x-bsp ]]; then camera_profile=c1; fi
    (cd "$src" && git apply --whitespace=error "$base/patches/$camera_profile-$repo.patch")
    (cd "$src" && git apply --whitespace=error "$base/patches/storage-$repo.patch")
    if [[ $stage == wired* ]]; then
        (cd "$src" && git apply --whitespace=error "$base/patches/wired-$repo.patch")
    fi
done
cd "$work/tgoskits"
git apply --whitespace=error "$base/patches/storage-sd.patch"
git apply --whitespace=error "$base/patches/storage-dtime.patch"
git apply --whitespace=error "$base/patches/storage-inode-release.patch"
if [[ $stage == wired-r3 || $stage == wired-hybrid || $stage == race ]]; then
    bsp="$work/sg200x-bsp"
    camera=os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera
    ext4=components/rsext4/src
    (cd "$bsp" && git apply --whitespace=error --exclude=src/usb/class/uvc.rs "$base/patches/sg200x-bsp.patch")
    install -Dm644 "$base/src/jpu/wait.rs" "$bsp/src/jpu/wait.rs"
    (cd "$bsp" && git apply --whitespace=error "$base/patches/r3-sg200x-bsp.patch")
    install -Dm644 -t "$camera" "$base/src/camera/"{profile,recovery}.rs
    install -Dm644 "$base/src/storage/dma_pages.rs" os/arceos/modules/axmm/src/dma_pages.rs
    install -Dm644 "$base/src/storage/journal_format.rs" "$ext4/jbd2/journal_format.rs"
    install -Dm644 "$base/src/storage/journal_tests.rs" "$ext4/blockdev/journal_tests.rs"
    git apply --whitespace=error "$base/patches/r3-tgoskits.patch"
    if $feedback || [[ $stage == race ]]; then git apply --whitespace=error "$base/patches/feedback-tgoskits.patch"; fi
fi
if [[ $stage != *-qemu || $stage == race-qemu ]]; then
    git apply --whitespace=error "$base/patches/vector-context-tgoskits.patch"
fi
if [[ $stage == wired-hybrid* || $stage == race* ]]; then
    git apply --whitespace=error "$base/patches/encoder-scheduling.patch"
    grep -qF 'const DEFAULT_TICKS_PER_SEC: usize = 1000;' os/arceos/modules/axruntime/build.rs
    grep -qF 'const MAX_TIME_SLICE: usize = 1;' os/arceos/modules/axtask/src/api.rs
    grep -qF '"sched-rr"' os/StarryOS/kernel/Cargo.toml
    for change in elf-loader boot-model; do
        patch --batch --forward --fuzz=0 -p1 -i "$base/patches/$change.patch"
    done
    source_dir=os/StarryOS/kernel/src
    install -m644 -t "$source_dir/mm" "$base/src/elf/"{records,metrics}.rs
    install -m644 "$base/src/boot/model.rs" "$source_dir/model.rs"
    install -m644 "$model" "$source_dir/tennis384-raw.cvimodel"
    grep -qF 'if !user_linked' "$source_dir/mm/loader.rs"
    grep -qF 'model::stage()' "$source_dir/entry.rs"
    test -s "$source_dir/mm/records.rs"
fi
if [[ $stage == race* ]]; then
    python3 -IB "$base/../race/prepare.py" "$stage" "$work"
    if [[ $stage == race-qemu ]]; then
        cargo starry build --config "$base/../race/qemu.toml" --arch riscv64
        binary=target/riscv64gc-unknown-linux-musl/release/starryos.bin
        python3 -IB "$base/verify/check_hybrid.py" "$binary"
        grep -aqF 'rr_slice_us=1000' "$binary"
        install -m644 "$binary" "$out/starryos.bin"
        (cd "$out" && sha256sum starryos.bin | tee SHA256SUMS)
        exit 0
    fi
fi
if [[ $stage == wired* ]]; then
    if [[ $stage == *-qemu ]]; then
        cargo starry build --config "$base/verify/wired-qemu.toml" --arch riscv64
        if [[ $stage == wired-hybrid-qemu ]]; then
            python3 -IB "$base/verify/check_hybrid.py" target/riscv64gc-unknown-linux-musl/release/starryos.bin
            grep -aqF 'rr_slice_us=1000' target/riscv64gc-unknown-linux-musl/release/starryos.bin
        fi
        install -m644 target/riscv64gc-unknown-linux-musl/release/starryos.bin "$out/starryos.bin"
        (cd "$out" && sha256sum starryos.bin | tee SHA256SUMS)
        exit 0
    fi
    board=os/StarryOS/configs/board/aka-00-sg2002
    if [[ $stage == wired-r3 || $stage == wired-hybrid ]]; then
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
if [[ $stage == wired-r3 || $stage == wired-hybrid || $stage == race ]]; then
    grep -aqF 'cvi-camera jpu-v3-' "$image"
fi
if [[ $stage == wired-hybrid || $stage == race ]]; then
    python3 -IB "$base/verify/check_hybrid.py" "$image"
    grep -aqF 'rr_slice_us=1000' "$image"
fi
if grep -aqE 'AKA00-Debug|aka00_wifi_boot|wlan0 device registered|SDIO1 HW init' "$image"; then
    echo 'Unexpected radio driver in offline image' >&2
    exit 1
fi
bash "$base/verify-fit.sh" "$image" | tee "$out/fit.txt"
python3 -IB "$base/verify/check_storage.py" "$work" --image "$image" --elf "${image%.uimg}" | tee "$out/storage.txt"
install -m 644 "$image" "$out/starryos.uimg"
if [[ $stage == wired* || $stage == race ]]; then
    install -m644 "${image%.uimg}" "$out/starryos.elf"
    (cd "$out" && sha256sum starryos.elf > starryos.elf.sha256)
fi
cd "$out"
sha256sum starryos.uimg | tee SHA256SUMS
if [[ $stage == wired ]]; then
    python3 -IB "$base/../card-tools/wired.py" boot
elif $feedback; then
    python3 -IB "$base/../card-tools/wired.py" boot-feedback
elif [[ $stage == wired-hybrid ]]; then
    python3 -IB "$base/../card-tools/wired.py" boot-hybrid
fi
