"""Run UVC tests on the host, or UVC and scaler tests inside StarryOS."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


VERIFY = Path(__file__).resolve().parent
ROOT = VERIFY.parents[1]
PROBE = b"""#!/bin/sh
set -e
trap 'echo FEEDBACK_QEMU_FAILED; echo STORAGE_PROBE_OK' EXIT
/root/feedback-tests --test-threads=1 --nocapture
/root/preprocess-tests race_384_planes_match_generic_scaler --test-threads=1 --nocapture
trap - EXIT
echo FEEDBACK_QEMU_PASS
echo STORAGE_PROBE_OK
while true; do /bin/busybox sleep 60; done
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, nargs="?")
    parser.add_argument("--host", action="store_true", help="run camera tests on the host without an image")
    parser.add_argument("--cache", type=Path, default=Path.home() / ".cache/aka00-wired-feedback")
    args = parser.parse_args()
    if not args.host and args.log is None:
        parser.error("provide a QEMU log path or use --host")
    if not (args.cache / "sg200x-bsp/src/usb/class/uvc.rs").is_file():
        parser.error("first build kernel/build.sh wired-feedback")
    harness = args.cache / "verify-feedback"
    harness.mkdir(exist_ok=True)
    for name in ("camera.rs", "Cargo.toml", "Cargo.lock"):
        shutil.copyfile(VERIFY / name, harness / name)
    env = os.environ.copy()
    env["PATH"] = str(Path.home() / ".cargo/bin") + os.pathsep + env["PATH"]
    if args.host:
        subprocess.run(["cargo", "+stable", "test", "--offline", "--locked"], cwd=harness, env=env, check=True)
        return
    sys.path.insert(0, str(VERIFY))
    from hybrid_qemu import put
    from storage_qemu import boot

    env.setdefault("CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER", str(
        Path.home() / ".cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0/bin/riscv64-unknown-linux-musl-gcc"))
    env["RUSTFLAGS"] = "-C link-arg=-Wl,--dynamic-linker=/lib/ld-musl-riscv64v0p7_xthead.so.1"
    output = subprocess.check_output([
        "cargo", "+stable", "test", "--offline", "--release", "--locked", "--target",
        "riscv64gc-unknown-linux-musl", "--features", "wired-feedback", "--lib",
        "--no-run", "--message-format=json-render-diagnostics",
    ], cwd=harness, env=env, text=True)
    binaries = [event["executable"] for event in map(json.loads, output.splitlines())
                if event.get("executable") and event["profile"]["test"]]
    if len(binaries) != 1:
        raise RuntimeError(f"expected one test executable, got {binaries}")
    args.log.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="aka00-feedback-") as directory:
        scratch = Path(directory)
        disk = scratch / "root.img"
        source = os.environ.get("AKA00_ROOTFS") or ROOT / "card-tools/local/aka00-rootfs.img"
        shutil.copyfile(Path(source).expanduser(), disk)
        compiler = args.cache / "cross/riscv64-linux-musl-gcc"
        sysroot = Path(subprocess.check_output([compiler, "-print-sysroot"], text=True).strip())
        put(disk, scratch, "/lib/libc.so", (sysroot / "usr/lib64/lp64d/libc.so").read_bytes())
        put(disk, scratch, "/root/feedback-tests", Path(binaries[0]).read_bytes())
        put(disk, scratch, "/root/preprocess-tests", (ROOT / "akars/target/perception/board-tests").read_bytes())
        put(disk, scratch, "/usr/bin/starry-run-case-tests", PROBE)
        boot(ROOT / "kernel/out/wired-hybrid-qemu/starryos.bin", disk, args.log)
    serial = args.log.read_bytes()
    for marker in (b"FEEDBACK_QEMU_PASS", b"mock UVC requested=Some(80)", b"mock UVC requested=Some(120)",
                   b"mock UVC requested=None", b"plane=Y median_us=", b"plane=U median_us=", b"plane=V median_us="):
        if marker not in serial:
            raise RuntimeError(f"missing {marker!r} in {args.log}")
    print(args.log)


if __name__ == "__main__":
    main()
