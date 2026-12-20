"""Run the application assembly in a C906FDV guest with StarryOS traps."""
from pathlib import Path
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "race"))
from test import BUILD, RELEASE, boot, debugfs, put, tools
from variant import P3


def main():
    tools()
    tc = Path(os.environ.get("AKARS_TOOLCHAIN_DIR", Path.home() / ".cache" /
              "Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0"))
    cc = tc / "bin/riscv64-unknown-linux-musl-gcc"
    src = ROOT / "akars/src"
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        image = work / "test.img"
        exe = work / "probe"
        subprocess.run([cc, "-march=rv64gc_xtheadvector", "-mabi=lp64d", "-O2",
            "-fno-builtin", "-fno-tree-vectorize", "-fno-tree-loop-distribute-patterns",
            "-pthread", "-Wl,--dynamic-linker=/lib/ld-musl-riscv64v0p7_xthead.so.1",
            HERE / "xthead_probe.c", HERE / "xthead_state.S",
            src / "memory_xthead.S", src / "i422_xthead.S", "-o", exe], check=True)
        shutil.copyfile(RELEASE / "rootfs.img", image)
        put(image, work, "/root/akars", exe.read_bytes())
        try:
            boot(image, "vector", b"[race] finished exit=0\r")
        finally:
            log = debugfs(image, "cat /root/race.log")
            (BUILD / "qemu-vector-probe.log").write_bytes(log)
            print(log.decode(errors="replace")[-1400:])
        if b"XTHEAD_PROBE_PASS" not in log:
            raise RuntimeError("C906 vector verification failed")
        # Publish only the executable that actually passed in the guest.
        dest = BUILD / "vector-check" if P3 else ROOT / "workstream-c/out/wired-feedback/vector-check"
        dest.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(exe, dest)
        sha = hashlib.sha256(dest.read_bytes()).hexdigest()
        dest.with_suffix(".sha256").write_text(sha + "  vector-check\n", encoding="ascii")
        print("Verified vector-check SHA-256", sha)


if __name__ == "__main__":
    main()
