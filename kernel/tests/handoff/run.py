#!/usr/bin/env python3
"""Run the akars frame slot against simulated reads in a throwaway QEMU guest."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os
import re
import subprocess
import sys

HERE = Path(__file__).resolve().parent
KERNEL = HERE.parents[1]
FEED = KERNEL.parent / "akars/src/frame_feed.rs"
MIB = 1 << 20
HOOK = "/usr/bin/starry-run-case-tests"


def run(*args, **kw):
    return subprocess.run(args, check=True, **kw)


def main(image, kernel):
    source = FEED.read_text(encoding="utf-8")
    anchor = "                        std::thread::yield_now();"
    if source.count(anchor) != 1:
        raise ValueError("Review the new producer loop before inserting the probe")
    variant = source.replace(anchor, """                        if crate::HANDOFF.load(std::sync::atomic::Ordering::Relaxed) {
                            std::thread::yield_now();
                        }""")
    if image.stat().st_size != 164 * MIB or not kernel.is_file():
        raise ValueError("Need the r4 selfcheck card image and sd-export-qemu kernel")
    with TemporaryDirectory(prefix="handoff-") as tmp:
        work = Path(tmp)
        feed = work / "feed.rs"
        feed.write_text(variant, encoding="utf-8")
        app = work / "probe"
        run("rustc", "+stable", "--edition=2021", "-O", "--target", "riscv64gc-unknown-linux-musl",
            "-C", "target-feature=+crt-static", "-C", "linker=riscv64-linux-musl-gcc",
            HERE / "probe.rs", "-o", app,
            env=dict(os.environ, FEED_RS=str(feed)))
        if b"INTERP" in run("readelf", "-l", app, capture_output=True).stdout:
            raise ValueError("The guest probe must use static musl")
        disk = work / "card.img"
        root = work / "root.ext4"
        with image.open("rb") as original:
            prefix = original.read(61 * MIB)
            root.write_bytes(original.read(100 * MIB))
            tail = original.read()
        hook = work / "hook"
        hook.write_text("#!/bin/ash\n/root/probe\nexec /root/camera-export poweroff\n")
        original_hook = run("debugfs", "-R", f"cat {HOOK}", root, capture_output=True).stdout
        if original_hook != (KERNEL / "scripts/akars-selfcheck.sh").read_bytes():
            raise ValueError("Not the r4 selfcheck image")
        def update(command):
            run("debugfs", "-w", "-R", command, root, stdout=subprocess.DEVNULL)

        for dst, src in ((HOOK, hook), ("/root/probe", app)):
            if dst == HOOK:
                update(f"rm {dst}")
            update(f'write "{src}" {dst}')
            update(f"set_inode_field {dst} mode 0100755")
            if run("debugfs", "-R", f"cat {dst}", root, capture_output=True).stdout != src.read_bytes():
                raise ValueError(f"Readback mismatch for {dst}")
        run("e2fsck", "-fn", root, stdout=subprocess.DEVNULL)
        with disk.open("wb") as out:
            out.write(prefix)
            out.write(root.read_bytes())
            out.write(tail)
        with (work / "boot.log").open("w+b") as output:
            try:
                run("qemu-system-riscv64", "-machine", "virt", "-cpu", "thead-c906", "-smp", "1",
                    "-m", "512M", "-nographic", "-no-reboot", "-kernel", kernel,
                    "-append", "root=/dev/vda2 rw console=ttyS0,115200",
                    "-device", "virtio-blk-pci,drive=disk0", "-drive",
                    f"if=none,id=disk0,format=raw,file={disk}", timeout=90,
                    stdout=output, stderr=subprocess.STDOUT)
            except subprocess.SubprocessError:
                output.seek(0)
                print(output.read().decode("utf-8", "replace")[-3000:], file=sys.stderr)
                raise
            output.seek(0)
            log = output.read().decode("utf-8", "replace")
        rows = re.findall(r"HANDOFF busy=.*?request95_us=\d+", log)
        timers = re.findall(r"TIMER busy=.*?sleep95_us=\d+", log)
        if len(rows) != 5 or len(timers) != 3 or "HANDOFF complete" not in log:
            print(log[-3000:], file=sys.stderr)
            raise RuntimeError("Guest did not finish all trials")
        print(*rows, *timers, sep="\n")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: run.py SELF_CHECK_IMG STARRYOS_SD_EXPORT_QEMU_BIN")
    main(*map(Path, sys.argv[1:]))
