"""Boot a throwaway copy of the automatic card in offline RISC-V QEMU."""
import argparse
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import time

HERE = Path(__file__).resolve().parent
MIB = 1024 * 1024
CHECK = """#!/bin/sh
set -e
svc=/etc/init.d/chenlongos-akars
case "$1" in
  offline)
    sh "$svc" status
    grep -Fxq ready /tmp/auto-hunt.trace
    original=$(cat /run/akars.pid)
    sh "$svc" start
    test "$original" = "$(cat /run/akars.pid)"
    sh "$svc" stop
    grep -Fxq stopped /tmp/auto-hunt.trace
    sleep 1
    test ! -f /run/akars.pid
    ;;
  disabled)
    test ! -e /tmp/auto-hunt.trace
    test ! -e /root/akars-boot.log
    test ! -e /run/akars.pid
    ;;
  missing-uart)
    cat /root/akars-boot.log
    grep -Fq '[motor] failed to open /dev/ttyS1' /root/akars-boot.log
    test ! -e /root/akars-boot.prev.log
    ;;
esac
if sh "$svc" status; then exit 1; fi
echo "AUTO-TEST-PASS $1"
"""


def run(*args):
    return subprocess.run(args, check=True, capture_output=True).stdout


def boot(image, kernel, work, mode):
    disk = work / "scratch.img"
    root = work / "root.ext4"
    shutil.copyfile(image, disk)
    with disk.open("rb") as card:
        card.seek(61 * MIB)
        root.write_bytes(card.read(100 * MIB))

    def install(name, source, replace=False):
        if replace:
            run("debugfs", "-w", "-R", "rm " + name, root)
        run("debugfs", "-w", "-R", f'write "{source}" {name}', root)
        run("debugfs", "-w", "-R", f"set_inode_field {name} mode 0100755", root)
        if run("debugfs", "-R", "cat " + name, root) != source.read_bytes():
            raise ValueError(name)

    # Keep the shipped startup entry point, service and configuration untouched.
    install("/root/verify-auto.sh", work / "guest")
    if mode == "missing-uart":
        # The board's vendor musl uses XThead instructions unavailable in QEMU.
        libc = Path(run("riscv64-linux-musl-gcc", "-print-file-name=libc.so").decode().strip())
        install("/lib/libc.so", libc, replace=True)
    else:
        install("/root/akars", work / "fixture", replace=True)
    if mode == "disabled":
        install("/root/disable-hunt", work / "disabled")
    run("e2fsck", "-fn", root)
    with disk.open("r+b") as card, root.open("rb") as part:
        card.seek(61 * MIB)
        shutil.copyfileobj(part, card)

    args = ["qemu-system-riscv64", "-machine", "virt", "-cpu", "thead-c906", "-m", "512M",
            "-nographic", "-no-reboot", "-nic", "none", "-kernel", str(kernel),
            "-append", "root=/dev/vda2 rw console=ttyS0,115200", "-device", "virtio-blk-pci,drive=d0",
            "-drive", f"if=none,id=d0,format=raw,file={disk}"]
    log = work / "console.log"
    with log.open("wb") as stream, subprocess.Popen(
        args, stdin=subprocess.PIPE, stdout=stream, stderr=subprocess.STDOUT
    ) as vm:
        try:
            deadline = time.monotonic() + 25
            while vm.poll() is None and time.monotonic() < deadline:
                if b"root@starry:" in log.read_bytes():
                    time.sleep(2)
                    # Send only to the VM's serial console.
                    vm.communicate(f"sh /root/verify-auto.sh {mode}; poweroff -f\n".encode(), timeout=18)
                    break
                time.sleep(0.1)
        except subprocess.TimeoutExpired:
            pass
        finally:
            if vm.poll() is None:
                vm.kill()
                vm.wait()
    text = log.read_text(errors="replace")
    if vm.returncode != 0 or f"AUTO-TEST-PASS {mode}" not in text or "kernel panic" in text:
        raise RuntimeError(f"{mode} failed:\n{text[-1500:]}")
    print("PASS", mode, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("qemu_kernel", type=Path)
    args = parser.parse_args()
    if not args.image.is_file() or args.image.stat().st_size != 164 * MIB:
        raise ValueError("Expected a 164 MiB r4 image file")
    with TemporaryDirectory(prefix="auto-hunt-qemu-") as folder:
        work = Path(folder)
        (work / "guest").write_text(CHECK)
        (work / "disabled").write_text("standby\n")
        run("riscv64-linux-musl-gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-static",
            "-Os", "-s", HERE / "field-fixture.c", "-o", work / "fixture")
        for mode in ("offline", "disabled", "missing-uart"):
            boot(args.image, args.qemu_kernel, work, mode)


if __name__ == "__main__":
    main()
