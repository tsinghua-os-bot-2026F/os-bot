"""Exercise the binary from the final IMG with an isolated pseudo-UART, then boot a copy."""
from concurrent.futures import ThreadPoolExecutor
from functools import reduce
import json
from operator import xor
import os
from pathlib import Path
import pty
import runpy
import select
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time

REPO = Path(__file__).resolve().parents[2]
TOOLS = REPO / "kernel/.build-tools"
VERIFY = runpy.run_path(str(REPO / "kernel/scripts/verify-akars-image.py"))
QEMU = os.environ.get("QEMU_RISCV64") or shutil.which("qemu-riscv64") or str(
    Path.home() / "qemu-7.0.0/build/qemu-riscv64")


def frame(cmd, data=b""):
    body = bytes([cmd, len(data)]) + data
    return b"\xaa\x55" + body + bytes([reduce(xor, body)])


def replay(program, mode):
    master, slave = pty.openpty()
    mux = program.parent / (mode + ".mux")
    mux.touch()
    # The guest can only access the PTY. Never open the workstation's ttyS1.
    info, writer = os.pipe()
    args = ["bwrap", "--die-with-parent", "--info-fd", str(writer), "--ro-bind", "/", "/", "--dev", "/dev",
            "--dev-bind", os.ttyname(slave), "/dev/ttyS1", "--bind", str(mux), "/dev/pinmux",
            "--", QEMU, str(program)]
    commands, pending = [], b""
    start = time.monotonic()
    proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, pass_fds=(writer,))
    os.close(writer)
    try:
        with os.fdopen(info) as stream:
            guest_pid = json.load(stream)["child-pid"]
        while True:
            if time.monotonic() - start > 10:
                raise TimeoutError(mode)
            if not select.select([master], [], [], .03)[0]:
                if proc.poll() is not None:
                    break
                continue
            pending += os.read(master, 4096)
            while len(pending) >= 5 and len(pending) >= pending[3] + 5:
                size = pending[3] + 5
                packet, pending = pending[:size], pending[size:]
                cmd, data = packet[2], packet[4:-1]
                assert packet == frame(cmd, data), packet
                commands.append((cmd, data, time.monotonic() - start))
                if cmd == 0x01:
                    assert not data
                    if mode == "no-init":
                        continue
                    # Split a valid ACK across two reads, after a stale ACK.
                    os.write(master, frame(0x80, b"\xff") + b"\xaa")
                    time.sleep(.003)
                    os.write(master, frame(0x80, b"\x01")[1:])
                elif cmd == 0x02:
                    assert data == struct.pack(">HH", 4680, 20000)
                    if mode == "bad-config":
                        os.write(master, frame(0x80, b"\x01") + frame(0x80)[:-1] + b"\x00")
                    else:
                        os.write(master, frame(0x80))
                elif cmd == 0x22:
                    assert not data
                    if mode != "no-encoder":
                        # Deliberate bias. Left counts decrease, right counts increase.
                        i = sum(c == 0x22 for c, _, _ in commands) - 1
                        if any(c == 0x12 for c, _, _ in commands):
                            i = 12
                        os.write(master, frame(0x22, struct.pack(">ii", 500 - 1000*i, 100 + 1500*i)))
                elif cmd in (0x10, 0x12):
                    os.write(master, frame(0x80, bytes([cmd])))
                    if mode == "cancel" and cmd == 0x10 and data[0] and commands[-1][2] > 2.4:
                        os.kill(guest_pid, signal.SIGTERM)
                else:
                    assert cmd == 0xff and not data
        output = proc.communicate(timeout=1)[0].decode(errors="replace")
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        os.close(master)
        os.close(slave)

    assert not pending and commands and commands[-1][0] == 0xff, (mode, commands, output)
    assert b"0x68 6" in mux.read_bytes(), output
    motion = [(cmd, data) for cmd, data, _ in commands if cmd in (0x10, 0x12)]
    if mode in ("no-init", "bad-config"):
        assert proc.returncode == 1 and not motion, (mode, output)
        expected = "CMD_INIT: no ACK" if mode == "no-init" else "CMD_CONFIG: no ACK"
        assert expected in output, output
        print("PASS", mode, "no drive")
        return

    drives = [t for cmd, data, t in commands if cmd == 0x10 and data[0] == 0]
    assert drives and drives[0] >= 2.0, (mode, output)
    expected = [(0x10, bytes([side, 0, 27])) for side in (0, 1)] * len(drives)
    expected += [(0x12, bytes([side])) for side in (0, 1)] * 3
    assert motion == expected, motion
    elapsed = next(t for cmd, _, t in commands if cmd == 0x12) - drives[0]
    if mode == "cancel":
        assert proc.returncode == 1 and elapsed < 1, (elapsed, output)
    else:
        assert proc.returncode == 0 and 2.95 <= elapsed <= 3.15, (elapsed, output)
        assert 30 <= len(drives) <= 39, drives
        if mode == "no-encoder":
            assert "encoder=unavailable" in output, output
        else:
            assert "left_mm=505.1 right_mm=757.6 right_minus_left_mm=252.5" in output, output
    print(f"PASS {mode}: {len(drives)} pairs +27/+27, brake at {elapsed:.3f}s")


def boot(image, tmp):
    disk = tmp / "copy.img"
    shutil.copyfile(image, disk)
    args = ["qemu-system-riscv64", "-machine", "virt", "-cpu", "thead-c906", "-m", "512M",
            "-nographic", "-no-reboot", "-nic", "none", "-kernel", str(TOOLS / "starryos-sd-export-qemu.bin"),
            "-append", "root=/dev/vda2 rw console=ttyS0,115200", "-device", "virtio-blk-pci,drive=d0",
            "-drive", f"if=none,id=d0,format=raw,file={disk}"]
    for n in (1, 2):
        log = tmp / "console.log"
        with log.open("wb") as stream, subprocess.Popen(
            args, stdin=subprocess.PIPE, stdout=stream, stderr=subprocess.STDOUT
        ) as vm:
            try:
                deadline = time.monotonic() + 15
                while vm.poll() is None and time.monotonic() < deadline:
                    if b"root@starry:" in log.read_bytes():
                        vm.communicate(b"sh /usr/bin/starry-run-case-tests; poweroff -f\n", timeout=12)
                        break
                    time.sleep(.1)
            finally:
                if vm.poll() is None:
                    vm.kill()
                    vm.wait()
        text = log.read_text(errors="replace")
        assert vm.returncode == 0 and text.count("AKA-00 straight,") == 1, text[-1500:]
        assert "kernel panic" not in text and "Could not unmount" not in text, text[-1500:]
        with disk.open("rb") as f:
            fat = VERIFY["Fat32"](f, 1024 * 1024)
            logs = [e for e in fat.list_root() if e["short"].startswith("STR0")]
            assert len(logs) == n, logs
            for e in logs:
                record = fat.read_file(e["start"], e["size"])
                assert b"straight test aborted" in record and b"exit_code=1" in record, record
                assert b"first drive sent" not in record, record
        print(f"PASS boot {n}: missing UART, one attempt, STR{n:04d}.TXT persisted")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Run without -O to enable checks")
    image = Path(sys.argv[1]) if len(sys.argv) > 1 else REPO / "delivery/aka00-straight/aka00-straight-3s.img"
    with tempfile.TemporaryDirectory() as folder:
        work = Path(folder)
        binary = work / "straight"
        with image.open("rb") as f:
            root = VERIFY["Ext4"](f, 61 * 1024 * 1024)
            binary.write_bytes(root.data(root.inode(root.resolve("/root/straight"))))
        binary.chmod(0o755)
        cases = ["normal", "no-encoder", "cancel", "no-init", "bad-config"]
        with ThreadPoolExecutor(max_workers=len(cases)) as pool:
            tasks = [pool.submit(replay, binary, case) for case in cases]
            for task in tasks:
                task.result()
        boot(image, work)
