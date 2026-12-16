"""Read-only camera stream using the team's wired SSH configuration."""
from pathlib import Path
import hashlib
import re
import subprocess

import numpy as np

BASE = Path(__file__).resolve().parents[1]
BIN = BASE / "target/camera-board/board_view"
HOST = "aka00-wired"
OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "ConnectionAttempts=1",
        "-F", str(BASE.parent / "card-tools/wired/ssh_config")]
SSH = ["ssh.exe", "-T", *OPTS, HOST]
IDLE = """
if pidof akars board_view map_frames perception_bench camera-bench capture-bench grab-cal turn-cal speed-cal encoder_latency >/dev/null 2>&1 ||
   sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1; then
    echo CAMERA_BUSY >&2
    exit 3
fi
test -c /dev/cvi-usb-camera0 || { echo NO_CAMERA >&2; exit 4; }
"""


def checked(command):
    try:
        result = subprocess.run(command, capture_output=True, timeout=24)
    except subprocess.TimeoutExpired as exc:
        raise OSError("有线连接超时，请检查车辆和网线。") from exc
    if result.returncode:
        raise OSError(result.stderr.decode(errors="replace").strip() or "有线传输失败")
    return result.stdout.decode().strip()


class Camera:
    def __init__(self):
        self.process = None

    def open(self):
        checksum = hashlib.sha256(BIN.read_bytes()).hexdigest()
        if BIN.with_suffix(".sha256").read_text().split() != [checksum, "board_view"]:
            raise OSError("相机采集程序校验失败，请重新构建。")
        directory = checked(SSH + ["set -eu\n" + IDLE + "umask 077; /bin/busybox mktemp -d /tmp/aka00-board-XXXXXX"])
        if not re.fullmatch(r"/tmp/aka00-board-[a-zA-Z0-9]{6}", directory):
            raise OSError("车上临时目录无效")
        clean = f"/bin/busybox rm -f {directory}/board_view; /bin/busybox rmdir {directory}"
        try:
            checked(["scp.exe", "-O", *OPTS, str(BIN), f"{HOST}:{directory}/board_view"])
            command = f"""set -eu
trap '{clean}' EXIT
{IDLE}
cd {directory}
echo '{checksum}  board_view' | sha256sum -c - >&2
chmod 700 board_view
./board_view
"""
            self.process = subprocess.Popen(SSH + [command], stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except Exception:
            checked(SSH + [clean])
            raise
        return self

    def read(self):
        proc = self.process
        try:
            proc.stdin.write(b"F")
            proc.stdin.flush()
            if proc.stdout.read(9) == b"Y640x360\n":
                raw = proc.stdout.read(640 * 360)
                if len(raw) == 640 * 360:
                    return np.frombuffer(raw, np.uint8).reshape(360, 640)
        except BrokenPipeError:
            pass
        self.close()
        raise OSError(proc.stderr.read().decode(errors="replace")[-360:] or "图像不完整，请重连")

    def close(self):
        proc = self.process
        if proc is None:
            return
        try:
            proc.stdin.close()
        except OSError:
            pass
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=3)
        self.process = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *args):
        self.close()
