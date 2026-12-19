"""Read the actual prepared driver, including fields copied by prepare.py."""
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
src = root / "tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72/os/StarryOS/kernel/src"
driver = (src / "pseudofs/dev/cvi_usb_camera.rs").read_text()
profile = (src / "pseudofs/dev/cvi_usb_camera/profile.rs").read_text()
client = (root.parent / "akars/src/camera.rs").read_text()


def fields(text):
    body = text.split("struct CameraDiag {", 1)[1].split("}", 1)[0]
    return re.findall(r"(\w+):\s+(u\d+),", body)


layout = fields(profile)
if len(layout) != 13 or layout != fields(client):
    raise SystemExit(f"CameraDiag ABI mismatch: {layout} vs {fields(client)}")
for text in (driver, client):
    if not re.search(r"CVI_CAMERA_IOCTL_GET_DIAG: u(?:32|64) = 7;", text):
        raise SystemExit("Missing ioctl 7")
if "CVI_CAMERA_IOCTL_GET_DIAG =>" not in driver or "vm_write(snapshot)" not in driver:
    raise SystemExit("Missing diagnostic handler")
if "TCFLSH =>" not in (src / "pseudofs/dev/tty/mod.rs").read_text():
    raise SystemExit("Missing TCFLSH")
print("r4 ABI: CameraDiag fields match, ioctl 7 and TCFLSH implemented")
