"""Use e2fsprogs to replay rsext4 records in a newly created throwaway file."""

import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


BLOCK = 4096
ROOT = Path(__file__).resolve().parent.parent
TG = ROOT / "tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72"


def check(scratch):
    # Never accept a filesystem path or a device as input.
    disk = scratch / "empty.ext4"
    with disk.open("xb") as f:
        f.truncate(32 * 1024 * 1024)
    subprocess.run(["mke2fs", "-q", "-t", "ext4", "-b", str(BLOCK), disk], check=True)

    def debug(command, write=False):
        args = ["debugfs", *(["-w"] if write else []), "-R", command, disk]
        return subprocess.run(args, cwd=scratch, capture_output=True, text=True,
                              check=True).stdout.strip()

    (scratch / "before").write_bytes(b"x" * (2 * BLOCK))
    debug("write before /fixture", True)
    target = [int(debug(f"bmap /fixture {i}")) for i in range(2)]
    journal = [int(debug(f"bmap <8> {i}")) for i in range(5)]
    if min(target + journal) <= 0 or len(set(target + journal)) != 7:
        raise RuntimeError("Expected seven distinct allocated blocks")
    with disk.open("rb") as f:
        f.seek(journal[0] * BLOCK)
        (scratch / "super.bin").write_bytes(f.read(BLOCK))

    env = dict(os.environ, JBD2_TEST_DIR=str(scratch), JBD2_TEST_A=str(target[0]),
               JBD2_TEST_B=str(target[1]))
    subprocess.run(["cargo", "test", "--offline", "--locked", "-p", "rsext4", "--lib",
                    "export_v3_for_e2fsck", "--", "--ignored"], cwd=TG, env=env, check=True)
    records = (scratch / "log.bin").read_bytes()
    if len(records) != len(journal) * BLOCK or int.from_bytes(records[40:44], "big") != 0x12:
        raise RuntimeError("Expected a committed CSUM_V3 | 64BIT transaction")
    debug("feature needs_recovery", True)
    with disk.open("r+b") as f:
        for i, block in enumerate(journal):
            f.seek(block * BLOCK)
            f.write(records[i * BLOCK:(i + 1) * BLOCK])
    debug("dump /fixture pre-replay")
    if (scratch / "pre-replay").read_bytes() != (scratch / "before").read_bytes():
        raise RuntimeError("Unexpected changes before recovery")
    subprocess.run(["e2fsck", "-y", "-E", "journal_only", disk], check=True)
    debug("dump /fixture after")
    expected = bytes.fromhex("c03b3998") + b"T" * (BLOCK - 4) + b"c" * BLOCK
    if (scratch / "after").read_bytes() != expected:
        raise RuntimeError("e2fsck did not replay both blocks with restored JBD2 magic")
    subprocess.run(["e2fsck", "-fn", disk], check=True)
    print("e2fsck replayed the two rsext4 blocks, including the escaped payload.")


if __name__ == "__main__":
    with TemporaryDirectory(dir=ROOT / ".build-tools", prefix="replay-") as tmp:
        check(Path(tmp))
