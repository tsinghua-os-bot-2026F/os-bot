"""Run the same 15 ms encoder reader against a PTY with one CPU-bound peer."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from hybrid_qemu import put
from storage_qemu import boot


PROBE = b"""#!/bin/sh
cat /proc/aka00_loader
/root/enc-test 100 4 loopback
echo RC=$?
echo STORAGE_PROBE_OK
while true; do sleep 60; done
"""


def compare(source, bench, report, *kernels):
    compiler = os.getenv("CC_RISCV", str(Path.home() / "workstream-c/cross/riscv64-linux-musl-gcc"))
    sysroot = Path(subprocess.check_output([compiler, "-print-sysroot"], text=True).strip())
    report.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(prefix="encoder-qemu-") as folder:
        scratch = Path(folder)
        image = scratch / "test.img"
        for i, kernel in enumerate(kernels):
            shutil.copyfile(source, image)
            put(image, scratch, "/lib/libc.so", (sysroot / "usr/lib64/lp64d/libc.so").read_bytes())
            put(image, scratch, "/root/enc-test", bench.read_bytes())
            payload = kernel.read_bytes()
            marker = next((mode for mode in ("P3-race", "P2-race", "p0")
                           if f"[race] {mode} start_uptime=".encode() in payload), None)
            if marker:
                put(image, scratch, "/root/aka00-race-" + marker[:2].lower(), b"probe\n")
                put(image, scratch, "/root/akars", PROBE.split(b"echo STORAGE_PROBE_OK")[0])
                put(image, scratch, "/usr/bin/chenlongos-init",
                    b"#!/bin/sh\ncat /tmp/race.log\necho STORAGE_PROBE_OK\n")
            else:
                put(image, scratch, "/usr/bin/starry-run-case-tests", PROBE)
            log = report / f"encoder-{i}.log"
            # Schedule in guest CPU time so host preemption cannot change the UART deadline.
            boot(kernel, image, log, icount=True)
            output = log.read_text(errors="replace")
            result = re.search(r"policy=loopback .+", output)
            if result is None:
                raise RuntimeError(f"Missing encoder result, see {log}")
            print(kernel, result[0], flush=True)
            if i == len(kernels) - 1 and (
                "rr_slice_us=1000" not in output or "RC=0" not in output
                or "ok=100 errors=0 changed=0" not in result[0]
            ):
                raise RuntimeError(f"Encoder deadline regression, see {log}")


if __name__ == "__main__":
    if len(sys.argv) < 5:
        sys.exit("encoder_qemu.py rootfs.img encoder_latency report [baseline.bin ...] new.bin")
    compare(*(Path(value).resolve() for value in sys.argv[1:]))
