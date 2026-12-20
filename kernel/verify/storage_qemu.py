import hashlib
import os
from pathlib import Path
import re
import selectors
import shutil
import subprocess
import sys
import tempfile
import time


PROBE = '''#!/bin/sh
set -e
echo STORAGE_PROBE_STARTED
count=0
while [ "$count" -lt 32 ]; do
  /bin/busybox cat /root/akars.toml > /root/probe.tmp
  /bin/busybox mv -f /root/probe.tmp /root/probe.copy
  echo "storage iteration $count" >> /root/probe.log
  /bin/busybox sync
  count=$((count + 1))
done
echo STORAGE_PROBE_OK
while true; do /bin/busybox sleep 60; done
'''


def debugfs(image, command, write=False):
    args = ['debugfs'] + (['-w'] if write else []) + ['-R', command, image]
    return subprocess.run(args, capture_output=True, check=True).stdout


def boot(kernel, image, log, *, icount=False):
    args = ['qemu-system-riscv64', '-machine', 'virt', '-cpu', 'thead-c906', '-m', '512M',
            '-nographic', '-monitor', 'none', '-no-reboot', '-net', 'none', '-kernel', kernel,
            '-device', 'virtio-blk-pci,drive=disk0', '-drive', f'id=disk0,if=none,format=raw,file={image}']
    if icount:
        args += ['-icount', 'shift=3,align=off,sleep=off']
    with subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as vm:
        deadline = time.monotonic() + 100
        output = bytearray()
        try:
            with selectors.DefaultSelector() as events:
                events.register(vm.stdout, selectors.EVENT_READ)
                while time.monotonic() < deadline:
                    if not events.select(1):
                        continue
                    data = os.read(vm.stdout.fileno(), 16384)
                    if not data:
                        break
                    output.extend(data)
                    if b'STORAGE_PROBE_OK' in output or b'panicked' in output:
                        break
        finally:
            vm.terminate()
            vm.wait(timeout=10)
            log.write_bytes(output)
        if b'STORAGE_PROBE_OK' not in output or b'panicked' in output:
            raise RuntimeError(f'QEMU failed, inspect {log}')


def check(kernel, source, report):
    report.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(prefix='aka00-qemu-') as folder:
        scratch = Path(folder)
        image = scratch / 'root.img'
        shutil.copyfile(source, image)
        script = scratch / 'probe'
        script.write_text(PROBE, encoding='ascii')
        hook = '/usr/bin/starry-run-case-tests'
        debugfs(image, f'rm {hook}', True)
        debugfs(image, f'write {script} {hook}', True)
        assert debugfs(image, f'cat {hook}') == script.read_bytes()
        original = debugfs(image, 'cat /root/akars.toml')
        assert original
        def timestamps(partition):
            return re.findall(rb'^\s*(?:a|m|c)time:.*$', debugfs(partition, 'stat /root/akars.toml'), re.M)
        before = timestamps(image)
        assert len(before) == 3
        for cycle in range(1, 4):
            boot(kernel, image, report / f'boot-{cycle}.log')
            verified = scratch / 'recovery.img'
            shutil.copyfile(image, verified)
            replay = subprocess.run(['e2fsck', '-p', '-E', 'journal_only', verified])
            assert replay.returncode in (0, 1)
            subprocess.run(['e2fsck', '-fn', verified], check=True)
            assert timestamps(verified) == before
            assert debugfs(verified, 'cat /root/akars.toml') == original
            assert debugfs(verified, 'cat /root/probe.copy') == original
            expected = ''.join(f'storage iteration {index}\n' for index in range(32)) * cycle
            assert debugfs(verified, 'cat /root/probe.log') == expected.encode()
            print(f'boot {cycle} passed, iterations {cycle * 32}, unchanged config {hashlib.sha256(original).hexdigest()}', flush=True)


if __name__ == '__main__':
    check(*(Path(value).resolve() for value in sys.argv[1:]))
