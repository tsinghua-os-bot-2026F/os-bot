#!/usr/bin/env python3
"""Inspect an AKA-00 full-card image and dump its rootfs for review."""
import shutil
import struct
import subprocess
import sys
from pathlib import Path

MIB = 1024 * 1024


def run(*args):
    print('+', ' '.join(map(str, args)), flush=True)
    return subprocess.run([str(a) for a in args], check=True, text=True,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT).stdout


def main():
    image = Path(sys.argv[1]).resolve()
    data = image.read_bytes()[:512]
    if data[510:512] != b'\x55\xaa':
        raise SystemExit('not an MBR image')
    print(image, image.stat().st_size, 'bytes')
    parts = []
    for i in range(4):
        entry = data[446 + i * 16: 446 + (i + 1) * 16]
        boot, ptype = entry[0], entry[4]
        start, sectors = struct.unpack_from('<II', entry, 8)
        if not sectors:
            continue
        print(f'part{i + 1}: type=0x{ptype:02x} boot=0x{boot:02x} '
              f'start={start} ({start * 512 // MIB} MiB) '
              f'sectors={sectors} ({sectors * 512 // MIB} MiB)')
        parts.append((i + 1, ptype, start, sectors))
    linux = [p for p in parts if p[1] == 0x83]
    if len(linux) != 1:
        raise SystemExit('expected exactly one Linux partition')
    _, _, start, sectors = linux[0]
    root = Path('/tmp/osbot-rootfs.img')
    with image.open('rb') as src, root.open('wb') as dst:
        src.seek(start * 512)
        remaining = sectors * 512
        while remaining:
            chunk = src.read(min(1 << 20, remaining))
            if not chunk:
                raise SystemExit('unexpected EOF')
            dst.write(chunk)
            remaining -= len(chunk)
    print('rootfs ->', root, root.stat().st_size, 'bytes')
    for path in ('/', '/usr/bin', '/bin', '/sbin', '/etc/init.d', '/dev', '/root'):
        print(f'--- {path} ---')
        print(run('debugfs', '-R', f'ls -l {path}', root))
    for path in ('/usr/bin/chenlongos-init', '/usr/bin/starry-run-case-tests',
                 '/etc/init.d/chenlongos-akars', '/root/run.sh', '/init', '/sbin/init'):
        print(f'--- cat {path} ---')
        try:
            print(run('debugfs', '-R', f'cat {path}', root))
        except subprocess.CalledProcessError as error:
            print('missing:', error.output.strip())


if __name__ == '__main__':
    main()
