#!/usr/bin/env python3
"""Extract or inject the Linux rootfs partition of an AKA-00 full-card image."""
import hashlib
import shutil
import struct
import sys
from pathlib import Path

MIB = 1024 * 1024


def linux_partition(image: Path):
    with image.open('rb') as handle:
        mbr = handle.read(512)
    if mbr[510:512] != b'\x55\xaa':
        raise SystemExit(f'{image}: not an MBR image')
    found = []
    for index in range(4):
        entry = mbr[446 + index * 16: 446 + (index + 1) * 16]
        ptype = entry[4]
        start, sectors = struct.unpack_from('<II', entry, 8)
        if sectors and ptype == 0x83:
            found.append((start, sectors))
    if len(found) != 1:
        raise SystemExit(f'{image}: expected one Linux partition, found {len(found)}')
    return found[0]


def digest(path: Path) -> str:
    sha = hashlib.sha256()
    with path.open('rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            sha.update(chunk)
    return sha.hexdigest()


def extract(base: Path, rootfs: Path):
    start, sectors = linux_partition(base)
    size = sectors * 512
    with base.open('rb') as source, rootfs.open('wb') as target:
        source.seek(start * 512)
        remaining = size
        while remaining:
            chunk = source.read(min(1 << 20, remaining))
            if not chunk:
                raise SystemExit('unexpected EOF while extracting rootfs')
            target.write(chunk)
            remaining -= len(chunk)
    print(f'rootfs offset={start * 512} ({start * 512 // MIB} MiB) size={size}')
    print(f'rootfs sha256={digest(rootfs)}')


def inject(base: Path, rootfs: Path, output: Path):
    start, sectors = linux_partition(base)
    offset, size = start * 512, sectors * 512
    if rootfs.stat().st_size != size:
        raise SystemExit(f'rootfs size {rootfs.stat().st_size} != partition {size}')
    shutil.copyfile(base, output)
    with output.open('r+b') as handle:
        handle.seek(offset)
        with rootfs.open('rb') as source:
            shutil.copyfileobj(source, handle)
    with base.open('rb') as original, output.open('rb') as candidate:
        if candidate.read(offset) != original.read(offset):
            raise SystemExit('boot area changed')
        original.seek(offset + size)
        candidate.seek(offset + size)
        if candidate.read() != original.read():
            raise SystemExit('disk tail changed')
        candidate.seek(offset)
        sha = hashlib.sha256()
        remaining = size
        while remaining:
            chunk = candidate.read(min(1 << 20, remaining))
            if not chunk:
                raise SystemExit('unexpected EOF reading output rootfs')
            sha.update(chunk)
            remaining -= len(chunk)
    if sha.hexdigest() != digest(rootfs):
        raise SystemExit('rootfs readback mismatch')
    print(f'output={output} size={output.stat().st_size}')
    print(f'output sha256={digest(output)}')


def main():
    action = sys.argv[1] if len(sys.argv) > 1 else ''
    if action == 'extract' and len(sys.argv) == 4:
        extract(Path(sys.argv[2]), Path(sys.argv[3]))
    elif action == 'inject' and len(sys.argv) == 5:
        inject(Path(sys.argv[2]), Path(sys.argv[3]), Path(sys.argv[4]))
    else:
        raise SystemExit('usage: image.py extract BASE ROOTFS | image.py inject BASE ROOTFS OUTPUT')


if __name__ == '__main__':
    main()
