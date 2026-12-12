"""Assemble a regular disk-image file with the official boot sectors and race rootfs."""
import hashlib
import os
import shutil
import struct
import tempfile
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    root = Path(__file__).resolve().parents[1] / 'target/round2'
    base = root / 'original/chenlongos-0.1.0.img'
    out = root / 'candidate'
    partition = out / 'aka00-round2-p2.ext4'
    if digest(base) != 'fa6af9e723714eda1065e06be6feff5455d02f45f9b90f082987564723098640':
        raise ValueError('official image digest mismatch')
    with base.open('rb') as reader:
        mbr = reader.read(512)
    if mbr[510:512] != bytes.fromhex('55aa') or mbr[466] != 0x83:
        raise ValueError('unexpected partition table')
    start, sectors = struct.unpack_from('<II', mbr, 470)
    offset, size = start * 512, sectors * 512
    if partition.stat().st_size != size or offset + size > base.stat().st_size:
        raise ValueError('root partition geometry mismatch')
    with tempfile.NamedTemporaryFile(dir=out, delete=False) as handle:
        path = Path(handle.name)
    try:
        shutil.copyfile(base, path)
        with path.open('r+b') as output, partition.open('rb') as body:
            output.seek(offset)
            shutil.copyfileobj(body, output)
        with path.open('rb') as candidate, base.open('rb') as original:
            if candidate.read(offset) != original.read(offset):
                raise ValueError('boot area mismatch')
            if hashlib.sha256(candidate.read(size)).hexdigest() != digest(partition):
                raise ValueError('rootfs readback mismatch')
            original.seek(offset + size)
            if original.read() != candidate.read():
                raise ValueError('disk tail mismatch')
        destination = out / 'aka00-round2-test-card.img'
        os.replace(path, destination)
        checksums = out / 'SHA256SUMS'
        files = [out / 'akars', out / 'akars.toml', partition, destination]
        checksums.write_text(''.join(f'{digest(item)}  {item.name}\n' for item in files))
        print(checksums.read_text(), end='')
    finally:
        path.unlink(missing_ok=True)


if __name__ == '__main__':
    main()
