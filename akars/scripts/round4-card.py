"""Assemble a Round 4 SD card image with official boot sectors and verified Round 4 ext4 rootfs."""
import hashlib
import os
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def install_boot(image: Path, mbr: bytes, boot_dir: Path, root_offset: int):
    start, sectors = struct.unpack_from('<II', mbr, 454)
    if not start or not sectors or (start + sectors) * 512 > root_offset:
        raise ValueError('boot partition geometry mismatch')
    drive = f'{image}@@{start * 512}'
    for name in ('starryos.uimg.orig', 'starryos.uimg'):
        subprocess.run(['mcopy', '-o', '-i', drive, boot_dir / name, f'::/{name}'], check=True)
    for name in ('starryos.uimg', 'starryos.uimg.orig', 'boot_cmd.txt', 'fip.bin', 'aka-00-sg2002.dtb'):
        data = subprocess.check_output(['mtype', '-i', drive, f'::/{name}'])
        if hashlib.sha256(data).hexdigest() != digest(boot_dir / name):
            raise ValueError(f'boot file readback mismatch: {name}')


def main():
    akars_root = Path(__file__).resolve().parents[1]
    base = akars_root / 'target/round2/original/chenlongos-0.1.0.img'
    out = Path(os.environ.get('AKARS_OUTPUT_DIR', akars_root / 'target/round4/candidate'))
    boot_dir = os.environ.get('AKARS_BOOT_DIR')
    partition = out / 'aka00-round4-p2.ext4'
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
        if boot_dir:
            install_boot(path, mbr, Path(boot_dir), offset)
        with path.open('r+b') as output, partition.open('rb') as body:
            output.seek(offset)
            shutil.copyfileobj(body, output)
        with path.open('rb') as candidate, base.open('rb') as original:
            prefix_size = struct.unpack_from('<I', mbr, 454)[0] * 512 if boot_dir else offset
            if candidate.read(prefix_size) != original.read(prefix_size):
                raise ValueError('boot area mismatch')
            candidate.seek(offset)
            h = hashlib.sha256()
            remaining = size
            while remaining > 0:
                chunk = candidate.read(min(1 << 20, remaining))
                if not chunk:
                    raise ValueError('unexpected EOF reading rootfs')
                h.update(chunk)
                remaining -= len(chunk)
            if h.hexdigest() != digest(partition):
                raise ValueError('rootfs readback mismatch')
            original.seek(offset + size)
            if original.read() != candidate.read():
                raise ValueError('disk tail mismatch')
        destination = out / 'aka00-round4-test-card.img'
        os.replace(path, destination)
        checksums = out / 'SHA256SUMS'
        files = [
            out / 'akars',
            out / 'akars.toml',
            out / 'tennis384-raw.cvimodel',
            out / 'tennis320-raw.cvimodel',
            out / 'tennis512-raw.cvimodel',
            out / 'switch-mode.sh',
            out / 'chenlongos-akars',
            out / 'chenlongos-init',
            partition,
            destination,
        ]
        checksums.write_text(''.join(f'{digest(item)}  {item.name}\n' for item in files))
        print(checksums.read_text(), end='')
    finally:
        path.unlink(missing_ok=True)


if __name__ == '__main__':
    main()
