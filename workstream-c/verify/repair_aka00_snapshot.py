import hashlib
import os
from pathlib import Path
import struct
import subprocess
import sys


KNOWN_ROOTS = {
    '3f376e4c945b8438863a551d462e1892233084f9867dcbcdc965076b0af97bf7',
    'd094ec6125197c14193b8b589104cda9b27514d0ee7d0ade20a402228c400010',
}
VENDOR_ROOT = '85bc9f79b07c92f4f1e801140a788635c4c0dc7e0d5947f8b2f4aa7680720d66'
RESTORE = (13, 48, 77, 80, 93, 97, 113, 120, 369)
BLOCK_SIZE = 4096
INODE_SIZE = 256
TABLE = 46 * BLOCK_SIZE


def require(condition, message):
    if not condition:
        raise ValueError(message)


def crc32c(data):
    value = 0xffffffff
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x82f63b78 if value & 1 else 0)
    return value


def record(number):
    start = TABLE + (number - 1) * INODE_SIZE
    return slice(start, start + INODE_SIZE)


def checked_inode(raw, number):
    inode = bytearray(raw[record(number)])
    inode[124:126] = inode[130:132] = bytes(2)
    checksum = crc32c(raw[1128:1144] + struct.pack('<I', number) + inode[100:104] + inode)
    inode[124:126] = struct.pack('<H', checksum & 0xffff)
    inode[130:132] = struct.pack('<H', checksum >> 16)
    return inode


def repair(source, vendor_card, output):
    require(source.is_file() and vendor_card.is_file(), 'Expected image files')
    raw = bytearray(source.read_bytes())
    require(hashlib.sha256(raw).hexdigest() in KNOWN_ROOTS, 'Unknown root partition')
    with vendor_card.open('rb') as card:
        card.seek(61 << 20)
        vendor = card.read(100 << 20)
    require(hashlib.sha256(vendor).hexdigest() == VENDOR_ROOT, 'Wrong vendor image')
    require(vendor[1128:1144] == raw[1128:1144], 'Different checksum seed')
    for number in RESTORE:
        original = vendor[record(number)]
        current = raw[record(number)]
        require(checked_inode(vendor, number) == original, f'Bad reference checksum {number}')
        require(original[:4] == current[:4] and original[8:64] == current[8:64], f'Layout changed {number}')
        if number != 369:
            require(original[4:8] == current[4:8], f'Size changed {number}')
        if number in (13, 48, 77, 80):
            require(current[40:47] == b'busybox' and current[4:8] == struct.pack('<I', 7), 'Unexpected link')
        else:
            require(struct.unpack_from('<HH', current, 40) == (0xf30a, 1), 'Unexpected extents')
            length, high, first = struct.unpack_from('<HHI', current, 56)
            require(high == 0 and 0 < length < 32768 and first + length <= 25600, 'Invalid extent')
            extent = slice(first * BLOCK_SIZE, (first + length) * BLOCK_SIZE)
            require(raw[extent] == vendor[extent], f'Data blocks changed {number}')
            if number == 369:
                require(not any(raw[extent][595584:]) and len(raw[extent]) == 598016, 'Nonzero trailing bytes')
        raw[record(number)] = original
    recovered = raw[record(91)]
    require(struct.unpack_from('<I', recovered, 60)[0] == 13945, 'Lost+found extent changed')
    recovered[64:128] = bytes(64)
    raw[record(91)] = recovered
    marker = raw[record(385)]
    require(struct.unpack_from('<I', marker, 4)[0] == 0 and marker[42:44] == bytes(2), 'Marker has content')
    marker[64:192] = bytes(128)
    marker[128:130] = struct.pack('<H', 32)
    raw[record(385)] = marker
    for number in (91, 385):
        raw[record(number)] = checked_inode(raw, number)
    allocated = [index + 1 for index in range(25600) if raw[30 * BLOCK_SIZE + index // 8] & (1 << (index % 8))]
    for number in allocated:
        if number <= 10:
            continue
        inode = raw[record(number)]
        require(inode[128:130] == struct.pack('<H', 32) and not any(inode[156:]), f'Unexpected extra fields {number}')
        require(not any(inode[120:124]) and checked_inode(raw, number) == inode, f'Invalid UID/GID or checksum {number}')
    original = source.read_bytes()
    for number in (*RESTORE, 91, 385):
        require(raw[record(number)] != original[record(number)], f'No change to {number}')
    with output.open('xb') as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    require(output.read_bytes() == raw, 'Readback mismatch')
    subprocess.run(['e2fsck', '-fn', output], check=True)
    print(f'{len(allocated)} allocated, 11 metadata records repaired, SHA256 {hashlib.sha256(raw).hexdigest()}')


if __name__ == '__main__':
    repair(*(Path(value) for value in sys.argv[1:]))
