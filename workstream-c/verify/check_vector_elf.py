"""Reject obsolete scalar AKARS or an SG2002 FIT missing vector state I/O."""
from pathlib import Path
import re
import struct
import subprocess
import sys


def check(kernel, app):
    fit = kernel.read_bytes()
    # th.vsetvli t4,zero,e8,m8,d1, length guard and four full LMUL=8 groups.
    # Match the actual encodings in executable code, not a version string.
    for opcode in (0x02028027, 0x12028007):
        chunks = [re.escape(struct.pack('<I', opcode + (i << 10))) for i in range(4)]
        pattern = (re.escape(struct.pack('<I', 0x00307ed7)) + b'.{4,16}' +
                   b'.{2,4}'.join(chunks))
        if not re.search(pattern, fit, re.S):
            raise ValueError(f'{kernel} 缺少完整向量寄存器组 {opcode:08x}')
    if struct.pack('<I', 0x80537057) not in fit or b'unexpected SG2002 XTheadVector' not in fit:
        raise ValueError(f'{kernel} 缺少向量控制寄存器恢复或硬件宽度检查')
    data = app.read_bytes()
    if not data.startswith(b'\x7fELF\x02\x01') or data[18:20] != b'\xf3\0':
        raise ValueError('需要 RV64 小端 ELF')
    phoff, = struct.unpack_from('<Q', data, 32)
    stride, count = struct.unpack_from('<HH', data, 54)
    text = []
    for i in range(count):
        kind, flags, off, addr, _, length = struct.unpack_from('<IIQQQQ', data, phoff + i * stride)
        if kind == 1 and flags & 1:
            text.append((addr, data[off:off+length]))
    symbols = subprocess.check_output(['readelf', '--dyn-syms', '-W', app], text=True)
    for name in ('memcpy', 'memmove', 'memset', 'memcmp', 'strlen', 'strcmp'):
        rows = [s.split() for s in symbols.splitlines() if s.endswith(' ' + name)]
        if len(rows) != 1 or rows[0][3:5] != ['FUNC', 'GLOBAL'] or not rows[0][6].isdigit():
            raise ValueError(f'缺少向量入口 {name}')
        addr, size = int(rows[0][1],16), int(rows[0][2])
        code = next((buf[addr-base:addr-base+size] for base, buf in text
                     if base <= addr and addr + size <= base + len(buf)), b'')
        if struct.pack('<I', 0x0022f2d7 if name in ('strlen','strcmp') else 0x002672d7) not in code:
            raise ValueError(f'{name} 未使用 XTheadVector')
    if not any(struct.pack('<III', 0x00a872d7, 0x02058007, 0x02060207) in buf for _, buf in text):
        raise ValueError('缺少 I422 RGB 向量转换')
    print('SG2002 vector FIT + AKARS 6 exports + I422 verified')


if __name__ == '__main__':
    check(Path(sys.argv[1]), Path(sys.argv[2]))
