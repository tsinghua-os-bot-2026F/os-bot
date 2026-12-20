import hashlib
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[2]


def check(image):
    expected, name = (ROOT / 'kernel/src/boot/model.sha256').read_text().split()
    model = (ROOT / 'akars' / name).read_bytes()
    if len(model) != 1_925_616 or hashlib.sha256(model).hexdigest() != expected:
        raise ValueError('Unexpected model payload')
    data = image.read_bytes()
    if data.count(model) != 1:
        raise ValueError('Expected one byte-exact embedded model')
    for marker in (b'[aka00-elf]', b'[aka00-hybrid]', b'aka00_loader', f'/tmp/aka00-384-{expected[:8]}.cvimodel'.encode()):
        if marker not in data:
            raise ValueError(f'Missing hybrid kernel marker {marker!r}')
    if b'\x7fELF\x02\x01\x01\x00' in data or b'/tmp/akars-637df8f5' in data:
        raise ValueError('Unexpected embedded executable in kernel')
    print('Hybrid ELF loader and tennis384 payload verified', expected)


if __name__ == '__main__':
    check(Path(sys.argv[1]))
