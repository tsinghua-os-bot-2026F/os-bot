import argparse
import re
import subprocess
import tempfile
from pathlib import Path


def verify_source(root):
    modules = root / 'tgoskits/os/arceos/modules'
    allocator = (modules / 'axdma/src/dma.rs').read_text(encoding='utf-8')
    runtime = (modules / 'axruntime/src/klib.rs').read_text(encoding='utf-8')
    memory = (modules / 'axmm/src/lib.rs').read_text(encoding='utf-8')
    cache = (root / 'sg200x-bsp/src/utils/cache.rs').read_text(encoding='utf-8')
    assert '0x0030000b' not in cache, 'C906 USB still flushes the whole cache'
    assert runtime.count('ax_mm::set_dma_cacheability(') == 2
    assert 'ax_mm::set_dma_cacheability(' in allocator
    assert allocator.count('global_allocator().dealloc_pages(') == 1
    release = allocator.split('fn release_pages(', 1)[1].split('\n    }', 1)[0]
    assert release.index('update_flags(') < release.index('dealloc_pages(')
    rollback = (root / 'tgoskits/components/axklib/src/dma.rs').read_text(encoding='utf-8')
    assert rollback.count('CoherentDmaPolicy::release_pages(') == 4
    cleanup = rollback.split('fn release_pages(', 1)[1].split('\n    }', 1)[0]
    assert cleanup.index('restore_cached(') < cleanup.index('dealloc_pages(')
    physical = 'dma_pages::remap_dma_pages as set_dma_cacheability' in memory
    if physical:
        mapping = (modules / 'axmm/src/dma_pages.rs').read_text(encoding='utf-8')
        assert 'virt_to_phys(start)' in mapping
        order = ['kernel_aspace().lock()', 'c906_prepare(', '.protect(', 'flush_tlb(', 'fence iorw, iorw']
    else:
        mapping = memory.split('fn set_dma_cacheability(', 1)[1].split('\n}', 1)[0]
        order = ['dma_clean_invalidate(', 'dma_barrier()', '.protect(', 'flush_tlb(', 'dma_invalidate(', 'dma_barrier()']
    for item in order:
        assert item in mapping, f'missing or misplaced {item}'
        mapping = mapping.split(item, 1)[1]
    return physical


def verify_binary(elf, image, physical):
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp) / 'text.bin'
        subprocess.run(['riscv64-linux-gnu-objcopy', '-O', 'binary', '-j', '.text', elf, path], check=True)
        text = path.read_bytes()
    assert len(text) > 4096 and text in image.read_bytes(), 'kernel text differs from FIT payload'
    codes = {'cva': 0x0250000b, 'iva': 0x0260000b, 'civa': 0x0270000b,
             'sync.s': 0x0190000b, 'fence': 0x0ff0000f, 'ciall': 0x0030000b}
    if physical:
        codes.update(ipa=0x02a0000b, cipa=0x02b0000b)
    counts = dict.fromkeys(codes, 0)
    for match in re.finditer(rb'[\x0b\x0f]', text):
        offset = match.start()
        if offset % 2:
            continue
        word = int.from_bytes(text[offset:offset + 4], 'little')
        for name, opcode in codes.items():
            mask = 0xfff07fff if name in ('cva', 'iva', 'civa', 'ipa', 'cipa') else 0xffffffff
            if (word & mask) == opcode:
                counts[name] += 1
    print('SG2002 .text', len(text), counts, flush=True)
    assert counts['iva'] and counts['sync.s'] and counts['fence']
    if physical:
        assert counts['cipa'] and counts['ipa'], 'missing C906 physical-address DMA operations'
    else:
        assert counts['civa']
    assert not counts['ciall'], 'global D-cache operations found in kernel'


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('root', type=Path)
    parser.add_argument('--elf', type=Path)
    parser.add_argument('--image', type=Path)
    args = parser.parse_args()
    physical = verify_source(args.root)
    if args.elf or args.image:
        verify_binary(args.elf, args.image, physical)
    print('Storage checks passed')
