//! Host tests of the actual BSP allocator and guarded stream writer (no MMIO).
mod regs {
    pub const JPU_DRAM_PHYSICAL_SIZE: usize = 1024 * 1024;
    pub const VMEM_PAGE_SIZE: usize = 16 * 1024;
}

#[path = "../vendor/sg200x-bsp/src/jpu/mem.rs"]
mod mem;
use mem::{GUARDED_STREAM_SIZE, MAX_JPEG, PhysBuffer, copy_guarded};

fn jpeg(n: usize) -> Vec<u8> {
    let mut bytes = vec![0x31; n];
    bytes[..2].copy_from_slice(&[0xff, 0xd8]);
    bytes[n - 2..].copy_from_slice(&[0xff, 0xd9]);
    bytes
}

#[test]
fn bbc_limits_and_cache_clean_cover_only_initialized_pages() {
    let mut dma = vec![0xab; GUARDED_STREAM_SIZE + 16];
    let buf = PhysBuffer {
        addr: dma.as_mut_ptr() as usize,
        size: GUARDED_STREAM_SIZE,
    };
    for n in [
        255,
        256,
        257,
        4095,
        4096,
        4097,
        262143,
        262144,
        262145,
        MAX_JPEG - 512,
        MAX_JPEG - 511,
        MAX_JPEG - 1,
        MAX_JPEG,
    ] {
        dma.fill(0xab);
        let image = jpeg(n);
        let (end, clean) = copy_guarded(buf, &image, n - 3).unwrap();
        assert_eq!(end, n + 512);
        assert_eq!(clean, n.next_multiple_of(256) + 512);
        assert!(clean <= buf.size);
        assert_eq!(&dma[..n], &image[..]);
        assert!(dma[n..clean].iter().all(|b| *b == 0));
        assert!(dma[clean..].iter().all(|b| *b == 0xab));
    }
}

#[test]
fn never_truncate_or_touch_dma_on_rejected_input() {
    let mut dma = vec![0x5a; GUARDED_STREAM_SIZE];
    let buf = PhysBuffer {
        addr: dma.as_mut_ptr() as usize,
        size: dma.len(),
    };
    assert!(copy_guarded(buf, &jpeg(MAX_JPEG + 1), 123).is_err());
    assert!(copy_guarded(buf, &jpeg(4096), 4096).is_err());
    assert!(copy_guarded(buf, &[0x55; 4096], 123).is_err());
    let short = PhysBuffer {
        size: 4096 + 511,
        ..buf
    };
    assert!(copy_guarded(short, &jpeg(4096), 123).is_err());
    assert!(dma.iter().all(|b| *b == 0x5a));
}

#[test]
fn largest_uvc_input_and_640x480_i422_fit_the_real_pool() {
    mem::init_jpu_memory();
    let stream = mem::jpu_alloc(GUARDED_STREAM_SIZE).unwrap();
    let output = mem::jpu_alloc(640 * 480 * 2).unwrap();
    assert_eq!(stream.addr % regs::VMEM_PAGE_SIZE, 0);
    assert!(stream.addr + stream.size <= output.addr);
    assert!(output.addr + output.size <= stream.addr + regs::JPU_DRAM_PHYSICAL_SIZE);
    let (_, clean) = copy_guarded(stream, &jpeg(MAX_JPEG), MAX_JPEG - 3).unwrap();
    assert_eq!(mem::phys_slice(stream.addr, clean)[MAX_JPEG], 0);
    mem::jpu_free(output);
    mem::jpu_free(stream);
}
