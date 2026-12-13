//! Change the cacheability of pages owned exclusively by a kernel DMA allocator.

use ax_errno::{AxError, AxResult};
use ax_hal::paging::MappingFlags;
use ax_memory_addr::{MemoryAddr, PAGE_SIZE_4K, VirtAddr};

/// The device must be idle and no other mapping may access these direct-map
/// pages until the transition is complete. Never operate on partial pages.
pub fn remap_dma_pages(start: VirtAddr, size: usize, uncached: bool) -> AxResult {
    if size == 0 {
        return Ok(());
    }
    if !start.is_aligned_4k()
        || !size.is_multiple_of(PAGE_SIZE_4K)
        || start.as_usize().checked_add(size).is_none()
    {
        return Err(AxError::InvalidInput);
    }
    let mut space = crate::kernel_aspace().lock();
    if !space.contains_range(start, size) {
        return Err(AxError::InvalidInput);
    }
    let mut flags = MappingFlags::READ | MappingFlags::WRITE;
    if uncached {
        flags |= MappingFlags::UNCACHED;
    }
    // SG2002 runs StarryOS on one C906 hart. The same kernel address-space
    // lock spans cache maintenance, the PTE change and the cursor's TLB flush.
    #[cfg(all(target_arch = "riscv64", feature = "sg2002-dma"))]
    c906_prepare(start, size, uncached);
    let result = space.protect(start, size, flags);
    #[cfg(all(target_arch = "riscv64", feature = "sg2002-dma"))]
    unsafe {
        core::arch::asm!("fence iorw, iorw", options(nostack));
    }
    result
}

/// C906 XTheadCmo uses a *physical* address. Clean dirty lines before
/// removing cacheability. On return, discard stale lines without ever
/// writing them back over the device's data. Only touch this allocation.
#[cfg(all(target_arch = "riscv64", feature = "sg2002-dma"))]
fn c906_prepare(start: VirtAddr, size: usize, uncached: bool) {
    use core::arch::asm;

    const LINE: usize = 64;
    let base = ax_hal::mem::virt_to_phys(start).as_usize();
    // SAFETY: the platform feature selects the C906 opcodes. The caller
    // owns a contiguous range of full pages in the linear RAM mapping.
    unsafe {
        asm!("fence iorw, iorw", options(nostack));
        for offset in (0..size).step_by(LINE) {
            if uncached {
                // th.dcache.cipa a0
                asm!(".word 0x02b5000b", in("a0") base + offset, options(nostack));
            } else {
                // th.dcache.ipa a0
                asm!(".word 0x02a5000b", in("a0") base + offset, options(nostack));
            }
        }
        // th.sync.s waits for cache operations to complete before PTE edits.
        asm!(".word 0x0190000b", "fence iorw, iorw", options(nostack));
    }
}
