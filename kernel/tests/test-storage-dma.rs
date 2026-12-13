//! Run the real ax-dma allocator and ax-mm remapping code with a tracing
//! kernel page table. The test never dereferences the simulated addresses.
extern crate self as ax_alloc;
extern crate self as ax_hal;
extern crate self as ax_kspin;
extern crate self as ax_mm;

use ax_errno::{AxError, AxResult};
use ax_memory_addr::{PAGE_SIZE_4K, VirtAddr};
use core::{alloc::Layout, cell::RefCell, ptr::NonNull};
use paging::MappingFlags;

mod dma;
mod dma_pages;
pub use ax_allocator::{AllocError, AllocResult};
pub use dma_pages::remap_dma_pages;

pub mod paging {
    pub use ax_page_table_entry::MappingFlags;
}
pub mod mem {
    pub fn virt_to_phys(addr: ax_memory_addr::VirtAddr) -> usize {
        addr.as_usize()
    }
}
pub type SpinNoIrq<T> = std::sync::Mutex<T>;
pub type BusAddr = usize;
pub fn phys_to_bus(addr: usize) -> BusAddr {
    addr
}
pub struct DMAInfo {
    cpu_addr: NonNull<u8>,
    bus_addr: BusAddr,
}
pub enum UsageKind {
    Dma,
}
const BASE: usize = 0x10000;
#[derive(Debug, PartialEq)]
enum Event {
    Map(usize, bool),
    Free(usize),
}
thread_local! {
    static LOG: RefCell<Vec<Event>> = const { RefCell::new(Vec::new()) };
    static FAIL: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
}

struct Memory;
fn global_allocator() -> Memory {
    Memory
}
fn kernel_aspace() -> Memory {
    Memory
}
impl Memory {
    fn lock(self) -> Self {
        self
    }
    fn contains_range(&self, addr: VirtAddr, size: usize) -> bool {
        addr.as_usize() == BASE && size <= 8 * PAGE_SIZE_4K
    }
    fn protect(&mut self, addr: VirtAddr, size: usize, flags: MappingFlags) -> AxResult {
        assert_eq!(addr.as_usize(), BASE);
        assert_eq!(
            flags - MappingFlags::UNCACHED,
            MappingFlags::READ | MappingFlags::WRITE
        );
        LOG.with_borrow_mut(|log| {
            log.push(Event::Map(size, flags.contains(MappingFlags::UNCACHED)))
        });
        if FAIL.get() {
            Err(AxError::BadState)
        } else {
            Ok(())
        }
    }
    fn available_pages(self) -> usize {
        8
    }
    fn alloc_pages(self, _: usize, _: usize, _: UsageKind) -> AllocResult<usize> {
        Ok(BASE)
    }
    fn alloc_dma32_pages(self, _: usize, _: usize, _: UsageKind) -> AllocResult<usize> {
        Ok(BASE)
    }
    fn dealloc_pages(self, addr: usize, pages: usize, _: UsageKind) {
        assert_eq!(addr, BASE);
        LOG.with_borrow_mut(|log| log.push(Event::Free(pages)));
    }
}

#[test]
fn ordinary_and_dma32_pages_restore_the_entire_mapping_before_free() {
    use Event::*;
    let mut alloc = dma::ALLOCATOR.lock().unwrap();
    let big = Layout::from_size_align(4097, 64).unwrap();
    let small = Layout::from_size_align(512, 64).unwrap();
    unsafe {
        let buf = alloc.alloc_coherent(big).unwrap();
        assert_eq!(buf.bus_addr, BASE);
        alloc.dealloc_coherent(buf, big);
        let buf = alloc.alloc_coherent_pages_dma32(small).unwrap();
        alloc.dealloc_coherent_pages(buf, small);
    }
    assert_eq!(
        LOG.take(),
        [
            Map(8192, true),
            Map(8192, false),
            Free(2),
            Map(4096, true),
            Map(4096, false),
            Free(1),
        ]
    );
}

#[test]
fn restore_failure_keeps_pages_out_of_the_allocator() {
    let mut alloc = dma::DmaAllocator::new();
    let layout = Layout::from_size_align(4096, 4096).unwrap();
    let buf = alloc.alloc_coherent_pages(layout).unwrap();
    FAIL.set(true);
    unsafe { alloc.dealloc_coherent_pages(buf, layout) };
    assert_eq!(
        LOG.take(),
        [Event::Map(4096, true), Event::Map(4096, false)]
    );
}

#[test]
fn bad_ranges_do_not_change_page_attributes() {
    assert!(remap_dma_pages(BASE.into(), 0, true).is_ok());
    for (start, len) in [
        (BASE + 1, 4096),
        (BASE, 1),
        (0, 4096),
        (usize::MAX - 4095, 4096),
    ] {
        assert!(remap_dma_pages(start.into(), len, false).is_err());
    }
    assert!(LOG.take().is_empty());
}
