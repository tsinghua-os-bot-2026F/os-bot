// Only RAM stands in for the register files. No system device is opened.
#[macro_use]
extern crate log;
pub mod tpu;
use std::cell::Cell;
use tpu::{
    Sg2002Tpu,
    tdma::{TDMA_INT_EOD, TDMA_INT_EOPMU, TDMA_INT_MASK, TDMA_SYNC_STATUS},
    types::{CpuSyncDesc, DmaHeader},
};
thread_local! {
    static REG: Cell<*mut u32> = const { Cell::new(std::ptr::null_mut()) };
    static DEV: Cell<*const Sg2002Tpu> = const { Cell::new(std::ptr::null()) };
    static EVENT: Cell<u32> = const { Cell::new(0) };
    static POLL: Cell<bool> = const { Cell::new(false) };
    static ID: Cell<u32> = const { Cell::new(1) };
    static FLAG: Cell<bool> = const { Cell::new(false) };
    static CALLS: Cell<u32> = const { Cell::new(0) };
}
fn wake(_: u64) -> bool {
    CALLS.set(CALLS.get() + 1);
    if EVENT.get() == 0 {
        return false;
    }
    // SAFETY: same-thread callback, invoked synchronously inside run_one.
    // Both buffers and the driver stay live until it returns.
    unsafe {
        let status = REG.get().add(TDMA_INT_MASK / 4);
        status.write_volatile(EVENT.get() << 16);
        REG.get().add(TDMA_SYNC_STATUS / 4).write_volatile(ID.get() << 16);
        if POLL.get() {
            return true;
        }
        FLAG.set((&*DEV.get()).handle_irq());
        status.write_volatile(0);
    }
    true
}
#[repr(C, align(4096))]
struct Fixture {
    h: DmaHeader,
    d: CpuSyncDesc,
    unused: [u8; 1024],
}
fn main() {
    for (raw, id, poll, expected) in [
        (TDMA_INT_EOD, 1, false, 0),
        (TDMA_INT_EOD, 1, true, 0),
        (TDMA_INT_EOD, 0, false, -5),
        (2, 1, false, -5),
        (2, 1, true, -5),
        (3, 1, false, -5),
        (TDMA_INT_EOPMU, 1, false, -5),
        (0, 0, false, -110),
    ] {
        ID.set(id);
        POLL.set(poll);
        let mut tdma = [0u32; 4096];
        let mut tiu = [0u32; 4096];
        let pt = tdma.as_mut_ptr();
        // SAFETY: separate aligned, writable, live arrays cover the entire test MMIO span.
        let dev = unsafe { Sg2002Tpu::from_vaddr(pt.cast(), tiu.as_mut_ptr().cast()) };
        REG.set(pt);
        DEV.set(&dev);
        EVENT.set(raw);
        CALLS.set(0);
        FLAG.set(false);
        dev.set_wait_irq_fn(wake);
        // SAFETY: all fixture fields are integers and arrays of integers.
        let mut buf: Fixture = unsafe { std::mem::zeroed() };
        buf.h.dmabuf_magic_m = tpu::TPU_DMABUF_HEADER_M;
        buf.h.dmabuf_size = 4096;
        buf.h.cpu_desc_count = 1;
        buf.h.tdma_desc_count = 1;
        buf.d.num_gdma = 1;
        buf.d.offset_gdma = 512;
        let result = dev.run_one(1, (&raw const buf) as usize, 0x1000);
        assert_eq!(result.map_or_else(|err| err.as_errno(), |_| 0), expected);
        if raw != 0 {
            assert_eq!(dev.irq_stats(), if poll { (0, 1) } else { (1, 0) });
        }
        println!(
            "event={raw:#x} id={id} poll={poll} handle_irq_error={} run_one={result:?} calls={} stats={:?}",
            FLAG.get(),
            CALLS.get(),
            dev.irq_stats()
        );
        REG.set(std::ptr::null_mut());
        DEV.set(std::ptr::null());
    }
}
