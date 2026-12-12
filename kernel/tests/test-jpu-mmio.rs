//! Tests compiled as children of the actual BSP decoder in a temporary crate.
use super::*;
use crate::jpu::DecodeError;
use crate::utils::cache::CLEAN;
use core::time::Duration;

fn registers(busy: bool) -> usize {
    // The driver returns static register views. Keep the simulated peripheral
    // alive until the test process exits, with read-only BUSY set before use.
    let words = Box::leak(Box::new([0u32; 1024]));
    words[0x224 / 4] = u32::from(busy);
    words.as_mut_ptr() as usize
}

fn dma(addr: usize) -> usize {
    0x8100_0000 + (addr & 0x00ff_ffff)
}

fn decoder(busy: bool) -> JpuDecoder {
    init_jpu_memory();
    JpuDecoder {
        mmio: JpuMmio {
            jpu_base: registers(busy),
            top_base: 0,
            vc_base: 0,
        },
        dma_to_phys: dma,
        stream_buf: jpu_alloc(STREAM_BUF_SIZE).unwrap(),
        frame_buf: PhysBuffer { addr: 0, size: 0 },
        initialized: true,
        reset_pending: false,
    }
}

fn image(n: usize) -> Vec<u8> {
    // SOF0 and SOS for 640x360 4:2:2. No actual entropy decoding is simulated.
    let mut data = vec![
        0xff, 0xd8, 0xff, 0xc0, 0, 17, 8, 1, 104, 2, 128, 3, 1, 0x21, 0, 2, 0x11, 1, 3, 0x11, 1,
        0xff, 0xda, 0, 12, 3, 1, 0, 2, 0x11, 3, 0x11, 0, 63, 0,
    ];
    data.resize(n - 2, 0);
    data.extend([0xff, 0xd9]);
    data
}

#[test]
fn read_ahead_programs_the_bbc_and_reuses_the_frame() {
    let mut jpu = decoder(false);
    let regs = jpu_regs_at(jpu.mmio.jpu_base);
    let mut previous = None;
    for n in [4095, 4096, 4097, 320 * 1024] {
        let result = jpu
            .decode_timed(&image(n), || {
                regs.pic_status.set(1);
                Duration::ZERO
            })
            .unwrap();
        let end = regs.bbc_bas_addr.get() + (n + 512) as u32;
        assert_eq!(regs.bbc_end_addr.get(), end);
        assert_eq!(regs.bbc_wr_ptr.get(), end);
        let pages = (n + 512).div_ceil(256);
        assert_eq!(regs.bbc_strm_ctrl.get(), bbc_strm_ctrl_value(pages as u32));
        assert_eq!(CLEAN.get(), pages * 256);
        assert_eq!(result.yuv_data.len(), 460800);
        assert_eq!(
            *previous.get_or_insert(result.yuv_phys_addr),
            result.yuv_phys_addr
        );
    }
}

#[test]
fn busy_prefetch_blocks_start_and_quarantines_dma_until_reset() {
    let mut jpu = decoder(true);
    let regs = jpu_regs_at(jpu.mmio.jpu_base);
    let input = image(4096);
    let never_poll = || panic!("decode started despite stuck BBC");
    assert_eq!(
        jpu.decode_timed(&input, never_poll).err(),
        Some(DecodeError::Setup("JPU BBC prefetch timeout"))
    );
    assert_eq!(regs.dpb_base_y.get(), 0);
    assert!(jpu.reset_pending());
    let stream = jpu.stream_buf.addr;
    let frame = jpu.frame_buf.addr;
    assert_eq!(
        jpu.decode_timed(&input, never_poll).err(),
        Some(DecodeError::ResetPending)
    );
    assert_eq!((jpu.stream_buf.addr, jpu.frame_buf.addr), (stream, frame));
    // Simulate a late reset acknowledgement with a fresh, idle register bank.
    jpu.mmio.jpu_base = registers(false);
    let idle = jpu_regs_at(jpu.mmio.jpu_base);
    assert!(
        jpu.decode_timed(&input, || {
            idle.pic_status.set(1);
            Duration::ZERO
        })
        .is_ok()
    );
    assert!(!jpu.reset_pending());
}

#[test]
fn unacknowledged_initial_reset_fails_before_allocation() {
    let top = Box::leak(Box::new([0u32; 4096]));
    let mmio = JpuMmio {
        jpu_base: registers(false),
        top_base: top.as_mut_ptr() as usize,
        vc_base: registers(false),
    };
    assert_eq!(
        JpuDecoder::new_with_mmio(mmio, dma).err(),
        Some("Initial JPU reset pending")
    );
}
