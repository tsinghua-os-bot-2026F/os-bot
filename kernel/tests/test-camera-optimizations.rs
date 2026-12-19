extern crate self as log;

use std::{
    cell::{Cell, RefCell},
    sync::atomic::AtomicBool,
};

#[macro_export]
macro_rules! info {
    ($($token:tt)*) => {{ let _ = format_args!($($token)*); }};
}

const UVC_ASSEMBLED_JPEG_DMA_OFF: usize = 0;
static FRAME_DEBUG: AtomicBool = AtomicBool::new(false);

#[derive(Debug, PartialEq)]
enum UsbError {
    Hardware(&'static str),
}

type UsbResult<T> = Result<T, UsbError>;

#[cfg(not(feature = "uvc-soi-resync"))]
enum FrameState {
    WaitFirstSwitch { last_fid: Option<u8> },
    Capturing { frame_fid: u8, saw_data: bool },
}

thread_local! {
    static TAIL_READS: Cell<usize> = const { Cell::new(0) };
    static FRAME: RefCell<[u8; 32]> = const { RefCell::new([0; 32]) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
    static FREES: Cell<usize> = const { Cell::new(0) };
    static UFRAME: Cell<u32> = const { Cell::new(0) };
}

mod dwc2_ep0 {
    use super::*;

    pub(super) fn dma_rx_slice(offset: usize, len: usize) -> Option<&'static [u8]> {
        TAIL_READS.set(TAIL_READS.get() + 1);
        FRAME.with_borrow(|frame| {
            frame.get(offset..offset + len).map(|bytes| {
                let slice: &'static [u8] = Box::leak(bytes.to_vec().into_boxed_slice());
                slice
            })
        })
    }

    pub(super) fn dma_write_at(offset: usize, bytes: &[u8]) -> UsbResult<()> {
        FRAME.with_borrow_mut(|frame| frame[offset..offset + bytes.len()].copy_from_slice(bytes));
        Ok(())
    }

    pub(super) fn current_uframe() -> u32 {
        UFRAME.get()
    }
}

#[cfg(not(feature = "uvc-soi-resync"))]
include!("../.build-tools/uvc-capture-under-test.rs");
#[cfg(feature = "uvc-soi-resync")]
include!("../.build-tools/uvc-r2-under-test.rs");

#[cfg(feature = "uvc-packet-guard")]
#[test]
fn damaged_packet_drops_partial_frame_until_fresh_start() {
    for damage in [0, 1, 2] {
        reset_frame_continuity();
        take_uvc_counts();
        let mut state = FrameState::WaitFirstSwitch { last_fid: None };
        let mut len = 0;
        let first = [2, 0, 0xff, 0xd8, 0x11];
        let tail = [2, 2, 0x44, 0xff, 0xd9];
        assert!(!process_packet(&first, &mut state, &mut len, 32, &mut 0).unwrap());
        assert_eq!(len, 3);
        if damage == 0 {
            discard_partial_frame(&mut state, &mut len);
        } else {
            let middle = if damage == 1 { [7, 0, 0x22] } else { [2, 0x40, 0x22] };
            assert!(!process_packet(&middle, &mut state, &mut len, 32, &mut 0).unwrap());
        }
        assert!(!process_packet(&tail, &mut state, &mut len, 32, &mut 0).unwrap());
        assert_eq!(len, 0);
        assert_eq!(take_uvc_counts(), (0, 1));
        let next = [2, 3, 0xff, 0xd8, 0x55, 0xff, 0xd9];
        assert!(process_packet(&next, &mut state, &mut len, 32, &mut 0).unwrap());
        assert_eq!(dwc2_ep0::dma_rx_slice(0, len).unwrap(), &next[2..]);
    }
}

#[cfg(feature = "uvc-soi-resync")]
#[test]
fn resync_requires_fresh_soi_and_handles_microframe_wrap() {
    reset_frame_continuity();
    take_uvc_counts();
    let mut state = FrameState::WaitFirstSwitch { last_fid: None };
    let mut len = 0;
    let complete = [2, 2, 0xff, 0xd8, 0x33, 0xff, 0xd9];
    assert!(process_packet(&complete, &mut state, &mut len, 32, &mut 0).unwrap());
    UFRAME.set(0x3ff0);
    continuity::delivered(0);
    state = FrameState::WaitFirstSwitch { last_fid: Some(0) };
    len = 0;
    UFRAME.set(0x0f); // 31 microframes since EOF
    assert!(!process_packet(&complete, &mut state, &mut len, 32, &mut 0).unwrap());
    UFRAME.set(0x10);
    for tail in [&[9, 0][..], &[2, 2, 0xff], &[2, 2, 0x11, 0xff, 0xd9]] {
        assert!(!process_packet(tail, &mut state, &mut len, 32, &mut 0).unwrap());
        assert_eq!(len, 0);
    }
    assert!(process_packet(&complete, &mut state, &mut len, 32, &mut 0).unwrap());
    assert_eq!((len, take_uvc_counts()), (5, (1, 0)));
    reset_frame_continuity();
    assert!(!continuity::fresh_start(Some(0), 0, &complete[2..]));
}

#[cfg(feature = "uvc-soi-resync")]
#[test]
fn error_payload_discards_the_partial_image_until_a_new_frame() {
    reset_frame_continuity();
    take_uvc_counts();
    let mut state = FrameState::WaitFirstSwitch { last_fid: None };
    let mut len = 0;
    let first = [2, 0, 0xff, 0xd8, 0x77];
    let bad = [2, 0x42, 0xff, 0xd9];
    let next = [2, 3, 0xff, 0xd8, 0x55, 0xff, 0xd9];
    assert!(!process_packet(&first, &mut state, &mut len, 32, &mut 0).unwrap());
    assert_eq!(len, 3);
    assert!(!process_packet(&bad, &mut state, &mut len, 32, &mut 0).unwrap());
    assert_eq!(len, 0);
    assert!(!process_packet(&first, &mut state, &mut len, 32, &mut 0).unwrap());
    assert!(process_packet(&next, &mut state, &mut len, 32, &mut 0).unwrap());
    assert_eq!(dwc2_ep0::dma_rx_slice(0, len).unwrap(), &next[2..]);
    assert_eq!(take_uvc_counts(), (0, 1));
    assert_eq!(take_uvc_counts(), (0, 0));
}

#[derive(Clone, Copy, Debug)]
struct PhysBuffer {
    addr: usize,
    size: usize,
}

impl PhysBuffer {
    fn is_empty(&self) -> bool {
        self.addr == 0 || self.size == 0
    }
}

fn jpu_alloc(size: usize) -> Option<PhysBuffer> {
    ALLOCATIONS.set(ALLOCATIONS.get() + 1);
    (size <= 128).then(|| PhysBuffer {
        addr: ALLOCATIONS.get(),
        size: size.div_ceil(16) * 16,
    })
}

fn jpu_free(frame: PhysBuffer) {
    if !frame.is_empty() {
        FREES.set(FREES.get() + 1);
    }
}

struct Decoder {
    frame_buf: PhysBuffer,
}

impl Decoder {
    fn allocate(&mut self, frame_size: usize) -> Result<(), &'static str> {
        include!("../.build-tools/jpu-allocation-under-test.rs");
        Ok(())
    }
}

fn packet(state: &mut FrameState, bytes: &[u8], eof: bool, fid: u8, len: &mut usize) -> UsbResult<bool> {
    process_packet_capturing(state, CapturingPacket {
        pkt: bytes,
        payload_len: bytes.len() - 2,
        eof,
        cur_fid: fid,
        info: 0,
        jpeg_len: len,
        jpeg_cap: 32,
    })
}

#[test]
fn continuation_skips_tail_read_and_eof_checks_split_marker() {
    let mut state = FrameState::Capturing { frame_fid: 0, saw_data: false };
    let mut len = 0;
    assert!(!packet(&mut state, &[2, 0, 0xff, 0xd8, 0xff], false, 0, &mut len).unwrap());
    assert_eq!(TAIL_READS.get(), usize::from(!cfg!(feature = "uvc-eoi-on-boundary")));
    assert!(packet(&mut state, &[2, 0, 0xd9], true, 0, &mut len).unwrap());
    assert_eq!(len, 4);
    assert_eq!(TAIL_READS.get(), 1 + usize::from(!cfg!(feature = "uvc-eoi-on-boundary")));
}

#[test]
fn fid_flip_can_finish_a_frame_without_eof_and_eof_can_reject_a_partial_frame() {
    let mut state = FrameState::Capturing { frame_fid: 0, saw_data: false };
    let mut len = 0;
    assert!(!packet(&mut state, &[2, 0, 0xff, 0xd8, 0xff, 0xd9], false, 0, &mut len).unwrap());
    assert!(packet(&mut state, &[2, 0, 0xff, 0xd8], false, 1, &mut len).unwrap());
    assert_eq!(len, 4);
    state = FrameState::Capturing { frame_fid: 0, saw_data: false };
    len = 0;
    assert!(!packet(&mut state, &[2, 0, 0xff, 0xd8, 0], true, 0, &mut len).unwrap());
    assert!(matches!(state, FrameState::WaitFirstSwitch { last_fid: Some(0) }));
    assert_eq!(len, 0);
}

#[test]
fn decoder_reuses_capacity_or_reallocates_for_growth() {
    let mut decoder = Decoder { frame_buf: PhysBuffer { addr: 0, size: 0 } };
    decoder.allocate(33).unwrap();
    assert_eq!(decoder.frame_buf.size, 48);
    decoder.allocate(48).unwrap();
    decoder.allocate(32).unwrap();
    let reuse = cfg!(feature = "jpu-frame-buffer-reuse");
    assert_eq!(ALLOCATIONS.get(), if reuse { 1 } else { 3 });
    assert_eq!(FREES.get(), if reuse { 0 } else { 2 });
    decoder.allocate(64).unwrap();
    assert_eq!(decoder.frame_buf.size, 64);
    assert_eq!(decoder.allocate(256), Err("Failed to alloc frame buf"));
    assert!(decoder.frame_buf.is_empty());
}
