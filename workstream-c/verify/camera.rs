#![cfg(test)]

#[path = "../sg200x-bsp/src/usb/error.rs"]
pub mod error;
#[path = "../sg200x-bsp/src/jpu/mem.rs"]
pub mod mem;
#[path = "../sg200x-bsp/src/usb/setup.rs"]
pub mod setup;
#[path = "../sg200x-bsp/src/usb/class/uvc.rs"]
pub mod uvc;

pub mod regs {
    pub const JPU_DRAM_PHYSICAL_SIZE: usize = 1 << 20;
    pub const VMEM_PAGE_SIZE: usize = 16 * 1024;
}

pub mod usb {
    pub use super::{error, setup};
    pub mod host {
        pub mod dwc2 {
            pub use crate::ep0;
        }
    }
}

pub mod ep0 {
    use crate::error::{UsbError, UsbResult};
    use std::cell::RefCell;
    use std::collections::{HashMap, VecDeque};

    pub const DMA_OFF_UVC_BULK: usize = 0;
    pub const UVC_BULK_DMA_CAP: usize = 384 * 1024;
    pub const PID_DATA0: u32 = 0;
    pub const PID_DATA1: u32 = 2;

    #[derive(Default)]
    pub struct Camera {
        pub clock: u32,
        pub packets: VecDeque<&'static [u8]>,
        pub current: &'static [u8],
        pub assembled: Vec<u8>,
        pub requests: Vec<([u8; 8], Vec<u8>)>,
        pub values: HashMap<(u8, u8, u8), u32>,
        pub fail: bool,
        pub reject_priority_in_manual: bool,
    }

    thread_local! { pub static CAM: RefCell<Camera> = RefCell::default(); }

    pub fn current_uframe() -> u32 {
        CAM.with_borrow(|cam| cam.clock)
    }

    pub fn ep0_control_read(_: u32, setup: [u8; 8], _: u32, out: &mut [u8]) -> UsbResult<()> {
        assert_eq!(setup[0], 0xa1);
        assert_eq!(setup[4], 7);
        assert_eq!(setup[6] as usize, out.len());
        CAM.with_borrow_mut(|cam| {
            cam.requests.push((setup, Vec::new()));
            if cam.fail {
                return Err(UsbError::Timeout);
            }
            let value = cam
                .values
                .get(&(setup[5], setup[3], setup[1]))
                .ok_or(UsbError::Stall)?;
            out.copy_from_slice(&value.to_le_bytes()[..out.len()]);
            Ok(())
        })
    }

    pub fn ep0_control_write(_: u32, setup: [u8; 8], _: u32, bytes: &[u8]) -> UsbResult<()> {
        assert_eq!(setup[0..3], [0x21, 1, 0]);
        assert_eq!(setup[4], 7);
        assert_eq!(setup[6] as usize, bytes.len());
        CAM.with_borrow_mut(|cam| {
            cam.requests.push((setup, bytes.to_vec()));
            if cam.fail {
                return Err(UsbError::Stall);
            }
            if cam.reject_priority_in_manual
                && setup[5] == 5
                && setup[3] == 3
                && cam.values.get(&(5, 2, 0x81)).copied().unwrap_or(0) == 1
            {
                return Err(UsbError::Stall);
            }
            let mut value = [0; 4];
            value[..bytes.len()].copy_from_slice(bytes);
            cam.values
                .insert((setup[5], setup[3], 0x81), u32::from_le_bytes(value));
            Ok(())
        })
    }

    pub fn ep0_control_write_no_data(_: u32, _: [u8; 8], _: u32) -> UsbResult<()> {
        unreachable!()
    }

    pub fn bulk_in(_: u32, _: u32, _: u32, _: u32, _: usize, _: usize) -> UsbResult<usize> {
        CAM.with_borrow_mut(|cam| {
            cam.clock = (cam.clock + 1) & 0x3fff;
            cam.current = cam.packets.pop_front().ok_or(UsbError::Timeout)?;
            Ok(cam.current.len())
        })
    }

    pub fn isoch_in_uframe(_: u32, _: u32, _: u16, _: usize) -> UsbResult<usize> {
        bulk_in(0, 0, 0, 0, 0, 0)
    }

    pub fn dma_write_at(offset: usize, bytes: &[u8]) -> UsbResult<()> {
        CAM.with_borrow_mut(|cam| {
            cam.assembled
                .truncate(offset - crate::uvc::UVC_ASSEMBLED_JPEG_DMA_OFF);
            cam.assembled.extend_from_slice(bytes);
        });
        Ok(())
    }

    pub fn dma_rx_slice(offset: usize, length: usize) -> Option<&'static [u8]> {
        CAM.with_borrow(|cam| {
            if offset == 0 {
                return Some(cam.current);
            }
            let start = offset - crate::uvc::UVC_ASSEMBLED_JPEG_DMA_OFF;
            let result: &'static [u8] = Box::leak(
                cam.assembled
                    .get(start..start + length)?
                    .to_vec()
                    .into_boxed_slice(),
            );
            Some(result)
        })
    }
}

use ep0::CAM;
use std::sync::atomic::Ordering;
use uvc::*;

fn controls() -> UvcControlEntities {
    UvcControlEntities {
        vc_interface: 7,
        camera_terminal_id: Some(5),
        ct_controls: 0b1110,
        processing_unit_id: Some(9),
        pu_controls: (1 << 6) | (1 << 9) | (1 << 12),
    }
}

fn tuning() -> UvcImageTuning {
    UvcImageTuning {
        exposure_time_100us: Some(70000),
        gain: Some(122),
        white_balance_temp_k: Some(0),
        ..Default::default()
    }
}

#[test]
fn wired_feedback_exposure_roundtrip() {
    let mut entities = controls();
    entities.ct_controls = 0x0002_002a;
    entities.pu_controls = 0x0000_157f;
    CAM.with_borrow_mut(|cam| {
        *cam = Default::default();
        cam.values.extend([
            ((5, 2, 0x84), 0x09),
            ((5, 4, 0x82), 1),
            ((5, 4, 0x83), 333),
            ((9, 10, 0x87), 4500),
        ]);
    });
    for exposure in [Some(80), Some(120), None] {
        let tune = UvcImageTuning { exposure_time_100us: exposure, ..Default::default() };
        let result = uvc_init_camera_controls(3, 64, &entities, &tune);
        assert_eq!(result.flags, if exposure.is_some() { 1 } else { 0 });
        assert_eq!(result.exposure_100us, exposure.unwrap_or(0));
        CAM.with_borrow(|cam| {
            let mode = cam.values[&(5, 2, 0x81)];
            assert_eq!(mode, if exposure.is_some() { 1 } else { 8 });
            assert_eq!(cam.values[&(9, 11, 0x81)], 1);
            assert!(!cam.requests.iter().any(|(setup, _)| setup[5] == 5 && setup[3] == 3));
            eprintln!("mock UVC requested={exposure:?} readback_100us={} mode={mode} awb=1",
                result.exposure_100us);
        });
    }
}

#[test]
fn exposure_width_shutter_fallback_gain_clamp_and_awb_order() {
    CAM.with_borrow_mut(|cam| {
        cam.values.extend([
            ((5, 2, 0x84), 4),
            ((5, 4, 0x82), 20),
            ((5, 4, 0x83), 66000),
            ((9, 4, 0x82), 0),
            ((9, 4, 0x83), 64),
            ((9, 11, 0x81), 1),
            ((9, 10, 0x81), 4800),
            ((9, 10, 0x82), 2800),
            ((9, 10, 0x83), 6500),
        ]);
    });
    let applied = uvc_init_camera_controls(3, 64, &controls(), &tuning());
    assert_eq!(
        (
            applied.flags,
            applied.exposure_100us,
            applied.white_balance_temp_k
        ),
        (7, 66000, 4800)
    );
    CAM.with_borrow(|cam| {
        let writes: Vec<_> = cam
            .requests
            .iter()
            .filter(|(_, bytes)| !bytes.is_empty())
            .map(|(setup, bytes)| (setup[5], setup[3], bytes.clone()))
            .collect();
        assert_eq!(
            writes,
            vec![
                (5, 3, vec![0]),
                (5, 2, vec![4]),
                (5, 4, 66000u32.to_le_bytes().to_vec()),
                (9, 11, vec![0]),
                (9, 10, 4800u16.to_le_bytes().to_vec()),
                (9, 4, vec![64, 0])
            ]
        );
        let index = |request, selector| {
            cam.requests
                .iter()
                .position(|(setup, _)| setup[5] == 9 && setup[1] == request && setup[3] == selector)
                .unwrap()
        };
        assert!(index(0x81, 10) < index(1, 11));
    });
}

#[test]
fn timeout_stall_and_missing_capabilities_do_not_report_lock() {
    CAM.with_borrow_mut(|cam| cam.fail = true);
    assert_eq!(
        uvc_init_camera_controls(3, 64, &controls(), &tuning()).flags,
        0
    );
    let mut entities = controls();
    entities.ct_controls = 0b0110;
    entities.pu_controls = 0;
    CAM.with_borrow_mut(|cam| *cam = Default::default());
    let result = uvc_init_camera_controls(3, 64, &entities, &tuning());
    assert_eq!(result.flags, 4);
    CAM.with_borrow(|cam| {
        assert!(
            cam.requests
                .iter()
                .all(|(setup, _)| setup[5] == 5 && setup[3] != 4)
        )
    });
}

#[test]
fn first_soi_same_fid_delay_wrap_and_reset() {
    for xfer in [UvcXferKind::Isoch, UvcXferKind::Bulk] {
        let selection = UvcStreamSelection {
            xfer,
            ep_num: 1,
            mps_raw: 512,
            vs_interface: 1,
            alt_setting: 1,
            format_index: 1,
            frame_index: 1,
            frame_interval: 333333,
            is_mjpeg: true,
            frame_w: 640,
            frame_h: 360,
            negotiated_payload_size: 512,
            negotiated_frame_size: 40960,
            isoch_alts_count: 0,
            isoch_alts: [(0, 0); 8],
        };
        reset_frame_continuity();
        let capture = |clock, packets: &[&'static [u8]]| {
            CAM.with_borrow_mut(|cam| {
                cam.clock = clock;
                cam.packets = packets.iter().copied().collect();
            });
            uvc_capture_one_frame(3, 64, &selection)
        };
        let same: &[u8] = &[2, 2, 255, 216, 1, 255, 217];
        let flip: &[u8] = &[2, 3, 255, 216, 2, 255, 217];
        assert_eq!(capture(0x3fef, &[same]), Ok(5));
        // The mock increments the microframe counter before delivering the packet.
        // EOF was at 0x3ff0, so starting at 0x0e delivers at a delta of 31.
        assert_eq!(capture(0x0e, &[same]), Err(error::UsbError::Timeout));
        assert_eq!(capture(0x10, &[&[7, 0], &[2, 0, 255], same]), Ok(5));
        assert_eq!(LAST_WAIT_UFRAMES.load(Ordering::Relaxed), 3);
        assert_eq!(capture(0x13, &[same, flip]), Ok(5));
        assert_eq!(LAST_WAIT_UFRAMES.load(Ordering::Relaxed), 2);
        reset_frame_continuity();
        assert_eq!(capture(0x15, &[flip]), Ok(5));
        // Mid-frame entry on a flipped FID (non-SOI tail) must NOT stamp wait=1:
        // wait must reflect the real SOI packet of the delivered frame.
        let mid_same: &[u8] = &[2, 0, 0x11, 0x22, 0x33];
        assert_eq!(
            capture(0x20, &[mid_same, mid_same, mid_same, flip]),
            Ok(5)
        );
        assert_eq!(LAST_WAIT_UFRAMES.load(Ordering::Relaxed), 4);
        // Metadata frame (SOI without EOI) discarded on FID-flip must update wait
        // to the real delivered frame's SOI rather than keeping the discarded frame's timestamp.
        let meta_same: &[u8] = &[2, 0, 255, 216, 0xaa, 0xbb];
        assert_eq!(capture(0x30, &[meta_same, mid_same, flip]), Ok(5));
        assert_eq!(LAST_WAIT_UFRAMES.load(Ordering::Relaxed), 3);
    }
}

#[test]
fn auto_ae_fallback_survives_quirky_get_res_and_manual_to_auto_priority() {
    CAM.with_borrow_mut(|cam| {
        *cam = Default::default();
        cam.reject_priority_in_manual = true;
        // Camera was previously in Manual mode (0x01) and reports quirky GET_RES = 0x01.
        cam.values.extend([
            ((5, 2, 0x81), 1),
            ((5, 2, 0x84), 1),
            ((9, 10, 0x87), 4600),
        ]);
    });
    let mut entities = controls();
    entities.pu_controls |= 1 << 0; // brightness D0
    let auto_tune = UvcImageTuning {
        brightness: Some(96),
        ae_priority: Some(0),
        ..Default::default()
    };
    let applied = uvc_init_camera_controls(3, 64, &entities, &auto_tune);
    assert_eq!(applied.flags, 4);
    CAM.with_borrow(|cam| {
        assert_eq!(cam.values.get(&(5, 2, 0x81)), Some(&8));
        assert_eq!(cam.values.get(&(5, 3, 0x81)), Some(&0));
        // Brightness still applied even though GET_MIN/GET_MAX STALLed.
        assert_eq!(cam.values.get(&(9, 2, 0x81)), Some(&96));
        // Sonix/0c45:64ab auto WB reset sequence: Auto=0 -> Temp=GET_DEF -> Auto=1.
        let wb_writes: Vec<_> = cam
            .requests
            .iter()
            .filter(|(setup, bytes)| setup[5] == 9 && !bytes.is_empty() && matches!(setup[3], 10 | 11))
            .map(|(setup, bytes)| (setup[3], bytes.clone()))
            .collect();
        assert_eq!(
            wb_writes,
            vec![
                (11, vec![0]),
                (10, 4600u16.to_le_bytes().to_vec()),
                (11, vec![1]),
            ]
        );
    });

    // Camera supporting WB Temp (D6) without Auto WB (D12) must still initialize to GET_DEF/4500K.
    CAM.with_borrow_mut(|cam| *cam = Default::default());
    let mut no_auto_wb = controls();
    no_auto_wb.pu_controls = 1 << 6;
    let _ = uvc_init_camera_controls(3, 64, &no_auto_wb, &UvcImageTuning::default());
    CAM.with_borrow(|cam| {
        assert_eq!(cam.values.get(&(9, 10, 0x81)), Some(&4500));
    });
}

#[cfg(not(feature = "wired-feedback"))]
#[test]
fn dma_pool_and_bbc_padding_stay_in_bounds() {
    mem::init_jpu_memory();
    let stream = mem::jpu_alloc(256 * 1024).unwrap();
    let frame = mem::jpu_alloc(640 * 480 * 2).unwrap();
    assert_eq!(frame.size, 622592);
    assert_eq!(frame.addr % 16384, 0);
    assert!(frame.addr + frame.size <= stream.addr + regs::JPU_DRAM_PHYSICAL_SIZE);
    for length in [255, 256, 257, stream.size - 1, stream.size] {
        mem::copy_stream(stream, &vec![0xaa; stream.size]).unwrap();
        let padded = mem::copy_stream(stream, &vec![0x55; length]).unwrap();
        assert_eq!(padded, (length + 512).min(stream.size));
        let data = mem::phys_slice(stream.addr, padded);
        assert_eq!(data[length - 1], 0x55);
        assert!(data[length..].iter().all(|value| *value == 0));
    }
    assert!(mem::copy_stream(stream, &vec![0; stream.size + 1]).is_err());
}
