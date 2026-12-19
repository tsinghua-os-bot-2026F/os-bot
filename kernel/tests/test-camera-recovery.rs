//! Compile the kernel's real retry loop with simulated USB, clock and decoder.
extern crate self as ax_runtime;
extern crate self as sg200x_bsp;

use core::time::Duration;
use std::collections::VecDeque;

pub mod hal {
    pub mod time {
        use core::{cell::Cell, time::Duration};
        thread_local! { static MS: Cell<u64> = const { Cell::new(0) }; }
        pub fn monotonic_time() -> Duration {
            MS.set(MS.get() + 1);
            Duration::from_millis(MS.get())
        }
    }
}

macro_rules! info { ($($args:tt)*) => { println!($($args)*) } }
macro_rules! warn { ($($args:tt)*) => { println!($($args)*) } }

#[path = "../src/jpu/wait.rs"]
mod wait;
pub mod jpu {
    pub use super::wait::DecodeError;
}
#[cfg(feature = "sg2002-camera-jpu-v3-r2")]
pub mod usb {
    pub mod class {
        pub mod uvc {
            pub fn take_uvc_counts() -> (u32, u32) {
                (3, 2)
            }
        }
    }
}
use jpu::DecodeError;

#[path = "../src/camera/profile.rs"]
mod profile;
use profile::{FrameProfile, FrameSample, Stage};
#[path = "../src/camera/recovery.rs"]
mod recovery;

#[derive(Debug, PartialEq)]
enum AxError {
    Io,
}
type VfsResult<T> = Result<T, AxError>;
struct Frame {
    #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
    width: u32,
    #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
    height: u32,
    yuv_data: &'static [u8],
}
struct JpuDecoder {
    outcomes: VecDeque<Result<(), DecodeError>>,
    pending: bool,
}
impl JpuDecoder {
    fn decode_timed(
        &mut self,
        jpeg: &'static [u8],
        _: fn() -> Duration,
    ) -> Result<Frame, DecodeError> {
        self.outcomes
            .pop_front()
            .expect("unexpected extra decode")?;
        Ok(Frame {
            #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
            width: 64,
            #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
            height: 32,
            yuv_data: &jpeg[..4096],
        })
    }
    fn reset_pending(&self) -> bool {
        self.pending
    }
}
struct UsbCameraState {
    #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
    diag: profile::CameraDiag,
    #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
    reported_size: Option<(u32, u32)>,
    jpu: Option<JpuDecoder>,
    yuv_requests: u64,
    captures: usize,
    disconnect: bool,
}
impl UsbCameraState {
    fn new(outcomes: impl Into<VecDeque<Result<(), DecodeError>>>) -> Self {
        Self {
            jpu: Some(JpuDecoder {
                outcomes: outcomes.into(),
                pending: false,
            }),
            #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
            diag: profile::CameraDiag::default(),
            #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
            reported_size: Some((64, 32)),
            yuv_requests: 0,
            captures: 0,
            disconnect: false,
        }
    }
    fn frame(&mut self) -> VfsResult<&'static [u8]> {
        self.captures += 1;
        match self.captures {
            1 => Ok(&[1; 4096]),
            2 if self.disconnect => Err(AxError::Io),
            2 => Ok(&[2; 4123]),
            _ => panic!("attempted a third capture"),
        }
    }
    fn ensure_jpu(&mut self) -> VfsResult<&mut JpuDecoder> {
        self.jpu.as_mut().ok_or(AxError::Io)
    }
}
fn timeout(empty: bool) -> Result<(), DecodeError> {
    Err(DecodeError::Timeout {
        status: if empty { 4 } else { 0 },
        polls: 4000,
        elapsed_us: 16000,
        empty,
    })
}
#[test]
fn returns_only_the_fresh_frame_and_counts_one_request() {
    let mut camera = UsbCameraState::new([timeout(true), Ok(())]);
    let mut sample = FrameSample::new();
    sample.finish(Stage::Lock);
    let frame = camera.yuv_frame(&mut sample).unwrap();
    assert_eq!(frame, &[2; 4096]);
    assert!(sample.retried);
    assert_eq!((camera.captures, camera.yuv_requests), (2, 1));
    sample.finish(Stage::CopyOut);
    sample.finish(Stage::Total);
    #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
    {
        camera.diag.delivered(&sample, 27);
        assert_eq!(camera.diag.jpu_resets, 1);
        assert_eq!(camera.diag.invalid_frames, 1);
        assert_eq!(camera.diag.last_uvc_us, 2000);
        assert_eq!(camera.diag.last_jpu_us, 4000);
        assert_eq!(camera.diag.last_copy_us, 1000);
        assert_eq!(camera.diag.last_wait_uframes, 27);
        assert_eq!(camera.diag.frames_ok, 1);
    }
    let mut profile = FrameProfile::default();
    assert!(profile.record(sample, true).is_none());
    for _ in 1..256 {
        if let Some(report) = profile.record(FrameSample::new(), true) {
            report.log();
        }
    }
}
#[test]
#[cfg(feature = "sg2002-camera-jpu-v3-r4")]
fn changed_dimensions_with_same_size_do_not_reach_copyout() {
    let mut camera = UsbCameraState::new([Ok(())]);
    camera.reported_size = Some((32, 64));
    assert_eq!(camera.yuv_frame(&mut FrameSample::new()), Err(AxError::Io));
    assert_eq!(camera.diag.invalid_frames, 1);
    assert_eq!(camera.diag.frames_ok, 0);
}

#[test]
fn second_starvation_returns_io() {
    let mut camera = UsbCameraState::new([timeout(true), timeout(true)]);
    assert_eq!(camera.yuv_frame(&mut FrameSample::new()), Err(AxError::Io));
    assert_eq!(camera.captures, 2);
    assert!(camera.jpu.is_none());
}
#[test]
fn no_retry_if_reset_not_confirmed() {
    let mut camera = UsbCameraState::new([timeout(true)]);
    camera.jpu.as_mut().unwrap().pending = true;
    assert_eq!(camera.yuv_frame(&mut FrameSample::new()), Err(AxError::Io));
    assert_eq!(camera.captures, 1);
    assert!(camera.jpu.is_some());
}
#[test]
fn other_failures_do_not_retry() {
    for failure in [
        timeout(false),
        Err(DecodeError::Hardware(2)),
        Err(DecodeError::Setup("bad header")),
    ] {
        let mut camera = UsbCameraState::new([failure]);
        assert_eq!(camera.yuv_frame(&mut FrameSample::new()), Err(AxError::Io));
        assert_eq!(camera.captures, 1);
    }
}
#[test]
fn unplug_during_retry_propagates_failure() {
    let mut camera = UsbCameraState::new([timeout(true)]);
    camera.disconnect = true;
    assert_eq!(camera.yuv_frame(&mut FrameSample::new()), Err(AxError::Io));
    assert_eq!(camera.captures, 2);
}
