use crate::config::ChassisConfig;
use crate::linux;
use std::fs::File;
use std::io;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;

const CVI_CAMERA_IOCTL_INIT: u64 = 1;
const CVI_CAMERA_IOCTL_GET_INFO: u64 = 2;
// cmd 4: kernel returns a raw YUV422 planar (I422) frame instead of MJPEG.
const CVI_CAMERA_IOCTL_GET_FRAME: u64 = 4;
const CVI_CAMERA_IOCTL_SET_EXP_FIX: u64 = 5;
const CVI_CAMERA_IOCTL_SET_UVC_CTRL: u64 = 6;
const CVI_CAMERA_IOCTL_GET_DIAG: u64 = 7;
const CVI_CAMERA_IOCTL_CAPTURE_MMAP: u64 = 8;
const MAPPING_BYTES: usize = 38 * 16384;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CameraDiag {
    pub frames_ok: u64,
    pub sum_uvc_us: u64,
    pub sum_jpu_us: u64,
    pub sum_copy_us: u64,
    pub last_uvc_us: u32,
    pub last_jpu_us: u32,
    pub last_copy_us: u32,
    pub invalid_frames: u32,
    pub uvc_recoveries: u32,
    pub jpu_resets: u32,
    pub last_wait_uframes: u16,
    pub ctrl_flags: u16,
    pub cur_exposure_100us: u32,
}

impl CameraDiag {
    pub fn since(self, start: Self) -> Self {
        Self {
            frames_ok: self.frames_ok.saturating_sub(start.frames_ok),
            sum_uvc_us: self.sum_uvc_us.saturating_sub(start.sum_uvc_us),
            sum_jpu_us: self.sum_jpu_us.saturating_sub(start.sum_jpu_us),
            sum_copy_us: self.sum_copy_us.saturating_sub(start.sum_copy_us),
            invalid_frames: self.invalid_frames.saturating_sub(start.invalid_frames),
            uvc_recoveries: self.uvc_recoveries.saturating_sub(start.uvc_recoveries),
            jpu_resets: self.jpu_resets.saturating_sub(start.jpu_resets),
            ..self
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CameraUvcCtrl {
    pub exp_lock: u8,
    pub wb_lock: u8,
    pub ae_priority: u8,
    pub _reserved: u8,
    pub exposure_100us: u32,
    pub gain: u16,
    pub wb_temp_k: u16,
    pub brightness: u16,
    pub power_line_freq: u8,
    pub _pad: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct MmapFrameMeta {
    offset: u32,
    len: u32,
    width: u16,
    height: u16,
    format: u8,
    _pad: [u8; 3],
    seq: u64,
}

const _: () = {
    assert!(size_of::<CameraDiag>() == 64);
    assert!(std::mem::offset_of!(CameraDiag, last_wait_uframes) == 56);
    assert!(std::mem::offset_of!(CameraDiag, cur_exposure_100us) == 60);
    assert!(size_of::<CameraUvcCtrl>() == 16);
    assert!(size_of::<MmapFrameMeta>() == 24);
};

impl MmapFrameMeta {
    fn validate(self, info: CameraInfo, previous: u64) -> io::Result<usize> {
        let expected = usize::from(info.width) * usize::from(info.height) * YUV_BYTES_PER_PIXEL;
        if self.width != info.width
            || self.height != info.height
            || self.format != 2
            || self.offset != 0
            || self.seq <= previous
            || self.len as usize != expected
            || expected == 0
            || expected > MAPPING_BYTES
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid camera mmap frame",
            ));
        }
        Ok(expected)
    }
}

struct Mapping {
    address: usize,
    sequence: u64,
}

impl Drop for Mapping {
    fn drop(&mut self) {
        unsafe {
            linux::munmap(self.address as *mut _, MAPPING_BYTES);
        }
    }
}

fn unsupported(err: &io::Error) -> bool {
    matches!(err.raw_os_error(), Some(22 | 25 | 38 | 95))
}
// I422 (YUV422 planar) frame layout: full-size Y plane + U and V planes each
// subsampled horizontally (w/2 × h), i.e. `width * height * 2` bytes.
// The concrete size is derived in `get_frame` from the resolution the kernel
// actually negotiated (reported by GET_INFO) instead of a hardcoded 640×480, so
// cameras without a 640×480 mode (e.g. b349:b182 → 640×360) also work while a
// 640×480 camera is unaffected.
const YUV_BYTES_PER_PIXEL: usize = 2;
const JPEG_MARKER_START: [u8; 2] = [0xFF, 0xD8];
const JPEG_MARKER_END: [u8; 2] = [0xFF, 0xD9];

#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct RawCameraInfo {
    width: u16,
    height: u16,
    format: u8,
    connected: u8,
}

#[derive(Clone, Copy, Debug)]
pub struct CameraInfo {
    pub width: u16,
    pub height: u16,
    pub format: u8,
    pub connected: bool,
}

impl RawCameraInfo {
    fn unpack(&self) -> CameraInfo {
        let width = unsafe { std::ptr::addr_of!(self.width).read_unaligned() };
        let height = unsafe { std::ptr::addr_of!(self.height).read_unaligned() };
        CameraInfo {
            width,
            height,
            format: self.format,
            connected: self.connected != 0,
        }
    }
}

/// 帧的平面格式。本分支的取帧路径固定返回 YUV422 planar,即 `I422`;
/// `I420` 仅用于让 `bucket` 的策略代码能表达两种布局。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlanarFormat {
    /// YUV420 planar: 640×480×1.5 = 460800 字节。
    I420,
    /// YUV422 planar: 640×480×2 = 614400 字节。
    I422,
}

#[derive(Debug, Default)]
pub struct CameraFrame<Pixels = Vec<u8>> {
    /// Raw YUV422 planar (I422) pixels: Y plane, then U plane, then V plane.
    pub pixels: Pixels,
    pub width: u16,
    pub height: u16,
}

impl CameraFrame {
    pub fn view(&self) -> CameraFrame<&[u8]> {
        CameraFrame {
            pixels: &self.pixels,
            width: self.width,
            height: self.height,
        }
    }
}

pub struct UsbCamera {
    mmap_view: Option<Mapping>,
    file: File,
    info: CameraInfo,
}

impl UsbCamera {
    pub fn open<P: AsRef<Path>>(path: P) -> io::Result<Self> {
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(linux::O_NOCTTY)
            .open(path.as_ref())?;

        ioctl_no_arg(file.as_raw_fd(), CVI_CAMERA_IOCTL_INIT)?;

        let mut raw = RawCameraInfo::default();
        ioctl_ptr(
            file.as_raw_fd(),
            CVI_CAMERA_IOCTL_GET_INFO,
            &mut raw as *mut RawCameraInfo,
        )?;
        let info = raw.unpack();
        if !info.connected {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "camera reports disconnected",
            ));
        }
        if info.format != 1 {
            eprintln!(
                "[camera] warning: camera format {} is not MJPEG(1)",
                info.format
            );
        }

        Ok(Self {
            file,
            info,
            mmap_view: None,
        })
    }

    pub fn info(&self) -> CameraInfo {
        self.info
    }

    /// Best-effort hook for StarryOS kernels that expose UVC manual exposure/WB locking.
    /// Returns `Ok(true)` if accepted, `Ok(false)` if the current kernel does not support cmd 5.
    pub fn try_set_exposure_lock(&self, enabled: bool) -> io::Result<bool> {
        let arg: usize = if enabled { 1 } else { 0 };
        let ret = unsafe {
            linux::ioctl(
                self.file.as_raw_fd(),
                CVI_CAMERA_IOCTL_SET_EXP_FIX as _,
                arg,
            )
        };
        if ret < 0 {
            let err = io::Error::last_os_error();
            if unsupported(&err) {
                return Ok(false);
            }
            return Err(err);
        }
        Ok(true)
    }

    pub fn try_set_uvc_ctrl(&self, ctrl: &CameraUvcCtrl) -> io::Result<bool> {
        let result = unsafe {
            linux::ioctl(
                self.file.as_raw_fd(),
                CVI_CAMERA_IOCTL_SET_UVC_CTRL as _,
                ctrl as *const _,
            )
        };
        if result >= 0 {
            return Ok(true);
        }
        let err = io::Error::last_os_error();
        if unsupported(&err) {
            if ctrl.exp_lock == ctrl.wb_lock {
                self.try_set_exposure_lock(ctrl.exp_lock != 0)
            } else {
                Ok(false)
            }
        } else {
            Err(err)
        }
    }

    pub fn try_get_diag(&self) -> io::Result<Option<CameraDiag>> {
        let mut diag = CameraDiag::default();
        match ioctl_ptr(self.file.as_raw_fd(), CVI_CAMERA_IOCTL_GET_DIAG, &mut diag) {
            Ok(()) => Ok(Some(diag)),
            Err(err) if unsupported(&err) => Ok(None),
            Err(err) => Err(err),
        }
    }

    pub fn prepare(&mut self, config: &ChassisConfig) -> io::Result<()> {
        let explicit_manual =
            config.lock_exposure && config.cam_exposure_100us != 0
                && (config.cam_auto_wb || config.cam_wb_temp_k != 0);
        if !explicit_manual {
            if let Err(err) = self.try_set_exposure_lock(false) {
                eprintln!("[camera] auto AE/WB unavailable: {err}");
            }
        }
        if config.lock_exposure {
            let warmup_frames = if explicit_manual {
                0
            } else if config.cam_exposure_100us != 0 {
                config.cam_warmup_frames.min(2)
            } else {
                config.cam_warmup_frames
            };
            if warmup_frames > 0 {
                let mut warmup = CameraFrame::default();
                for _ in 0..warmup_frames {
                    self.get_frame_into(&mut warmup)?;
                }
            }
            let result = if config.cam_exposure_100us != 0
                || config.cam_auto_wb
                || config.cam_gain != 0
                || config.cam_wb_temp_k != 0
            {
                self.try_set_uvc_ctrl(&CameraUvcCtrl {
                    exp_lock: 1,
                    wb_lock: u8::from(!config.cam_auto_wb),
                    exposure_100us: config.cam_exposure_100us,
                    gain: config.cam_gain,
                    wb_temp_k: config.cam_wb_temp_k,
                    ..Default::default()
                })
            } else {
                self.try_set_exposure_lock(true)
            };
            match result {
                Ok(true) => {
                    eprintln!("[camera] AE/WB request accepted; verify flags via selfcheck")
                }
                Ok(false) => eprintln!("[camera] AE/WB unsupported; using camera defaults"),
                Err(err) => eprintln!("[camera] AE/WB request failed: {err}"),
            }
        }
        if config.camera_mmap && self.mmap_view.is_none() {
            let address = unsafe {
                linux::mmap(
                    std::ptr::null_mut(),
                    MAPPING_BYTES,
                    linux::PROT_READ,
                    linux::MAP_SHARED,
                    self.file.as_raw_fd(),
                    0,
                )
            };
            if address as usize == usize::MAX || address.is_null() {
                eprintln!(
                    "[camera] mmap unavailable ({}); using ioctl 4",
                    io::Error::last_os_error()
                );
            } else {
                self.mmap_view = Some(Mapping {
                    address: address as usize,
                    sequence: 0,
                });
            }
        }
        Ok(())
    }

    pub fn mapped(&self) -> bool {
        self.mmap_view.is_some()
    }

    fn mapped_frame(&mut self) -> io::Result<Option<CameraFrame<&[u8]>>> {
        if self.mmap_view.is_none() {
            return Ok(None);
        }
        let mut meta = MmapFrameMeta::default();
        if let Err(err) = ioctl_ptr(
            self.file.as_raw_fd(),
            CVI_CAMERA_IOCTL_CAPTURE_MMAP,
            &mut meta,
        ) {
            if unsupported(&err) || err.raw_os_error() == Some(19) {
                self.mmap_view = None;
                eprintln!("[camera] ioctl 8 unavailable; using ioctl 4");
                return Ok(None);
            }
            return Err(err);
        }
        let mapping = self.mmap_view.as_mut().unwrap();
        let length = meta.validate(self.info, mapping.sequence)?;
        mapping.sequence = meta.seq;
        let pixels = unsafe { std::slice::from_raw_parts(mapping.address as *const u8, length) };
        Ok(Some(CameraFrame {
            pixels,
            width: meta.width,
            height: meta.height,
        }))
    }

    pub fn frame_view<'frame>(
        &'frame mut self,
        buffer: &'frame mut CameraFrame,
    ) -> io::Result<CameraFrame<&'frame [u8]>> {
        let info = self.info;
        let fd = self.file.as_raw_fd();
        if let Some(mapped) = self.mapped_frame()? {
            return Ok(mapped);
        }
        Self::copy_frame(fd, info, buffer)?;
        Ok(buffer.view())
    }

    pub fn get_frame(&mut self) -> io::Result<CameraFrame> {
        let mut frame = CameraFrame::default();
        self.get_frame_into(&mut frame)?;
        Ok(frame)
    }

    pub fn get_frame_into(&mut self, frame: &mut CameraFrame) -> io::Result<()> {
        if let Some(mapped) = self.mapped_frame()? {
            frame.width = mapped.width;
            frame.height = mapped.height;
            frame.pixels.clear();
            frame.pixels.extend_from_slice(mapped.pixels);
            return Ok(());
        }
        Self::copy_frame(self.file.as_raw_fd(), self.info, frame)
    }

    fn copy_frame(fd: i32, info: CameraInfo, frame: &mut CameraFrame) -> io::Result<()> {
        // Size the buffer from the negotiated resolution reported at open time.
        // The kernel decodes MJPEG to I422 (`width * height * 2` bytes) at that
        // resolution, so a 640×480 camera keeps the old 614400-byte path while a
        // 640×360 camera (no 640×480 mode) gets a correctly-sized 460800-byte frame.
        let width = info.width as usize;
        let height = info.height as usize;
        let expected = width * height * YUV_BYTES_PER_PIXEL;
        if expected == 0 {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "camera reported a zero-sized frame",
            ));
        }

        let buffer = &mut frame.pixels;
        if buffer.capacity() < MAPPING_BYTES {
            buffer.reserve_exact(MAPPING_BYTES - buffer.len());
        }
        buffer.resize(expected, 0);
        let ret = unsafe { linux::ioctl(fd, CVI_CAMERA_IOCTL_GET_FRAME as _, buffer.as_mut_ptr()) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }

        // eprintln!("[camera] ioctl returned {ret} bytes");
        // The kernel may signal success with 0 or report the byte count; either
        // way we expect one full I422 frame in the buffer.
        let size = ret as usize;

        if size != 0 && size != expected {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "camera frame size changed; reopen camera",
            ));
        }
        frame.width = info.width;
        frame.height = info.height;
        Ok(())
    }
}

fn ioctl_no_arg(fd: i32, request: u64) -> io::Result<()> {
    let ret = unsafe { linux::ioctl(fd, request as _, 0usize) };
    if ret < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

fn ioctl_ptr<T>(fd: i32, request: u64, ptr: *mut T) -> io::Result<()> {
    let ret = unsafe { linux::ioctl(fd, request as _, ptr) };
    if ret < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

pub fn is_valid_jpeg(data: &[u8]) -> bool {
    data.len() >= 4 && data.starts_with(&JPEG_MARKER_START) && data.ends_with(&JPEG_MARKER_END)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn info(height: u16) -> CameraInfo {
        CameraInfo {
            width: 640,
            height,
            format: 1,
            connected: true,
        }
    }

    #[test]
    fn legacy_ioctl_fallback_does_not_hide_io_errors() {
        let camera = UsbCamera {
            file: File::open("/dev/null").unwrap(),
            info: info(360),
            mmap_view: None,
        };
        assert!(camera.try_get_diag().unwrap().is_none());
        assert!(!camera
            .try_set_uvc_ctrl(&CameraUvcCtrl {
                exp_lock: 1,
                ..Default::default()
            })
            .unwrap());
        for code in [22, 25, 38, 95] {
            assert!(unsupported(&io::Error::from_raw_os_error(code)));
        }
        for code in [5, 14, 110] {
            assert!(!unsupported(&io::Error::from_raw_os_error(code)));
        }
    }

    #[test]
    fn prepare_falls_back_cleanly_when_mmap_unsupported() {
        let mut camera = UsbCamera {
            file: File::open("/dev/null").unwrap(),
            info: info(480),
            mmap_view: None,
        };
        let cfg = ChassisConfig {
            camera_mmap: true,
            ..Default::default()
        };
        camera.prepare(&cfg).unwrap();
        assert!(!camera.mapped());
    }

    #[test]
    fn prepare_skips_warmup_frames_for_explicit_manual_exposure() {
        let mut camera = UsbCamera {
            file: File::open("/dev/null").unwrap(),
            info: info(360),
            mmap_view: None,
        };
        let cfg = ChassisConfig {
            lock_exposure: true,
            cam_exposure_100us: 80,
            cam_wb_temp_k: 4500,
            cam_warmup_frames: 6,
            ..Default::default()
        };
        // Explicit manual exposure+WB skips warmup frame reads (which would fail on /dev/null).
        camera.prepare(&cfg).unwrap();
    }

    #[test]
    fn mmap_requires_current_complete_i422_frame() {
        for height in [360, 480] {
            let meta = MmapFrameMeta {
                width: 640,
                height,
                len: 1280 * u32::from(height),
                format: 2,
                seq: 8,
                ..Default::default()
            };
            assert_eq!(meta.validate(info(height), 7).unwrap(), meta.len as usize);
            assert!(meta.validate(info(height), 8).is_err());
            for invalid in [
                MmapFrameMeta { format: 4, ..meta },
                MmapFrameMeta {
                    offset: 4096,
                    ..meta
                },
                MmapFrameMeta {
                    len: u32::MAX,
                    ..meta
                },
                MmapFrameMeta { height: 0, ..meta },
            ] {
                assert!(invalid.validate(info(height), 7).is_err());
            }
        }
    }

    #[test]
    fn diagnostics_and_tuning_are_scoped_to_the_run() {
        let start = CameraDiag {
            frames_ok: 20,
            sum_uvc_us: 600,
            jpu_resets: 2,
            ..Default::default()
        };
        let end = CameraDiag {
            frames_ok: 26,
            sum_uvc_us: 780,
            ctrl_flags: 7,
            ..start
        };
        let delta = end.since(start);
        assert_eq!(
            (
                delta.frames_ok,
                delta.sum_uvc_us,
                delta.jpu_resets,
                delta.ctrl_flags
            ),
            (6, 180, 0, 7)
        );
        let defaults: ChassisConfig = toml::from_str("").unwrap();
        assert!(!defaults.camera_mmap && !defaults.lock_exposure);
        assert_eq!(defaults.cam_warmup_frames, 3);
        let tuned: ChassisConfig = toml::from_str("lock_exposure=true\ncam_exposure_100us=100\ncam_gain=32\ncam_wb_temp_k=4500\ncam_warmup_frames=0\ncamera_mmap=true").unwrap();
        assert_eq!(
            (
                tuned.cam_exposure_100us,
                tuned.cam_gain,
                tuned.cam_wb_temp_k,
                tuned.cam_warmup_frames,
            ),
            (100, 32, 4500, 0)
        );
        assert!(tuned.lock_exposure && tuned.camera_mmap);
    }

    #[test]
    fn checks_jpeg_markers() {
        assert!(is_valid_jpeg(&[0xFF, 0xD8, 1, 2, 0xFF, 0xD9]));
        assert!(!is_valid_jpeg(&[0x00, 0xD8, 1, 2, 0xFF, 0xD9]));
        assert!(!is_valid_jpeg(&[0xFF, 0xD8, 1]));
    }
}
