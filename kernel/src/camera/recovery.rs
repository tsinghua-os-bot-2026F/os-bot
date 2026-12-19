//! Bounded recovery for a complete MJPEG frame that starved the JPU.
use ax_runtime::hal::time::monotonic_time;
use sg200x_bsp::jpu::DecodeError;

use super::{AxError, FrameSample, Stage, UsbCameraState, VfsResult};

impl UsbCameraState {
    pub(super) fn yuv_frame(&mut self, sample: &mut FrameSample) -> VfsResult<&'static [u8]> {
        self.yuv_requests = self.yuv_requests.wrapping_add(1);
        let request = self.yuv_requests;
        let mut pass = 1;
        loop {
            let jpeg = self.frame();
            sample.finish(Stage::Uvc);
            let jpeg = jpeg?;
            sample.observe_jpeg(jpeg.len());
            let jpu = self.ensure_jpu();
            sample.finish(Stage::JpuInit);
            let jpu = jpu?;
            let decoded = jpu.decode_timed(jpeg, monotonic_time);
            sample.finish(Stage::JpuDecode);
            let error = match decoded {
                Ok(frame) => {
                    #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
                    if self.reported_size.is_some_and(|size| size != (frame.width, frame.height))
                        || frame.yuv_data.len() != (frame.width * frame.height * 2) as usize
                    {
                        self.diag.invalid_frames = self.diag.invalid_frames.saturating_add(1);
                        return Err(AxError::Io);
                    }
                    return Ok(frame.yuv_data);
                }
                Err(e) => e,
            };

            let reset_pending = jpu.reset_pending();
            #[cfg(feature = "sg2002-camera-jpu-v3-r4")]
            {
                self.diag.invalid_frames = self.diag.invalid_frames.saturating_add(1);
                if matches!(error, DecodeError::Timeout { .. } | DecodeError::Hardware(_)) {
                    self.diag.jpu_resets = self.diag.jpu_resets.saturating_add(1);
                }
            }
            if let DecodeError::Timeout {
                status,
                polls,
                elapsed_us,
                empty,
            } = error
            {
                warn!(
                    "[JPU] Timeout! status=0x{status:x}, polls={polls} elapsed_us={elapsed_us} \
                     jpeg_len={} mod_256={} request={request} pass={pass} empty={empty} \
                     reset_pending={reset_pending}",
                    jpeg.len(),
                    jpeg.len() % 256,
                );
                // Only a confirmed reset permits recycling the buffers. Each retry
                // captures a fresh JPEG, never the previous frame's DMA output.
                if empty && !reset_pending && pass == 1 {
                    sample.retried = true;
                    pass = 2;
                    continue;
                }
            } else {
                warn!(
                    "cvi-camera: JPU decode failed request={request} pass={pass} error={error:?} \
                     reset_pending={reset_pending}"
                );
            }
            if !reset_pending {
                self.jpu = None;
            }
            return Err(AxError::Io);
        }
    }
}
