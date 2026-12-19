use core::time::Duration;

use ax_runtime::hal::time::monotonic_time;

// ioctl 7 is shared with akars/src/camera.rs. This lifetime counter is
// independent of the 256-request logging window. Zero flags denote auto mode.
#[cfg(feature = "sg2002-camera-jpu-v3-r4")]
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct CameraDiag {
    pub(super) frames_ok: u64,
    pub(super) sum_uvc_us: u64,
    pub(super) sum_jpu_us: u64,
    pub(super) sum_copy_us: u64,
    pub(super) last_uvc_us: u32,
    pub(super) last_jpu_us: u32,
    pub(super) last_copy_us: u32,
    pub(super) invalid_frames: u32,
    pub(super) uvc_recoveries: u32,
    pub(super) jpu_resets: u32,
    pub(super) last_wait_uframes: u16,
    pub(super) ctrl_flags: u16,
    pub(super) cur_exposure_100us: u32,
}

#[cfg(feature = "sg2002-camera-jpu-v3-r4")]
const _: () = {
    assert!(size_of::<CameraDiag>() == 64);
    assert!(core::mem::offset_of!(CameraDiag, last_wait_uframes) == 56);
    assert!(core::mem::offset_of!(CameraDiag, cur_exposure_100us) == 60);
};

#[cfg(feature = "sg2002-camera-jpu-v3-r4")]
impl CameraDiag {
    pub(super) fn delivered(&mut self, sample: &FrameSample, wait: u16) {
        let us = |stage: Stage| {
            sample.elapsed[stage as usize]
                .unwrap_or_default()
                .as_micros()
                .min(u32::MAX as u128) as u32
        };
        self.frames_ok = self.frames_ok.saturating_add(1);
        self.last_wait_uframes = wait;
        self.last_uvc_us = us(Stage::Uvc);
        self.last_jpu_us = us(Stage::JpuInit).saturating_add(us(Stage::JpuDecode));
        self.last_copy_us = us(Stage::CopyOut);
        self.sum_uvc_us = self.sum_uvc_us.saturating_add(u64::from(self.last_uvc_us));
        self.sum_jpu_us = self.sum_jpu_us.saturating_add(u64::from(self.last_jpu_us));
        self.sum_copy_us = self.sum_copy_us.saturating_add(u64::from(self.last_copy_us));
    }
}

const REPORT_INTERVAL: u16 = 256;
const UPPER_US: [u64; 15] = [
    100, 250, 500, 1_000, 2_000, 4_000, 8_000, 16_000, 33_000, 50_000, 66_000, 100_000, 250_000,
    500_000, 1_000_000,
];

#[derive(Clone, Copy, Debug)]
pub(super) enum Stage {
    Lock,
    Uvc,
    JpuInit,
    JpuDecode,
    CopyOut,
    Total,
}

const STAGES: [Stage; 6] = [
    Stage::Lock,
    Stage::Uvc,
    Stage::JpuInit,
    Stage::JpuDecode,
    Stage::CopyOut,
    Stage::Total,
];

pub(super) struct FrameSample {
    start: Duration,
    last: Duration,
    elapsed: [Option<Duration>; STAGES.len()],
    #[cfg(feature = "sg2002-camera-jpu-v3")]
    pub(super) retried: bool,
    #[cfg(feature = "sg2002-camera-jpu-v3")]
    jpeg_counts: [u16; 2],
    #[cfg(feature = "sg2002-camera-jpu-v3-r2")]
    jpeg_bytes: usize,
}

impl FrameSample {
    pub(super) fn new() -> Self {
        let now = monotonic_time();
        Self {
            start: now,
            last: now,
            elapsed: [None; STAGES.len()],
            #[cfg(feature = "sg2002-camera-jpu-v3")]
            retried: false,
            #[cfg(feature = "sg2002-camera-jpu-v3")]
            jpeg_counts: [0; 2],
            #[cfg(feature = "sg2002-camera-jpu-v3-r2")]
            jpeg_bytes: 0,
        }
    }

    #[cfg(feature = "sg2002-camera-jpu-v3")]
    pub(super) fn observe_jpeg(&mut self, len: usize) {
        self.jpeg_counts[0] += 1;
        self.jpeg_counts[1] += u16::from(len.is_multiple_of(256));
        #[cfg(feature = "sg2002-camera-jpu-v3-r2")]
        {
            self.jpeg_bytes += len;
        }
    }

    pub(super) fn finish(&mut self, stage: Stage) {
        let now = monotonic_time();
        let start = match stage {
            Stage::Total => self.start,
            _ => self.last,
        };
        // One ioctl can contain two capture/decode passes. Count both in the same sample.
        let slot = &mut self.elapsed[stage as usize];
        *slot = Some(
            slot.unwrap_or_default()
                .saturating_add(now.saturating_sub(start)),
        );
        self.last = now;
    }
}

#[derive(Default)]
pub(super) struct FrameProfile {
    requests: u16,
    failed: u16,
    counts: [[u16; UPPER_US.len() + 1]; STAGES.len()],
    #[cfg(feature = "sg2002-camera-jpu-v3")]
    jpeg_counts: [u16; 2],
    #[cfg(feature = "sg2002-camera-jpu-v3")]
    retries: u16,
    #[cfg(feature = "sg2002-camera-jpu-v3")]
    recovered: u16,
    #[cfg(feature = "sg2002-camera-jpu-v3-r2")]
    jpeg_bytes: usize,
}

impl FrameProfile {
    pub(super) fn record(&mut self, sample: FrameSample, success: bool) -> Option<Self> {
        self.requests += 1;
        self.failed += u16::from(!success);
        #[cfg(feature = "sg2002-camera-jpu-v3")]
        {
            self.jpeg_counts[0] += sample.jpeg_counts[0];
            self.jpeg_counts[1] += sample.jpeg_counts[1];
            self.retries += u16::from(sample.retried);
            self.recovered += u16::from(sample.retried && success);
        }
        #[cfg(feature = "sg2002-camera-jpu-v3-r2")]
        {
            self.jpeg_bytes += sample.jpeg_bytes;
        }
        for (counts, elapsed) in self.counts.iter_mut().zip(sample.elapsed) {
            if let Some(elapsed) = elapsed {
                let bucket =
                    UPPER_US.partition_point(|&upper| Duration::from_micros(upper) < elapsed);
                counts[bucket] += 1;
            }
        }
        (self.requests == REPORT_INTERVAL).then(|| core::mem::take(self))
    }

    pub(super) fn log(self) {
        #[cfg(feature = "sg2002-camera-jpu-v3-r2")]
        {
            let (same_fid, uvc_err) = sg200x_bsp::usb::class::uvc::take_uvc_counts();
            let revision = if cfg!(feature = "sg2002-camera-jpu-v3-r4") {
                "r4"
            } else if cfg!(feature = "sg2002-camera-jpu-v3-r3") {
                "r3"
            } else {
                "r2"
            };
            info!(
                "cvi-camera jpu-v3-{revision}: jpeg={} aligned_256={} retries={} recovered={} \
                 jpeg_bytes={} same_fid={same_fid} uvc_err={uvc_err}",
                self.jpeg_counts[0],
                self.jpeg_counts[1],
                self.retries,
                self.recovered,
                self.jpeg_bytes,
            );
        }
        #[cfg(all(
            feature = "sg2002-camera-jpu-v3",
            not(feature = "sg2002-camera-jpu-v3-r2")
        ))]
        info!(
            "cvi-camera jpu-v3: jpeg={} aligned_256={} retries={} recovered={}",
            self.jpeg_counts[0], self.jpeg_counts[1], self.retries, self.recovered,
        );
        info!(
            "cvi-camera profile: requests={} failed={} upper_us={UPPER_US:?} stages={STAGES:?} \
             counts={:?}",
            self.requests, self.failed, self.counts,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovery_preserves_the_first_attempt_time() {
        let mut sample = FrameSample::new();
        sample.elapsed[Stage::Uvc as usize] = Some(Duration::from_millis(58));
        sample.finish(Stage::Uvc);
        assert!(sample.elapsed[Stage::Uvc as usize].unwrap() >= Duration::from_millis(58));
    }

    #[test]
    fn report_counts_failed_requests_and_only_the_stages_reached() {
        let mut profile = FrameProfile::default();
        for _ in 1..REPORT_INTERVAL {
            let mut sample = FrameSample::new();
            sample.elapsed[Stage::Uvc as usize] = Some(Duration::from_micros(100));
            sample.elapsed[Stage::CopyOut as usize] = Some(Duration::from_nanos(100_001));
            assert!(profile.record(sample, true).is_none());
        }

        let mut sample = FrameSample::new();
        sample.elapsed[Stage::Uvc as usize] = Some(Duration::from_secs(2));
        let report = profile.record(sample, false).unwrap();
        assert_eq!(report.requests, REPORT_INTERVAL);
        assert_eq!(report.failed, 1);
        assert_eq!(report.counts[Stage::Uvc as usize][0], REPORT_INTERVAL - 1);
        assert_eq!(report.counts[Stage::Uvc as usize][UPPER_US.len()], 1);
        assert_eq!(
            report.counts[Stage::CopyOut as usize][1],
            REPORT_INTERVAL - 1
        );
        assert_eq!(
            report.counts[Stage::CopyOut as usize].iter().sum::<u16>(),
            REPORT_INTERVAL - 1
        );
        assert_eq!(profile.requests, 0);
    }
}
