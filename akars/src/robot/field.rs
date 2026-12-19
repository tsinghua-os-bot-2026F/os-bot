use super::{
    config::Config, Arm, BucketPhase, Detection, Duration, GrabVerdict, Instant, Motor, RobotState,
    RobotStatus,
};
use crate::navigation::Guidance;
use crate::odometry::{wrap_angle, Odometry};

pub(super) const HINT_CONF: f32 = 0.25;

#[cfg(feature = "imaging")]
// Allow retries in multi-ball runs. At 320×180 I422 this is at most 7.1 MiB.
const MAX_FRAMES: usize = 64;

#[cfg(feature = "imaging")]
#[derive(Default)]
pub(super) struct Evidence {
    folder: Option<std::path::PathBuf>,
    frames: Vec<(String, Vec<u8>)>,
    p3_frames: Vec<(String, Vec<u8>)>,
    last_pause: Option<u8>,
    awaiting_result: bool,
    preclose_taken: bool,
    clamp_samples: u8,
}

#[cfg(feature = "imaging")]
impl Evidence {
    pub(super) fn from_env() -> Self {
        Self {
            folder: std::env::var_os("AKARS_FIELD_IMAGES").map(Into::into),
            ..Default::default()
        }
    }

    pub(super) fn observe(
        &mut self,
        frame: &crate::camera::CameraFrame<&[u8]>,
        sequence: u64,
        robot: &RobotState,
    ) {
        if self.folder.is_none()
            || self.frames.len() >= MAX_FRAMES
            || (frame.width, frame.height) != (640, 360)
            || frame.pixels.len() < 640 * 360 * 2
        {
            return;
        }
        let label = if self.awaiting_result && matches!(robot.grab_phase, super::GrabPhase::Idle) {
            self.awaiting_result = false;
            if robot.bucket.is_active() {
                "lift"
            } else {
                "miss"
            }
        } else if robot.bucket.is_active() {
            return;
        } else {
            match robot.action {
                "confirm" => {
                    self.awaiting_result = true;
                    self.preclose_taken = false;
                    self.clamp_samples = 0;
                    "confirm"
                }
                "stage" | "cancel" | "reacquire" | "abort" => robot.action,
                "scan_watch"
                    if matches!(robot.scan.pauses, 0 | 3 | 6 | 9)
                        && self.last_pause != Some(robot.scan.pauses)
                        && robot
                            .scan
                            .stationary(Instant::now(), &robot.spatial.local.odom) =>
                {
                    self.last_pause = Some(robot.scan.pauses);
                    "scan"
                }
                "scan_stop" => "stop",
                "acquire"
                    if self
                        .frames
                        .iter()
                        .all(|(name, _)| !name.ends_with("-acquire.jpg")) =>
                {
                    "acquire"
                }
                _ => return,
            }
        };
        self.capture(frame, sequence, label);
    }

    pub(super) fn grip_phase(
        &mut self,
        camera: &mut crate::frame_feed::Requested,
        buffer: &mut crate::camera::CameraFrame,
        sequence: u64,
        phase: super::GrabPhase,
        arm: &crate::config::ArmConfig,
    ) {
        if self.folder.is_none() || !self.awaiting_result || self.frames.len() >= MAX_FRAMES - 1 {
            return;
        }
        let (label, started) = match phase {
            super::GrabPhase::Lowering { until } if !self.preclose_taken => {
                // The settled P0/P1 final stroke lasts 150 ms, followed by a
                // dwell. Leave at least 90 ms before the close deadline.
                let left = until.saturating_duration_since(Instant::now()).as_millis();
                if !(90..=125).contains(&left) {
                    return;
                }
                self.preclose_taken = true;
                let Some(started) =
                    until.checked_sub(Duration::from_millis(arm.pre_lower_settle_ms))
                else {
                    return;
                };
                ("preclose", started)
            }
            super::GrabPhase::Clamping { started, .. } => {
                let elapsed = started.elapsed().as_millis() as u64;
                if elapsed + 80 > arm.clamp_early_poll_ms {
                    return;
                }
                let (name, next) = match (self.clamp_samples, elapsed) {
                    (0, 80..=145) => ("close_start", 1),
                    (0 | 1, 235..=275) => ("closing", 2),
                    _ => return,
                };
                self.clamp_samples = next;
                (name, started)
            }
            _ => return,
        };
        if super::stop_requested() {
            return;
        }
        let elapsed = started.elapsed().as_millis();
        match camera
            .capture(buffer, Instant::now())
            .map(|_| buffer.view())
        {
            Ok(frame)
                if (frame.width, frame.height) == (640, 360)
                    && frame.pixels.len() >= 640 * 360 * 2 =>
            {
                self.capture(&frame, sequence, label);
                eprintln!(
                    "[evidence] seq={sequence} label={label} request_ms={elapsed} delivered_ms={}",
                    started.elapsed().as_millis()
                );
            }
            Ok(_) => eprintln!("[evidence] unsupported capture for {label}"),
            Err(error) => eprintln!("[evidence] skipped {label} {error}"),
        }
    }

    pub(super) fn transport(
        &mut self,
        frame: &crate::camera::CameraFrame<&[u8]>,
        sequence: u64,
        action: &str,
    ) {
        if self.folder.is_none()
            || (frame.width, frame.height) != (640, 360)
            || frame.pixels.len() < 640 * 360 * 2
            || !matches!(action, "drop" | "blocked" | "unverified")
        {
            return;
        }
        if self.frames.len() >= MAX_FRAMES {
            self.frames.remove(0);
        }
        self.capture(frame, sequence, action);
    }

    // Separate budget keeps the opening and detour views across grip retries.
    pub(super) fn p3(
        &mut self,
        frame: &crate::camera::CameraFrame<&[u8]>,
        seq: u64,
        label: Option<&str>,
    ) {
        let Some(label) = label else { return };
        if self.folder.is_none()
            || (frame.width, frame.height) != (640, 360)
            || frame.pixels.len() < 640 * 360 * 2
        {
            return;
        }
        if self.p3_frames.len() >= 36 {
            self.p3_frames.remove(10);
        }
        self.capture(frame, seq, label);
        if let Some(saved) = self.frames.pop() {
            self.p3_frames.push(saved);
        }
    }

    fn capture(&mut self, frame: &crate::camera::CameraFrame<&[u8]>, sequence: u64, label: &str) {
        let mut pixels = Vec::with_capacity(320 * 180 * 2);
        for (offset, stride) in [(0, 640), (640 * 360, 320), (640 * 540, 320)] {
            for row in frame.pixels[offset..offset + stride * 360]
                .chunks_exact(stride)
                .step_by(2)
            {
                pixels.extend(row.iter().step_by(2));
            }
        }
        self.frames
            .push((format!("scene-{sequence}-{label}.jpg"), pixels));
    }

    pub(super) fn save(self) {
        let Some(folder) = self.folder else { return };
        for (name, pixels) in self.frames.into_iter().chain(self.p3_frames) {
            if let Err(error) =
                crate::image_bridge::save_yuv422p(&pixels, 320, 180, &folder.join(&name))
            {
                eprintln!("[evidence] {name} failed {error}");
            } else {
                eprintln!("[evidence] saved {name}");
            }
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub(super) struct Candidates {
    pub count: usize,
    pub best: Option<f32>,
    pub below: usize,
    pub masked: usize,
    pub weak: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Transport {
    pub(super) guard: super::p3::Guard,
    check: Option<Instant>,
    progress: Option<(Instant, f32, f32)>,
    unreadable: u8,
    empty: u8,
    blocked: bool,
}

impl Transport {
    fn obstructed(&mut self, area: f32, path: f32, now: Instant, cfg: &Config) -> bool {
        if area < cfg.bucket.area_brake * 0.8 || area >= cfg.bucket.area_deposit {
            self.progress = None;
            return false;
        }
        let (start, base, distance) = *self.progress.get_or_insert((now, area, path));
        if area >= base + 0.035 || area < base - 0.12 {
            self.progress = Some((now, area, path));
            return false;
        }
        let elapsed = now.saturating_duration_since(start);
        elapsed >= Duration::from_millis(900)
            && (path - distance > 36. || elapsed >= Duration::from_millis(1450))
    }
}

pub(super) fn carry(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    now: Instant,
    cfg: &Config,
) -> bool {
    robot.action = "";
    if robot.pending_lift_verify.is_some() {
        return true;
    }
    let area = robot.bucket.last_area().unwrap_or_default();
    let moving_in = matches!(robot.bucket.phase(), BucketPhase::Approaching)
        && motor
            .last_sent_pwm()
            .is_some_and(|(left, right)| left > 0 && right > 0);
    robot.transport.blocked |= !cfg.planner.carry_guard
        && moving_in
        && robot
            .transport
            .obstructed(area, robot.spatial.local.path_mm, now, cfg);
    let blocked = robot.transport.blocked;
    if !moving_in && robot.transport.empty == 0 && robot.transport.unreadable == 0 {
        robot.transport.progress = None;
    }
    let release_check = matches!(robot.bucket.phase(), BucketPhase::Braking { started, .. }
        if robot.transport.check.is_none_or(|checked| checked <= started));
    let near = area >= cfg.bucket.area_brake;
    let interval = cfg
        .bucket
        .transport_verify_ms
        .clamp(100, if near { 160 } else { 300 });
    let retry = robot.transport.empty > 0 || robot.transport.unreadable > 0;
    if !blocked
        && !release_check
        && !retry
        && robot.transport.check.is_some_and(|last| {
            now.saturating_duration_since(last) < Duration::from_millis(interval)
        })
    {
        return true;
    }
    if blocked || release_check || retry {
        motor.brake();
    }
    let timeout = if motor.is_commanding_motion() { 25 } else { 50 };
    let verdict = arm.verify_once_fast(Duration::from_millis(timeout), &cfg.arm);
    robot.transport.check = Some(Instant::now());
    eprintln!("[carry] area={area:.3} blocked={blocked} release_check={release_check} verdict={verdict:?}");
    match verdict {
        GrabVerdict::Held { .. } => {
            robot.transport.unreadable = 0;
            robot.transport.empty = 0;
            if blocked {
                motor.brake();
                robot.action = "blocked";
                robot.field_abort = Some("transport_blocked");
                return false;
            }
            robot.action = "held";
            true
        }
        GrabVerdict::Missed { .. } => {
            motor.brake();
            robot.transport.empty = robot.transport.empty.saturating_add(1);
            robot.action = "hold_check";
            if robot.transport.empty >= 2 {
                super::abort_transport(robot, motor, arm, cfg);
                robot.action = "drop";
            }
            false
        }
        GrabVerdict::Unknown => {
            motor.brake();
            robot.transport.unreadable = robot.transport.unreadable.saturating_add(1);
            robot.action = "hold_check";
            if robot.transport.unreadable >= 3 {
                robot.field_abort = Some("transport_unverified");
                robot.action = "unverified";
            }
            false
        }
    }
}

pub(super) fn filter(
    detections: &mut Vec<Detection>,
    buckets: &[crate::bucket::BucketResult],
    confidence: f32,
    sequence: u64,
) -> Candidates {
    let mut stats = Candidates::default();
    detections.retain(|item| {
        if item.cls != 0 {
            return true;
        }
        let bounds = item.bbox;
        stats.count += 1;
        stats.best = Some(stats.best.unwrap_or_default().max(item.score));
        let reason = if !crate::navigation::outside_buckets(bounds, buckets) {
            stats.masked += 1;
            "in_bucket"
        } else if !item.score.is_finite() || item.score < confidence {
            stats.below += 1;
            stats.weak |= item.score >= HINT_CONF
                && bounds.w >= 5. && bounds.h >= 5.
                && (0.65..=1.5).contains(&(bounds.w / bounds.h));
            "below_conf"
        } else {
            "valid"
        };
        if stats.count <= 4 {
            eprintln!("[ball-candidate] seq={sequence} score={:.3} cx={:.1} cy={:.1} w={:.1} h={:.1} reason={reason}", item.score, bounds.x, bounds.y, bounds.w, bounds.h);
        }
        reason == "valid"
    });
    stats
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Pickup {
    Drive,
    Brake,
    Adjust { speed: i32, turn: bool, goal: f32 },
    Arc { distance_mm: f32, yaw_right: f32 },
    Stage,
    Grab,
    Cancel,
    Reacquire,
    Abort,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct View {
    pub area: f32,
    pub filtered: f32,
    pub offset: i32,
    pub width: i32,
    pub clipped: bool,
    pub age_ms: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct PickupControl {
    fast_correction: bool,
    brake: Option<Instant>,
    stable: Option<StableWindow>,
    pending_entry: bool,
    arc_attempted: bool,
    invalid_since: Option<Instant>,
    alignment: Progress,
    range: Progress,
    staged_view: Option<View>,
    feedback_lost: Option<Instant>,
    near_since: Option<Instant>,
    cancellations: u8,
    recovering: Option<Instant>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Progress {
    best: Option<f32>,
    stalled: u8,
}

impl Progress {
    fn record(&mut self, error: f32, threshold: f32) -> bool {
        if self.best.is_none_or(|best| error + threshold < best) {
            self.best = Some(error);
            self.stalled = 0;
        } else {
            self.stalled = self.stalled.saturating_add(1);
        }
        self.stalled < 3
    }
}

fn camera_distance(area: f32) -> f32 {
    115. * (0.40 / area.max(0.002)).sqrt()
}

pub(super) fn approach_limit(area: f32, cfg: &Config) -> i32 {
    let near = cfg.chassis.chase_speed_near;
    let remaining = camera_distance(area) - camera_distance(cfg.grab.grab_area);
    let extra = if remaining < 36. {
        (remaining - 16.).max(0.) * 0.24
    } else if remaining < 70. {
        4.8 + (remaining - 36.) * 0.30
    } else {
        15. + (remaining - 70.) * 0.145
    };
    (near + extra.round() as i32).min(cfg.chassis.chase_speed_far)
}

fn stopped(odom: &Odometry, since: Instant, now: Instant, cfg: &Config) -> bool {
    let limit = cfg.chassis.stop_v_mm_s;
    odom.velocity_updated_after(since)
        && odom.is_physically_stopped(limit, now)
        && odom.wheels_stopped(limit)
}

#[derive(Clone, Copy, Debug)]
struct StableWindow {
    since: Instant,
    first: View,
    ready: bool,
    frames: u8,
    quick: bool,
}

impl View {
    fn centered(self, cfg: &Config) -> bool {
        if cfg.grab.settled_width_px > 0 && cfg.camera.image_width == 640. {
            (-4..=24).contains(&self.offset)
        } else {
            self.offset.abs() <= cfg.chassis.center_margin
        }
    }

    // Do not shorten a window that crosses a steering or range boundary.
    fn same_correction(self, other: View, cfg: &Config) -> bool {
        let width = cfg.grab.settled_width_px;
        let width_band = |w: i32| (w < width - 12, w > width + 12);
        let area_band = |a: f32| (a < cfg.grab.grab_area, a >= cfg.grab.grab_area_max);
        self.centered(cfg) == other.centered(cfg)
            && area_band(self.area) == area_band(other.area)
            && area_band(self.filtered) == area_band(other.filtered)
            && (width == 0
                || cfg.camera.image_width != 640.
                || width_band(self.width) == width_band(other.width))
    }
}

// V4 overlaps the first part of arm travel with stopping. The calibrated
// aperture must contain both the observed and the projected stopping pose.
fn can_pre_lower(view: View, odom: &Odometry, cfg: &Config) -> bool {
    if !cfg.grab.pre_lower_early
        || view.clipped
        || view.age_ms > 125
        || !view.centered(cfg)
        || view.offset.abs() > cfg.chassis.center_margin
        || !(-2.0..=85.0).contains(&odom.v_mm_s)
        || odom.omega_rad_s.abs() > 0.12
    {
        return false;
    }
    let travel = odom.braking_distance_mm(cfg.chassis.brake_decel_mm_s2, view.age_ms);
    let drift = odom.omega_rad_s * (view.age_ms as f32 * 0.001 + 0.068) * cfg.camera.fx;
    let offset = view.offset as f32 + drift;
    let width = cfg.grab.settled_width_px;
    let calibrated = width > 0 && cfg.camera.image_width == 640.;
    let min = cfg.grab.grab_area;
    let max = cfg.grab.grab_area_max;
    // FNeDhH/t009: the arm added ~4 px of width and the reconstructed
    // area rose from 0.421 to 0.457. Keep the near and left edges on
    // the normal, unobstructed confirmation path (ffmdHG/t002 shifted left).
    if calibrated
        && (view.offset < 0
            || offset < 0.
            || view.area.max(view.filtered) > max - 0.020
            || (view.area - view.filtered).abs() > 0.015)
    {
        return false;
    }
    let lower = if calibrated { min } else { min * 0.85 };
    let in_range = |area| {
        let distance = camera_distance(area) - travel;
        (lower..max).contains(&area)
            && distance <= camera_distance(min)
            && distance > camera_distance(max)
    };
    if !in_range(view.area)
        || !in_range(view.filtered)
        || offset.abs() > cfg.chassis.center_margin as f32
    {
        return false;
    }
    let distance = camera_distance(view.area.max(view.filtered)) - travel;
    let growth = view.width as f32 * travel / distance;
    growth <= 25.0
        && (!calibrated
            || ((width - 12..=width + 12).contains(&view.width)
                && view.width as f32 + growth <= (width + 6) as f32))
}

impl PickupControl {
    pub(super) fn recover(&mut self, now: Instant, cfg: &Config) {
        self.brake(now);
        self.staged_view = None;
        self.pending_entry = false;
        self.recovering = Some(now + Duration::from_millis(cfg.arm.lift_time_ms.max(550) as u64));
    }

    pub(super) fn waiting(&self, now: Instant) -> bool {
        self.recovering.is_some_and(|until| now < until)
    }

    pub(super) fn reset_view(&mut self) {
        self.stable = None;
        self.invalid_since = None;
    }

    fn brake(&mut self, now: Instant) {
        self.brake = Some(now);
        self.reset_view();
    }

    fn stable(&mut self, view: View, ready: bool, now: Instant, cfg: &Config) -> bool {
        let limit = cfg.grab.settle_stable_px;
        let fresh = !view.clipped && view.age_ms <= 125;
        let initial = StableWindow {
            since: now,
            first: view,
            ready,
            frames: 0,
            quick: fresh && !ready,
        };
        let entry = self.stable.get_or_insert(initial);
        if entry.ready != ready
            || (entry.first.offset - view.offset).abs() > limit
            || (entry.first.width - view.width).abs() > limit
        {
            *entry = initial;
        }
        entry.frames = entry.frames.saturating_add(1);
        entry.quick &= fresh && entry.first.same_correction(view, cfg);
        let mut frames = 3;
        let mut confirm_ms = cfg.grab.grab_confirm_ms;
        if entry.quick && cfg.grab.adjust_confirm_ms > 0 {
            frames = 2;
            confirm_ms = cfg.grab.adjust_confirm_ms.max(50);
        } else if cfg.grab.adjust_confirm_ms == 0
            && self.fast_correction
            && !ready
            && !view.clipped
            && (view.offset.abs() >= cfg.chassis.center_margin + 6
                || view.area.max(view.filtered) <= cfg.grab.grab_area - 0.015)
        {
            confirm_ms = confirm_ms.min(75);
        }
        entry.frames >= frames
            && now.saturating_duration_since(entry.since) >= Duration::from_millis(confirm_ms)
    }

    fn early_stage(&mut self, view: View, odom: &Odometry, cfg: &Config) -> bool {
        if self.cancellations != 0 || self.stable.is_some() || !can_pre_lower(view, odom, cfg) {
            return false;
        }
        self.staged_view = Some(view);
        self.pending_entry = true;
        self.reset_view();
        true
    }

    pub(super) fn decide(
        &mut self,
        view: View,
        staged: Option<Instant>,
        odom: &Odometry,
        feedback: bool,
        now: Instant,
        cfg: &Config,
    ) -> Pickup {
        let min = cfg.grab.grab_area;
        let max = cfg.grab.grab_area_max;
        let latest = view.area.max(view.filtered);
        let width = cfg.grab.settled_width_px;
        let calibrated = width > 0 && cfg.camera.image_width == 640.;
        let remaining = camera_distance(latest) - camera_distance(min + 0.024);
        let delay = view.age_ms + cfg.chassis.brake_lookahead_ms / 2;
        let braking = odom.braking_distance_mm(cfg.chassis.brake_decel_mm_s2, delay);
        let near =
            latest >= min * 0.91 || view.clipped || (latest >= 0.20 && view.offset.abs() > 50);
        let settled = self.brake.is_some_and(|since| {
            stopped(odom, since, now, cfg)
                && now.saturating_duration_since(since) >= Duration::from_millis(view.age_ms + 35)
        });
        if !feedback || !odom.has_fresh_velocity(now, Duration::from_millis(125)) {
            self.reset_view();
            self.brake.get_or_insert(now);
            let since = *self.feedback_lost.get_or_insert(now);
            return if now.saturating_duration_since(since) >= Duration::from_millis(1000) {
                Pickup::Abort
            } else {
                Pickup::Brake
            };
        }
        if self.feedback_lost.take().is_some() {
            self.brake(now);
            return Pickup::Brake;
        }
        if let Some(until) = self.recovering {
            if now < until {
                return Pickup::Brake;
            }
            self.recovering = None;
        }
        if self.brake.is_none() {
            if !near && staged.is_none() && remaining > braking {
                return Pickup::Drive;
            }
            self.brake(now);
            if staged.is_none() && self.early_stage(view, odom, cfg) {
                return Pickup::Stage;
            }
            return Pickup::Brake;
        }
        if !settled {
            self.reset_view();
            return if self.brake.is_some_and(|since| {
                now.saturating_duration_since(since) >= Duration::from_millis(1200)
            }) {
                Pickup::Abort
            } else {
                Pickup::Brake
            };
        }
        if self
            .brake
            .is_some_and(|since| now.saturating_duration_since(since) >= Duration::from_secs(3))
        {
            return Pickup::Reacquire;
        }
        let within = (min..max).contains(&view.area) && (min..max).contains(&view.filtered);
        let widths = width - 12..=width + 12;
        let width_ok = widths.contains(&view.width);
        let within = within && (!calibrated || width_ok);
        let centered = view.centered(cfg);
        let entry_ready = !view.clipped && within && centered;
        if let Some(start) = staged {
            let lower = min * (1. - cfg.grab.grab_hysteresis_frac);
            let upper = max + 0.025;
            let ready = !view.clipped
                && (lower..upper).contains(&view.area)
                && (lower..upper).contains(&view.filtered)
                && view.offset.abs() <= cfg.chassis.center_margin + 4
                && self.staged_view.is_some_and(|entry| {
                    (entry.offset - view.offset).abs() <= 16
                        && (entry.width - view.width).abs() <= 25
                });
            // Arm shadow changes the measured height. Anchor to the last
            // unobstructed frame and still reject displacement and clipping.
            let ready = if calibrated {
                !view.clipped
                    && (0.33..0.49).contains(&view.area)
                    && (0.33..0.49).contains(&view.filtered)
                    && (-12..=32).contains(&view.offset)
                    && self.staged_view.is_some_and(|entry| {
                        (entry.offset - view.offset).abs() <= 16
                            && (entry.width - view.width).abs() <= 22
                    })
            } else {
                ready
            };
            if !ready || (self.pending_entry && (!entry_ready || view.age_ms > 125)) {
                self.stable = None;
                let since = *self.invalid_since.get_or_insert(now);
                if now.saturating_duration_since(since) >= Duration::from_millis(240) {
                    return Pickup::Cancel;
                }
                return Pickup::Brake;
            }
            self.invalid_since = None;
            if self.stable(view, true, now, cfg) {
                // Arm shadow tolerance is only available after strict entry.
                if self.pending_entry {
                    self.pending_entry = false;
                    self.staged_view = Some(view);
                }
                if now.saturating_duration_since(start)
                    >= Duration::from_millis(super::pre_lower_ready_ms(&cfg.arm))
                {
                    return Pickup::Grab;
                }
            }
            return Pickup::Brake;
        }
        if !near && latest < min * 0.68 && remaining > braking {
            self.brake = None;
            self.reset_view();
            self.range = Default::default();
            self.alignment = Default::default();
            self.near_since = None;
            self.arc_attempted = false;
            return Pickup::Drive;
        }
        let started = *self.near_since.get_or_insert(now);
        if now.saturating_duration_since(started) > Duration::from_secs(6) {
            return Pickup::Reacquire;
        }
        if entry_ready && self.early_stage(view, odom, cfg) {
            return Pickup::Stage;
        }
        if !self.stable(view, entry_ready, now, cfg) {
            return Pickup::Brake;
        }
        self.reset_view();
        if entry_ready {
            self.pending_entry = false;
            self.staged_view = Some(view);
            return Pickup::Stage;
        }
        let too_close =
            view.clipped || view.area >= max || (calibrated && view.width > *widths.end());
        let target = camera_distance(view.area) - camera_distance(min + (max - min) * 0.34);
        if !centered && (!too_close || view.offset.abs() > 120) {
            if !self.alignment.record(view.offset.abs() as f32, 3.) {
                return Pickup::Reacquire;
            }
            let bearing = (view.offset.abs() as f32 / cfg.camera.fx).atan();
            // Only one forward arc per approach. Use the closer observation,
            // and reject an arc that would cross the calibrated width limit.
            let current_mm = camera_distance(latest);
            let distance_mm = current_mm - camera_distance(min + (max - min) * 0.34);
            let forward_mm = distance_mm.min(22.0);
            let yaw_goal = bearing * 0.82;
            let half_difference = yaw_goal * cfg.chassis.wheel_base_mm * 0.5;
            if cfg.grab.arc_adjust
                && !self.arc_attempted
                && !too_close
                && latest < min
                && view.age_ms <= 125
                && view.offset.abs() <= 52
                && (9.0..=25.0).contains(&distance_mm)
                && (0.0..=0.42 * forward_mm).contains(&half_difference)
                && (!calibrated
                    || (view.width > 0
                        && view.width as f32 * current_mm
                            <= (width + 12) as f32 * (current_mm - forward_mm)))
                && cfg.chassis.chase_speed_near == 20
                && cfg.motor.min_speed == 18
                && cfg.motor.speed_scale == 80
            {
                self.arc_attempted = true;
                return Pickup::Arc {
                    distance_mm: forward_mm,
                    yaw_right: view.offset.signum() as f32 * yaw_goal,
                };
            }
            let speed = match view.offset.abs() {
                0..=24 => 20,
                25..=46 => 22,
                _ => 23,
            };
            return Pickup::Adjust {
                speed: view.offset.signum() * (speed + i32::from(self.alignment.stalled)),
                turn: true,
                goal: (bearing * 0.82).clamp(0.025, 0.19),
            };
        }
        if calibrated && !view.clipped && !width_ok && (min..max).contains(&view.area) {
            let error = width - view.width;
            if !self.range.record(error.abs() as f32, 2.) {
                return Pickup::Reacquire;
            }
            return Pickup::Adjust {
                speed: error.signum() * cfg.chassis.chase_speed_near,
                turn: false,
                goal: (error.abs() as f32 * 0.16).clamp(2., 5.),
            };
        }
        if !too_close && view.area >= min {
            return Pickup::Brake;
        }
        if !self.range.record(target.abs(), 0.9) {
            return Pickup::Reacquire;
        }
        let speed = cfg.chassis.chase_speed_near + i32::from(self.range.stalled);
        if too_close {
            Pickup::Adjust {
                speed: -speed,
                turn: false,
                goal: if calibrated && !view.clipped {
                    (-target * 0.55).clamp(2., 12.)
                } else {
                    (-target).clamp(6., 20.)
                },
            }
        } else {
            Pickup::Adjust {
                speed,
                turn: false,
                goal: if calibrated && latest > 0.30 {
                    (target * 0.55).clamp(2., 9.)
                } else {
                    target.clamp(3., 22.)
                },
            }
        }
    }
}

fn reacquire(robot: &mut RobotState, now: Instant, cfg: &Config) {
    eprintln!(
        "[pickup] reacquire offset={} area={:.3} alignment_stalls={} range_stalls={}",
        robot.ball_cx - cfg.camera.image_width as i32 / 2 - cfg.grab.grab_offset_px,
        robot.area_ratio,
        robot.pickup.alignment.stalled,
        robot.pickup.range.stalled
    );
    robot.spatial.cooldown_blocked(now, cfg);
    robot.next_search_hint = Some(robot.track.search_sign(cfg.camera.image_width as i32, None));
    robot.track = Default::default();
    robot.pickup = PickupControl {
        recovering: robot.pickup.recovering,
        ..Default::default()
    };
    robot.gate.reset();
    robot.prev_ema = None;
    robot.scan = Default::default();
    robot.needs_fresh_capture = true;
}

pub(super) fn retract(robot: &mut RobotState, arm: &mut Arm, now: Instant, cfg: &Config) {
    if super::take_lowered_arm(robot) {
        arm.grab_pos();
        if cfg.grab.settled_pickup {
            robot.pickup.recover(now, cfg);
            robot.pickup.cancellations = robot.pickup.cancellations.saturating_add(1);
            robot.action = "cancel";
            eprintln!("[pickup] cancel count={}", robot.pickup.cancellations);
            if robot.pickup.cancellations >= 2 {
                reacquire(robot, now, cfg);
            }
        }
    }
}

pub(super) fn pickup(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    view: View,
    now: Instant,
    cfg: &Config,
) -> Pickup {
    let dispatch = Instant::now();
    let feedback = motor.encoder_healthy()
        && (cfg.p0_visual() || robot.spatial.quality != crate::odometry::Quality::Lost)
        && robot
            .spatial
            .last_poll
            .is_none_or(|poll| motor.encoder_sample_time.is_some_and(|time| time >= poll));
    if robot.scan.active() {
        motor.brake();
        robot.action = "acquire";
        robot.pickup.brake(now);
        if robot.track.consecutive < 2 {
            return Pickup::Brake;
        }
        robot.scan = Scan::default();
    }
    robot.pickup.fast_correction = robot.p0_review;
    let action = robot.pickup.decide(
        view,
        robot.arm_pre_lowered_at,
        &robot.spatial.local.odom,
        feedback,
        now,
        cfg,
    );
    robot.gate.engaged = action != Pickup::Drive && view.area >= cfg.grab.grab_area * 0.60;
    robot.status = RobotStatus::ChaseTennis;
    if action != Pickup::Drive {
        // A predicted stopping pose is invalid if the brake write failed.
        // Do not send an arm command or a corrective pulse on this path.
        if let Err(error) = motor.try_brake() {
            eprintln!("[pickup] brake write failed: {error}");
            motor.brake();
            robot.action = "abort";
            robot.field_abort = Some("pickup_brake_write_failed");
            return Pickup::Abort;
        }
        robot.vel_pi.reset();
        robot.near_stall_anchor = None;
        robot.near_stiction_boost = 0;
        robot.steer_phase = super::SteerPhase::Straight;
        robot.last_steer_time = None;
    }
    robot.action = match action {
        Pickup::Drive => "drive",
        Pickup::Brake if robot.arm_pre_lowered_at.is_some() => "staged",
        Pickup::Brake => "brake",
        Pickup::Stage => {
            arm.pre_lower();
            // Keep the control-loop clock and account for sending the commands.
            robot.arm_pre_lowered_at = Some(now + dispatch.elapsed());
            eprintln!(
                "[pickup] stage area={:.3} ema={:.3} off={} age_ms={} cx={} aim={} early={}",
                view.area,
                view.filtered,
                view.offset,
                view.age_ms,
                robot.ball_cx,
                robot.ball_cx - view.offset,
                robot.pickup.pending_entry
            );
            "stage"
        }
        Pickup::Grab => {
            eprintln!(
                "[grab] confirmed area={:.3} ema={:.3} cx={} off={} w={}",
                view.area, view.filtered, robot.ball_cx, view.offset, view.width
            );
            // The staged view has already passed the displacement checks. Use
            // the last unobstructed distance for start_grab's backoff gate.
            let entry_area = robot
                .pickup
                .staged_view
                .filter(|_| cfg.grab.settled_width_px > 0 && cfg.camera.image_width == 640.)
                .map_or(view.filtered, |entry| entry.filtered);
            robot.status = RobotStatus::GrabTennis;
            robot.pickup = Default::default();
            super::start_grab(robot, entry_area);
            "confirm"
        }
        Pickup::Cancel => {
            retract(robot, arm, now, cfg);
            "cancel"
        }
        Pickup::Reacquire => {
            if super::take_lowered_arm(robot) {
                arm.grab_pos();
                robot.pickup.recover(now, cfg);
            }
            reacquire(robot, now, cfg);
            "reacquire"
        }
        Pickup::Abort => {
            retract(robot, arm, now, cfg);
            robot.field_abort = Some("pickup_feedback_or_stop_timeout");
            "abort"
        }
        Pickup::Arc {
            distance_mm,
            yaw_right,
        } => {
            adjust(
                robot,
                motor,
                cfg,
                cfg.chassis.chase_speed_near,
                false,
                distance_mm,
                yaw_right,
            );
            "arc"
        }
        Pickup::Adjust { speed, turn, goal } => {
            adjust(robot, motor, cfg, speed, turn, goal, 0.);
            if turn {
                "align"
            } else if speed > 0 {
                "creep"
            } else {
                "retreat"
            }
        }
    };
    action
}

fn turn_projection(travel: f32, omega: f32, goal: f32, sample_s: f32, anticipate: bool) -> f32 {
    // If just short of the setpoint, waiting a whole encoder interval can
    // already carry the ball across the grip window. Bound the extra lookahead.
    let extra =
        if anticipate && (0.030..=0.085).contains(&goal) && travel > 0. && omega.abs() >= 0.30 {
            (0.60 * sample_s).clamp(0., 0.012)
        } else {
            0.
        };
    travel + omega.abs() * (0.068 + extra)
}

// fullcal-eHCjBd/stiction.csv: commands 17/20/23 give PWM 24/26/28.
// Keep the inner wheel above cold-start friction. The encoder stops the
// differential before the end of the forward pulse if the yaw goal is met.
fn arc_trim(distance_mm: f32, yaw_right: f32, cfg: &Config) -> i32 {
    let ratio = yaw_right * cfg.chassis.wheel_base_mm / (2.0 * distance_mm);
    let trim = (ratio.abs() * 7.5).round().clamp(2.0, 3.0) as i32;
    let polarity = if cfg.chassis.turn_reverse { -1 } else { 1 };
    trim * yaw_right.signum() as i32 * polarity
}

// Return None to end the pulse. Once coasting to the target, never restart
// the differential on a noisy velocity sample.
fn arc_next_trim(trim: i32, goal: f32, yaw: f32, omega: f32) -> Option<i32> {
    let projected = (yaw - omega * 0.068) * goal.signum();
    if projected >= goal.abs() + 0.015 || yaw.abs() >= goal.abs() + 0.015 {
        None
    } else if projected >= goal.abs() {
        Some(0)
    } else {
        Some(trim)
    }
}

fn adjust(
    robot: &mut RobotState,
    motor: &mut Motor,
    cfg: &Config,
    speed: i32,
    turn: bool,
    goal: f32,
    yaw_right: f32,
) {
    // pickup() has already sent the paired brake before dispatch.
    let arc = yaw_right != 0.0;
    let origin = robot.spatial.local.odom.pose();
    let epoch = robot.spatial.local.resets;
    let started = Instant::now();
    let max_ms = if turn {
        (115. + 1200. * goal).min(310.) as u64
    } else if speed > 0 {
        (92. + 10. * goal).min(300.) as u64
    } else {
        ((92. + 9. * goal) as u64).min(cfg.grab.grab_backoff_ms)
    };
    let deadline = started + Duration::from_millis(max_ms);
    let signed = if turn && cfg.chassis.turn_reverse {
        -speed
    } else {
        speed
    };
    let mut travel = 0.;
    let mut trim = if arc {
        arc_trim(goal, yaw_right, cfg)
    } else {
        0
    };
    let mut projected = 0.;
    let correction = super::p0::Correction::new(speed, turn, goal, arc);
    correction.record(motor, robot, "begin", 0., 0., None);
    while !super::stop_requested() && Instant::now() < deadline {
        let drive = if arc {
            (signed + trim, signed - trim)
        } else if turn {
            (signed, -signed)
        } else {
            (signed + trim.max(0), signed + (-trim).max(0))
        };
        motor.drive(drive.0, drive.1);
        std::thread::sleep(
            deadline
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(16)),
        );
        if Instant::now() >= deadline || super::stop_requested() {
            break;
        }
        let before = motor.encoder_sample_time;
        super::poll_position(robot, motor, cfg, true);
        if before == motor.encoder_sample_time || epoch != robot.spatial.local.resets {
            motor.brake();
            correction.record(motor, robot, "feedback_lost", travel, projected, None);
            robot.pickup.feedback_lost = Some(Instant::now());
            eprintln!("[pickup] interrupted adjustment, braking for fresh encoder samples");
            break;
        }
        let odom = &robot.spatial.local.odom;
        let pose = odom.pose();
        let yaw = wrap_angle(origin.heading - pose.heading);
        projected = if turn {
            travel = yaw * speed.signum() as f32;
            let sample_s = motor
                .encoder_sample_time
                .zip(before)
                .map(|(end, start)| end.saturating_duration_since(start).as_secs_f32())
                .unwrap_or_default();
            turn_projection(
                travel,
                odom.omega_rad_s,
                goal,
                sample_s,
                robot.p0_review && robot.pickup.alignment.stalled == 0,
            )
        } else {
            travel = origin.backed_mm(pose.position) * -speed.signum() as f32;
            travel
                + odom.v_mm_s.abs() * 0.015
                + odom.v_mm_s.powi(2) / (2. * cfg.chassis.brake_decel_mm_s2)
        };
        correction.record(motor, robot, "sample", travel, projected, Some(drive));
        if motor.p0_trial.as_ref().is_some_and(|trial| trial.pickup()) && !turn && !arc && speed > 0
        {
            let delta_mm = wrap_angle(pose.heading - origin.heading) * cfg.chassis.wheel_base_mm;
            if !delta_mm.is_finite() || delta_mm.abs() > 5.0 {
                robot.field_abort = Some("p0_creep_wheel_mismatch");
                break;
            }
            trim = super::p0::wheel_trim(delta_mm, goal - projected, odom.v_mm_s);
        }
        let reverse_limit = if turn { -0.025 } else { -3. };
        if travel < reverse_limit || (arc && yaw * yaw_right.signum() < -0.025) {
            robot.field_abort = Some("adjust_direction_mismatch");
            break;
        }
        if projected >= goal {
            break;
        }
        if arc {
            let Some(next) = arc_next_trim(trim, yaw_right, yaw, odom.omega_rad_s) else {
                break;
            };
            trim = next;
        }
    }
    if let Err(error) = motor.try_brake() {
        eprintln!("[pickup] correction brake failed: {error}");
        motor.brake();
        robot.field_abort = Some("pickup_brake_write_failed");
    }
    let now = Instant::now();
    correction.record(motor, robot, "brake", travel, projected, None);
    eprintln!("[pickup] correction turn={turn} speed={speed} goal={goal:.3} measured={travel:.3} elapsed_ms={} yaw_right={yaw_right:.3}",now.duration_since(started).as_millis());
    robot.pickup.brake(now);
    robot.gate.reset();
    robot.prev_ema = None;
    robot.needs_fresh_capture = true;
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Scan {
    memory_turn: bool,
    started: Option<Instant>,
    segment: Option<Instant>,
    pause: Option<Instant>,
    last_heading: Option<f32>,
    angle: f32,
    total: f32,
    pub pauses: u8,
    direction: i32,
    reverse: bool,
    weak_pause: bool,
    review_hold: bool,
    completed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum ScanStep {
    Watch,
    Spin(i32),
    End,
}

pub(super) fn search(
    robot: &mut RobotState,
    motor: &mut Motor,
    width: i32,
    now: Instant,
    cfg: &Config,
) {
    if robot.pickup.waiting(now) || robot.field_abort.is_some() {
        motor.brake();
        return;
    }
    if !motor.encoder_healthy() {
        motor.brake();
        robot.action = "scan_feedback_wait";
        if motor.encoder_disconnected() {
            robot.field_abort = Some("scan_feedback_lost");
        }
        return;
    }
    robot.pickup.brake = None;
    robot.pickup.near_since = None;
    robot.pickup.feedback_lost = None;
    robot.pickup.alignment = Default::default();
    robot.pickup.range = Default::default();
    let direction = robot.track.search_sign(width, robot.next_search_hint);
    let odom = &robot.spatial.local.odom;
    let step = if let Guidance::Rotate(speed) = robot.spatial.guidance {
        // A clipped ball can be visible before it has a valid map measurement.
        let speed = if robot.candidates.count > robot.candidates.masked {
            speed.signum() * speed.abs().min(cfg.navigation.scan_speed)
        } else {
            speed
        };
        robot.scan.turn_to_memory(now, odom, speed, cfg)
    } else {
        if robot.scan.memory_turn {
            // A failed map turn must not consume any part of the ordinary search sweep.
            robot.scan = Scan::default();
        }
        robot
            .scan
            .step(now, odom, direction, robot.candidates.weak, cfg)
    };
    robot.action = match step {
        ScanStep::Watch => {
            motor.brake();
            "scan_watch"
        }
        ScanStep::Spin(speed) => {
            motor.drive(speed, -speed);
            if robot.scan.memory_turn {
                "map_ball_turn"
            } else {
                "scan_turn"
            }
        }
        _ => {
            motor.brake();
            robot.field_abort = Some("search_exhausted");
            "scan_stop"
        }
    };
}

impl Scan {
    // A remembered direction comes from the same angle controller as bucket search.
    // Only the entry stop is shared with the ordinary step-and-watch scan.
    fn turn_to_memory(
        &mut self,
        now: Instant,
        odom: &Odometry,
        speed: i32,
        cfg: &Config,
    ) -> ScanStep {
        if !self.memory_turn {
            *self = Self {
                memory_turn: true,
                started: Some(now),
                pause: Some(now),
                ..Self::default()
            };
        }
        if let Some(pause) = self.pause {
            let wait = now.saturating_duration_since(pause);
            if wait >= Duration::from_millis(1200) {
                return ScanStep::End;
            }
            let settle_ms = cfg.navigation.turn_brake_ms.max(120) + cfg.localization.frame_delay_ms;
            if wait < Duration::from_millis(settle_ms) || !stopped(odom, pause, now, cfg) {
                return ScanStep::Watch;
            }
            self.pause = None;
        }
        if !odom.has_fresh_velocity(now, Duration::from_millis(125)) {
            return ScanStep::Watch;
        }
        ScanStep::Spin(if cfg.chassis.turn_reverse {
            -speed
        } else {
            speed
        })
    }

    pub(super) fn active(&self) -> bool {
        self.started.is_some()
    }

    // A clock timeout or an interrupted memory turn says nothing about coverage.
    pub(super) fn full_sweep(&self) -> bool {
        self.completed
    }

    pub(super) fn hold_for_review(&mut self) {
        // Fixed extension per stop. Fluctuating candidates cannot renew it.
        self.review_hold = true;
    }

    pub(super) fn stationary(&self, now: Instant, odom: &Odometry) -> bool {
        self.pause.is_some_and(|since| {
            now.saturating_duration_since(since) >= Duration::from_millis(210)
                && odom.velocity_updated_after(since)
                && odom.is_physically_stopped(35., now)
                && odom.wheels_stopped(35.)
        })
    }

    fn step(
        &mut self,
        now: Instant,
        odom: &Odometry,
        direction: i32,
        weak: bool,
        cfg: &Config,
    ) -> ScanStep {
        if self.started.is_none() {
            self.started = Some(now);
            self.pause = Some(now);
            self.direction = if cfg.chassis.turn_reverse {
                -direction
            } else {
                direction
            };
        }
        let since = self.started.unwrap();
        if now.saturating_duration_since(since) >= Duration::from_millis(cfg.navigation.max_scan_ms)
        {
            return ScanStep::End;
        }
        let fresh = odom.has_fresh_velocity(now, Duration::from_millis(125));
        if let Some(previous) = self.last_heading.replace(odom.theta_rad) {
            let delta = wrap_angle(previous - odom.theta_rad) * self.direction as f32;
            if fresh && delta.abs() < 0.6 {
                self.angle += delta;
                self.total += delta;
            }
        }
        if let Some(pause) = self.pause {
            let wait = now.saturating_duration_since(pause);
            if wait >= Duration::from_millis(1200) {
                return ScanStep::End;
            }
            let review_ms = if self.review_hold { 100 } else { 0 };
            if wait < Duration::from_millis(300 + cfg.localization.frame_delay_ms + review_ms)
                || !fresh
                || !stopped(odom, pause, now, cfg)
            {
                return ScanStep::Watch;
            }
            if self.reverse && self.total >= 1.4 {
                self.completed = true;
                return ScanStep::End;
            }
            if !self.reverse && self.total >= 5.95 {
                self.reverse = true;
                self.direction = -self.direction;
                self.total = 0.;
                eprintln!("[search] sweep complete, checking the seam in reverse");
            }
            self.review_hold = false;
            self.pause = None;
            self.segment = Some(now);
            self.angle = 0.;
        }
        let elapsed = now.saturating_duration_since(self.segment.unwrap());
        let hint = weak && !self.weak_pause;
        if !fresh || hint || self.angle >= 0.52 || elapsed >= Duration::from_millis(650) {
            self.weak_pause |= hint;
            self.pause = Some(now);
            self.pauses += 1;
            eprintln!(
                "[search] pause={} swept_deg={:.1} weak={hint}",
                self.pauses,
                self.total.to_degrees()
            );
            return ScanStep::Watch;
        }
        let speed = cfg.navigation.scan_speed - if self.reverse { 3 } else { 0 };
        ScanStep::Spin(self.direction * speed.max(1))
    }
}

#[cfg(test)]
mod review_tests {
    use super::*;

    fn profiles() -> impl Iterator<Item = Config> {
        [
            include_str!("../../profiles/06-p0.toml"),
            include_str!("../../profiles/07-p1.toml"),
            include_str!("../../profiles/08-p2.toml"),
            include_str!("../../profiles/09-p3.toml"),
        ]
        .into_iter()
        .map(|text| toml::from_str(text).unwrap())
    }

    fn sample() -> View {
        View {
            area: 0.4,
            filtered: 0.4,
            offset: 0,
            width: 308,
            clipped: false,
            age_ms: 60,
        }
    }

    fn stationary(cfg: &Config, now: Instant) -> Odometry {
        let mut odom = RobotState::default().spatial.local.odom;
        for dt in [100, 50, 0] {
            odom.update_timed(
                0,
                0,
                &cfg.chassis,
                cfg.motor.ppr,
                now - Duration::from_millis(dt),
            );
        }
        odom
    }

    #[test]
    fn pickup_steers_earlier_without_oscillating_at_center() {
        for cfg in profiles() {
            let wheels = |offset| {
                super::super::pd_wheel_speeds(
                    offset,
                    Some(offset),
                    640,
                    40,
                    Some(Duration::from_millis(40)),
                    &cfg.chassis,
                )
            };
            assert_eq!(wheels(8), (40, 40));
            assert_eq!(wheels(-8), (40, 40));
            assert_eq!(wheels(49), (45, 35));
            assert_eq!(wheels(-49), (35, 45));
        }
    }

    #[test]
    fn pickup_arc_cuts_steering_before_coast_and_brakes_on_overshoot() {
        for sign in [-1.0, 1.0] {
            let next = |trim, yaw: f32, omega: f32| {
                arc_next_trim(trim, sign * 0.05, sign * yaw, sign * omega)
            };
            assert_eq!(next(3, 0.01, -0.20), Some(3));
            assert_eq!(next(3, 0.04, -0.20), Some(0));
            assert_eq!(next(0, 0.04, 0.0), Some(0));
            assert_eq!(next(3, 0.04, -0.40), None);
            assert_eq!(next(0, 0.07, 0.1), None);
        }
    }

    #[test]
    fn replay_omjong_post_turn_window_keeps_the_arm_dwell() {
        // Recorded frames after the last turn. Compare the same observations
        // at rest, not an estimate of the physical path or the time to score.
        const RUN: &str = include_str!("../../tests/data/p3-omjonG.csv");
        let start = Instant::now();
        let replay = |cfg: &Config| {
            let mut control = PickupControl::default();
            let mut stage = None;
            let mut gate = super::super::GrabGate::default();
            for line in RUN.lines().skip(92).take(21) {
                let f: Vec<_> = line.split(',').collect();
                let seq = f[0].parse::<usize>().unwrap();
                let now = start + Duration::from_micros(f[1].parse().unwrap());
                if seq == 92 {
                    control.brake(now);
                    continue;
                }
                let px = |i: usize| f[i].parse::<f32>().unwrap();
                let det = Detection {
                    bbox: crate::detector::Box2d {
                        x: px(8),
                        y: px(9),
                        w: px(10),
                        h: px(11),
                    },
                    score: px(7),
                    ..Default::default()
                };
                let (area, clipped) = super::super::effective_ball_area_ratio(&det, 640, 360, cfg);
                gate.observe(area, cfg);
                // Frame 95 is only 127 ms after braking. At 96 ms frame age
                // the earliest usable observation is frame 96.
                let view = View {
                    area,
                    filtered: gate.ema,
                    offset: det.bbox.x as i32 - 320 - cfg.pickup_aim_px(640, gate.ema),
                    width: det.bbox.w.round() as i32,
                    clipped,
                    age_ms: if seq == 110 { 97 } else { 96 },
                };
                match control.decide(view, stage, &stationary(cfg, now), true, now, cfg) {
                    Pickup::Stage => {
                        assert!(stage.replace(now).is_none());
                    }
                    Pickup::Brake => {}
                    Pickup::Grab => {
                        let staged = stage.unwrap();
                        assert!(now.duration_since(staged) >= Duration::from_millis(550));
                        return (
                            staged.duration_since(start).as_micros(),
                            seq,
                            now.duration_since(start).as_micros(),
                        );
                    }
                    action => panic!("unexpected action {action:?} at frame {seq}"),
                }
            }
            panic!("missed pickup window")
        };
        for mut cfg in profiles() {
            assert_eq!(replay(&cfg), (4_402_018, 109, 4_960_010));
            cfg.grab.pre_lower_early = false;
            cfg.grab.adjust_confirm_ms = 0;
            assert_eq!(replay(&cfg), (4_536_901, 112, 5_098_489));
        }
    }

    #[test]
    fn four_profiles_distinguish_quick_adjustments_from_grip_and_boundary_wobble() {
        let start = Instant::now();
        let at = |ms| start + Duration::from_millis(ms);
        for mut cfg in profiles() {
            let mut ctl = PickupControl::default();
            let v = View {
                offset: -7,
                ..sample()
            };
            assert!(!ctl.stable(v, false, start, &cfg));
            assert!(!ctl.stable(v, false, at(54), &cfg));
            assert!(ctl.stable(v, false, at(55), &cfg));
            // The calibrated aperture is asymmetric about x=384.
            for (a, b) in [(-5, -4), (24, 25)] {
                ctl.reset_view();
                let v = View {
                    offset: a,
                    area: 0.33,
                    filtered: 0.33,
                    ..sample()
                };
                assert!(!ctl.stable(v, false, start, &cfg));
                assert!(!ctl.stable(View { offset: b, ..v }, false, at(55), &cfg));
                assert!(!ctl.stable(v, false, at(85), &cfg));
                assert!(ctl.stable(v, false, at(105), &cfg));
            }
            for (view, ready) in [
                (sample(), true),
                (View { clipped: true, ..v }, false),
                (View { age_ms: 126, ..v }, false),
            ] {
                ctl.reset_view();
                assert!(!ctl.stable(view, ready, start, &cfg));
                assert!(!ctl.stable(view, ready, at(55), &cfg));
                assert!(!ctl.stable(view, ready, at(104), &cfg));
                assert!(ctl.stable(view, ready, at(105), &cfg));
            }
            for invalid in [1, 49, 106] {
                cfg.grab.adjust_confirm_ms = invalid;
                assert!(!cfg.mapping_valid());
            }
        }
    }

    #[test]
    fn early_stage_requires_strict_entry_after_stopping_before_allowing_arm_shadow() {
        let start = Instant::now();
        let at = |ms| start + Duration::from_millis(ms);
        for cfg in profiles() {
            let v = sample();
            let mut odom = stationary(&cfg, start);
            odom.v_mm_s = 25.;
            let mut ctl = PickupControl::default();
            assert_eq!(ctl.decide(v, None, &odom, true, start, &cfg), Pickup::Stage);
            assert!(ctl.pending_entry);
            let invalid = View { width: 321, ..v };
            let shadow = View {
                area: 0.452,
                filtered: 0.445,
                ..invalid
            };
            let decide = |ctl: &mut PickupControl, view: View, ms| {
                ctl.decide(
                    view,
                    Some(start),
                    &stationary(&cfg, at(ms)),
                    true,
                    at(ms),
                    &cfg,
                )
            };
            let mut rejected = ctl;
            assert_eq!(decide(&mut rejected, invalid, 160), Pickup::Brake);
            assert_eq!(decide(&mut rejected, shadow, 400), Pickup::Cancel);
            for ms in [150, 205, 254] {
                assert_eq!(decide(&mut ctl, v, ms), Pickup::Brake);
                assert!(ctl.pending_entry);
            }
            assert_eq!(decide(&mut ctl, v, 255), Pickup::Brake);
            assert!(!ctl.pending_entry);
            for ms in [390, 445, 549] {
                assert_eq!(decide(&mut ctl, shadow, ms), Pickup::Brake);
            }
            assert_eq!(decide(&mut ctl, shadow, 550), Pickup::Grab);
            for bad in [
                invalid,
                shadow,
                View { clipped: true, ..v },
                View { age_ms: 126, ..v },
                View { offset: -5, ..v },
                View { width: 319, ..v },
                View {
                    filtered: 0.425,
                    ..v
                },
            ] {
                assert!(!can_pre_lower(bad, &odom, &cfg), "{bad:?}");
            }
            let mut retry = PickupControl {
                cancellations: 1,
                ..Default::default()
            };
            assert_eq!(
                retry.decide(v, None, &odom, true, start, &cfg),
                Pickup::Brake
            );
            assert_eq!(
                PickupControl::default().decide(v, None, &odom, false, start, &cfg),
                Pickup::Brake
            );
            odom.v_mm_s = 85.;
            assert!(!can_pre_lower(v, &odom, &cfg));
        }
    }

    #[test]
    fn one_bounded_arc_needs_enough_distance_and_releases_the_differential() {
        let start = Instant::now();
        for cfg in profiles() {
            let decide = |ctl: &mut PickupControl, v: View, ms| {
                let now = start + Duration::from_millis(ms);
                ctl.decide(v, None, &stationary(&cfg, now), true, now, &cfg)
            };
            for sign in [-1, 1] {
                let mut ctl = PickupControl::default();
                let v = View {
                    area: 0.288,
                    filtered: 0.288,
                    width: 260,
                    offset: 42 * sign,
                    ..sample()
                };
                ctl.brake(start);
                assert_eq!(decide(&mut ctl, v, 200), Pickup::Brake);
                let Pickup::Arc {
                    distance_mm,
                    yaw_right,
                } = decide(&mut ctl, v, 255)
                else {
                    panic!("expected one arc for {v:?}");
                };
                assert!((9.0..=22.0).contains(&distance_mm));
                assert_eq!(yaw_right.signum(), sign as f32);
                let trim = arc_trim(distance_mm, yaw_right, &cfg);
                assert!((2..=3).contains(&trim.abs()));
                assert_eq!(trim.signum(), sign);
                assert_eq!(arc_next_trim(trim, yaw_right, yaw_right, 0.), Some(0));
                assert_eq!(arc_next_trim(0, yaw_right, 0., 0.), Some(0));
                assert_eq!(
                    arc_next_trim(trim, yaw_right, yaw_right + 0.02 * sign as f32, 0.),
                    None
                );
                for (repeat, view) in [
                    (true, v),
                    (false, View { width: 300, ..v }),
                    (false, View { age_ms: 126, ..v }),
                    (
                        false,
                        View {
                            offset: sign * 55,
                            ..v
                        },
                    ),
                    (
                        false,
                        View {
                            area: 0.37,
                            filtered: 0.37,
                            ..v
                        },
                    ),
                ] {
                    let mut check = if repeat {
                        ctl
                    } else {
                        PickupControl::default()
                    };
                    check.brake(start);
                    assert_eq!(decide(&mut check, view, 300), Pickup::Brake);
                    let mut action = decide(&mut check, view, 355);
                    if action == Pickup::Brake {
                        action = decide(&mut check, view, 405);
                    }
                    assert!(
                        matches!(action, Pickup::Adjust { turn: true, .. }),
                        "{view:?}: {action:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn p1_auto_exposure_pickup_bounds_and_arm_shadow() {
        let cfg: Config = toml::from_str(include_str!("../../profiles/07-p1.toml")).unwrap();
        let begin = Instant::now();
        let decide = |ctl: &mut PickupControl, view: View, staged: Option<Instant>, ms| {
            let now = begin + Duration::from_millis(ms);
            ctl.decide(view, staged, &stationary(&cfg, now), true, now, &cfg)
        };
        // Width and area must both pass before the arm starts moving.
        for (width, area, expected_speed) in [
            (295, 0.40, 20),
            (321, 0.40, -20),
            (308, 0.379, 20),
            (308, 0.430, -20),
        ] {
            let mut ctl = PickupControl::default();
            ctl.brake(begin);
            let v = View {
                area,
                filtered: area,
                offset: 0,
                width,
                clipped: false,
                age_ms: 110,
            };
            assert_eq!(decide(&mut ctl, v, None, 300), Pickup::Brake);
            assert!(matches!(decide(&mut ctl, v, None, 355),
                Pickup::Adjust { turn: false, speed, .. } if speed == expected_speed));
        }
        // Calibration samples, both endpoints and the ogIEph approach frames.
        for (width, offset, area) in [
            (296, 0, 0.380),
            (297, 0, 0.38352),
            (305, -4, 0.40261),
            (306, -3, 0.40698),
            (308, 0, 0.41174),
            (309, 8, 0.39690),
            (309, 19, 0.40943),
            (320, 3, 0.41945),
            (305, 10, 0.403),
            (302, 7, 0.396),
            (312, 3, 0.423),
            (313, 5, 0.424),
        ] {
            let mut ctl = PickupControl::default();
            ctl.brake(begin);
            let v = View {
                area,
                filtered: area,
                offset,
                width,
                clipped: false,
                age_ms: 110,
            };
            let stage = if (0..=12).contains(&offset) && area <= 0.410 && width <= 314 {
                assert_eq!(decide(&mut ctl, v, None, 300), Pickup::Stage);
                let stage = Some(begin + Duration::from_millis(300));
                for ms in [350, 405, 455] {
                    assert_eq!(decide(&mut ctl, v, stage, ms), Pickup::Brake);
                }
                assert!(!ctl.pending_entry);
                stage
            } else {
                // Outside the inner pre-lower window require full entry first.
                for ms in [300, 360] {
                    assert_eq!(decide(&mut ctl, v, None, ms), Pickup::Brake);
                }
                assert_eq!(decide(&mut ctl, v, None, 420), Pickup::Stage);
                Some(begin + Duration::from_millis(420))
            };
            let shadow = View {
                width: width + 5,
                area: 0.466,
                filtered: 0.461,
                ..v
            };
            for ms in [720, 810] {
                assert!(matches!(decide(&mut ctl, shadow, stage, ms), Pickup::Brake));
            }
            assert!(matches!(
                decide(&mut ctl, shadow, stage, 1050),
                Pickup::Grab
            ));
            let moved = View { offset: -32, ..v };
            assert!(matches!(
                decide(&mut ctl, moved, stage, 1100),
                Pickup::Brake
            ));
            assert!(matches!(
                decide(&mut ctl, moved, stage, 1360),
                Pickup::Cancel
            ));
        }
    }

    #[test]
    fn race_needs_the_goal_and_a_clean_sweep_including_the_reverse_seam() {
        let cfg: Config = toml::from_str(include_str!("../../profiles/08-p2.toml")).unwrap();
        let mut robot = RobotState::default();
        let motor = Motor::mock();
        let mut race = super::super::race::Race::default();
        let now = Instant::now();
        let begin = now - Duration::from_millis(500);
        for dt in [120, 80, 40, 0] {
            robot.spatial.encoder_wheels_guarded(
                (0, 0),
                now - Duration::from_millis(dt),
                [false; 2],
                false,
                &cfg,
            );
        }
        robot.spatial.quality = crate::odometry::Quality::Good;
        robot.spatial.alignment = crate::odometry::Alignment::Ok;
        let odom = &mut robot.spatial.local.odom;
        odom.update_timed(
            0,
            0,
            &cfg.chassis,
            cfg.motor.ppr,
            now - Duration::from_millis(80),
        );
        odom.update_timed(0, 0, &cfg.chassis, cfg.motor.ppr, now);
        robot.scan = Scan {
            started: Some(now - Duration::from_secs(21)),
            pause: Some(begin),
            reverse: true,
            total: 1.45,
            ..Default::default()
        };
        assert_eq!(robot.scan.step(now, odom, 1, false, &cfg), ScanStep::End);
        robot.field_abort = Some("search_exhausted");
        race.after_deposit(true, 0);
        robot.spatial.world.releases = 10;
        assert!(!race.complete(&robot, &motor, now, &cfg));
        robot.scan.started = Some(begin);
        assert_eq!(
            robot
                .scan
                .step(now, &robot.spatial.local.odom, 1, false, &cfg),
            ScanStep::End
        );
        race.after_deposit(false, 0);
        assert!(!race.complete(&robot, &motor, now, &cfg));
        race.after_deposit(true, 0);
        assert!(race.complete(&robot, &motor, now, &cfg));
        race.invalidate_sweep();
        assert!(!race.complete(&robot, &motor, now, &cfg));
    }

    #[test]
    fn race_sweeps_on_encoder_samples_before_the_deadline() {
        let mut cfg: Config = toml::from_str(include_str!("../../profiles/08-p2.toml")).unwrap();
        cfg.race_recovery = true;
        let mut scan = Scan::default();
        let mut odom = Odometry::default();
        let start = Instant::now();
        let mut ticks = 0;
        let mut forward = false;
        let mut reverse = false;
        // 50 ms samples, one startup interval, ~60 deg/s forward sweep and
        // ~45 deg/s seam review. Raw wheel signs match 08-p2.toml.
        let mut turning = false;
        for ms in (0..=cfg.navigation.max_scan_ms).step_by(50) {
            let now = start + Duration::from_millis(ms);
            odom.update_timed(ticks, ticks, &cfg.chassis, cfg.motor.ppr, now);
            match scan.step(now, &odom, 1, false, &cfg) {
                ScanStep::Spin(speed) => {
                    forward |= speed > 0;
                    reverse |= speed < 0;
                    if turning {
                        ticks += if speed > 0 { -128 } else { 96 };
                    }
                    turning = true;
                }
                ScanStep::Watch => turning = false,
                ScanStep::End => {
                    assert!(forward && reverse && scan.full_sweep());
                    assert!(scan.stationary(now, &odom));
                    assert!(ms < cfg.navigation.max_scan_ms);
                    return;
                }
            }
        }
        panic!("P2-race never completed the sweep");
    }

    #[test]
    fn short_turn_anticipation_only_changes_final_sample_of_a_moving_turn() {
        for (travel, omega, dt, goal) in [
            (0.029264, -0.48376, 0.019571, 0.067063),
            (0.016781, 0.33147, 0.019807, 0.040295),
        ] {
            assert!(turn_projection(travel, omega, goal, dt, false) < goal);
            assert!(turn_projection(travel, omega, goal, dt, true) >= goal);
        }
        for (travel, omega, goal) in [(0.02, 0.2, 0.04), (0.02, 0.4, 0.12), (-0.01, 0.4, 0.04)] {
            assert_eq!(
                turn_projection(travel, omega, goal, 0.02, true),
                travel + omega * 0.068
            );
        }
        assert!(turn_projection(0.02, 0.4, 0.06, 0.5, true) < 0.06);
    }

    #[test]
    fn early_correction_still_needs_three_frames_and_never_advances_grip() {
        let mut cfg = Config::default();
        cfg.grab.grab_confirm_ms = 105;
        cfg.chassis.center_margin = 12;
        let t = Instant::now();
        for (enabled, ready, offset, early) in [
            (false, false, 40, false),
            (true, false, 40, true),
            (true, true, 4, false),
            (true, false, 13, false),
        ] {
            let mut ctl = PickupControl {
                fast_correction: enabled,
                ..Default::default()
            };
            let v = View {
                area: cfg.grab.grab_area + 0.01,
                filtered: cfg.grab.grab_area + 0.01,
                offset,
                width: 311,
                clipped: false,
                age_ms: 60,
            };
            assert!(!ctl.stable(v, ready, t, &cfg));
            assert!(!ctl.stable(v, ready, t + Duration::from_millis(76), &cfg));
            assert_eq!(
                ctl.stable(v, ready, t + Duration::from_millis(95), &cfg),
                early
            );
            assert!(ctl.stable(v, ready, t + Duration::from_millis(106), &cfg));
        }
    }
}
