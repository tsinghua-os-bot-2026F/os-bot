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
    stable: Option<(Instant, i32, i32, u8, bool)>,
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

impl PickupControl {
    pub(super) fn recover(&mut self, now: Instant, cfg: &Config) {
        self.brake(now);
        self.staged_view = None;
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
        let entry = self
            .stable
            .get_or_insert((now, view.offset, view.width, 0, ready));
        if entry.4 != ready
            || (entry.1 - view.offset).abs() > limit
            || (entry.2 - view.width).abs() > limit
        {
            *entry = (now, view.offset, view.width, 0, ready);
        }
        entry.3 = entry.3.saturating_add(1);
        // Only shorten the wait for a clear correction, never for lowering the arm.
        let mut confirm_ms = cfg.grab.grab_confirm_ms;
        if self.fast_correction
            && !ready
            && !view.clipped
            && (view.offset.abs() >= cfg.chassis.center_margin + 6
                || view.area.max(view.filtered) <= cfg.grab.grab_area - 0.015)
        {
            confirm_ms = confirm_ms.min(75);
        }
        entry.3 >= 3 && now.saturating_duration_since(entry.0) >= Duration::from_millis(confirm_ms)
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
            if !ready {
                self.stable = None;
                let since = *self.invalid_since.get_or_insert(now);
                if now.saturating_duration_since(since) >= Duration::from_millis(240) {
                    return Pickup::Cancel;
                }
                return Pickup::Brake;
            }
            self.invalid_since = None;
            if self.stable(view, true, now, cfg)
                && now.saturating_duration_since(start)
                    >= Duration::from_millis(super::pre_lower_ready_ms(&cfg.arm))
            {
                return Pickup::Grab;
            }
            return Pickup::Brake;
        }
        if !near && latest < min * 0.68 && remaining > braking {
            self.brake = None;
            self.reset_view();
            self.range = Default::default();
            self.alignment = Default::default();
            self.near_since = None;
            return Pickup::Drive;
        }
        let within = (min..max).contains(&view.area) && (min..max).contains(&view.filtered);
        let widths = width - 12..=width + 12;
        let width_ok = widths.contains(&view.width);
        let within = within && (!calibrated || width_ok);
        let centered = if calibrated {
            (-4..=24).contains(&view.offset)
        } else {
            view.offset.abs() <= cfg.chassis.center_margin
        };
        let ready = !view.clipped && within && centered;
        let started = *self.near_since.get_or_insert(now);
        if now.saturating_duration_since(started) > Duration::from_secs(6) {
            return Pickup::Reacquire;
        }
        if !self.stable(view, ready, now, cfg) {
            return Pickup::Brake;
        }
        self.reset_view();
        if ready {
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
        motor.brake();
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
            robot.arm_pre_lowered_at = Some(now);
            eprintln!(
                "[pickup] stage area={:.3} ema={:.3} off={} age_ms={} cx={} aim={}",
                view.area,
                view.filtered,
                view.offset,
                view.age_ms,
                robot.ball_cx,
                robot.ball_cx - view.offset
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
        Pickup::Adjust { speed, turn, goal } => {
            adjust(robot, motor, cfg, speed, turn, goal);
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

fn adjust(
    robot: &mut RobotState,
    motor: &mut Motor,
    cfg: &Config,
    speed: i32,
    turn: bool,
    goal: f32,
) {
    motor.brake();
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
    let mut trim = 0;
    let mut projected = 0.;
    let correction = super::p0::Correction::new(speed, turn, goal);
    correction.record(motor, robot, "begin", 0., 0., None);
    while !super::stop_requested() && Instant::now() < deadline {
        let drive = (
            signed + trim.max(0),
            if turn {
                -signed
            } else {
                signed + (-trim).max(0)
            },
        );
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
        projected = if turn {
            travel = wrap_angle(origin.heading - pose.heading) * speed.signum() as f32;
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
        if motor.p0_trial.as_ref().is_some_and(|trial| trial.pickup()) && !turn && speed > 0 {
            let delta_mm = wrap_angle(pose.heading - origin.heading) * cfg.chassis.wheel_base_mm;
            if !delta_mm.is_finite() || delta_mm.abs() > 5.0 {
                robot.field_abort = Some("p0_creep_wheel_mismatch");
                break;
            }
            trim = super::p0::wheel_trim(delta_mm, goal - projected, odom.v_mm_s);
        }
        let reverse_limit = if turn { -0.025 } else { -3. };
        if travel < reverse_limit {
            robot.field_abort = Some("adjust_direction_mismatch");
            break;
        }
        if projected >= goal {
            break;
        }
    }
    motor.brake();
    let now = Instant::now();
    correction.record(motor, robot, "brake", travel, projected, None);
    eprintln!("[pickup] correction turn={turn} speed={speed} goal={goal:.3} measured={travel:.3} elapsed_ms={}",now.duration_since(started).as_millis());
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

    #[test]
    fn p1_auto_exposure_pickup_bounds_and_arm_shadow() {
        let cfg: Config = toml::from_str(include_str!("../../profiles/07-p1.toml")).unwrap();
        let begin = Instant::now();
        let decide = |ctl: &mut PickupControl, view: View, staged: Option<Instant>, ms| {
            let now = begin + Duration::from_millis(ms);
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
            ctl.decide(view, staged, &odom, true, now, &cfg)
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
            for ms in [300, 360] {
                assert!(matches!(decide(&mut ctl, v, None, ms), Pickup::Brake));
            }
            assert!(matches!(decide(&mut ctl, v, None, 420),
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
            for ms in [300, 360] {
                assert!(matches!(decide(&mut ctl, v, None, ms), Pickup::Brake));
            }
            let action = decide(&mut ctl, v, None, 420);
            assert!(matches!(action, Pickup::Stage));
            let stage = Some(begin + Duration::from_millis(420));
            let shadow = View {
                width: width + 5,
                area: 0.466,
                filtered: 0.461,
                ..v
            };
            for ms in [850, 910] {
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
