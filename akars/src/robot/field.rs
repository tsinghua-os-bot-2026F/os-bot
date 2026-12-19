use super::{
    config::Config, Arm, BucketPhase, Detection, Duration, GrabVerdict, Instant, Motor, RobotState,
    RobotStatus,
};
use crate::navigation::Guidance;
use crate::odometry::{wrap_angle, Odometry};

pub(crate) const HINT_CONF: f32 = 0.25;

#[cfg(feature = "imaging")]
// Allow retries in multi-ball runs. At 320×180 I422 this is at most 7.1 MiB.
const MAX_FRAMES: usize = 64;

#[cfg(feature = "imaging")]
#[derive(Default)]
pub(super) struct Evidence {
    folder: Option<std::path::PathBuf>,
    frames: Vec<(String, Vec<u8>)>,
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
        camera: &mut super::UsbCamera,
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
                let Some(started) = until.checked_sub(Duration::from_millis(arm.pre_lower_settle_ms))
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
        match camera.frame_view(buffer) {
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
        for (name, pixels) in self.frames {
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
pub(super) struct RecoveryState {
    pub shifts: u8,
    pub transport_blocks: u8,
    pub pickup_faults: u8,
    pub stop_unconfirmed: u8,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Transport {
    check: Option<Instant>,
    progress: Option<(Instant, f32, f32)>,
    unreadable: u8,
    empty: u8,
    blocked: bool,
    prad_degraded: bool,
}

impl Transport {
    pub(super) fn verified_lift(&mut self, now: Instant, cfg: &Config) {
        // The lift check read the same claw sensor. Only skip a redundant periodic
        // read. Blockage, retries and the pre-release check still take precedence.
        if cfg.grab.single_trial && cfg.grab.settled_pickup {
            self.check = Some(now);
        }
    }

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
    robot.transport.blocked |= moving_in
        && robot
            .transport
            .obstructed(area, robot.spatial.local.path_mm, now, cfg);
    let blocked = robot.transport.blocked;
    if !moving_in && robot.transport.empty == 0 && robot.transport.unreadable == 0 {
        robot.transport.progress = None;
    }
    if robot.transport.prad_degraded && !blocked && !moving_in {
        return true;
    }
    if robot.transport.prad_degraded && !blocked && moving_in {
        robot.transport.progress = None;
        return true;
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
    let started = Instant::now();
    let verdict = arm.verify_once_fast(Duration::from_millis(timeout), &cfg.arm);
    robot.transport.check = Some(Instant::now());
    eprintln!("[carry] area={area:.3} blocked={blocked} release_check={release_check} verdict={verdict:?} read_us={}", started.elapsed().as_micros());
    match verdict {
        GrabVerdict::Held { .. } => {
            robot.transport.unreadable = 0;
            robot.transport.empty = 0;
            if blocked {
                motor.brake();
                if cfg.planner.resilient_multi_ball && robot.recovery.transport_blocks < 4 {
                    robot.recovery.transport_blocks = robot.recovery.transport_blocks.saturating_add(1);
                    let pose = robot.spatial.local.odom.pose();
                    let cooled = robot.spatial.world.force_bucket_cooldown(pose, Instant::now(), cfg);
                    let has_other_bucket = robot.spatial.world.objects().any(|item| {
                        item.kind == crate::geometry::Kind::Bucket
                            && item.eligible(now, cfg)
                            && (cfg.planner.bucket_capacity == 0
                                || item.deposits < cfg.planner.bucket_capacity)
                    });
                    // Back off cleanly away from the rim/obstruction before re-routing or dropping.
                    let back = -cfg.chassis.backward_speed.clamp(24, 48);
                    drive_recover_backoff(robot, motor, cfg, back, 220);
                    robot.transport.progress = None;
                    robot.transport.blocked = false;
                    if has_other_bucket {
                        robot.bucket.abort();
                        robot.spatial.end_selection();
                        robot.action = "blocked_reroute";
                        eprintln!(
                            "[recovery] transport_blocked count={} cooled_bucket={cooled:?} -> reroute",
                            robot.recovery.transport_blocks
                        );
                        return false;
                    }
                    super::abort_transport(robot, motor, arm, cfg);
                    robot.action = "blocked_drop";
                    eprintln!(
                        "[recovery] transport_blocked count={} no_alt_bucket -> drop & resume balls",
                        robot.recovery.transport_blocks
                    );
                    return false;
                }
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
                if cfg.planner.resilient_multi_ball {
                    robot.transport.prad_degraded = true;
                    robot.transport.unreadable = 0;
                    robot.action = "prad_degraded";
                    eprintln!("[recovery] prad_unverified -> degrading to open-loop transport");
                    return true;
                }
                robot.field_abort = Some("transport_unverified");
                robot.action = "unverified";
            }
            false
        }
    }
}

fn drive_recover_backoff(
    robot: &mut RobotState,
    motor: &mut Motor,
    cfg: &Config,
    signed_speed: i32,
    duration_ms: u64,
) {
    let deadline = Instant::now() + Duration::from_millis(duration_ms);
    while !super::stop_requested() && Instant::now() < deadline {
        motor.drive(signed_speed, signed_speed);
        std::thread::sleep(
            deadline
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(16)),
        );
        if Instant::now() < deadline && !super::stop_requested() {
            super::poll_position(robot, motor, cfg, true);
        }
    }
    motor.brake();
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
    coast_started: Option<Instant>,
    rolling: bool,
    arm_checked: bool,
    arm_ready: bool,
    restarted: bool,
    edge_side: i32,
    edge_corrected: bool,
    brake: Option<Instant>,
    stable: Option<(Instant, i32, i32, u8, bool)>,
    invalid_since: Option<Instant>,
    alignment: Progress,
    range: Progress,
    staged_view: Option<View>,
    // Early staging must still pass the original, tighter entry gate at rest.
    pending_entry: bool,
    arc_attempted: bool,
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
    let far = cfg.chassis.chase_speed_far.max(near);
    let remaining = (camera_distance(area) - camera_distance(cfg.grab.grab_area)).max(0.);
    if cfg.chassis.approach_curve == crate::config::ApproachCurve::SqrtRemaining {
        let span = (camera_distance(cfg.chassis.chase_far_area.max(0.01))
            - camera_distance(cfg.grab.grab_area))
        .max(1.);
        let frac = (remaining / span).clamp(0., 1.).sqrt();
        return (near as f32 + (far - near) as f32 * frac)
            .round()
            .clamp(near as f32, far as f32) as i32;
    }
    let extra = if remaining < 36. {
        (remaining - 16.).max(0.) * 0.24
    } else if remaining < 70. {
        4.8 + (remaining - 36.) * 0.30
    } else {
        15. + (remaining - 70.) * 0.145
    };
    (near + extra.round() as i32).min(far)
}

fn stopped(odom: &Odometry, since: Instant, now: Instant, cfg: &Config) -> bool {
    let limit = cfg.chassis.stop_v_mm_s;
    odom.velocity_updated_after(since)
        && odom.is_physically_stopped(limit, now)
        && odom.wheels_stopped(limit)
}

fn can_pre_lower(view: View, odom: &Odometry, cfg: &Config) -> bool {
    let min = cfg.grab.grab_area;
    let max = cfg.grab.grab_area_max;
    let margin = if cfg.grab.single_trial {
        cfg.chassis.center_margin.saturating_sub(3).max(1)
    } else {
        cfg.chassis.center_margin
    };
    if !cfg.grab.pre_lower_early
        || view.clipped
        || view.age_ms > 125
        || view.offset.abs() > margin
        || !(-2.0..=85.0).contains(&odom.v_mm_s)
        || odom.omega_rad_s.abs() > 0.12
        || !(min * 0.85..max).contains(&view.area)
        || !(min * 0.85..max).contains(&view.filtered)
    {
        return false;
    }
    // Project from the image timestamp, including the coast after braking.
    let travel = odom.braking_distance_mm(cfg.chassis.brake_decel_mm_s2, view.age_ms);
    let drift = odom.omega_rad_s * (view.age_ms as f32 * 0.001 + 0.068) * cfg.camera.fx;
    let distance = camera_distance(view.area) - travel;
    distance <= camera_distance(min)
        && distance > camera_distance(max)
        && view.width as f32 * travel / distance <= 25.0
        && (view.offset as f32 + drift).abs() <= margin as f32
}

impl PickupControl {
    pub(super) fn approach_cap(&self, area: f32, cfg: &Config) -> i32 {
        let limit = approach_limit(area, cfg);
        if cfg.grab.single_v4 && self.rolling {
            // Resume once below cruise speed, never accelerate to the far speed.
            let ramp = ((area - 0.065) / 0.085).clamp(0., 1.);
            return limit.min((39. - 8. * ramp).round() as i32).max(cfg.chassis.chase_speed_near);
        }
        if cfg.grab.single_trial && self.restarted && area >= 0.09 {
            // Reduce the second acceleration without lowering the stiction floor.
            ((limit * 88 + 50) / 100).max(cfg.chassis.chase_speed_near)
        } else {
            limit
        }
    }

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
        self.edge_side = 0;
        self.invalid_since = None;
    }

    pub(super) fn interrupt_approach(&mut self) {
        self.coast_started = None;
        self.arm_ready = false;
        self.reset_view();
    }

    fn brake(&mut self, now: Instant) {
        self.coast_started = None;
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
        // A 1–2 px wobble across the centering boundary can change the
        // requested motion from forward to pivot. Wait the full window then.
        let centered = |offset: i32| offset.abs() <= cfg.chassis.center_margin;
        let quick =
            !ready && cfg.grab.adjust_confirm_ms > 0 && centered(entry.1) == centered(view.offset);
        let (needed_frames, wait_ms) = if quick {
            (2, cfg.grab.adjust_confirm_ms.max(50))
        } else {
            (3, cfg.grab.grab_confirm_ms)
        };
        entry.3 >= needed_frames
            && now.saturating_duration_since(entry.0) >= Duration::from_millis(wait_ms)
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
        let remaining = camera_distance(latest) - camera_distance(min + 0.024);
        let restarting = cfg.grab.single_trial && self.restarted && latest >= 0.09;
        let lookahead = if restarting && odom.v_mm_s > 150. {
            cfg.chassis.brake_lookahead_ms
        } else {
            cfg.chassis.brake_lookahead_ms / 2
        };
        let delay = view.age_ms + lookahead;
        let braking = odom.braking_distance_mm(cfg.chassis.brake_decel_mm_s2, delay);
        let near =
            latest >= min * 0.91 || view.clipped || (latest >= 0.20 && view.offset.abs() > 50);
        let settled = self.brake.is_some_and(|since| {
            stopped(odom, since, now, cfg)
                && now.saturating_duration_since(since) >= Duration::from_millis(view.age_ms + 35)
        });
        if !feedback || !odom.has_fresh_velocity(now, Duration::from_millis(125)) {
            self.interrupt_approach();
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
            if cfg.grab.single_v4 && !self.restarted && !near && staged.is_none()
                && self.near_since.is_none() && odom.v_mm_s >= 400. && latest < 0.075
                && view.age_ms <= 120 && view.offset.abs() <= 60
            {
                self.coast_started = Some(now);
            }
            if staged.is_none() && self.cancellations == 0 && can_pre_lower(view, odom, cfg) {
                self.staged_view = Some(view);
                self.pending_entry = true;
                return Pickup::Stage;
            }
            return Pickup::Brake;
        }
        if let Some(start) = self.coast_started {
            let elapsed = now.saturating_duration_since(start);
            if settled || elapsed > Duration::from_millis(520) || staged.is_some() || near
                || view.age_ms > 120 || view.offset.abs() > 48 || latest >= 0.12
                || odom.v_mm_s < 55. || odom.omega_rad_s.abs() > 0.45
            {
                self.coast_started = None;
            } else if elapsed >= Duration::from_millis(240)
                && odom.velocity_updated_after(start) && odom.v_mm_s <= 155.
                && latest >= 0.065 && remaining > braking + 45.
            {
                self.coast_started = None;
                self.restarted = true;
                self.rolling = true;
                self.brake = None;
                self.reset_view();
                eprintln!("[v4] rolling approach v={:.1} remaining={remaining:.1} stop={braking:.1}", odom.v_mm_s);
                return Pickup::Drive;
            }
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
        let centered = view.offset.abs() <= cfg.chassis.center_margin;
        let ready = !view.clipped && within && centered;
        if let Some(start) = staged {
            let lower = min * (1. - cfg.grab.grab_hysteresis_frac);
            let upper = max + 0.025;
            let verified = !view.clipped
                && (!self.pending_entry || ready)
                && (lower..upper).contains(&view.area)
                && (lower..upper).contains(&view.filtered)
                && view.offset.abs() <= cfg.chassis.center_margin + 4
                && self.staged_view.is_some_and(|entry| {
                    (entry.offset - view.offset).abs() <= 16
                        && (entry.width - view.width).abs() <= 25
                });
            if !verified {
                self.arm_ready = false;
                self.stable = None;
                let since = *self.invalid_since.get_or_insert(now);
                if now.saturating_duration_since(since) >= Duration::from_millis(240) {
                    return Pickup::Cancel;
                }
                return Pickup::Brake;
            }
            self.invalid_since = None;
            if self.stable(view, true, now, cfg) {
                if self.pending_entry {
                    self.pending_entry = false;
                    self.staged_view = Some(view);
                }
                let wait = if ready && view.age_ms <= 125 {
                    self.lower_wait(cfg)
                } else {
                    super::pre_lower_ready_ms(&cfg.arm)
                };
                if now.saturating_duration_since(start) >= Duration::from_millis(wait)
                {
                    return Pickup::Grab;
                }
            }
            return Pickup::Brake;
        }
        if !near && latest < min * 0.68 && remaining > braking {
            self.rolling = false;
            self.restarted = true;
            self.edge_corrected = false;
            self.brake = None;
            self.reset_view();
            self.range = Default::default();
            self.alignment = Default::default();
            self.arc_attempted = false;
            self.near_since = None;
            return Pickup::Drive;
        }
        let started = *self.near_since.get_or_insert(now);
        if now.saturating_duration_since(started) > Duration::from_secs(6) {
            return Pickup::Reacquire;
        }
        // After a correction the capture must already be fresh and both wheels stopped.
        // Overlap the entry dwell with pre-lowering only on a clean first attempt.
        if ready && self.cancellations == 0 && can_pre_lower(view, odom, cfg) {
            self.staged_view = Some(view);
            self.pending_entry = true;
            self.reset_view();
            return Pickup::Stage;
        }
        // A marginal entry (10..15 px at the single-ball settings) must show
        // three consistent stationary frames before one small pivot. Never
        // relax the final entry gate or pivot while the arm is down.
        let margin = cfg.chassis.center_margin;
        let edge = cfg.grab.single_trial && !self.edge_corrected && within
            && !view.clipped && view.age_ms <= 125
            && view.offset.abs() > (margin - 3).max(1) && view.offset.abs() <= margin + 3;
        let side = if edge { view.offset.signum() } else { 0 };
        if self.edge_side != side {
            self.stable = None;
            self.edge_side = side;
        }
        if !self.stable(view, ready || edge, now, cfg) {
            return Pickup::Brake;
        }
        self.reset_view();
        if ready && !edge {
            self.staged_view = Some(view);
            return Pickup::Stage;
        }
        let too_close = view.clipped || view.area >= max;
        let target = camera_distance(view.area) - camera_distance(min + (max - min) * 0.34);
        if edge || (!centered && (!too_close || view.offset.abs() > 120)) {
            if edge {
                self.edge_corrected = true;
            }
            if !self.alignment.record(view.offset.abs() as f32, 3.) {
                return Pickup::Reacquire;
            }
            let bearing = (view.offset.abs() as f32 / cfg.camera.fx).atan();
            // One bounded arc per approach. Use the closer of the two observations
            // so a lagging area filter cannot extend the drive towards the ball.
            let distance_mm = camera_distance(latest) - camera_distance(min + (max - min) * 0.34);
            // At 5–9 mm only request a partial turn. Keep the inner wheel moving,
            // and accept the result only after braking and re-observing the ball.
            let short = cfg.grab.single_v3 && (5.0..9.0).contains(&distance_mm)
                && (13..=20).contains(&view.offset.abs())
                && view.age_ms <= 110 && (view.area - view.filtered).abs() <= 0.015
                && self.cancellations == 0 && self.range.stalled == 0;
            let yaw_goal = if short {
                (bearing * 0.72).min(0.72 * distance_mm / cfg.chassis.wheel_base_mm)
            } else {
                bearing * 0.82
            };
            // Calibrated cold starts at PWM 24/28 give a wheel speed ratio
            // (outer - inner) / (outer + inner) of about 0.40.
            let half_difference = yaw_goal * cfg.chassis.wheel_base_mm * 0.5;
            if cfg.grab.arc_adjust
                && !self.arc_attempted
                && !too_close
                && latest < min
                && view.age_ms <= 125
                && view.offset.abs() <= 52
                && (short || (9.0..=25.0).contains(&distance_mm))
                && (0.0..=0.42 * distance_mm.min(22.0)).contains(&half_difference)
                && cfg.chassis.chase_speed_near == 20
                && cfg.motor.min_speed == 18
                && cfg.motor.speed_scale == 80
            {
                self.arc_attempted = true;
                return Pickup::Arc {
                    distance_mm: distance_mm.min(22.0),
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
                goal: (-target).clamp(6., 20.),
            }
        } else {
            Pickup::Adjust {
                speed,
                turn: false,
                goal: target.clamp(3., 22.),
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

impl PickupControl {
    fn lower_wait(&self, cfg: &Config) -> u64 {
        let normal = super::pre_lower_ready_ms(&cfg.arm);
        if cfg.grab.single_v4 && self.arm_ready && normal == 550 && cfg.arm.lower_time_ms == 400 {
            500
        } else {
            normal
        }
    }
}

fn pre_lower_reached(samples: [Option<i32>; 2], cfg: &Config) -> bool {
    let targets = Arm::pre_lower_angles(&cfg.arm);
    samples.iter().enumerate().all(|(i, sample)| sample.is_some_and(|p|
        (cfg.arm.pulse_min..=cfg.arm.pulse_max).contains(&p)
        && (crate::arm::pulse_to_angle(p, &cfg.arm) - targets[i]).abs() <= 3.0))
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
        && robot.spatial.quality != crate::odometry::Quality::Lost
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
            robot.pickup.arm_checked = false;
            robot.pickup.arm_ready = false;
            robot.arm_pre_lowered_at = Some(if cfg.grab.single_v4 { Instant::now() } else { now });
            eprintln!(
                "[pickup] stage area={:.3} ema={:.3} off={} age_ms={} cx={} aim={}",
                view.area, view.filtered, view.offset, view.age_ms, robot.ball_cx, robot.ball_cx - view.offset
            );
            "stage"
        }
        Pickup::Grab => {
            eprintln!(
                "[grab] confirmed area={:.3} ema={:.3} cx={} off={} w={}",
                view.area, view.filtered, robot.ball_cx, view.offset, view.width
            );
            robot.status = RobotStatus::GrabTennis;
            let wait_ms = robot.pickup.lower_wait(cfg);
            robot.pickup = Default::default();
            super::start_grab(robot, view.filtered);
            // Start the final stroke before scheduling the photo write. The Turn
            // state credits only elapsed time and enforces both dwell deadlines.
            let dispatch = Instant::now();
            if cfg.grab.single_v3 && cfg.grab.grab_turn_count == 0
                && matches!(robot.grab_phase, super::GrabPhase::Turn)
                && robot.arm_lower_finish_at.is_none()
                && robot.arm_pre_lowered_at.is_some_and(|start| {
                    dispatch.saturating_duration_since(start)
                        >= Duration::from_millis(wait_ms)
                })
                && !view.clipped && view.offset.abs() <= cfg.chassis.center_margin
                && (cfg.grab.grab_area..cfg.grab.grab_area_max).contains(&view.area)
                && view.age_ms <= 125 && feedback && !motor.is_commanding_motion()
                && robot.spatial.local.odom.is_physically_stopped(cfg.chassis.stop_v_mm_s, dispatch)
                && robot.spatial.local.odom.wheels_stopped(cfg.chassis.stop_v_mm_s)
                && !super::stop_requested()
            {
                arm.lower_finish();
                robot.arm_lower_finish_at = Some(Instant::now());
                if let Some(start) = robot.arm_pre_lowered_at {
                    eprintln!("[grab] final stroke pre_elapsed_ms={} gate_ms={wait_ms}", start.elapsed().as_millis());
                }
                eprintln!("[grab] final stroke on confirmed stationary frame");
            }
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
            if cfg.planner.resilient_multi_ball
                && !motor.encoder_disconnected()
                && robot.recovery.pickup_faults < 8
            {
                robot.recovery.pickup_faults = robot.recovery.pickup_faults.saturating_add(1);
                reacquire(robot, now, cfg);
                let back = -cfg.chassis.backward_speed.clamp(24, 42);
                drive_recover_backoff(robot, motor, cfg, back, 160);
                eprintln!(
                    "[recovery] pickup_feedback_or_stop_timeout count={} -> cooldown & continue",
                    robot.recovery.pickup_faults
                );
                return Pickup::Reacquire;
            }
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
            adjust(robot, motor, cfg, speed, turn, goal, 0.0);
            if turn {
                "align"
            } else if speed > 0 {
                "creep"
            } else {
                "retreat"
            }
        }
    };
    // Poll once on a stopped frame before the candidate early-grab frame.
    // Never use the frame that paid the UART latency to authorize a grab.
    if cfg.grab.single_v4 && action == Pickup::Brake && !robot.pickup.arm_checked
        && feedback && !motor.is_commanding_motion() && !super::stop_requested()
        && robot.spatial.local.odom.is_physically_stopped(cfg.chassis.stop_v_mm_s, now)
        && robot.spatial.local.odom.wheels_stopped(cfg.chassis.stop_v_mm_s)
    {
        if let Some(start) = robot.arm_pre_lowered_at.filter(|s|
            (420..500).contains(&now.saturating_duration_since(*s).as_millis()))
        {
            robot.pickup.arm_checked = true;
            let timeout = Duration::from_millis(12);
            let samples = [arm.read_pulse_timeout(0, timeout), arm.read_pulse_timeout(1, timeout)];
            robot.pickup.arm_ready = pre_lower_reached(samples, cfg) && start.elapsed().as_millis() < 500;
            eprintln!("[v4] pre_lower elapsed_ms={} pulses={samples:?} ready={}",
                start.elapsed().as_millis(), robot.pickup.arm_ready);
        }
    }
    action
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
    motor.brake();
    let origin = robot.spatial.local.odom.pose();
    let epoch = robot.spatial.local.resets;
    let started = Instant::now();
    let max_ms = if yaw_right != 0.0 && goal < 9.0 {
        (92. + 10. * goal).min(150.) as u64
    } else if turn {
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
    let mut trim = if yaw_right != 0.0 {
        arc_trim(goal, yaw_right, cfg)
    } else {
        0
    };
    while !super::stop_requested() && Instant::now() < deadline {
        motor.drive(signed + trim, if turn { -signed } else { signed - trim });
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
            robot.pickup.feedback_lost = Some(Instant::now());
            eprintln!("[pickup] interrupted adjustment, braking for fresh encoder samples");
            break;
        }
        let odom = &robot.spatial.local.odom;
        let pose = odom.pose();
        let yaw = wrap_angle(origin.heading - pose.heading);
        let projected = if turn {
            travel = yaw * speed.signum() as f32;
            travel + odom.omega_rad_s.abs() * 0.068
        } else {
            travel = origin.backed_mm(pose.position) * -speed.signum() as f32;
            travel
                + odom.v_mm_s.abs() * 0.015
                + odom.v_mm_s.powi(2) / (2. * cfg.chassis.brake_decel_mm_s2)
        };
        let reverse_limit = if turn { -0.025 } else { -3. };
        if travel < reverse_limit || (yaw_right != 0.0 && yaw * yaw_right.signum() < -0.025) {
            if cfg.planner.resilient_multi_ball
                && !motor.encoder_disconnected()
                && robot.recovery.pickup_faults < 8
            {
                robot.recovery.pickup_faults = robot.recovery.pickup_faults.saturating_add(1);
                eprintln!(
                    "[recovery] adjust_direction_mismatch turn={turn} travel={travel:.2} count={} -> break & retry",
                    robot.recovery.pickup_faults
                );
            } else {
                robot.field_abort = Some("adjust_direction_mismatch");
            }
            break;
        }
        if projected >= goal {
            break;
        }
        if yaw_right != 0.0 {
            let Some(next) = arc_next_trim(trim, yaw_right, yaw, odom.omega_rad_s) else {
                break;
            };
            trim = next;
        }
    }
    motor.brake();
    let now = Instant::now();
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
    robot.pickup.arc_attempted = false;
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
        robot.scan.step(now, odom, direction, robot.candidates.weak, cfg)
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
            if cfg.planner.resilient_multi_ball
                && cfg.chassis.allow_assist_explore
                && robot.recovery.shifts < 6
            {
                let pose = robot.spatial.local.odom.pose();
                let candidates = [
                    0.0_f32, 0.785, -0.785, 1.571, -1.571, 2.356, -2.356, std::f32::consts::PI,
                ];
                if let Some(delta) = candidates.into_iter().find(|&rel| {
                    crate::planner::shift_clear_objects(pose, rel, &robot.spatial.world, cfg)
                }) {
                    robot.recovery.shifts = robot.recovery.shifts.saturating_add(1);
                    execute_clear_shift(robot, motor, cfg, delta);
                    robot.scan = Scan::default();
                    robot.action = "scan_shift";
                    eprintln!(
                        "[recovery] search_exhausted shift=#{} delta_deg={:.0} -> re-scan",
                        robot.recovery.shifts,
                        delta.to_degrees()
                    );
                    return;
                }
            }
            robot.field_abort = Some("search_exhausted");
            "scan_stop"
        }
    };
}

fn execute_clear_shift(robot: &mut RobotState, motor: &mut Motor, cfg: &Config, delta_rad: f32) {
    let turn_spd = cfg.navigation.scan_speed.clamp(32, 58);
    if delta_rad.abs() > 0.08 {
        let origin = robot.spatial.local.odom.pose();
        let epoch = robot.spatial.local.resets;
        let sign = if delta_rad > 0. { -1. } else { 1. };
        let signed = if cfg.chassis.turn_reverse {
            -(sign as i32) * turn_spd
        } else {
            (sign as i32) * turn_spd
        };
        let deadline = Instant::now() + Duration::from_millis(950);
        while !super::stop_requested() && Instant::now() < deadline {
            motor.drive(signed, -signed);
            std::thread::sleep(Duration::from_millis(16));
            if Instant::now() >= deadline || super::stop_requested() {
                break;
            }
            super::poll_position(robot, motor, cfg, true);
            if epoch != robot.spatial.local.resets {
                break;
            }
            let pose = robot.spatial.local.odom.pose();
            let turned = wrap_angle(origin.heading - pose.heading) * sign;
            if turned + robot.spatial.local.odom.omega_rad_s.abs() * 0.08 >= delta_rad.abs() {
                break;
            }
        }
        motor.brake();
        std::thread::sleep(Duration::from_millis(
            cfg.navigation.turn_brake_ms.clamp(80, 160)
                + cfg.localization.frame_delay_ms.min(80),
        ));
    }
    let drive_ms = cfg.chassis.explore_drive_ms.clamp(180, 420);
    let shift_spd = cfg.chassis.chase_speed_mid.clamp(32, 54);
    let deadline = Instant::now() + Duration::from_millis(drive_ms);
    while !super::stop_requested() && Instant::now() < deadline {
        let pose = robot.spatial.local.odom.pose();
        if !crate::planner::shift_clear_objects(pose, 0., &robot.spatial.world, cfg) {
            break;
        }
        motor.drive(shift_spd, shift_spd);
        std::thread::sleep(
            deadline
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(16)),
        );
        if Instant::now() < deadline && !super::stop_requested() {
            super::poll_position(robot, motor, cfg, true);
        }
    }
    motor.brake();
    std::thread::sleep(Duration::from_millis(120));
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
            if wait < Duration::from_millis(settle_ms)
                || !stopped(odom, pause, now, cfg)
            {
                return ScanStep::Watch;
            }
            self.pause = None;
        }
        if !odom.has_fresh_velocity(now, Duration::from_millis(125)) {
            return ScanStep::Watch;
        }
        ScanStep::Spin(if cfg.chassis.turn_reverse { -speed } else { speed })
    }

    pub(super) fn active(&self) -> bool {
        self.started.is_some()
    }

    #[cfg(feature = "imaging")]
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
        let fast_step_rad = if cfg.grab.fast_scan_step_deg > 0.0 {
            cfg.grab.fast_scan_step_deg.to_radians().clamp(0.35, 1.05)
        } else {
            0.52
        };
        let dwell_ms = if cfg.grab.fast_scan_step_deg > 0.0 {
            200 + cfg.localization.frame_delay_ms
        } else {
            300 + cfg.localization.frame_delay_ms
        };
        let max_seg_ms = if cfg.grab.fast_scan_step_deg > 0.0 {
            900
        } else {
            650
        };
        if let Some(pause) = self.pause {
            let wait = now.saturating_duration_since(pause);
            if wait >= Duration::from_millis(1200) {
                return ScanStep::End;
            }
            if wait < Duration::from_millis(dwell_ms)
                || !fresh
                || !stopped(odom, pause, now, cfg)
            {
                return ScanStep::Watch;
            }
            if self.reverse && self.total >= 1.4 {
                return ScanStep::End;
            }
            if !self.reverse && self.total >= 5.95 {
                self.reverse = true;
                self.direction = -self.direction;
                self.total = 0.;
                eprintln!("[search] sweep complete, checking the seam in reverse");
            }
            self.pause = None;
            self.segment = Some(now);
            self.angle = 0.;
        }
        let elapsed = now.saturating_duration_since(self.segment.unwrap());
        let hint = weak && !self.weak_pause;
        // When fast_scan_step_deg is enabled, trigger stop early by the predicted
        // spin-coast angle so real chassis inertia (2026-12-16 turn.csv: ~28-38 deg
        // coast at PWM 48-52) settles on the target sector instead of overshooting.
        let coast_lead = if cfg.grab.fast_scan_step_deg > 0.0 && fresh {
            let omega = odom.omega_rad_s.abs();
            if omega > 0.5 {
                (0.5 * omega * omega / 13.0).clamp(0.0, (fast_step_rad - 0.25).max(0.0))
            } else {
                0.0
            }
        } else {
            0.0
        };
        let step_reached = if cfg.grab.fast_scan_step_deg > 0.0 && fresh {
            self.angle >= 0.25 && self.angle + coast_lead >= fast_step_rad
        } else {
            self.angle >= fast_step_rad
        };
        if !fresh || hint || step_reached || elapsed >= Duration::from_millis(max_seg_ms) {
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
mod tests {
    use super::*;

    fn pickup_profiles() -> [Config; 3] {
        [
            include_str!("../../profiles/06-p0.toml"),
            include_str!("../../profiles/07-p1.toml"),
            include_str!("../../profiles/08-finals-10ball.toml"),
        ]
        .map(|source| toml::from_str(source).unwrap())
    }

    fn ball(offset: i32, area: f32) -> View {
        View {
            offset,
            area,
            filtered: area,
            width: (area * 640. * 360.).sqrt().round() as i32,
            age_ms: 95,
            clipped: false,
        }
    }

    fn at_rest(
        control: &mut PickupControl,
        view: View,
        stage: Option<Instant>,
        now: Instant,
        cfg: &Config,
    ) -> Pickup {
        let mut odom = Odometry::default();
        odom.set_test_state(0., 0., 0., now);
        control.decide(view, stage, &odom, true, now, cfg)
    }

    #[test]
    fn v4_replay_v3_first_brake_resumes_only_with_margin() {
        let t = Instant::now();
        let mut cfg = pickup_profiles()[2].clone();
        cfg.grab.single_trial = true;
        for (enabled, age, feedback, clipped, resume) in [
            (true, 104, true, false, true), (false, 104, true, false, false),
            (true, 130, true, false, false), (true, 104, false, false, false),
            (true, 104, true, true, false),
        ] {
            cfg.grab.single_v4 = enabled;
            let mut control = PickupControl::default();
            let mut odom = Odometry::default();
            odom.set_test_state(0., 550., 0.045, t);
            let mut first = ball(-32, 0.03742);
            first.area = 99.4 * 95.3 / (640. * 360.);
            first.age_ms = 103;
            assert_eq!(control.decide(first, None, &odom, true, t, &cfg), Pickup::Brake);
            let at = t + Duration::from_millis(362);
            odom.set_test_state(0., 123.2, 0.025, at);
            let mut v = ball(-30, 0.08341);
            v.area = 143.8 * 144.2 / (640. * 360.);
            v.age_ms = age;
            v.clipped = clipped;
            assert_eq!(control.decide(v, None, &odom, feedback, at, &cfg),
                if resume { Pickup::Drive } else { Pickup::Brake });
            if resume {
                assert!(control.approach_cap(0.09, &cfg) <= 39);
                let end = at + Duration::from_millis(180);
                odom.set_test_state(0., 300., 0., end);
                assert_eq!(control.decide(ball(0, 0.18), None, &odom, true, end, &cfg), Pickup::Brake);
                assert!(control.coast_started.is_none());
            }
        }
    }

    #[test]
    fn v4_arm_requires_both_joints_and_a_stable_view() {
        let mut cfg = pickup_profiles()[2].clone();
        cfg.grab.single_v4 = true;
        let targets = Arm::pre_lower_angles(&cfg.arm);
        let pulse = |a: f32| Some((500. + a * 2000. / 270.).round() as i32);
        let ok = [pulse(targets[0]), pulse(targets[1])];
        for (sample, ready) in [(ok,true), ([None,ok[1]],false),
            ([ok[0],None],false), ([ok[0],pulse(targets[1]-6.)],false)] {
            let mut control = PickupControl::default();
            control.arm_ready = pre_lower_reached(sample, &cfg);
            assert_eq!(control.arm_ready, ready);
            let t = Instant::now();
            control.brake(t);
            let v = ball(2, 0.41);
            control.staged_view = Some(v);
            for elapsed in [250, 350, 499, 500, 550] {
                let action = at_rest(&mut control, v, Some(t), t + Duration::from_millis(elapsed), &cfg);
                assert_eq!(action == Pickup::Grab, elapsed >= if ready { 500 } else { 550 });
            }
        }
    }

    #[test]
    fn v3_short_arc_replays_frames_72_73() {
        let t = Instant::now();
        let mut cfg = pickup_profiles()[2].clone();
        cfg.grab.single_trial = true;
        for (enabled, age, offset, expect_arc) in [
            (true, 104, -14, true), (true, 104, 14, true),
            (true, 120, -14, false), (true, 104, -28, false), (false, 104, -14, false),
        ] {
            cfg.grab.single_v3 = enabled;
            let mut control = PickupControl::default();
            control.brake(t);
            let mut v = ball(offset, 0.35960);
            v.width = 292;
            v.area = 292.3 * 291.0 / (640. * 360.);
            v.age_ms = age;
            v.offset = offset + 2 * offset.signum();
            assert_eq!(at_rest(&mut control, v, None, t + Duration::from_millis(420), &cfg), Pickup::Brake);
            v.offset = offset;
            v.width = 293;
            v.filtered = 0.36638;
            v.area = 293.2 * 292.3 / (640. * 360.);
            let action = at_rest(&mut control, v, None, t + Duration::from_millis(480), &cfg);
            if expect_arc {
                let Pickup::Arc { distance_mm, yaw_right } = action else { panic!("{action:?}") };
                assert!((5.0..9.0).contains(&distance_mm));
                assert!(yaw_right * offset as f32 > 0. && yaw_right.abs() < 0.025);
                assert!(control.arc_attempted);
            } else {
                assert!(matches!(action, Pickup::Adjust {turn:true, ..}));
            }
        }
    }

    #[test]
    fn v3_confirm_starts_one_final_stroke_and_keeps_settle() {
        let mut cfg = pickup_profiles()[2].clone();
        cfg.grab.single_trial = true;
        cfg.grab.single_v3 = true;
        crate::config::with_test_config(cfg, || {
            let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
            let mut robot = RobotState::default();
            robot.spatial.quality = crate::odometry::Quality::Good;
            let now = Instant::now();
            let stage = now - Duration::from_millis(605);
            let v = ball(1, 0.415);
            robot.pickup.brake(stage - Duration::from_millis(200));
            robot.arm_pre_lowered_at = Some(stage);
            robot.pickup.staged_view = Some(v);
            for age in [180, 100, 0] {
                let at = now - Duration::from_millis(age);
                robot.spatial.local.odom.set_test_state(0., 0., 0., at);
                pickup(&mut robot, &mut motor, &mut arm, v, at, &cfg);
            }
            assert_eq!(robot.action, "confirm");
            let sent = robot.arm_lower_finish_at.unwrap();
            super::super::advance_grab_with_cfg(&mut robot, &mut motor, &mut arm, true, &cfg,
                sent + Duration::from_millis(200));
            assert!(matches!(robot.grab_phase, super::super::GrabPhase::Lowering {until}
                if until == sent + Duration::from_millis(cfg.arm.pre_lower_settle_ms)));
        });
    }

    #[test]
    fn trial_replays_boundary_before_lowering() {
        let mut cfg = pickup_profiles()[2].clone();
        cfg.grab.single_trial = true;
        let t = Instant::now();
        for sign in [-1, 1] {
            let mut control = PickupControl::default();
            control.brake(t);
            // Frames 146..148, then the measured post-pivot position.
            for (ms, offset, width, area) in [(200, 12, 326, 0.44263),
                (258, 11, 324, 0.43791), (318, 10, 322, 0.44451)] {
                let mut view = ball(sign * offset, area);
                view.width = width;
                let action = at_rest(&mut control, view, None, t + Duration::from_millis(ms), &cfg);
                if ms == 318 {
                    assert!(matches!(action, Pickup::Adjust { turn: true, speed, .. } if speed == sign * 20));
                } else {
                    assert_eq!(action, Pickup::Brake);
                }
            }
            control.brake(t + Duration::from_millis(400));
            let stage = t + Duration::from_millis(680);
            assert_eq!(at_rest(&mut control, ball(5, 0.424), None, stage, &cfg), Pickup::Stage);
            for ms in [60, 120, 180, 549, 600] {
                let action = at_rest(&mut control, ball(4, 0.42), Some(stage),
                    stage + Duration::from_millis(ms), &cfg);
                assert_eq!(action, if ms < 550 { Pickup::Brake } else { Pickup::Grab });
            }
        }
    }

    #[test]
    fn trial_restarts_slowly_and_brakes_earlier() {
        let t = Instant::now();
        for trial in [false, true] {
            let mut cfg = pickup_profiles()[2].clone();
            cfg.grab.single_trial = trial;
            let mut control = PickupControl::default();
            control.brake(t);
            assert_eq!(at_rest(&mut control, ball(49, 0.1175), None,
                t + Duration::from_millis(480), &cfg), Pickup::Drive);
            assert_eq!(control.approach_cap(0.03, &cfg), approach_limit(0.03, &cfg));
            assert_eq!(control.approach_cap(0.12, &cfg) < approach_limit(0.12, &cfg), trial);
            let now = t + Duration::from_millis(720);
            let mut odom = Odometry::default();
            odom.set_test_state(0., 262.4, 0., now);
            let mut view = ball(53, 0.13558);
            view.area = 182.7 * 181.2 / (640. * 360.);
            view.age_ms = 104;
            assert_eq!(control.decide(view, None, &odom, true, now, &cfg),
                if trial { Pickup::Brake } else { Pickup::Drive });
        }
    }

    #[test]
    fn trial_lift_read_does_not_skip_transport_retries() {
        let mut cfg = pickup_profiles()[2].clone();
        cfg.grab.single_trial = true;
        let mut robot = RobotState::default();
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        let now = Instant::now();
        robot.transport.verified_lift(now, &cfg);
        Arm::mock_pulses([None, None]);
        assert!(carry(&mut robot, &mut motor, &mut arm, now, &cfg));
        assert!(!carry(&mut robot, &mut motor, &mut arm, now + Duration::from_millis(301), &cfg));
        assert!(!carry(&mut robot, &mut motor, &mut arm, now + Duration::from_millis(302), &cfg));
        assert_eq!(robot.transport.unreadable, 2);
    }

    #[test]
    fn pickup_steers_earlier_without_oscillating_at_center() {
        for cfg in pickup_profiles() {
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
    fn pickup_short_window_only_applies_to_corrections() {
        for cfg in pickup_profiles() {
            let t = Instant::now();
            let mut control = PickupControl::default();
            control.brake(t);
            let view = ball(25, 0.40);
            let sample = |control: &mut PickupControl, ms| {
                at_rest(control, view, None, t + Duration::from_millis(ms), &cfg)
            };
            assert_eq!(sample(&mut control, 129), Pickup::Brake);
            assert_eq!(sample(&mut control, 130), Pickup::Brake);
            assert_eq!(sample(&mut control, 184), Pickup::Brake);
            assert!(matches!(
                sample(&mut control, 185),
                Pickup::Adjust { turn: true, .. }
            ));
            assert!(!control.stable(view, true, t, &cfg));
            assert!(!control.stable(view, true, t + Duration::from_millis(55), &cfg));
            assert!(!control.stable(view, true, t + Duration::from_millis(89), &cfg));
            assert!(control.stable(
                view,
                true,
                t + Duration::from_millis(cfg.grab.grab_confirm_ms),
                &cfg
            ));
        }
    }

    #[test]
    fn pickup_arc_is_mirrored_limited_and_never_repeated() {
        for cfg in pickup_profiles() {
            for sign in [-1, 1] {
                let t = Instant::now();
                let mut control = PickupControl::default();
                control.brake(t);
                // eOgdLf seq 1031: offset 49, area 0.288, filtered 0.286.
                let view = View {
                    filtered: 0.286,
                    ..ball(sign * 49, 0.288)
                };
                let sample = |control: &mut PickupControl, ms| {
                    at_rest(control, view, None, t + Duration::from_millis(ms), &cfg)
                };
                assert_eq!(sample(&mut control, 140), Pickup::Brake);
                let Pickup::Arc {
                    distance_mm,
                    yaw_right,
                } = sample(&mut control, 220)
                else {
                    panic!("expected one combined correction");
                };
                assert!((21.0..=22.0).contains(&distance_mm));
                assert!((0.075..0.085).contains(&(yaw_right * sign as f32)));
                assert_eq!(arc_trim(distance_mm, yaw_right, &cfg), 3 * sign);
                control.brake(t + Duration::from_millis(500));
                assert_eq!(sample(&mut control, 640), Pickup::Brake);
                assert!(matches!(
                    sample(&mut control, 720),
                    Pickup::Adjust { turn: true, .. }
                ));
            }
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
    fn pickup_replays_single_ball_stop_windows() {
        // MEpjNd: replay independent stationary windows, not a prediction of
        // the new path. Rows containing a correction are logged AFTER motion.
        let rows = include_str!(
            "../../calibration/field-data/p01-20261216-190909/akars-field-MEpjNd/control.csv"
        );
        let sample = |seq: usize| {
            let row: Vec<_> = rows.lines().nth(seq).unwrap().split(',').collect();
            assert_eq!(row[1].parse::<usize>().unwrap(), seq);
            let elapsed = Duration::from_micros(row[0].parse().unwrap());
            let offset = row[10].parse().unwrap();
            let mut view = ball(offset, row[6].parse().unwrap());
            let (width, height): (f32, f32) = match seq {
                45 => (284.2, 272.4),
                46 => (286.2, 272.3),
                47 => (286.7, 274.2),
                52 => (293.1, 279.3),
                53 => (292.2, 278.9),
                54 => (290.4, 275.3),
                65 => (314.8, 297.9),
                66 => (313.3, 296.8),
                67 => (313.8, 295.5),
                68 => (315.4, 298.5),
                _ => return (elapsed, view), // time reference only
            };
            view.width = width.round() as i32;
            view.area = width * height / (640. * 360.);
            view.age_ms = row[35].parse().unwrap();
            (elapsed, view)
        };
        let cfg = &pickup_profiles()[0];
        let t = Instant::now();
        let mut control = PickupControl::default();
        control.brake(t + sample(39).0);
        for seq in [45, 46, 47] {
            let (elapsed, view) = sample(seq);
            let action = at_rest(&mut control, view, None, t + elapsed, cfg);
            if seq == 47 {
                assert!(matches!(
                    action,
                    Pickup::Adjust {
                        turn: true,
                        speed: -23,
                        ..
                    }
                ));
            } else {
                assert_eq!(action, Pickup::Brake);
            }
        }
        control.brake(t + sample(48).0);
        for seq in [52, 53, 54] {
            let (elapsed, view) = sample(seq);
            assert_eq!(
                at_rest(&mut control, view, None, t + elapsed, cfg),
                Pickup::Brake
            );
        }
        // The last correction ended at frame 62. Use recorded raw widths
        // from run.log at frames 65–68, with EMA area from control.csv.
        let wait = |cfg: &Config| {
            let mut control = PickupControl::default();
            control.brake(t + sample(62).0);
            for seq in 65..=68 {
                let (elapsed, view) = sample(seq);
                if at_rest(&mut control, view, None, t + elapsed, cfg) == Pickup::Stage {
                    return elapsed - sample(62).0;
                }
            }
            panic!("missed valid staging window");
        };
        let mut baseline = cfg.clone();
        baseline.grab.pre_lower_early = false;
        baseline.grab.adjust_confirm_ms = 0;
        assert_eq!(wait(&baseline).as_millis(), 258);
        assert_eq!(wait(cfg).as_millis(), 129);
    }

    #[test]
    fn pickup_arc_rejects_tight_turns_clip_stale_or_close_range() {
        let cfg = &pickup_profiles()[0];
        let t = Instant::now();
        for view in [
            ball(50, 0.336),
            ball(20, 0.40),
            ball(55, 0.29),
            View {
                clipped: true,
                ..ball(24, 0.3)
            },
            View {
                age_ms: 140,
                ..ball(24, 0.3)
            },
            View {
                filtered: 0.41,
                ..ball(24, 0.3)
            },
        ] {
            let mut control = PickupControl::default();
            control.brake(t);
            for ms in [180, 260, 340] {
                let action = at_rest(&mut control, view, None, t + Duration::from_millis(ms), cfg);
                assert!(!matches!(
                    action,
                    Pickup::Arc { .. } | Pickup::Stage | Pickup::Grab
                ));
            }
        }
    }

    #[test]
    fn pickup_early_stage_keeps_stop_entry_and_arm_dwell() {
        for cfg in pickup_profiles() {
            let t = Instant::now();
            let mut control = PickupControl::default();
            let mut odom = Odometry::default();
            odom.set_test_state(0., 50., 0., t);
            let approach = ball(3, 0.36);
            assert_eq!(
                control.decide(approach, None, &odom, true, t, &cfg),
                Pickup::Stage
            );
            let view = ball(2, 0.40);
            let later = t + Duration::from_millis(150);
            odom.set_test_state(0., 45., 0., later);
            assert_eq!(
                control.decide(view, Some(t), &odom, true, later, &cfg),
                Pickup::Brake
            );
            for ms in [180, 220, 260, 300, 549] {
                let now = t + Duration::from_millis(ms);
                assert_eq!(
                    at_rest(&mut control, view, Some(t), now, &cfg),
                    Pickup::Brake
                );
            }
            assert_eq!(
                at_rest(
                    &mut control,
                    view,
                    Some(t),
                    t + Duration::from_millis(550),
                    &cfg
                ),
                Pickup::Grab
            );
        }
    }

    #[test]
    fn pickup_early_stage_cancels_if_strict_entry_never_passes() {
        let cfg = &pickup_profiles()[1];
        let t = Instant::now();
        for invalid in [
            ball(13, 0.40),
            ball(0, 0.36),
            View {
                clipped: true,
                ..ball(0, 0.40)
            },
        ] {
            let mut control = PickupControl::default();
            assert_eq!(
                at_rest(&mut control, ball(0, 0.40), None, t, cfg),
                Pickup::Stage
            );
            for ms in [140, 200, 260] {
                let now = t + Duration::from_millis(ms);
                assert_eq!(
                    at_rest(&mut control, invalid, Some(t), now, cfg),
                    Pickup::Brake
                );
            }
            let now = t + Duration::from_millis(380);
            assert_eq!(
                at_rest(&mut control, invalid, Some(t), now, cfg),
                Pickup::Cancel
            );
        }
    }

    #[test]
    fn pickup_early_stage_rejects_overshoot_spin_and_lost_feedback() {
        let cfg = &pickup_profiles()[0];
        let t = Instant::now();
        for (v, omega, feedback) in [(80., 0., true), (0., 0.2, true), (0., 0., false)] {
            let mut control = PickupControl::default();
            let mut odom = Odometry::default();
            odom.set_test_state(0., v, omega, t);
            let action = control.decide(ball(0, 0.44), None, &odom, feedback, t, cfg);
            assert_eq!(action, Pickup::Brake);
        }
    }

    #[test]
    fn fast_scan_step_predicts_real_turn_csv_coast_angle() {
        // 2026-12-16 fullcal-eHCjBd/turn.csv:
        // PWM 48 (scan_speed=52): omega=206.4 deg/s (3.60 rad/s), coast=28.4 deg
        // PWM 52 (scan_speed=58): omega=235.5 deg/s (4.11 rad/s), coast=35.5 deg
        for &(scan_speed, omega_deg_s, coast_deg) in &[(52, 206.4_f32, 28.4_f32), (58, 235.5, 35.5)] {
            let mut cfg: Config = toml::from_str(include_str!("../../profiles/08-finals-10ball.toml")).unwrap();
            cfg.navigation.scan_speed = scan_speed;
            let mut scan = Scan::default();
            let mut odom = Odometry::default();
            let t0 = Instant::now();
            // Initial dwell while stationary
            for step in 0..30u64 {
                let now = t0 + Duration::from_millis(step * 20);
                odom.set_test_state(0.0, 0.0, 0.0, now);
                let _ = scan.step(now, &odom, 1, false, &cfg);
            }
            // Spin at measured real omega_deg_s until Scan commands Watch (stop), then coast by coast_deg.
            let omega_rad_s = omega_deg_s.to_radians();
            let mut heading = 0.0_f32;
            let mut final_swept_deg = 0.0_f32;
            for step in 30..120u64 {
                let now = t0 + Duration::from_millis(step * 20);
                // direction=+1 turns clockwise (right), decreasing theta_rad.
                heading -= omega_rad_s * 0.02;
                odom.set_test_state(heading, 0.0, -omega_rad_s, now);
                match scan.step(now, &odom, 1, false, &cfg) {
                    ScanStep::Spin(_) => {}
                    ScanStep::Watch => {
                        final_swept_deg = scan.total.to_degrees() + coast_deg;
                        break;
                    }
                    ScanStep::End => break,
                }
            }
            assert!(
                (47.0..=63.0).contains(&final_swept_deg),
                "scan_speed={scan_speed} landed at {final_swept_deg:.1} deg (expected ~55 deg)"
            );
        }
    }
}
