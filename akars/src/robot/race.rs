//! Offline P2 recovery. A recovery always starts with a brake. Keep the same
//! controller, grasp and deposit counter across retries, including camera delays.
use super::{
    config::Config, field, poll_position, stop_requested, Arm, BucketPhase, Duration, GrabPhase,
    GrabVerdict, Instant, Kind, Motor, RobotState,
};
use crate::frame_feed::Stamp;
use crate::odometry::{Quality, ResetCause};

type Ticks = (i32, i32);

// The offline init opens stderr in append mode on tmpfs. Keep the most recent
// segment on long runs, including the eventual summary and init exit status.
pub(super) fn cap_log(deposits: u32) {
    if std::env::var_os("AKARS_TRACE").as_deref() != Some(std::ffi::OsStr::new("/tmp/control.csv"))
    {
        return;
    }
    let path = "/tmp/race.log";
    if std::fs::metadata(path).is_ok_and(|m| m.len() >= 4 * 1024 * 1024)
        && std::fs::OpenOptions::new()
            .write(true)
            .open(path)
            .and_then(|f| f.set_len(0))
            .is_ok()
    {
        eprintln!("[race] log continued deposits={deposits}");
    }
}

pub(super) fn reopen_camera(device: &str, cfg: &Config) -> Option<crate::frame_feed::Requested> {
    let mut attempts = 0u32;
    while !stop_requested() {
        std::thread::sleep(Duration::from_millis(350));
        attempts = attempts.saturating_add(1);
        let result = super::UsbCamera::open(device).and_then(|mut camera| {
            camera.prepare(&cfg.chassis)?;
            crate::frame_feed::Requested::open(camera)
        });
        match result {
            Ok(feed) => {
                eprintln!("[race] camera reopened");
                return Some(feed);
            }
            Err(e) if attempts.is_power_of_two() => {
                eprintln!("[race] camera unavailable attempt={attempts}: {e}")
            }
            Err(_) => {}
        }
    }
    None
}

#[derive(Default)]
struct Progress {
    wheels: [Option<(Instant, i32, i16)>; 2],
    approach: Option<(Instant, f32)>,
    task: Option<(Instant, bool)>,
    pursuing: bool,
    epoch: u32,
}

impl Progress {
    fn stalled(&mut self, now: Instant, ticks: Ticks, pwm: (i16, i16)) -> bool {
        for (slot, (tick, power)) in self
            .wheels
            .iter_mut()
            .zip([(ticks.0, pwm.0), (ticks.1, pwm.1)])
        {
            if power == 0 {
                *slot = None;
                continue;
            }
            let (since, start, sign) = *slot.get_or_insert((now, tick, power.signum()));
            if power.signum() != sign || tick.wrapping_sub(start).unsigned_abs() >= 32 {
                *slot = Some((now, tick, power.signum()));
            } else if now.saturating_duration_since(since) >= Duration::from_millis(350) {
                return true;
            }
        }
        false
    }

    // Wheels may spin freely against a wall. An approaching target must grow.
    fn spinning(&mut self, now: Instant, area: Option<f32>) -> bool {
        let Some(area) = area.filter(|a| a.is_finite() && *a > 0.) else {
            self.approach = None;
            return false;
        };
        let (start, initial) = *self.approach.get_or_insert((now, area));
        if area > initial * 1.10 + 0.0004 {
            self.approach = Some((now, area));
            return false;
        }
        now.saturating_duration_since(start) >= Duration::from_millis(950)
    }

    fn watch(
        &mut self,
        robot: &RobotState,
        motor: &Motor,
        now: Instant,
        cfg: &Config,
    ) -> Option<&'static str> {
        let local = &robot.spatial.local;
        let loaded = robot.bucket.is_active();
        let reset = self.epoch != local.resets;
        self.epoch = local.resets;
        if robot.pending_lift_verify.is_some()
            || !matches!(robot.grab_phase, GrabPhase::Idle)
            || (loaded && !robot.bucket.needs_vision())
        {
            *self = Self {
                epoch: local.resets,
                ..Default::default()
            };
            return None;
        }
        if reset && local.last_reset == ResetCause::WheelStall {
            return Some("wheel_stall");
        }
        if motor.encoder_disconnected() {
            return Some("scan_feedback_lost");
        }
        if !loaded
            && u16::from(robot.consecutive_misses) >= cfg.planner.max_grab_retries.clamp(2, 255)
        {
            return Some("repeated_miss");
        }
        if !loaded && robot.action == "reacquire" {
            return Some("alignment_stalled");
        }
        let pursuing = if loaded {
            !matches!(robot.bucket.phase(), BucketPhase::Find)
        } else {
            robot.track.consecutive >= 2
        };
        let (start, was_loaded) = *self.task.get_or_insert((now, loaded));
        // A target found near the end of a sweep gets its own approach budget.
        // Repeated loss and reacquisition must not keep extending that budget.
        if was_loaded != loaded || (pursuing && !self.pursuing) {
            self.task = Some((now, loaded));
            self.pursuing = pursuing;
            self.approach = None;
        } else if now.saturating_duration_since(start)
            >= Duration::from_millis(if loaded {
                9500
            } else {
                cfg.navigation.max_scan_ms + 2000
            })
        {
            // Also catches a stale map lock, repeated stop/align cycles or a
            // memory-guided turn that never enters the ordinary sweep.
            return Some(
                if loaded
                    && matches!(
                        robot.bucket.phase(),
                        BucketPhase::Braking { .. } | BucketPhase::Approaching
                    )
                {
                    "transport_blocked"
                } else if loaded {
                    "bucket_timeout"
                } else if robot.track.last.is_some() || robot.arm_pre_lowered_at.is_some() {
                    "alignment_stalled"
                } else {
                    "ball_timeout"
                },
            );
        }
        let pwm = motor.last_sent_pwm().unwrap_or_default();
        if let Some(ticks) = motor.last_encoder_ticks {
            if self.stalled(now, ticks, pwm) {
                return Some("wheel_stall");
            }
        }
        let area = if loaded {
            robot.bucket.last_area()
        } else {
            Some(robot.area_ratio)
        };
        if self.spinning(now, area.filter(|_| pwm.0 > 0 && pwm.1 > 0)) {
            return Some("no_visual_progress");
        }
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Move {
    Back,
    Turn,
    Shift,
    Resume,
}

#[derive(Clone, Copy)]
struct Recovery {
    reason: &'static str,
    next: Move,
    since: Instant,
    quiet: Option<(Instant, Ticks)>,
    direction: i32,
    retreat: bool,
    missed: bool,
}

#[derive(Default)]
pub(super) struct Race {
    progress: Progress,
    recovery: Option<Recovery>,
    awaiting_view: Option<Recovery>,
    retries: u32,
    stuck: u8,
    clean_sweep: bool,
    goal_reached: bool,
    retreat_tries: u8,
    release_retry: Option<Instant>,
}

impl Race {
    pub(super) fn after_deposit(&mut self, goal_reached: bool, epoch: u32) {
        self.goal_reached = goal_reached;
        self.clean_sweep = true;
        self.progress = Progress {
            epoch,
            ..Default::default()
        };
        self.awaiting_view = None;
        self.retreat_tries = 0;
        self.stuck = 0;
        if goal_reached {
            eprintln!("[race] target reached, scanning for remaining balls");
        }
    }

    pub(super) fn invalidate_sweep(&mut self) {
        self.clean_sweep = false;
    }

    pub(super) fn vision_error(&mut self, robot: &mut RobotState) {
        // A stream of bad images must never trigger a timed exploration step.
        self.invalidate_sweep();
        self.progress.task = None;
        self.progress.pursuing = false;
        if let Some(recovery) = self.awaiting_view.take() {
            self.recovery = Some(recovery);
        }
        if self.goal_reached && robot.scan.active() {
            robot.scan = Default::default();
            robot.field_abort = None;
        }
        self.progress.approach = None;
        self.progress.wheels = Default::default();
    }

    pub(super) fn release_pending(
        &mut self,
        phase: BucketPhase,
        arm: &mut Arm,
        now: Instant,
        cfg: &Config,
    ) -> bool {
        let BucketPhase::DepositRelease { until } = phase else {
            return false;
        };
        if now < until {
            return false;
        }
        if self.release_retry.is_some_and(|retry| now < retry) {
            return true;
        }
        let a = &cfg.arm;
        let open = arm
            .read_claw_pulse_fast(Duration::from_millis(50), a)
            .is_some_and(|pulse| {
                (a.pulse_min..=a.pulse_max).contains(&pulse)
                    && crate::arm::pulse_to_angle(pulse, a) >= a.id2_angle_open - 12.
            });
        if open {
            self.release_retry = None;
            return false;
        }
        if !stop_requested() {
            arm.release();
        }
        self.release_retry = Some(now + Duration::from_millis(cfg.bucket.deposit_ms.max(450)));
        eprintln!("[race] awaiting open claw, retry release at rim");
        true
    }

    pub(super) fn complete(
        &self,
        robot: &RobotState,
        motor: &Motor,
        now: Instant,
        cfg: &Config,
    ) -> bool {
        self.goal_reached
            && self.clean_sweep
            && robot.scan.full_sweep()
            && robot.field_abort == Some("search_exhausted")
            && !robot.bucket.is_active()
            && robot.spatial.pending.is_none()
            && robot.spatial.world.carried.is_none()
            && !robot.spatial.world.objects().any(|item| {
                item.kind == Kind::Ball && item.state != crate::world_map::State::Deposited
            })
            && robot.track.last.is_none()
            && self.progress.epoch == robot.spatial.local.resets
            && motor.encoder_healthy()
            && robot.spatial.quality != Quality::Lost
            && robot.spatial.local.quality(now, cfg) != Quality::Lost
            && robot.scan.stationary(now, &robot.spatial.local.odom)
    }

    pub(super) fn interrupt(
        &mut self,
        robot: &mut RobotState,
        motor: &mut Motor,
        arm: &mut Arm,
        cfg: &Config,
        reason: &'static str,
    ) {
        motor.brake();
        self.awaiting_view = None;
        robot.field_abort = None;
        let now = Instant::now();
        let loaded = robot.bucket.is_active();
        let retreat = robot.bucket.is_in_backoff();
        self.clean_sweep = true;
        self.progress = Progress {
            epoch: robot.spatial.local.resets,
            ..Default::default()
        };
        self.retries = self.retries.saturating_add(1);
        // Two consecutive turns in the same direction avoid undoing the previous
        // escape if the first new heading was still obstructed.
        let direction = if retreat {
            // Do not shuttle between the same two blocked retreat headings.
            if self.retreat_tries % 8 < 4 {
                -1
            } else {
                1
            }
        } else if (self.retries - 1) % 4 < 2 {
            -1
        } else {
            1
        };
        let next = match reason {
            "wheel_stall" | "no_visual_progress" | "transport_blocked" | "repeated_miss"
            | "alignment_stalled" => Move::Back,
            "search_exhausted" | "ball_timeout" | "bucket_timeout" => Move::Shift,
            "retreat_blocked" | "retreat_stalled" => Move::Turn,
            "retreat_short" if self.retreat_tries > 0 => Move::Turn,
            _ => Move::Resume,
        };
        if !loaded {
            field::retract(robot, arm, now, cfg);
            if matches!(
                reason,
                "wheel_stall" | "no_visual_progress" | "ball_timeout"
            ) && robot.track.last.is_some()
            {
                robot.spatial.cooldown_blocked(now, cfg);
            }
            robot.track = Default::default();
            robot.gate.reset();
            let recovering_arm = robot.pickup.waiting(now);
            robot.pickup = Default::default();
            if recovering_arm {
                robot.pickup.recover(now, cfg);
            }
            robot.scan = Default::default();
            robot.miss_count = 0;
            robot.consecutive_misses = 0;
            robot.prev_ema = None;
            robot.blocked_clip = false;
            robot.unsafe_range = false;
            robot.vel_pi.reset();
            robot.steer_phase = super::SteerPhase::Straight;
            robot.last_steer_time = None;
            robot.next_search_hint = Some(direction);
        } else if !retreat {
            // Keep the claw closed. Discard the stale bucket pair and all brake
            // confirmations so release requires a fresh centered rim and stop.
            robot.bucket.start();
            robot.bucket.set_hint(direction);
            robot.transport = Default::default();
        }
        robot.action = "recover";
        robot.spatial.restart_visual_search(if loaded && !retreat {
            Kind::Bucket
        } else {
            Kind::Ball
        });
        self.recovery = Some(Recovery {
            reason,
            next,
            since: now,
            quiet: None,
            direction,
            retreat,
            missed: false,
        });
        eprintln!(
            "[race] recovery={} reason={reason} loaded={loaded} next={next:?} dir={direction}",
            self.retries
        );
    }

    // Called before requesting a new frame. Only moves after confirming stationary
    // wheels from raw feedback, even if a stalled wheel has invalidated the map.
    pub(super) fn recovering(
        &mut self,
        robot: &mut RobotState,
        motor: &mut Motor,
        arm: &mut Arm,
        cfg: &Config,
    ) -> bool {
        let now = Instant::now();
        if self.recovery.is_none() {
            // A reset during a sweep can change the measured heading. Start a
            // new sweep before considering the field empty, even at the goal.
            if robot.scan.active() && self.progress.epoch != robot.spatial.local.resets {
                self.invalidate_sweep();
            }
            let reason = robot
                .field_abort
                .or_else(|| self.progress.watch(robot, motor, now, cfg));
            let Some(reason) = reason else {
                return false;
            };
            self.interrupt(robot, motor, arm, cfg, reason);
        }
        let rec = self.recovery.as_mut().unwrap();
        motor.brake();
        let prev = motor.encoder_sample_time;
        poll_position(robot, motor, cfg, true);
        let Some(ticks) = motor
            .last_encoder_ticks
            .filter(|_| motor.encoder_healthy() && motor.encoder_sample_time != prev)
        else {
            rec.quiet = None;
            return true;
        };
        let (since, origin) = *rec.quiet.get_or_insert((now, ticks));
        if distance(origin, ticks, cfg) > 1.5 {
            rec.quiet = Some((now, ticks));
            return true;
        }
        let wait = if self.stuck >= 3 {
            1800
        } else if rec.reason == "repeated_miss" || rec.reason == "alignment_stalled" {
            600
        } else {
            200
        };
        if robot.pickup.waiting(now)
            || now.saturating_duration_since(since) < Duration::from_millis(120)
            || now.saturating_duration_since(rec.since) < Duration::from_millis(wait)
        {
            return true;
        }
        if robot.bucket.is_active() && !rec.retreat {
            match super::lift_verdict(arm, cfg).unwrap_or(GrabVerdict::Unknown) {
                GrabVerdict::Unknown => {
                    rec.missed = false;
                    rec.since = now;
                    return true;
                }
                GrabVerdict::Missed { .. } if !rec.missed => {
                    rec.missed = true;
                    rec.since = now;
                    return true;
                }
                GrabVerdict::Missed { .. } => {
                    super::abort_transport(robot, motor, arm, cfg);
                    self.recovery = None;
                    return true;
                }
                GrabVerdict::Held { .. } => rec.missed = false,
            }
        }
        if stop_requested() {
            return true;
        }
        if robot.spatial.local.restart_stalled(ticks, now, cfg) {
            robot.spatial.forget();
            self.progress.epoch = robot.spatial.local.resets;
            rec.quiet = None;
            return true;
        }
        if rec.next == Move::Resume {
            if rec.retreat {
                self.retreat_tries = self.retreat_tries.saturating_add(1);
                // Keep verified partial retreat distance. Losing the coordinate
                // frame, not a timeout or obstacle, invalidates that origin.
                if rec.reason == "retreat_feedback_lost"
                    || robot
                        .deposit_backoff_origin
                        .is_some_and(|(_, epoch)| epoch != robot.spatial.local.resets)
                {
                    robot.deposit_backoff_origin = None;
                }
                robot.spatial.exit_target = None;
                robot.bucket.retry_exit(now, &cfg.bucket);
            }
            self.recovery = None;
            self.progress.epoch = robot.spatial.local.resets;
            robot.action = "resume";
            return true;
        }
        let mut step = rec.next;
        if step == Move::Shift
            && (robot.spatial.local.quality(now, cfg) == Quality::Lost
                || !corridor(robot, now, cfg, 100.)
                || self.stuck > 0)
        {
            step = Move::Turn;
        }
        if step == Move::Back && (!corridor(robot, now, cfg, -90.) || self.stuck >= 2) {
            step = Move::Turn;
        }
        if step == Move::Shift {
            // Stay braked. Run the normal camera, TPU and bucket detector once
            // at rest before committing to ANY forward recovery movement.
            self.awaiting_view = self.recovery.take();
            robot.action = "check_shift";
            return false;
        }
        self.execute(robot, motor, cfg, ticks, step);
        true
    }

    pub(super) fn needs_view(&self) -> bool {
        self.awaiting_view.is_some()
    }

    pub(super) fn check_shift(
        &mut self,
        robot: &mut RobotState,
        motor: &mut Motor,
        cfg: &Config,
        stamp: Stamp,
        occupied: bool,
    ) -> bool {
        let Some(rec) = self.awaiting_view.take() else {
            return false;
        };
        let now = Instant::now();
        let Some(ticks) = motor.last_encoder_ticks else {
            self.awaiting_view = Some(rec);
            return false;
        };
        let odom = &robot.spatial.local.odom;
        if occupied {
            self.recovery = None;
            robot.field_abort = None;
            robot.scan = Default::default();
            self.progress.task = Some((now, robot.bucket.is_active()));
            self.progress.pursuing = false;
            self.progress.approach = None;
            if !robot.bucket.is_active() && robot.candidates.count > 0 {
                self.clean_sweep = false;
            }
            return true;
        }
        if stop_requested()
            || motor.is_commanding_motion()
            || !motor.encoder_healthy()
            || !motor
                .encoder_sample_time
                .is_some_and(|t| t >= stamp.requested)
            || super::Spatial::expired(stamp, now)
            || !odom.is_physically_stopped(35., now)
            || !odom.wheels_stopped(35.)
            || robot.spatial.quality != Quality::Good
            || robot.spatial.local.quality(now, cfg) != Quality::Good
            || robot.spatial.alignment != crate::odometry::Alignment::Ok
            || robot.field_abort.is_some()
            || !matches!(robot.grab_phase, GrabPhase::Idle)
            || robot.pickup.waiting(now)
            || (rec.reason == "bucket_timeout") != robot.bucket.is_active()
        {
            self.recovery = Some(rec);
            return true;
        }
        if !corridor(robot, now, cfg, 100.) {
            let mut turn = rec;
            turn.next = Move::Turn;
            self.recovery = Some(turn);
            return true;
        }
        self.recovery = Some(rec);
        self.execute(robot, motor, cfg, ticks, Move::Shift);
        true
    }

    fn execute(
        &mut self,
        robot: &mut RobotState,
        motor: &mut Motor,
        cfg: &Config,
        ticks: Ticks,
        step: Move,
    ) {
        let rec = self.recovery.as_mut().unwrap();
        let moved = pulse(robot, motor, cfg, ticks, step, rec.direction);
        self.stuck = if moved {
            0
        } else {
            self.stuck.saturating_add(1)
        };
        rec.next = if step == Move::Back || (!moved && step == Move::Shift) {
            Move::Turn
        } else {
            Move::Resume
        };
        rec.since = Instant::now();
        rec.quiet = None;
    }
}

fn distance(a: Ticks, b: Ticks, cfg: &Config) -> f32 {
    let ticks =
        b.0.wrapping_sub(a.0)
            .unsigned_abs()
            .max(b.1.wrapping_sub(a.1).unsigned_abs());
    ticks as f32 * std::f32::consts::PI * cfg.chassis.wheel_diameter_mm
        / cfg.motor.ppr.max(1) as f32
}

fn corridor(robot: &RobotState, now: Instant, cfg: &Config, mm: f32) -> bool {
    let pose = robot.spatial.local.odom.pose();
    let end = pose.project(crate::geometry::Point::polar(mm, 0.));
    let margin = cfg.planner.clearance_mm.max(180.);
    if crate::planner::clearance(end, cfg.planner.arena_bounds_mm).is_some_and(|d| d < margin) {
        return false;
    }
    !robot.spatial.world.objects().any(|item| {
        let (along, gap) = crate::route::segment_distance(pose.position, end, item.position);
        item.eligible(now, cfg)
            && along > 0.
            && gap
                < if item.kind == Kind::Bucket {
                    crate::route::radius(item, cfg)
                } else {
                    margin
                }
    })
}

fn pulse(
    robot: &mut RobotState,
    motor: &mut Motor,
    cfg: &Config,
    start: Ticks,
    step: Move,
    dir: i32,
) -> bool {
    let spin = dir * cfg.chassis.idle_speed.clamp(32, 48);
    let (left, right, limit, ms) = match step {
        Move::Turn => (spin, -spin, 47., 360),
        Move::Back => (-25, -25, 55., 320),
        Move::Shift => (24, 24, 75., 390),
        Move::Resume => return false,
    };
    let began = Instant::now();
    let mut moved = false;
    while !stop_requested()
        && began.elapsed() < Duration::from_millis(ms)
        && motor.encoder_healthy()
    {
        motor.drive(left, right);
        std::thread::sleep(Duration::from_millis(18));
        let before = motor.encoder_sample_time;
        poll_position(robot, motor, cfg, true);
        if !motor.encoder_healthy() || before == motor.encoder_sample_time {
            break;
        }
        let Some(ticks) = motor.last_encoder_ticks else {
            break;
        };
        let delta = distance(start, ticks, cfg);
        let dl = ticks.0.wrapping_sub(start.0) as f32
            * cfg.chassis.encoder_left_sign as f32
            * left.signum() as f32;
        let dr = ticks.1.wrapping_sub(start.1) as f32
            * cfg.chassis.encoder_right_sign as f32
            * right.signum() as f32;
        if dl < -65. || dr < -65. {
            break;
        }
        moved = dl >= 32. && dr >= 32.;
        if delta >= limit || (!moved && began.elapsed() >= Duration::from_millis(160)) {
            break;
        }
    }
    motor.brake();
    eprintln!(
        "[race] pulse={step:?} moved={moved} ms={}",
        began.elapsed().as_millis()
    );
    moved
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config;

    fn profile() -> Config {
        let mut cfg: Config = toml::from_str(include_str!("../../profiles/08-p2.toml")).unwrap();
        assert!(!cfg.race_recovery);
        cfg.race_recovery = true;
        assert!(cfg.assist() && cfg.dual_bucket());
        cfg
    }

    #[test]
    fn rolling_turn_is_not_a_jam_but_one_frozen_wheel_is() {
        let mut p = Progress::default();
        let t = Instant::now();
        for i in 0..12 {
            assert!(!p.stalled(
                t + Duration::from_millis(i * 50),
                (i as i32 * 80, i as i32 * 80),
                (-40, 40)
            ));
        }
        assert!(p.stalled(t + Duration::from_secs(1), (880, 1600), (-40, 40)));
        assert!(!p.stalled(t + Duration::from_secs(2), (880, 1600), (0, 0)));
    }

    #[test]
    fn holding_a_ball_survives_wall_and_search_failures() {
        let cfg = profile();
        let mut robot = RobotState::default();
        let mut race = Race::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        robot.bucket.start();
        let now = Instant::now();
        assert_eq!(race.progress.watch(&robot, &motor, now, &cfg), None);
        assert_eq!(
            race.progress
                .watch(&robot, &motor, now + Duration::from_secs(10), &cfg),
            Some("bucket_timeout")
        );
        for cause in [
            "transport_blocked",
            "transport_unverified",
            "stop_unconfirmed",
            "bucket_timeout",
        ] {
            motor.drive(42, 42);
            robot.field_abort = Some(cause);
            race.interrupt(&mut robot, &mut motor, &mut arm, &cfg, cause);
            assert!(!motor.is_commanding_motion());
            assert_eq!(robot.bucket.phase(), BucketPhase::Find);
            assert!(robot.field_abort.is_none());
            assert!(!race.complete(&robot, &motor, now, &cfg));
        }
    }

    #[test]
    fn missed_grabs_free_spinning_and_lost_vision_have_distinct_recovery() {
        let cfg = profile();
        let mut robot = RobotState::default();
        let motor = Motor::mock();
        let mut race = Race::default();
        let t = Instant::now();
        robot.consecutive_misses = 2;
        assert_eq!(
            race.progress.watch(&robot, &motor, t, &cfg),
            Some("repeated_miss")
        );
        robot.consecutive_misses = 0;
        assert!(!race.progress.spinning(t, Some(0.04)));
        assert!(race
            .progress
            .spinning(t + Duration::from_secs(1), Some(0.041)));
        race.progress.watch(&robot, &motor, t, &cfg);
        race.vision_error(&mut robot);
        assert_eq!(
            race.progress
                .watch(&robot, &motor, t + Duration::from_secs(45), &cfg),
            None
        );
        assert!(!race
            .progress
            .spinning(t + Duration::from_secs(45), Some(0.041)));
    }

    #[test]
    fn transient_lift_read_keeps_the_grasp_until_a_real_verdict() {
        let cfg = profile();
        config::with_test_config(cfg, || {
            for (pulse, holding) in [(1170, true), (795, false), (1537, false)] {
                let mut robot = RobotState::default();
                let mut motor = Motor::mock();
                let mut arm = Arm::mock();
                let now = Instant::now();
                robot.bucket.start();
                robot.pending_lift_verify = Some(now);
                robot.close_confirmed = true;
                Arm::mock_pulses([None, Some(pulse)]);
                let _ = crate::commands::take();
                super::super::poll_pending_lift_verify(&mut robot, &mut motor, &mut arm, now, &cfg);
                assert!(!motor.is_commanding_motion());
                assert!(robot.bucket.is_active());
                assert!(!robot.close_confirmed);
                assert!(!crate::commands::take()
                    .iter()
                    .any(|e| matches!(e, crate::commands::Event::Servo(_))));
                let retry = robot.pending_lift_verify.unwrap();
                assert!(retry > now);
                super::super::poll_pending_lift_verify(
                    &mut robot, &mut motor, &mut arm, retry, &cfg,
                );
                assert!(robot.pending_lift_verify.is_none());
                assert_eq!(robot.bucket.is_active(), holding);
                assert_eq!(robot.consecutive_misses, u8::from(!holding));
            }
        });
    }

    #[test]
    fn lost_or_occupied_view_cancels_forward_repositioning() {
        let cfg = profile();
        let mut robot = RobotState::default();
        let mut race = Race::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        let t = Instant::now();
        for ms in [100, 50, 0] {
            robot.spatial.encoder_wheels_guarded(
                (0, 0),
                t - Duration::from_millis(ms),
                [false; 2],
                false,
                &cfg,
            );
        }
        motor.encoder_sample_time = Some(t);
        motor.last_encoder_ticks = Some((0, 0));
        for (age, occupied) in [(250, false), (0, true)] {
            race.interrupt(&mut robot, &mut motor, &mut arm, &cfg, "search_exhausted");
            race.awaiting_view = race.recovery.take();
            let at = t - Duration::from_millis(age);
            let stamp = Stamp {
                sequence: 1,
                requested: at,
                delivered: at,
            };
            let resumed = race.check_shift(&mut robot, &mut motor, &cfg, stamp, occupied);
            assert!(resumed);
            assert!(!motor.is_commanding_motion());
            assert!(!race.needs_view());
            assert_eq!(race.recovery.is_some(), !occupied);
        }
    }

    #[test]
    fn scan_deadline_does_not_interrupt_a_newly_acquired_target() {
        let cfg = profile();
        let mut robot = RobotState::default();
        let mut p = Progress::default();
        let motor = Motor::mock();
        let t = Instant::now();
        assert_eq!(p.watch(&robot, &motor, t, &cfg), None);
        robot.track.consecutive = 2;
        assert_eq!(
            p.watch(&robot, &motor, t + Duration::from_secs(19), &cfg),
            None
        );
        assert_eq!(
            p.watch(&robot, &motor, t + Duration::from_secs(23), &cfg),
            None
        );
        robot.track.consecutive = 0;
        assert_eq!(
            p.watch(&robot, &motor, t + Duration::from_secs(30), &cfg),
            None
        );
        robot.track.consecutive = 2;
        assert!(p
            .watch(&robot, &motor, t + Duration::from_secs(42), &cfg)
            .is_some());
    }

    #[test]
    fn no_retreat_until_the_open_claw_is_observed() {
        let cfg = profile();
        let mut race = Race::default();
        let mut arm = Arm::mock();
        let now = Instant::now();
        let phase = BucketPhase::DepositRelease { until: now };
        config::with_test_config(cfg, || {
            Arm::mock_pulses([Some(960), Some(1537)]);
            assert!(race.release_pending(phase, &mut arm, now, &cfg));
            assert!(race.release_pending(phase, &mut arm, now + Duration::from_millis(100), &cfg));
            assert!(!race.release_pending(phase, &mut arm, now + Duration::from_secs(1), &cfg));
        });
    }

    #[test]
    fn camera_timeout_drain_does_not_reuse_an_old_frame() {
        let (wake, wait) = std::sync::mpsc::channel();
        let mut sequence = 0;
        let mut camera = crate::frame_feed::Requested::spawn(move |buffer| {
            sequence += 1;
            if sequence == 1 {
                wait.recv().unwrap();
            }
            buffer.width = sequence;
            Ok(())
        })
        .unwrap();
        let mut buffer = crate::camera::CameraFrame::default();
        assert_eq!(
            camera
                .capture(&mut buffer, Instant::now())
                .unwrap_err()
                .kind(),
            std::io::ErrorKind::TimedOut
        );
        wake.send(()).unwrap();
        camera.drain_late().unwrap();
        camera.capture(&mut buffer, Instant::now()).unwrap();
        assert_eq!(buffer.width, 2);
    }
}
