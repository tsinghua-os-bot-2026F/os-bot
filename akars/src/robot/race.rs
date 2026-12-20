//! Offline P2/P3 recovery. A recovery always starts with a brake. Keep the same
//! controller, grasp and deposit counter across retries, including camera delays.
use super::{
    config::Config, field, poll_position, stop_requested, Arm, BucketPhase, Duration, ExitCommand,
    GrabPhase, GrabVerdict, Instant, Kind, Motor, RobotState,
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

// Drain (and discard) a late response before requesting a new image. A
// dead worker or persistent device I/O error requires reopening the device.
// The caller is already braked and retains the exact current mission phase.
pub(super) fn recover_camera(
    requested: &mut Option<crate::frame_feed::Requested>,
    device: &str,
    cfg: &Config,
    err: &std::io::Error,
    failures: u64,
) -> bool {
    use std::io::ErrorKind;
    let mut reopen =
        err.kind() == ErrorKind::BrokenPipe || (err.kind() != ErrorKind::TimedOut && failures >= 3);
    if let Some(feed) = requested.as_mut().filter(|f| f.failed()) {
        match feed.drain_late() {
            Ok(()) => {}
            Err(e) if e.kind() == ErrorKind::TimedOut => return true,
            Err(_) => reopen = true,
        }
    }
    if failures.is_power_of_two() {
        eprintln!("[race] braked on camera error attempt={failures}: {err}");
    }
    if reopen {
        drop(requested.take());
        *requested = reopen_camera(device, cfg);
    }
    requested.is_some()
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
    fn spinning(&mut self, now: Instant, area: Option<f32>, p2: bool) -> bool {
        let Some(area) = area.filter(|a| a.is_finite() && *a > 0.) else {
            self.approach = None;
            return false;
        };
        let (start, initial) = *self.approach.get_or_insert((now, area));
        // 0.0004 is 92 pixels at 640x360, nearly the entire area of a
        // distant 10 px ball. Scale that margin down for small P2 targets.
        let margin = if p2 {
            (initial * 0.03).min(0.0004)
        } else {
            0.0004
        };
        if area > initial * 1.10 + margin {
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
        // P3 limits each detour itself (55 s). The P2 visual timer must
        // never cut a valid guarded manoeuvre or its subsequent scan short.
        if loaded && cfg.planner.carry_guard && robot.transport.guard.detouring() {
            self.task = None;
            self.approach = None;
            self.pursuing = false;
            return None;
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
            >= Duration::from_millis(if loaded && cfg.planner.carry_guard {
                cfg.navigation.max_scan_ms.saturating_add(3500)
            } else if loaded {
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
        if self.spinning(now, area.filter(|_| pwm.0 > 0 && pwm.1 > 0), cfg.p2_race()) {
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
    loaded: bool,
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

    // After two genuinely blocked attempts, check a shorter straight exit.
    // The caller still needs fresh perception, encoder distance, and pivot
    // clearance. Never lower at the rim just because a deadline expired.
    pub(super) fn short_exit(&self, cfg: &Config) -> bool {
        cfg.race_recovery
            && cfg.planner.carry_guard
            && self.retreat_tries >= 2
            && cfg.planner.exit_straight_mm > 0.
            && cfg.planner.exit_straight_mm < cfg.bucket.deposit_backoff_dist_mm
    }

    #[cfg(test)]
    pub(in crate::robot) fn force_retreat_tries(&mut self, tries: u8) {
        self.retreat_tries = tries;
    }

    // P2's timed tail can finish after just the straight part of a retreat.
    // In P3, even at the deadline, require a fresh, stationary pivot check
    // before the timed tail can lower the arm and count this delivery.
    pub(super) fn guarded_exit(
        &self,
        robot: &mut RobotState,
        distance: f32,
        elapsed: Duration,
        now: Instant,
        cfg: &Config,
    ) -> ExitCommand {
        let s = &robot.spatial;
        let odom = &s.local.odom;
        if !distance.is_finite() || !odom.has_fresh_velocity(now, Duration::from_millis(125)) {
            return ExitCommand::FeedbackLost;
        }
        let full = distance >= cfg.bucket.deposit_backoff_dist_mm;
        let short = self.short_exit(cfg);
        if full || (short && distance >= cfg.planner.exit_straight_mm) {
            if odom.is_physically_stopped(cfg.chassis.stop_v_mm_s, now)
                && odom.wheels_stopped(cfg.chassis.stop_v_mm_s)
                && robot.mission.race_clear(s, 0., now, cfg)
            {
                if !full {
                    eprintln!("[p3-race] verified short exit backed_mm={distance:.1}");
                    robot.bucket.end_backoff(now);
                }
                return ExitCommand::Straight;
            }
            return ExitCommand::Blocked;
        }
        if elapsed >= Duration::from_millis(cfg.bucket.deposit_backoff_ms) {
            return ExitCommand::InsufficientDistance;
        }
        let mut exit_cfg = *cfg;
        if short && distance < cfg.planner.exit_straight_mm {
            exit_cfg.bucket.deposit_backoff_dist_mm = cfg.planner.exit_straight_mm;
        }
        if !robot.mission.retreat_clear(s, distance, now, &exit_cfg) {
            return ExitCommand::Blocked;
        }
        s.exit_command(distance, elapsed, now, &exit_cfg)
    }

    pub(super) fn invalidate_sweep(&mut self) {
        self.clean_sweep = false;
    }

    pub(super) fn vision_error(&mut self, robot: &mut RobotState) {
        // A stream of bad images must never trigger a timed exploration step.
        self.invalidate_sweep();
        let detouring = robot.transport.guard.detouring();
        if detouring {
            // The next frame must start a new search, not advance the old leg.
            robot.field_abort = Some("p3_feedback_lost");
        }
        self.progress.task = None;
        self.progress.pursuing = false;
        if let Some(recovery) = self.awaiting_view.take() {
            self.recovery = Some(recovery);
        }
        if self.goal_reached && robot.scan.active() {
            robot.scan = Default::default();
            if !detouring {
                robot.field_abort = None;
            }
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
            && (!cfg.planner.carry_guard
                || (robot.mission.race_survey_clear(&robot.spatial, now)
                    && robot.mission.court_active()
                    && robot.spatial.alignment == crate::odometry::Alignment::Ok
                    && robot.spatial.quality == Quality::Good
                    && robot.spatial.local.quality(now, cfg) == Quality::Good))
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
        // Once the release sequence starts, never send the robot back to
        // Find, run a carry check or spin by the rim.
        if loaded && !retreat && !robot.bucket.needs_vision() {
            robot.mission.retry_exit_view();
            return;
        }
        if cfg.planner.carry_guard {
            robot
                .mission
                .race_retry(&robot.spatial, loaded && !retreat, reason, now, cfg);
            // Search and maneuver state belongs to the failed scene. The next
            // P3 decision must begin from the fresh frame collected at rest.
            robot.transport.guard = Default::default();
        }
        let mut next = match reason {
            _ if cfg.planner.carry_guard && retreat => Move::Resume,
            "p3_pick_reacquire_timeout"
            | "p3_pick_reacquire_blocked"
            | "p3_pick_turn_blocked"
            | "p3_no_progress"
            | "p3_step_blocked"
            | "p3_turn_blocked"
            | "p3_review_timeout"
            | "p3_bucket_no_progress"
            | "p3_exit_blocked"
            | "p3_path_changed"
            | "p3_detour_invalid"
            | "p3_pulse_interrupted" => Move::Back,
            "p3_no_feasible_pair"
            | "p3_rescan_blocked"
            | "p3_search_deadline"
            | "p3_bucket_not_confirmed"
            | "p3_rim_lost"
            | "p3_lost_bucket"
            | "p3_opening_blocked"
            | "p3_opening_timeout" => Move::Shift,
            "wheel_stall" | "no_visual_progress" | "transport_blocked" | "repeated_miss"
            | "alignment_stalled" => Move::Back,
            "search_exhausted" | "ball_timeout" | "bucket_timeout" => Move::Shift,
            "retreat_blocked" | "retreat_stalled" => Move::Turn,
            "retreat_short" if self.retreat_tries > 0 => Move::Turn,
            _ => Move::Resume,
        };
        if cfg.planner.carry_guard && loaded && next == Move::Shift {
            // An empty image after losing a rim is not a verified delivery
            // route. Let P3 reacquire the bucket before any forward motion.
            next = Move::Resume;
        }
        if !loaded {
            field::retract(robot, arm, now, cfg);
            if (matches!(
                reason,
                "wheel_stall" | "no_visual_progress" | "ball_timeout"
            ) && robot.track.last.is_some())
                || (cfg.planner.carry_guard
                    && robot.spatial.plan.locked.is_some()
                    && matches!(
                        reason,
                        "p3_pick_reacquire_timeout"
                            | "p3_pick_reacquire_blocked"
                            | "p3_pick_turn_blocked"
                            | "alignment_stalled"
                            | "repeated_miss"
                    ))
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
            loaded,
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
        if robot.field_abort == Some("p3_court_origin_lost") {
            // The ten-ball court constraints are relative to the original
            // encoder origin. Never restart motion in an unregistered frame.
            motor.brake();
            return false;
        }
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
        let Some(rec) = self.recovery.as_mut() else {
            return true;
        };
        if motor.try_brake().is_err() {
            rec.quiet = None;
            return true;
        }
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
                if !cfg.planner.carry_guard || rec.reason != "retreat_feedback_lost" {
                    self.retreat_tries = self.retreat_tries.saturating_add(1);
                }
                // Keep verified partial retreat distance. Losing the coordinate
                // frame, not a timeout or obstacle, invalidates that origin.
                // Backoff defers the ordinary drift renewal. If this caused
                // the stall, rebase only after confirmed standstill, keeping
                // the measured distance (Drift preserves the odometer).
                if cfg.planner.carry_guard
                    && robot.spatial.local.quality(now, cfg) == Quality::Limited
                    && robot
                        .spatial
                        .local
                        .odom
                        .has_fresh_velocity(now, Duration::from_millis(125))
                {
                    let local = &mut robot.spatial.local;
                    let epoch = local.resets;
                    local.rebase_drift();
                    if let Some((_, saved)) = &mut robot.deposit_backoff_origin {
                        if *saved == epoch {
                            *saved = local.resets;
                        }
                    }
                    robot.spatial.forget();
                }
                // P3 must detect a broken release origin, never silently
                // substitute the current axle and reverse another full leg.
                if !cfg.planner.carry_guard
                    && (rec.reason == "retreat_feedback_lost"
                        || robot
                            .deposit_backoff_origin
                            .is_some_and(|(_, epoch)| epoch != robot.spatial.local.resets))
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
        if cfg.planner.carry_guard {
            // Back, turn and shift all go through the same fresh-frame gate.
            self.awaiting_view = self.recovery.take();
            robot.action = "check_escape";
            return false;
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
        if rec.loaded != robot.bucket.is_active() {
            motor.brake();
            return true;
        }
        let Some(ticks) = motor.last_encoder_ticks else {
            self.recovery = Some(rec);
            return true;
        };
        let odom = &robot.spatial.local.odom;
        if occupied && !cfg.planner.carry_guard {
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
        {
            // Let the ordinary P3 quality watchdog rebuild stale odometry.
            // Waiting for Good here forever would bypass Mission::ready.
            if cfg.planner.carry_guard
                && now.saturating_duration_since(rec.since) > Duration::from_secs(2)
            {
                motor.brake();
                self.progress.task = None;
            } else {
                self.recovery = Some(rec);
            }
            return true;
        }
        if cfg.planner.carry_guard {
            let clear = |mm| robot.mission.race_clear(&robot.spatial, mm, now, cfg);
            let step = if rec.next == Move::Shift && !occupied && self.stuck == 0 && clear(125.) {
                Move::Shift
            } else if rec.next == Move::Back && self.stuck < 2 && clear(-110.) {
                Move::Back
            } else if clear(0.) {
                Move::Turn
            } else if rec.next == Move::Shift && clear(-110.) {
                Move::Back
            } else {
                // No verified corridor. Replan from a stationary frame; no
                // blind pulse and no authorization to release a held ball.
                motor.brake();
                eprintln!("[p3-race] no clear escape, replanning at rest");
                return true;
            };
            self.recovery = Some(rec);
            self.execute(robot, motor, cfg, ticks, step);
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
    let epoch = robot.spatial.local.resets;
    let mut moved = false;
    while !stop_requested()
        && began.elapsed() < Duration::from_millis(ms)
        && motor.encoder_healthy()
    {
        motor.drive(left, right);
        std::thread::sleep(Duration::from_millis(18));
        let before = motor.encoder_sample_time;
        poll_position(robot, motor, cfg, true);
        if !motor.encoder_healthy()
            || before == motor.encoder_sample_time
            || (cfg.planner.carry_guard
                && (robot.spatial.local.resets != epoch
                    || robot.spatial.local.quality(Instant::now(), cfg) != Quality::Good))
        {
            moved = false;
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

    fn p3() -> Config {
        let mut cfg: Config = toml::from_str(include_str!("../../profiles/09-p3.toml")).unwrap();
        assert!(cfg.planner.carry_guard && !cfg.race_recovery);
        cfg.race_recovery = true;
        cfg
    }

    #[test]
    fn guarded_race_accepts_only_the_synchronous_verified_p3_profile() {
        let path = std::env::temp_dir().join(format!("akars-p3-race-{}.toml", std::process::id()));
        let cfg = p3();
        let check = |c: Config| {
            std::fs::write(&path, toml::to_string(&c).unwrap()).unwrap();
            config::checked(&path)
        };
        assert!(check(cfg).is_ok());
        for i in 0..6 {
            let mut unsafe_cfg = cfg;
            match i {
                0 => unsafe_cfg.planner.carry_detour = false,
                1 => unsafe_cfg.chassis.async_tpu = true,
                2 => unsafe_cfg.world_map.transport_ball_interval = 3,
                3 => unsafe_cfg.arm.verify_after_close = false,
                4 => unsafe_cfg.bucket.stop_after_deposit = true,
                _ => unsafe_cfg.bucket.stop_confirm_timeout_ms = 0,
            }
            assert!(check(unsafe_cfg).is_err());
        }
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn p3_court_origin_loss_terminates_without_an_escape_pulse() {
        let cfg = p3();
        let mut robot = RobotState::default();
        let mut race = Race::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        robot.field_abort = Some("p3_court_origin_lost");
        assert!(!race.recovering(&mut robot, &mut motor, &mut arm, &cfg));
        assert_eq!(robot.field_abort, Some("p3_court_origin_lost"));
        assert!(!motor.is_commanding_motion());
        assert!(race.recovery.is_none());
    }

    #[test]
    fn p3_recovery_never_spends_a_ball_or_a_deposit_on_an_interruption() {
        let cfg = p3();
        let mut r = RobotState::default();
        let mut race = Race::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        let t = Instant::now();
        race.after_deposit(false, 0);
        r.mission.configure_court(&cfg, Some(10));
        for reason in [
            "p3_opening_timeout",
            "p3_opening_blocked",
            "p3_opening_origin_lost",
            "p3_encoder_link",
            "p3_pose_alignment",
            "p3_stale_image",
            "p3_no_feasible_pair",
            "p3_pick_reacquire_timeout",
            "p3_pick_reacquire_blocked",
            "p3_pick_turn_blocked",
            "p3_rescan_blocked",
            "pickup_feedback_or_stop_timeout",
            "adjust_direction_mismatch",
            "pickup_brake_write_failed",
            "wheel_stall",
            "repeated_miss",
            "search_exhausted",
        ] {
            motor.drive(35, 35);
            r.field_abort = Some(reason);
            race.interrupt(&mut r, &mut motor, &mut arm, &cfg, reason);
            assert!(r.field_abort.is_none() && !r.mission.scanning());
            assert!(!motor.is_commanding_motion() && !r.bucket.is_active());
            assert!(!race.complete(&r, &motor, t, &cfg));
            assert!(!race.recovery.unwrap().loaded);
        }
        r.bucket.start();
        let mut watch = Progress::default();
        assert_eq!(watch.watch(&r, &motor, t, &cfg), None);
        assert_eq!(
            watch.watch(&r, &motor, t + Duration::from_secs(21), &cfg),
            None
        );
        assert_eq!(
            watch.watch(&r, &motor, t + Duration::from_secs(24), &cfg),
            Some("bucket_timeout")
        );
        for reason in [
            "p3_bucket_not_confirmed",
            "p3_bucket_no_progress",
            "p3_rim_lost",
            "p3_search_deadline",
            "p3_no_progress",
            "p3_exit_blocked",
            "p3_path_changed",
            "p3_interrupted",
            "p3_origin_lost",
            "p3_feedback_lost",
            "p3_step_blocked",
            "p3_pulse_interrupted",
            "p3_review_timeout",
            "stop_unconfirmed",
            "transport_unverified",
            "p3_lost_bucket",
            "p3_detour_invalid",
            "p3_turn_blocked",
        ] {
            r.bucket.force_approaching(0.65);
            motor.drive(25, 25);
            r.field_abort = Some(reason);
            race.interrupt(&mut r, &mut motor, &mut arm, &cfg, reason);
            assert!(r.field_abort.is_none() && race.recovery.unwrap().loaded);
            assert_eq!(r.bucket.phase(), BucketPhase::Find);
            assert!(r.bucket.previous_result().is_none() && !motor.is_commanding_motion());
            assert_eq!(r.spatial.world.releases, 0);
        }
    }

    #[test]
    fn p3_retreat_camera_retries_never_restart_release_or_turn_at_the_rim() {
        let cfg = p3();
        let mut robot = RobotState::default();
        let mut race = Race::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        let t = Instant::now();
        let until = t + Duration::from_millis(900);
        for phase in [
            BucketPhase::DepositRelease { until },
            BucketPhase::DepositHome { until },
            BucketPhase::Backoff { until },
        ] {
            robot.bucket.force_phase(phase);
            for reason in [
                "retreat_blocked",
                "retreat_short",
                "retreat_stalled",
                "retreat_feedback_lost",
            ] {
                race.interrupt(&mut robot, &mut motor, &mut arm, &cfg, reason);
                assert_eq!(robot.bucket.phase(), phase);
                assert!(!motor.is_commanding_motion());
                if robot.bucket.is_in_backoff() {
                    assert_eq!(race.recovery.unwrap().next, Move::Resume);
                    for _ in 0..3 {
                        assert_eq!(robot.mission.exit_view(phase, 0., t, &cfg), Some("retreat"));
                        race.vision_error(&mut robot);
                        robot.mission.retry_exit_view();
                    }
                } else {
                    assert!(race.recovery.is_none());
                }
            }
        }
        assert!(!race.short_exit(&cfg));
        race.retreat_tries = 2;
        assert!(race.short_exit(&cfg) && !race.short_exit(&profile()));
        race.after_deposit(true, 0);
        assert!(!race.short_exit(&cfg));
    }

    #[test]
    fn small_ball_growth_counts_as_progress_but_a_frozen_box_still_times_out() {
        let mut progress = Progress::default();
        let t = Instant::now();
        let area = |w: f32| Some(w * w / (640. * 360.));
        assert!(!progress.spinning(t, area(12.), true));
        assert!(!progress.spinning(t + Duration::from_millis(960), area(14.), true));
        assert!(progress.spinning(t + Duration::from_millis(1920), area(14.), true));
    }

    #[test]
    fn p2_brakes_on_dropout_then_reacquires_the_same_map_target() {
        use crate::bucket::FrameView;
        use crate::camera::PlanarFormat;
        use crate::detector::{Box2d, Detection};
        use crate::navigation::Sightings;
        let cfg = profile();
        config::with_test_config(cfg, || {
            let mut robot = RobotState {
                ball_conf: 0.5,
                ..Default::default()
            };
            let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
            let t = Instant::now();
            let ball = Detection {
                bbox: Box2d {
                    x: 329.,
                    y: 194.,
                    w: 18.,
                    h: 18.,
                },
                score: 0.88,
                ..Default::default()
            };
            let other = Detection {
                bbox: Box2d {
                    x: 530.,
                    ..ball.bbox
                },
                ..ball
            };
            let mut lock = None;
            robot.spatial.encoder((0, 0), t, false, &cfg);
            robot
                .spatial
                .encoder((0, 0), t + Duration::from_millis(50), false, &cfg);
            for seq in 1..=13 {
                let now = t + Duration::from_millis(50 * (seq + 1));
                robot.spatial.encoder((0, 0), now, false, &cfg);
                let detections: &[Detection] = match seq {
                    5..=10 => &[],
                    11..=12 => &[other],
                    13 => &[other, ball],
                    _ => &[ball],
                };
                robot.spatial.observe(
                    Sightings {
                        stamp: Stamp {
                            sequence: seq,
                            requested: now,
                            delivered: now,
                        },
                        frame: FrameView {
                            pixels: &[],
                            width: 640,
                            height: 360,
                            planar: PlanarFormat::I422,
                        },
                        balls: Some(detections),
                        buckets: Some(&[]),
                        ball_conf: 0.5,
                        carrying: false,
                    },
                    now,
                    &cfg,
                );
                let (chosen, guided) = super::super::guide_ball(
                    &mut robot, &mut motor, &mut arm, detections, 640, 360, false, now, &mut None,
                    &cfg,
                );
                assert!(!guided);
                super::super::handle_at(
                    chosen,
                    (640, 360),
                    None,
                    &mut robot,
                    &mut motor,
                    &mut arm,
                    now,
                );
                if seq == 4 {
                    lock = robot.spatial.plan.locked;
                    assert!(lock.is_some());
                    motor.drive(50, 50);
                } else if (5..=12).contains(&seq) {
                    assert_eq!(robot.spatial.reason, "p2_ball_review");
                    assert_eq!(robot.track.missed, seq as i32 - 4);
                    assert!(!motor.is_commanding_motion() && !robot.scan.active());
                    assert!(robot.track.last.is_some());
                }
            }
            assert_eq!(robot.spatial.plan.locked, lock);
            assert_eq!(robot.track.missed, 0);
            assert_eq!(robot.track.last.unwrap().x, ball.bbox.x);
            assert!(!robot.scan.active());

            // If the ball really disappears the brake must give way to
            // ordinary bounded search, even without a current map target.
            robot.spatial.world.reset_coordinates();
            robot.spatial.plan.clear();
            for seq in 14..=22 {
                let now = t + Duration::from_millis(50 * (seq + 1));
                robot.spatial.encoder((0, 0), now, false, &cfg);
                let (chosen, guided) = super::super::guide_ball(
                    &mut robot,
                    &mut motor,
                    &mut arm,
                    &[],
                    640,
                    360,
                    false,
                    now,
                    &mut None,
                    &cfg,
                );
                assert!(!guided);
                super::super::handle_at(
                    chosen,
                    (640, 360),
                    None,
                    &mut robot,
                    &mut motor,
                    &mut arm,
                    now,
                );
                assert_eq!(robot.scan.active(), seq == 22);
            }
        });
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
        assert!(!race.progress.spinning(t, Some(0.04), true));
        assert!(race
            .progress
            .spinning(t + Duration::from_secs(1), Some(0.041), true));
        race.progress.watch(&robot, &motor, t, &cfg);
        race.vision_error(&mut robot);
        assert_eq!(
            race.progress
                .watch(&robot, &motor, t + Duration::from_secs(45), &cfg),
            None
        );
        assert!(!race
            .progress
            .spinning(t + Duration::from_secs(45), Some(0.041), true));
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
