use crate::{
    bucket::{BucketResult, FrameView},
    config::{Config, ScanMode},
    detector::{Box2d, Detection},
    frame_feed::Stamp,
    geometry::{Kind, Pose},
    odometry::{wrap_angle, Alignment, Localizer, Quality},
    planner::{path_clear_to, shift_clear, NavigationTarget, Planner},
    world_map::{Id, Observation, State, WorldMap, BALLS, BUCKETS},
};
use std::{
    f32::consts::TAU,
    fmt,
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Debug, Default)]
pub struct Sector {
    pub at: Option<Instant>,
    pub pose: Pose,
    pub ball: bool,
    pub bucket: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Guidance {
    #[default]
    Legacy,
    Visual(usize),
    Hold,
    Rotate(i32),
    Shift(i32),
    Arc(i32, i32),
}

impl fmt::Display for Guidance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Legacy => write!(f, "Legacy"),
            Self::Visual(index) => write!(f, "Visual({index})"),
            Self::Hold => write!(f, "Hold"),
            Self::Rotate(speed) => write!(f, "Rotate({speed})"),
            Self::Shift(speed) => write!(f, "Shift({speed})"),
            Self::Arc(left, right) => write!(f, "Arc({left}/{right})"),
        }
    }
}

fn base_turn_speed(cfg: &Config, kind: Kind) -> i32 {
    let configured = if kind == Kind::Ball {
        cfg.chassis.idle_speed
    } else {
        cfg.bucket.search_speed
    };
    configured.clamp(24, 60)
}

fn fine_turn_speed(cfg: &Config, kind: Kind) -> i32 {
    let base = base_turn_speed(cfg, kind);
    let floor = cfg.chassis.turn_pulse_speed.clamp(24, base);
    (base * 3 / 4).max(floor)
}

fn shift_drive_speed(cfg: &Config) -> i32 {
    cfg.chassis.chase_speed_near.clamp(24, 45)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Spatial {
    pub local: Localizer,
    pub world: WorldMap,
    pub plan: Planner,
    pub nav: Navigation,
    pub target: Option<NavigationTarget>,
    pub quality: Quality,
    pub alignment: Alignment,
    pub guidance: Guidance,
    pub pending: Option<Id>,
    pub last_control: Option<Id>,
    pub last_poll: Option<Instant>,
    pub inference_ms: u64,
    pub reason: &'static str,
    pub misses: u32,
    pub drops: u32,
    pub corrections: u32,
    pub frames: u64,
    dropped_at: Option<Instant>,
    confirm_since: Option<Instant>,
    observed_pick: Option<Option<Id>>,
    visual: [VisualFallback; 2],
}

#[derive(Clone, Copy, Debug, Default)]
struct VisualFallback {
    last: Option<(Instant, Box2d, u16)>,
    source: Option<usize>,
    bounds: Option<(Box2d, i32)>,
}

impl VisualFallback {
    fn observe(
        &mut self,
        candidates: impl Iterator<Item = (usize, Box2d, bool)>,
        frame_width: i32,
        now: Instant,
        confirmations: u16,
    ) {
        self.source = None;
        self.bounds = None;
        let mut candidates = candidates.filter(|(_, bounds, _)| bounds.w > 0. && bounds.h > 0.);
        let Some((index, bounds, near)) = candidates.next() else {
            self.last = None;
            return;
        };
        if candidates.next().is_some() {
            self.last = None;
            return;
        }
        let streak = self
            .last
            .filter(|(last, previous, _)| {
                now.saturating_duration_since(*last) < Duration::from_millis(250)
                    && crate::detector::cal_iou(*previous, bounds) > 0.25
            })
            .map_or(1, |(_, _, count)| count.saturating_add(1));
        self.last = Some((now, bounds, streak));
        if near || streak >= confirmations.max(2) {
            self.source = Some(index);
            self.bounds = Some((bounds, frame_width));
        }
    }
}

#[derive(Clone, Copy)]
pub struct Sightings<'a> {
    pub stamp: Stamp,
    pub frame: FrameView<'a>,
    pub balls: Option<&'a [Detection]>,
    pub buckets: Option<&'a [BucketResult]>,
    pub ball_conf: f32,
    pub carrying: bool,
}

impl Spatial {
    pub fn encoder(&mut self, ticks: (i32, i32), time: Instant, moving: bool, cfg: &Config) {
        self.encoder_wheels(ticks, time, [moving; 2], cfg);
    }

    pub fn encoder_wheels(
        &mut self,
        ticks: (i32, i32),
        time: Instant,
        commanded: [bool; 2],
        cfg: &Config,
    ) {
        self.encoder_wheels_guarded(ticks, time, commanded, false, cfg);
    }

    pub fn encoder_wheels_guarded(
        &mut self,
        ticks: (i32, i32),
        time: Instant,
        commanded: [bool; 2],
        defer_renew: bool,
        cfg: &Config,
    ) {
        let resets = self.local.resets;
        self.local.sample_wheels(ticks, time, commanded, cfg);
        if !defer_renew {
            self.local.renew_map_origin(cfg);
        }
        if self.local.resets != resets {
            self.forget();
        }
        self.quality = self.local.quality(time, cfg);
        self.world.follow_claw(self.local.odom.pose());
    }

    pub fn forget(&mut self) {
        self.world.reset_coordinates();
        self.plan.clear();
        self.nav = Navigation::default();
        self.target = None;
        self.guidance = Guidance::Legacy;
        self.quality = Quality::Lost;
        self.alignment = Alignment::NoPose;
        self.confirm_since = None;
        self.observed_pick = None;
        self.visual = Default::default();
        self.dropped_at = None;
    }

    pub(crate) fn expired(stamp: Stamp, now: Instant) -> bool {
        now.saturating_duration_since(stamp.delivered) > Duration::from_millis(120)
    }

    pub(crate) fn reject_frame(&mut self, cause: Alignment, now: Instant, cfg: &Config) {
        self.world.begin_frame(now, cfg);
        self.end_selection();
        self.alignment = cause;
        self.quality = Quality::Lost;
        self.guidance = Guidance::Hold;
        self.reason = "frame_rejected";
    }

    fn frame_pose(
        &self,
        stamp: Stamp,
        now: Instant,
        cfg: &Config,
    ) -> Result<(Instant, Pose), Alignment> {
        if stamp.requested > stamp.delivered || stamp.delivered > now {
            return Err(Alignment::FutureImage);
        }
        if Self::expired(stamp, now) {
            return Err(Alignment::StaleImage);
        }
        let middle =
            stamp.requested + stamp.delivered.saturating_duration_since(stamp.requested) / 2;
        let exposed = middle
            .checked_sub(Duration::from_millis(cfg.localization.frame_delay_ms))
            .ok_or(Alignment::OutOfHistory)?;
        let pose = self.local.aligned_pose(exposed, cfg)?;
        if self.quality == Quality::Lost {
            return Err(Alignment::LostPose);
        }
        Ok((exposed, pose))
    }

    pub fn observe(&mut self, input: Sightings<'_>, now: Instant, cfg: &Config) {
        self.frames = self.frames.saturating_add(1);
        for fallback in &mut self.visual {
            fallback.source = None;
            fallback.bounds = None;
        }
        self.world.begin_frame(now, cfg);
        self.quality = self.local.quality(now, cfg);
        let (exposed, mut pose) = match self.frame_pose(input.stamp, now, cfg) {
            Ok(aligned) => aligned,
            Err(cause) => {
                self.alignment = cause;
                self.quality = Quality::Lost;
                self.visual = Default::default();
                return;
            }
        };
        self.alignment = Alignment::Ok;
        let (width, height) = (input.frame.width, input.frame.height);
        let blurred = (self.local.odom.omega_rad_s.abs() * 0.018).min(0.35);
        if let Some(items) = input.buckets {
            self.visual[1].observe(
                items
                    .iter()
                    .enumerate()
                    .map(|(index, item)| (index, item.bounds(), item.area_ratio >= 0.08)),
                width,
                now,
                cfg.world_map.bucket_confirm_frames,
            );
            let mut batch = [Observation::default(); BUCKETS];
            let mut count = 0;
            for (source, item) in items.iter().enumerate().take(BUCKETS) {
                let bounds = item.bounds();
                if let Some(mut measurement) =
                    cfg.camera
                        .map_measurement(Kind::Bucket, bounds, width, height, 0.95 - blurred)
                {
                    measurement.error_mm += blurred * 100.;
                    batch[count] = Observation {
                        measurement,
                        width: bounds.w,
                        source,
                    };
                    count += 1;
                }
            }
            if let Some((shift, turn, paired)) =
                self.world.correction(&batch[..count], pose, now, cfg)
            {
                self.local.correct(pose, shift, turn, paired);
                pose = self.local.pose_at(exposed, cfg).unwrap_or(pose);
                self.corrections = self.corrections.saturating_add(1);
            }
            self.world
                .observe(Kind::Bucket, &batch[..count], pose, now, cfg);
        }
        if let Some(items) = input.balls {
            let outside_bucket = |bounds: Box2d| {
                !input.buckets.unwrap_or_default().iter().any(|bucket| {
                    bounds.w < bucket.w as f32 * 0.65
                        && bounds.h < bucket.h as f32 * 0.65
                        && (bounds.x - bucket.cx as f32).abs() < bucket.w as f32 * 0.42
                        && bounds.y >= bucket.y as f32 - bounds.h * 0.25
                        && bounds.y + 0.5 * bounds.h < (bucket.y + bucket.h) as f32
                })
            };
            let visible = items.iter().enumerate().filter(|(_, item)| {
                item.cls == 0
                    && !input.carrying
                    && outside_bucket(item.bbox)
                    && item.score >= input.ball_conf.max(cfg.world_map.min_confidence)
                    && (0.0..=width as f32).contains(&item.bbox.x)
                    && (0.0..=height as f32).contains(&item.bbox.y)
            });
            self.visual[0].observe(
                visible.map(|(index, item)| {
                    (
                        index,
                        item.bbox,
                        item.bbox.w >= width as f32 * 0.12 && item.bbox.h >= height as f32 * 0.1,
                    )
                }),
                width,
                now,
                cfg.world_map.ball_confirm_frames,
            );
            let mut batch = [Observation::default(); BALLS];
            let mut count = 0;
            for (source, item) in items.iter().enumerate() {
                if item.cls != 0
                    || item.score < input.ball_conf
                    || !outside_bucket(item.bbox)
                    || (input.carrying && cfg.camera.in_claw(item.bbox, width, height))
                {
                    continue;
                }
                if let Some(mut measurement) = cfg.camera.map_measurement(
                    Kind::Ball,
                    item.bbox,
                    width,
                    height,
                    item.score * (1. - blurred),
                ) {
                    if input.carrying && measurement.local.forward < 260. {
                        continue;
                    }
                    measurement.error_mm += blurred * 100.;
                    batch[count] = Observation {
                        measurement,
                        width: item.bbox.w,
                        source,
                    };
                    count += 1;
                    if count == BALLS {
                        break;
                    }
                }
            }
            self.world
                .observe(Kind::Ball, &batch[..count], pose, now, cfg);
        }
        if (input.balls.is_some() && !input.carrying) || (input.buckets.is_some() && input.carrying)
        {
            let seen = |kind| {
                self.world
                    .objects()
                    .any(|item| item.kind == kind && item.visible())
            };
            self.nav
                .observe(pose, now, seen(Kind::Ball), seen(Kind::Bucket), cfg);
        }
    }

    pub fn decide(&mut self, kind: Kind, freeze: bool, now: Instant, cfg: &Config) -> Guidance {
        let mut params = *cfg;
        if self.local.resets != 0 {
            params.planner.arena_bounds_mm = [0.; 4];
        }
        let cfg = &params;
        let pose = self.local.odom.pose();
        let previous = self.plan.locked;
        let fallback = self.visual[usize::from(kind == Kind::Bucket)];
        let fallback_bearing = fallback.bounds.map(|(bounds, frame_w)| {
            let scale_x = cfg.camera.image_width / frame_w.max(1) as f32;
            let dx = bounds.x * scale_x - cfg.camera.cx;
            (-dx / cfg.camera.fx.max(1.)).atan() + cfg.camera.yaw_deg.to_radians()
        });
        let nearby = fallback.source.filter(|source| {
            !self.world.objects().any(|item| {
                if item.kind != kind {
                    return false;
                }
                if item.source == Some(*source) {
                    return true;
                }
                if item.state != State::Cooldown {
                    return false;
                }
                let (dist, bearing) = pose.relative(item.position);
                dist < 750.
                    && fallback_bearing
                        .is_none_or(|vis| wrap_angle(bearing - vis).abs() < 0.42)
            })
        });
        if cfg.smart() {
            self.observed_pick = None;
        }
        let waiting = self
            .world
            .objects()
            .any(|item| item.kind == kind && item.visible() && item.awaiting_confirmation());
        if !waiting {
            self.confirm_since = None;
        }
        let recovering = kind == Kind::Ball
            && self.dropped_at.is_some_and(|time| {
                now.saturating_duration_since(time) < Duration::from_millis(900)
            });
        let close_seen = self.world.objects().any(|item| {
            item.kind == kind
                && item.visible()
                && item.eligible(now, cfg)
                && pose.position.distance(item.position) < 400.
        });
        let mut command = Guidance::Legacy;
        if self.quality == Quality::Lost {
            self.reason = "vision_only";
            self.target = None;
            self.plan.clear();
            self.nav.clear_search();
        } else if recovering && !close_seen && nearby.is_none() {
            self.reason = "drop_recovery";
            command = if now.saturating_duration_since(self.dropped_at.unwrap())
                < Duration::from_millis(250)
            {
                Guidance::Hold
            } else {
                Guidance::Rotate(fine_turn_speed(cfg, Kind::Ball))
            };
        } else if kind == Kind::Ball
            && self.quality == Quality::Good
            && self.nav.start_full(now, cfg)
        {
            self.reason = "full_scan";
            self.target = None;
            command = Guidance::Rotate(base_turn_speed(cfg, Kind::Ball).min(45));
        } else {
            self.dropped_at = None;
            self.target = self
                .plan
                .choose(&self.world, kind, pose, self.quality, now, freeze, cfg);
            if let Some(target) = self.target {
                self.reason = if freeze {
                    "final_lock"
                } else if target.source.is_none() {
                    "memory"
                } else if previous == Some(target.id) {
                    "tracking"
                } else {
                    match if kind == Kind::Ball {
                        cfg.planner.ball_strategy
                    } else {
                        cfg.planner.bucket_strategy
                    } {
                        crate::config::Strategy::Nearest => "nearest",
                        crate::config::Strategy::RoundTrip => "round_trip",
                        crate::config::Strategy::EstimatedTime => "estimated_time",
                    }
                };
                if let Some(entry) = self.world.change(target.id) {
                    entry.state = if target.source.is_some() {
                        State::Approaching
                    } else {
                        State::Selected
                    };
                }
                command = self.nav.guide_with_world(
                    target,
                    pose,
                    &self.world,
                    self.local.odom.omega_rad_s,
                    now,
                    cfg,
                );
                if freeze && target.source.is_none() {
                    command = Guidance::Hold;
                }
                if let Some(id) = self.nav.lost.take() {
                    if let Some(item) = self.world.change(id) {
                        item.state = State::Lost;
                    }
                    self.plan.clear();
                    self.reason = "search_timeout";
                    self.target = None;
                }
            } else if freeze && previous.is_some() {
                command = Guidance::Hold;
                self.reason = "final_lost";
                self.plan.clear();
            } else if waiting
                && now.saturating_duration_since(*self.confirm_since.get_or_insert(now))
                    < Duration::from_millis(450)
            {
                command = Guidance::Hold;
                self.reason = "confirm";
            } else if let Some(source) = nearby {
                command = Guidance::Visual(source);
                self.reason = "visual_only";
            } else if self.quality == Quality::Limited {
                self.reason = "limited_vision";
                if self.world.objects().any(|item| {
                    item.kind == kind && item.visible() && item.state == State::Cooldown
                }) {
                    command = Guidance::Hold;
                }
            } else {
                self.reason = "explore";
                command = self.nav.explore(pose, &self.world, now, cfg, kind);
            }
        }
        if previous != self.plan.locked {
            if let Some(item) = previous.and_then(|id| self.world.change(id)) {
                if matches!(item.state, State::Approaching | State::Selected) {
                    item.state = State::Confirmed;
                }
            }
            eprintln!(
                "[planner] kind={kind:?} previous={previous:?} target={:?} reason={} quality={:?}",
                self.plan.locked, self.reason, self.quality
            );
        }
        self.guidance = if cfg.smart() {
            command
        } else {
            Guidance::Legacy
        };
        self.guidance
    }

    pub fn near_match(&mut self, kind: Kind, index: Option<usize>, now: Instant) {
        if self.quality == Quality::Lost || self.guidance == Guidance::Legacy {
            return;
        }
        let (Some(id), Some(source)) = (self.plan.locked, index) else {
            return;
        };
        self.world.continue_visual(kind, id, source, now);
    }

    pub fn watch_pick(&mut self, source: Option<usize>) {
        self.observed_pick = Some(source.and_then(|index| {
            self.world
                .objects()
                .find(|item| item.kind == Kind::Ball && item.source == Some(index))
                .map(|item| item.id)
        }));
    }

    pub fn changed(&mut self) -> bool {
        let new = if self.guidance == Guidance::Legacy {
            None
        } else {
            self.plan.locked
        };
        let changed = new != self.last_control;
        self.last_control = new;
        changed
    }

    pub fn start_grab(&mut self) {
        let actual = self.observed_pick.take().unwrap_or(self.plan.locked);
        if let Some(item) = actual
            .and_then(|id| self.world.change(id))
            .filter(|entry| entry.kind == Kind::Ball && entry.visible())
        {
            self.pending = Some(item.id);
            item.state = State::PendingGrab;
        }
        self.end_selection();
    }

    pub fn end_selection(&mut self) {
        if let Some(entry) = self.plan.locked.and_then(|id| self.world.change(id)) {
            if matches!(entry.state, State::Selected | State::Approaching) {
                entry.state = State::Confirmed;
            }
        }
        self.plan.clear();
        self.target = None;
        self.last_control = None;
        self.guidance = Guidance::Legacy;
        self.nav.clear_target();
        self.nav.last_seen = None;
        self.confirm_since = None;
        self.observed_pick = None;
        self.visual = Default::default();
        self.reason = "idle";
    }

    pub fn verify(&mut self, held: bool, now: Instant, cfg: &Config) {
        if let Some(id) = self.pending.take() {
            if held {
                self.world.held(id);
            } else {
                self.world.miss(id, now, cfg);
            }
            eprintln!("[map] grab ball={id} held={held}");
        }
        if !held {
            self.misses += 1;
            self.end_selection();
        }
    }

    pub fn drop_ball(&mut self, now: Instant) {
        self.world.dropped(self.local.odom.pose(), now);
        self.drops += 1;
        self.end_selection();
        self.dropped_at = Some(now);
    }

    pub fn cooldown_blocked(&mut self, now: Instant, cfg: &Config) {
        let pose = self.local.odom.pose();
        let target_id = self
            .plan
            .locked
            .or_else(|| self.observed_pick.flatten())
            .or_else(|| {
                self.world
                    .objects()
                    .filter(|item| {
                        item.kind == Kind::Ball
                            && !matches!(item.state, State::Carried | State::Deposited)
                            && pose.position.distance(item.position) < 600.
                    })
                    .min_by(|a, b| {
                        pose.position
                            .distance(a.position)
                            .total_cmp(&pose.position.distance(b.position))
                    })
                    .map(|item| item.id)
            });
        if let Some(id) = target_id {
            self.world.force_cooldown(id, now, cfg);
            eprintln!("[map] blocked_clip cooldown ball={id}");
        }
        self.end_selection();
    }

    pub fn delivered(&mut self, cfg: &Config) {
        let bucket = if cfg.smart() { self.plan.locked } else { None };
        eprintln!(
            "[map] release_command ball={:?} bucket={:?}",
            self.world.carried, bucket
        );
        self.world.release(bucket, self.local.odom.pose(), cfg);
        self.local.anchor_at_deposit(cfg);
        self.end_selection();
    }

    pub fn allow_extra_inference(&self, sequence: u64, cfg: &Config) -> bool {
        let interval = cfg.world_map.transport_ball_interval;
        interval > 0
            && sequence.is_multiple_of(interval)
            && cfg.world_map.inference_budget_ms > 0
            && self.inference_ms <= cfg.world_map.inference_budget_ms
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Navigation {
    pub sectors: [Sector; 24],
    pub covered: u32,
    pub initial_complete: bool,
    scan_since: Option<Instant>,
    searching: Option<(Id, Instant)>,
    pub lost: Option<Id>,
    shift_until: Option<Instant>,
    shifts: u8,
    paused_until: Option<Instant>,
    pub last_seen: Option<(Instant, i32)>,
}

impl Navigation {
    pub fn observe(&mut self, pose: Pose, now: Instant, ball: bool, bucket: bool, cfg: &Config) {
        let count = cfg.navigation.sector_count.clamp(4, 24);
        let field = (cfg.camera.image_width * 0.43 / cfg.camera.fx).atan();
        for (index, sector) in self.sectors.iter_mut().take(count).enumerate() {
            let center = index as f32 * TAU / count as f32;
            if crate::odometry::wrap_angle(pose.heading + cfg.camera.yaw_deg.to_radians() - center)
                .abs()
                <= field.max(TAU / (count as f32 * 2.))
            {
                self.covered |= 1 << index;
                *sector = Sector {
                    at: Some(now),
                    pose,
                    ball,
                    bucket,
                };
            }
        }
    }

    pub fn start_full(&mut self, now: Instant, cfg: &Config) -> bool {
        if cfg.navigation.initial_scan != ScanMode::Full || self.initial_complete {
            return false;
        }
        let start = *self.scan_since.get_or_insert(now);
        if self.covered.count_ones() as usize >= cfg.navigation.sector_count.clamp(4, 24)
            || now.saturating_duration_since(start)
                >= Duration::from_millis(cfg.navigation.max_scan_ms.clamp(500, 20000))
        {
            self.initial_complete = true;
            self.scan_since = None;
            return false;
        }
        true
    }

    pub fn clear_search(&mut self) {
        self.searching = None;
        self.lost = None;
        self.shift_until = None;
        self.paused_until = None;
    }

    pub fn clear_target(&mut self) {
        self.clear_search();
        self.scan_since = None;
        self.covered = 0;
    }

    pub fn guide(
        &mut self,
        target: NavigationTarget,
        omega: f32,
        now: Instant,
        cfg: &Config,
    ) -> Guidance {
        self.guide_inner(target, None, omega, now, cfg)
    }

    pub fn guide_with_world(
        &mut self,
        target: NavigationTarget,
        pose: Pose,
        world: &WorldMap,
        omega: f32,
        now: Instant,
        cfg: &Config,
    ) -> Guidance {
        let clear = path_clear_to(pose, target.position, target.id, world, now, cfg);
        self.guide_inner(target, Some(clear), omega, now, cfg)
    }

    fn guide_inner(
        &mut self,
        target: NavigationTarget,
        path_clear: Option<bool>,
        omega: f32,
        now: Instant,
        cfg: &Config,
    ) -> Guidance {
        self.lost = None;
        self.shift_until = None;
        let direction = if target.bearing_rad > 0. { -1 } else { 1 };
        if let Some(index) = target.source {
            self.clear_target();
            self.shifts = 0;
            self.last_seen = Some((now, direction));
            return Guidance::Visual(index);
        }
        if self.searching.is_none_or(|(id, _)| id != target.id) {
            self.searching = Some((target.id, now));
        }
        let elapsed = now
            .saturating_duration_since(self.searching.unwrap().1)
            .as_millis() as u64;
        let nav = cfg.navigation;
        if elapsed > nav.search_timeout_ms.clamp(400, 12000) {
            self.clear_target();
            self.lost = Some(target.id);
            return Guidance::Hold;
        }
        let angle = target.bearing_rad.to_degrees();
        let braking = omega.to_degrees() * nav.turn_brake_ms.min(400) as f32 * 0.001;
        let remaining = angle - braking;
        if remaining.signum() != angle.signum() && braking.abs() > 3. {
            return Guidance::Hold;
        }
        let base = base_turn_speed(cfg, target.kind);
        let fine = fine_turn_speed(cfg, target.kind);
        let travel = remaining.abs();
        // Smooth curved approach for clear, moderately ahead distant memory targets.
        if path_clear == Some(true)
            && target.distance_mm > 750.
            && travel <= 30.
            && travel > nav.visual_align_angle_deg
            && elapsed < 900
        {
            let fwd = if target.kind == Kind::Ball {
                cfg.chassis.chase_speed_mid
            } else {
                cfg.bucket.approach_speed
            }
            .clamp(shift_drive_speed(cfg), 60);
            let bias = ((travel / 30.) * (base as f32 * 0.45)).round() as i32;
            let bias = bias.clamp(6, 22) * direction;
            let left = (fwd + bias).clamp(24, 70);
            let right = (fwd - bias).clamp(24, 70);
            return Guidance::Arc(left, right);
        }
        let speed = if travel > nav.fast_turn_angle_deg {
            (base + 15).min(70)
        } else if travel > nav.slow_turn_angle_deg {
            base
        } else if travel > nav.visual_align_angle_deg {
            fine
        } else if elapsed < 240 {
            return Guidance::Hold;
        } else {
            return Guidance::Rotate(if elapsed % 1500 < 750 { fine } else { -fine });
        };
        Guidance::Rotate(direction * speed)
    }

    pub fn explore(
        &mut self,
        pose: Pose,
        world: &WorldMap,
        now: Instant,
        cfg: &Config,
        kind: Kind,
    ) -> Guidance {
        if self.paused_until.is_some_and(|until| now < until) {
            return Guidance::Hold;
        }
        if self.shift_until.is_some_and(|end| now < end) && shift_clear(pose, world, cfg) {
            return Guidance::Shift(shift_drive_speed(cfg));
        }
        if self.shift_until.take().is_some() {
            self.covered = 0;
            self.scan_since = None;
            return Guidance::Hold;
        }
        if let Some((seen, direction)) = self.last_seen {
            if now.saturating_duration_since(seen) < Duration::from_millis(380) {
                return Guidance::Rotate(direction * fine_turn_speed(cfg, kind));
            }
        }
        let start = *self.scan_since.get_or_insert(now);
        let complete =
            self.covered.count_ones() as usize >= cfg.navigation.sector_count.clamp(4, 24);
        if complete
            || now.saturating_duration_since(start)
                >= Duration::from_millis(cfg.navigation.max_scan_ms.clamp(500, 20000))
        {
            self.covered = 0;
            self.scan_since = None;
            if complete
                && kind == Kind::Ball
                && self.shifts < 2
                && cfg.chassis.explore_drive_ms > 0
                && shift_clear(pose, world, cfg)
            {
                self.shifts += 1;
                self.shift_until =
                    Some(now + Duration::from_millis(cfg.chassis.explore_drive_ms.min(300)));
            } else {
                self.paused_until = Some(now + Duration::from_millis(500));
            }
            return Guidance::Hold;
        }
        Guidance::Rotate(base_turn_speed(cfg, kind).min(45))
    }
}
