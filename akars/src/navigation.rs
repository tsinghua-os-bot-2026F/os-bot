use crate::{
    bucket::{BucketResult, FrameView},
    config::{Config, ScanMode},
    detector::{Box2d, Detection},
    frame_feed::Stamp,
    geometry::{Kind, Point, Pose},
    odometry::{wrap_angle, Alignment, Localizer, Quality},
    planner::{path_clear_to, shift_clear, NavigationTarget, Planner},
    world_map::{Id, Observation, State, Visibility, WorldMap, BALLS, BUCKETS},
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
    Search,
    Visual(usize),
    Hold,
    Rotate(i32),
    Shift(i32),
    Arc(i32, i32),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExitCommand {
    Straight,
    Arc(i32, i32),
    Blocked,
    FeedbackLost,
    InsufficientDistance,
}

impl fmt::Display for Guidance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Legacy => write!(f, "Legacy"),
            Self::Search => write!(f, "Search"),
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
    let max = if cfg.planner.resilient_multi_ball { 75 } else { 60 };
    configured.clamp(24, max)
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
    pub heading_locks: u32,
    pub contact_loops: u32,
    pub exit_target: Option<Id>,
    pub frames: u64,
    // Once a predicted view is empty, finish this search using live detections.
    visual_search: Option<Kind>,
    visual_search_until: Option<Instant>,
    last_frame: Option<Stamp>,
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
    near: bool,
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
        self.near = false;
        let fresh_last = self.last.filter(|(last, _, _)| {
            now.saturating_duration_since(*last) < Duration::from_millis(250)
        });
        let mut total = 0usize;
        let mut sole = None;
        let mut best_near: Option<(usize, Box2d, f32, f32)> = None;
        for (index, bounds, near) in
            candidates.filter(|(_, bounds, _)| bounds.w > 0. && bounds.h > 0.)
        {
            total += 1;
            if total == 1 {
                sole = Some((index, bounds, near));
            }
            if near {
                let iou = fresh_last.map_or(0., |(_, previous, _)| {
                    crate::detector::cal_iou(previous, bounds)
                });
                let matched = if iou > 0.25 { iou } else { 0. };
                let area = bounds.w * bounds.h;
                let better = best_near.is_none_or(|(_, _, prev_match, prev_area)| {
                    matched > prev_match || (matched == prev_match && area > prev_area)
                });
                if better {
                    best_near = Some((index, bounds, matched, area));
                }
            }
        }
        let Some((index, bounds, near)) = best_near
            .map(|(index, bounds, _, _)| (index, bounds, true))
            .or_else(|| (total == 1).then_some(sole).flatten())
        else {
            self.last = None;
            return;
        };
        let streak = fresh_last
            .filter(|(_, previous, _)| crate::detector::cal_iou(*previous, bounds) > 0.25)
            .map_or(1, |(_, _, count)| count.saturating_add(1));
        self.last = Some((now, bounds, streak));
        if near || streak >= confirmations.max(2) {
            self.source = Some(index);
            self.bounds = Some((bounds, frame_width));
            self.near = near;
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

pub(crate) fn outside_buckets(bounds: Box2d, buckets: &[BucketResult]) -> bool {
    !buckets.iter().any(|bucket| {
        bounds.w < bucket.w as f32 * 0.65
            && bounds.h < bucket.h as f32 * 0.65
            && (bounds.x - bucket.cx as f32).abs() < bucket.w as f32 * 0.42
            && bounds.y >= bucket.y as f32 - bounds.h * 0.25
            && bounds.y + 0.5 * bounds.h < (bucket.y + bucket.h) as f32
    })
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
            if cfg.world_map.soft_drift_reset
                && self.local.last_reset == crate::odometry::ResetCause::Drift
            {
                self.soft_forget();
            } else {
                self.forget();
            }
        }
        self.quality = self.local.quality(time, cfg);
        self.world.follow_claw(self.local.odom.pose());
    }

    pub fn soft_forget(&mut self) {
        self.exit_target = None;
        self.visual_search = None;
        self.visual_search_until = None;
        self.world.degrade_on_drift();
        self.plan.clear();
        self.nav.clear_search();
        self.target = None;
        self.guidance = Guidance::Legacy;
        self.alignment = Alignment::Ok;
        self.confirm_since = None;
        self.observed_pick = None;
        self.visual = Default::default();
    }

    pub fn forget(&mut self) {
        self.exit_target = None;
        self.visual_search = None;
        self.visual_search_until = None;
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
        let visual_search = self.visual_search;
        self.end_selection();
        self.visual_search = visual_search;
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
        let pose = match self.local.aligned_pose(exposed, cfg) {
            Err(Alignment::FutureImage) if cfg.world_map.assist_only => {
                return Err(Alignment::PoseGap);
            }
            result => result?,
        };
        if self.quality == Quality::Lost {
            return Err(Alignment::LostPose);
        }
        Ok((exposed, pose))
    }

    pub fn observe(&mut self, input: Sightings<'_>, now: Instant, cfg: &Config) {
        self.last_frame = Some(input.stamp);
        self.frames = self.frames.saturating_add(1);
        for fallback in &mut self.visual {
            fallback.source = None;
            fallback.bounds = None;
            fallback.near = false;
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
        let omega_rad_s = self.local.odom.omega_rad_s;
        let blurred = (omega_rad_s.abs() * 0.018).min(0.35);
        if let Some(items) = input.buckets {
            let bearing = |item: BucketResult| {
                let camera = cfg.camera;
                let horizontal = item.cx as f32 * camera.image_width / width as f32;
                camera.yaw_deg.to_radians() + ((camera.cx - horizontal) / camera.fx).atan()
            };
            if cfg.assist()
                && cfg.planner.bearing_lock
                && items.len() == 1
                && self.local.odom.omega_rad_s.abs() < 0.65
                && width > 0
            {
                let item = items[0];
                if item.x > 2
                    && item.x + item.w < width - 2
                    && item.w >= width / 12
                    && item.w <= width / 2
                    && item.area_ratio < 0.25
                {
                    if let Some(turn) = self.world.bearing_update(pose, bearing(item), now, cfg) {
                        self.local.lock_heading(turn);
                        pose = self.local.pose_at(exposed, cfg).unwrap_or(pose);
                        self.heading_locks = self.heading_locks.saturating_add(1);
                        self.corrections = self.corrections.saturating_add(1);
                    }
                }
            }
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
            let clipped_bearing = match items {
                [item]
                    if cfg.assist()
                        && cfg.planner.contact_loop
                        && !input.carrying
                        && count == 0
                        && width > 0
                        && height > 0
                        && item.w >= width / 2
                        && item.area_ratio >= 0.25
                        && (item.y <= 1
                            || item.y + item.h >= height - 2
                            || item.x <= 1
                            || item.x + item.w >= width - 1) =>
                {
                    Some(bearing(*item))
                }
                _ => None,
            };
            // A bucket slipping out of view can still produce one red component
            // long after its full width is unavailable for ranging. Suppress a miss
            // only for a unique matching track, without moving or refreshing it.
            let edge_bucket = match items {
                [item]
                    if cfg.navigation.scan_speed > 0
                        && cfg.assist()
                        && !input.carrying
                        && width > 0
                        && count == 0
                        && item.area_ratio >= 0.04
                        && item.w >= width / 10
                        && (item.x <= 2 || item.x + item.w >= width - 2) =>
                {
                    let mut matches = self.world.objects().filter(|track| {
                        if track.kind != Kind::Bucket || !track.eligible(now, cfg) {
                            return false;
                        }
                        let (distance, angle) = pose.relative(track.position);
                        let camera = cfg.camera;
                        let angle = wrap_angle(angle - camera.yaw_deg.to_radians());
                        let x = (camera.cx - camera.fx * angle.tan()) * width as f32
                            / camera.image_width;
                        let pad = width as f32 * 0.05;
                        distance <= 1200.
                            && angle.abs() < std::f32::consts::FRAC_PI_2
                            && x >= item.x as f32 - pad
                            && x <= (item.x + item.w) as f32 + pad
                    });
                    let first = matches.next().map(|track| track.id);
                    first.filter(|_| matches.next().is_none())
                }
                _ => None,
            };
            self.world.observe_motion(
                Kind::Bucket,
                &batch[..count],
                pose,
                Visibility {
                    omega_rad_s,
                    clipped_bearing,
                    defer_miss: self.nav.field_turn_id(cfg)
                        .filter(|id| self.world.get(*id).is_some_and(|track| track.kind == Kind::Bucket))
                        .or(edge_bucket),
                },
                now,
                cfg,
            );
        }
        if let Some(items) = input.balls {
            let outside_bucket =
                |bounds| outside_buckets(bounds, input.buckets.unwrap_or_default());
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
            let map_ball_conf = if cfg.world_map.far_ball_min_confidence > 0.0 {
                input
                    .ball_conf
                    .min(cfg.world_map.far_ball_min_confidence)
                    .max(crate::robot::field::HINT_CONF)
            } else {
                input.ball_conf
            };
            for (source, item) in items.iter().enumerate() {
                if item.cls != 0
                    || item.score < map_ball_conf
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
            self.world.observe_motion(
                Kind::Ball,
                &batch[..count],
                pose,
                Visibility {
                    omega_rad_s,
                    clipped_bearing: None,
                    defer_miss: self.nav.field_turn_id(cfg),
                },
                now,
                cfg,
            );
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

    pub(crate) fn control(
        &mut self,
        kind: Kind,
        freeze: bool,
        now: Instant,
        cfg: &Config,
    ) -> Guidance {
        let command = self.decide(kind, freeze, now, cfg);
        let finished = Instant::now();
        if cfg.map_control()
            && self
                .last_frame
                .is_some_and(|stamp| Self::expired(stamp, finished))
        {
            self.reject_frame(Alignment::StaleImage, finished, cfg);
            return Guidance::Hold;
        }
        command
    }

    pub fn decide(&mut self, kind: Kind, freeze: bool, now: Instant, cfg: &Config) -> Guidance {
        let mut params = *cfg;
        let field_search = cfg.navigation.scan_speed > 0 && cfg.assist();
        let turning_to = self.nav.field_turn_id(cfg);
        if self.visual_search == Some(kind) {
            if let Some(until) = self.visual_search_until {
                if now >= until {
                    self.visual_search = None;
                    self.visual_search_until = None;
                } else {
                    // Hold memory-guided search off for 600 ms so live vision sweeps without ping-ponging
                    // straight back into another memory turn on the next 40 ms frame.
                    params.navigation.memory_guided_search = false;
                }
            } else {
                self.visual_search_until = Some(now + Duration::from_millis(600));
                params.navigation.memory_guided_search = false;
            }
        }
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
        let cooldown_near = self.world.objects().any(|item| {
            if item.kind != kind || item.state != State::Cooldown {
                return false;
            }
            let (dist, bearing) = pose.relative(item.position);
            dist < 750.
                && fallback_bearing.is_some_and(|vis| wrap_angle(bearing - vis).abs() < 0.42)
        });
        let assist = cfg.assist();
        let nearby = fallback.source.filter(|source| {
            !cooldown_near
                && !self.world.objects().any(|item| {
                    item.kind == kind
                        && item.source == Some(*source)
                        && (!assist || item.eligible(now, cfg) || item.state == State::Cooldown)
                })
        });
        if cfg.map_control() {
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
        if assist
            && matches!(
                self.alignment,
                Alignment::StaleImage | Alignment::FutureImage
            )
        {
            self.reject_frame(self.alignment, now, cfg);
            return self.guidance;
        }
        let interrupted = turning_to.is_some_and(|id| {
            self.quality != Quality::Good
                || self
                    .world
                    .get(id)
                    .is_none_or(|item| item.kind != kind || !item.eligible(now, cfg))
        });
        if interrupted && !freeze {
            self.visual_search = Some(kind);
            self.visual_search_until = Some(now + Duration::from_millis(600));
            self.reason = "assist_interrupted";
            self.target = None;
            self.plan.clear();
            self.nav.clear_search();
            command = Guidance::Hold;
        } else if self.quality == Quality::Lost {
            self.reason = "vision_only";
            self.target = None;
            self.plan.clear();
            self.nav.clear_search();
        } else if assist && freeze && previous.is_none() {
            self.reason = "visual_final";
            self.target = None;
            self.nav.clear_search();
        } else if let Some(source) = nearby.filter(|_| assist && !freeze && fallback.near) {
            self.reason = "visual_close";
            self.target = None;
            self.plan.clear();
            self.nav.clear_search();
            command = Guidance::Visual(source);
        } else if !assist && recovering && !close_seen && nearby.is_none() {
            self.reason = "drop_recovery";
            command = if now.saturating_duration_since(self.dropped_at.unwrap())
                < Duration::from_millis(250)
            {
                Guidance::Hold
            } else {
                Guidance::Rotate(fine_turn_speed(cfg, Kind::Ball))
            };
        } else if (!assist || cfg.chassis.allow_assist_explore)
            && kind == Kind::Ball
            && self.quality == Quality::Good
            && self.nav.start_full(now, cfg)
        {
            self.reason = "full_scan";
            self.target = None;
            let max_spin = if cfg.planner.resilient_multi_ball { 32 } else { 55 };
            command = Guidance::Rotate(base_turn_speed(cfg, Kind::Ball).min(max_spin));
        } else {
            self.dropped_at = None;
            self.target = self.plan.choose(
                &self.world,
                kind,
                pose,
                self.quality,
                now,
                freeze || turning_to.is_some(),
                cfg,
            );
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
                        crate::config::Strategy::Global => "global",
                    }
                };
                if let Some(entry) = self.world.change(target.id) {
                    entry.state = if target.source.is_some() {
                        State::Approaching
                    } else {
                        State::Selected
                    };
                }
                if assist && freeze && target.source.is_none() {
                    self.nav.clear_search();
                    if let Some(source) = nearby.filter(|_| {
                        fallback.near
                            && fallback_bearing.is_some_and(|vis| {
                                wrap_angle(target.bearing_rad - vis).abs() < 0.45
                            })
                    }) {
                        self.reason = "visual_close";
                        command = Guidance::Visual(source);
                    } else {
                        command = Guidance::Search;
                    }
                } else {
                    let bypass = if !freeze
                        && self.quality == Quality::Good
                        && cfg.planner.tangent_avoidance
                    {
                        self.nav.bypass(target, pose, &self.world, now, cfg)
                    } else {
                        self.nav.waypoint = None;
                        None
                    };
                    command = bypass.unwrap_or_else(|| {
                        self.nav.guide_with_world(
                            target,
                            pose,
                            &self.world,
                            self.local.odom.omega_rad_s,
                            now,
                            cfg,
                        )
                    });
                    if bypass.is_some() {
                        self.reason = "bucket_detour";
                        if field_search && turning_to.is_some() {
                            self.visual_search = Some(kind);
                            self.nav.clear_search();
                            self.plan.clear();
                            self.target = None;
                            command = Guidance::Hold;
                        }
                    } else if freeze && target.source.is_none() {
                        command = Guidance::Hold;
                    } else if assist && target.source.is_none() {
                        self.reason = if command == Guidance::Hold {
                            "assist_brake"
                        } else {
                            "assist_turn"
                        };
                    }
                }
                if let Some(id) = self.nav.lost.take() {
                    self.world.lose_target(id);
                    self.plan.clear();
                    if field_search {
                        self.visual_search = Some(kind);
                    }
                    self.reason = if assist && self.nav.reached_view {
                        "assist_unseen"
                    } else {
                        "search_timeout"
                    };
                    self.target = None;
                }
            } else if assist {
                self.nav.clear_search();
                self.plan.clear();
                let blocked = self.world.objects().any(|item| {
                    item.kind == kind && item.state == State::Cooldown && item.visible()
                });
                if blocked || cooldown_near {
                    self.reason = "cooldown";
                    command = Guidance::Search;
                } else {
                    self.reason = if freeze {
                        "visual_final"
                    } else if self.visual_search == Some(kind) {
                        "visual_search"
                    } else {
                        "vision_only"
                    };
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
        if let (Some(id), Guidance::Visual(_)) = (turning_to, command) {
            eprintln!("[map-turn] visual kind={kind:?} id={id}");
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
        self.guidance = if cfg.map_control() {
            command
        } else {
            Guidance::Legacy
        };
        self.guidance
    }

    pub fn continue_bucket(
        &mut self,
        previous: Option<BucketResult>,
        buckets: &[BucketResult],
        frame: FrameView<'_>,
        braking: bool,
        now: Instant,
        cfg: &Config,
    ) -> bool {
        let Some(last) = previous else {
            return braking;
        };
        let near = braking || last.area_ratio >= cfg.bucket.area_brake * 0.55;
        if (near || last.area_ratio > 0.04) && self.plan.locked.is_some() && cfg.map_control() {
            let mut consistent = buckets.iter().enumerate().filter(|(_, item)| {
                (item.cx - last.cx).abs() <= frame.width / 5
                    && (item.cy - last.cy).abs() <= frame.height / 3
                    && item.w * 2 >= last.w
                    && item.w <= last.w * 2
            });
            let source = consistent.next().map(|(index, _)| index);
            if consistent.next().is_none() {
                self.near_match(Kind::Bucket, source, now);
            }
        }
        near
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

    pub(crate) fn reset_visual_track(
        &mut self,
        previous: Option<Box2d>,
        current: Option<Box2d>,
        cfg: &Config,
    ) -> bool {
        let old_id = self.last_control;
        let changed = self.changed();
        if !cfg.assist() || !changed {
            return changed;
        }
        if self.last_control.is_none() {
            return false;
        }
        old_id.is_some()
            || !previous
                .zip(current)
                .is_some_and(|(old, new)| crate::detector::cal_iou(old, new) > 0.28)
    }

    pub fn start_grab(&mut self) {
        let pose = self.local.odom.pose();
        let claw = pose.project(crate::geometry::Point {
            forward: 145.,
            left: 0.,
        });
        let near_claw = |entry: &crate::world_map::Object| {
            let (dist, bearing) = pose.relative(entry.position);
            dist <= 420. && bearing.abs() < 0.55 && claw.distance(entry.position) <= 280.
        };
        let mut candidate = match self.observed_pick.take() {
            Some(Some(id)) => Some(id),
            Some(None) => None,
            None => self.plan.locked,
        };
        if candidate.is_some_and(|id| {
            !self.world.get(id).is_some_and(|entry| {
                entry.kind == Kind::Ball
                    && !matches!(
                        entry.state,
                        State::Carried | State::Deposited | State::PendingGrab
                    )
                    && (entry.visible() || (self.quality != Quality::Lost && near_claw(entry)))
            })
        }) {
            candidate = None;
        }
        if candidate.is_none() && self.quality != Quality::Lost {
            candidate = self
                .world
                .objects()
                .filter(|entry| {
                    entry.kind == Kind::Ball
                        && !matches!(
                            entry.state,
                            State::Carried | State::Deposited | State::PendingGrab
                        )
                        && near_claw(entry)
                })
                .min_by(|a, b| {
                    claw.distance(a.position)
                        .total_cmp(&claw.distance(b.position))
                })
                .map(|entry| entry.id);
        }
        if let Some(item) = candidate.and_then(|id| self.world.change(id)) {
            self.pending = Some(item.id);
            item.state = State::PendingGrab;
        }
        self.end_selection();
    }

    pub fn end_selection(&mut self) {
        self.visual_search = None;
        self.visual_search_until = None;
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
        self.release_at(Instant::now(), false, cfg);
    }

    pub fn release_at(&mut self, now: Instant, stopped: bool, cfg: &Config) {
        let pose = self.local.odom.pose();
        let relaxed_contact = cfg.planner.contact_decay_ema;
        let bucket = if cfg.assist() && cfg.planner.contact_loop && stopped {
            let mut candidates = self.world.objects().filter(|item| {
                let (range, angle) = pose.relative(item.position);
                item.kind == Kind::Bucket
                    && (item.visible() || relaxed_contact)
                    && item.eligible(now, cfg)
                    && (140.0..=580.).contains(&range)
                    && angle.abs() <= if relaxed_contact { 0.42 } else { 0.30 }
            });
            let candidate = candidates.next().map(|item| item.id);
            candidate.filter(|id| {
                candidates.next().is_none() && self.plan.locked.is_none_or(|locked| locked == *id)
            })
        } else if cfg.map_control() {
            self.plan.locked.filter(|id| {
                self.world
                    .get(*id)
                    .is_some_and(|item| item.kind == Kind::Bucket)
            })
        } else {
            None
        };
        eprintln!(
            "[map] release_command ball={:?} bucket={:?}",
            self.world.carried, bucket
        );
        if cfg.assist()
            && cfg.planner.contact_loop
            && stopped
            && self.world.carried.is_some()
            && self.quality != Quality::Lost
            && self.alignment == Alignment::Ok
        {
            if let Some(shift) = bucket.and_then(|id| self.world.contact_update(id, pose, now, cfg))
            {
                self.local.correct(pose, shift, 0., true);
                self.local.anchor_at_deposit(cfg);
                self.contact_loops = self.contact_loops.saturating_add(1);
                self.corrections = self.corrections.saturating_add(1);
                eprintln!("[map] contact bucket={bucket:?} shift={shift:?}");
            } else if relaxed_contact && bucket.is_some() {
                self.local.anchor_at_deposit(cfg);
            }
        }
        self.world.release(bucket, self.local.odom.pose(), cfg);
        if cfg.smart() {
            self.local.anchor_at_deposit(cfg);
        }
        self.end_selection();
        self.exit_target =
            if cfg.map_control() && cfg.planner.smart_exit && self.quality == Quality::Good {
                let pose = self.local.odom.pose();
                let after_exit = Pose {
                    position: pose.project(Point::polar(-cfg.bucket.deposit_backoff_dist_mm, 0.)),
                    ..pose
                };
                crate::route::solve(&self.world, after_exit, Kind::Ball, now, cfg)
                    .and_then(|choice| choice.ball)
            } else {
                None
            };
    }

    pub fn allow_extra_inference(&self, sequence: u64, cfg: &Config) -> bool {
        let interval = cfg.world_map.transport_ball_interval;
        interval > 0
            && sequence.is_multiple_of(interval)
            && cfg.world_map.inference_budget_ms > 0
            && self.inference_ms <= cfg.world_map.inference_budget_ms
    }

    pub fn exit_command(
        &self,
        backed_mm: f32,
        elapsed: Duration,
        now: Instant,
        cfg: &Config,
    ) -> ExitCommand {
        if !cfg.map_control() || !cfg.planner.smart_exit {
            return ExitCommand::Straight;
        }
        if !backed_mm.is_finite()
            || !self
                .local
                .odom
                .has_fresh_velocity(now, Duration::from_millis(160))
        {
            return ExitCommand::FeedbackLost;
        }
        if elapsed >= Duration::from_millis(cfg.bucket.deposit_backoff_ms) {
            return if backed_mm < cfg.planner.exit_straight_mm {
                ExitCommand::InsufficientDistance
            } else {
                ExitCommand::Straight
            };
        }
        if backed_mm >= cfg.bucket.deposit_backoff_dist_mm
            || self.quality == Quality::Lost
            || self.local.quality(now, cfg) == Quality::Lost
        {
            return ExitCommand::Straight;
        }
        let pose = self.local.odom.pose();
        let horizon = (cfg.bucket.deposit_backoff_dist_mm - backed_mm).min(160.)
            + self.local.odom.reverse_braking_mm(
                cfg.chassis.brake_decel_mm_s2,
                cfg.chassis.brake_lookahead_ms,
            );
        let clear = |heading| {
            let end = pose.project(Point::polar(-horizon, heading));
            let edge = self.local.resets == 0
                && crate::planner::clearance(end, cfg.planner.arena_bounds_mm)
                    .is_some_and(|distance| distance < cfg.planner.clearance_mm.max(150.));
            !edge
                && !self.world.objects().any(|item| {
                    if !item.eligible(now, cfg) {
                        return false;
                    }
                    let (along, gap) =
                        crate::route::segment_distance(pose.position, end, item.position);
                    let safe = if item.kind == Kind::Bucket {
                        crate::route::radius(item, cfg)
                    } else {
                        180.
                    };
                    along > 0. && gap < safe
                })
        };
        if !clear(0.) {
            return if cfg.planner.resilient_multi_ball {
                ExitCommand::Straight
            } else {
                ExitCommand::Blocked
            };
        }
        if self.quality != Quality::Good
            || self.local.quality(now, cfg) != Quality::Good
            || backed_mm < cfg.planner.exit_straight_mm
            || elapsed < Duration::from_millis(400)
            || self.local.odom.v_mm_s >= -5.
        {
            return ExitCommand::Straight;
        }
        let Some(target) = self
            .exit_target
            .and_then(|id| self.world.get(id))
            .filter(|item| item.kind == Kind::Ball && item.eligible(now, cfg))
        else {
            return ExitCommand::Straight;
        };
        let (_, angle) = pose.relative(target.position);
        if angle.abs() < 0.45 || !clear(angle.signum() * 0.3) {
            return ExitCommand::Straight;
        }
        let max_back = if cfg.planner.resilient_multi_ball { 55 } else { 42 };
        let fast = -cfg.chassis.backward_speed.clamp(24, max_back);
        let slow = if angle.abs() >= 1.1 { 0 } else { fast / 2 };
        if (angle > 0.) != cfg.chassis.turn_reverse {
            ExitCommand::Arc(fast, slow)
        } else {
            ExitCommand::Arc(slow, fast)
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Detour {
    target: Id,
    obstacle: Id,
    point: Point,
    started: Instant,
    last_progress: Instant,
    remaining_mm: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Navigation {
    waypoint: Option<Detour>,
    pub sectors: [Sector; 24],
    pub covered: u32,
    pub initial_complete: bool,
    scan_since: Option<Instant>,
    searching: Option<(Id, Instant)>,
    assist_turn: Option<AssistTurn>,
    reached_view: bool,
    pub lost: Option<Id>,
    shift_until: Option<Instant>,
    shifts: u8,
    paused_until: Option<Instant>,
    pub last_seen: Option<(Instant, i32)>,
}

#[derive(Clone, Copy, Debug)]
struct AssistTurn {
    id: Id,
    since: Instant,
    direction: i32,
    brake_since: Option<Instant>,
    resumes: u8,
    slow: bool,
}

impl Navigation {
    fn field_turn_id(&self, cfg: &Config) -> Option<Id> {
        self.assist_turn
            .filter(|_| cfg.navigation.scan_speed > 0 && cfg.assist())
            .map(|turn| turn.id)
    }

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
        self.waypoint = None;
        self.searching = None;
        self.assist_turn = None;
        self.reached_view = false;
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

    pub fn bypass(
        &mut self,
        target: NavigationTarget,
        pose: Pose,
        world: &WorldMap,
        now: Instant,
        cfg: &Config,
    ) -> Option<Guidance> {
        use crate::route::{radius, segment_distance, tangent_waypoint};
        if !cfg.map_control() || !cfg.planner.tangent_avoidance || target.distance_mm < 450. {
            self.waypoint = None;
            return None;
        }
        let buckets = world.objects().filter(|item| {
            item.kind == Kind::Bucket && item.id != target.id && item.eligible(now, cfg)
        });
        let Some(obstacle) =
            crate::planner::first_obstruction(pose, target.position, target.id, world, now, cfg)
        else {
            self.waypoint = None;
            return None;
        };
        // Never interrupt an already-visible bucket or ball with a blind search spin.
        if cfg.planner.resilient_multi_ball && target.source.is_some() {
            self.waypoint = None;
            return None;
        }
        if !cfg.smart() || cfg.planner.arena_bounds_mm == [0.; 4] {
            if cfg.planner.resilient_multi_ball {
                // Only fall back to search when the obstructing bucket is genuinely close (< 700 mm);
                // distant obstructions (> 700 mm) should not trigger bucket-flapping before reaching them.
                let obs_dist = pose.position.distance(obstacle.position);
                if obs_dist > 700. {
                    self.waypoint = None;
                    return None;
                }
            }
            self.waypoint = None;
            return Some(Guidance::Search);
        }
        let safe = radius(obstacle, cfg);
        let previous = self
            .waypoint
            .filter(|entry| entry.target == target.id && entry.obstacle == obstacle.id);
        let cleared = |waypoint: Point| {
            !crate::planner::clearance(waypoint, cfg.planner.arena_bounds_mm)
                .is_some_and(|margin| margin < cfg.planner.clearance_mm.max(150.))
                && buckets.clone().all(|other| {
                    let required = radius(other, cfg);
                    segment_distance(pose.position, waypoint, other.position).1 >= required
                        && segment_distance(waypoint, target.position, other.position).1 >= required
                })
        };
        let point = previous
            .map(|entry| entry.point)
            .filter(|point| cleared(*point))
            .or_else(|| {
                [-1., 1.]
                    .into_iter()
                    .filter_map(|side| {
                        tangent_waypoint(
                            pose.position,
                            target.position,
                            obstacle.position,
                            safe + 30.,
                            side,
                        )
                    })
                    .filter(|point| cleared(*point))
                    .min_by(|first, second| {
                        let length = |point: Point| {
                            pose.position.distance(point) + target.position.distance(point)
                        };
                        length(*first).total_cmp(&length(*second))
                    })
            });
        let timeout = Duration::from_millis(cfg.navigation.search_timeout_ms);
        if point.is_none()
            || previous.is_some_and(|entry| {
                now.saturating_duration_since(entry.last_progress) >= timeout
                    || now.saturating_duration_since(entry.started) >= timeout * 3
            })
        {
            self.waypoint = None;
            self.lost = Some(target.id);
            return Some(Guidance::Hold);
        }
        let waypoint = point?;
        let (distance, angle) = pose.relative(waypoint);
        let mut detour = previous.unwrap_or(Detour {
            target: target.id,
            obstacle: obstacle.id,
            point: waypoint,
            started: now,
            last_progress: now,
            remaining_mm: distance,
        });
        if detour.point != waypoint {
            detour.point = waypoint;
            detour.remaining_mm = distance;
        } else if distance <= detour.remaining_mm - 40. {
            detour.remaining_mm = distance;
            detour.last_progress = now;
        }
        self.waypoint = Some(detour);
        if distance < 55. {
            return Some(Guidance::Hold);
        }
        if angle.abs() > 0.10 {
            let speed = fine_turn_speed(cfg, target.kind);
            return Some(Guidance::Rotate(if angle > 0. { -speed } else { speed }));
        }
        let step = pose.project(Point::polar(distance.min(180.), 0.));
        if !crate::planner::clearance(step, cfg.planner.arena_bounds_mm)
            .is_some_and(|margin| margin >= cfg.planner.clearance_mm.max(150.))
            || buckets.clone().any(|other| {
                segment_distance(pose.position, step, other.position).1 < radius(other, cfg)
            })
        {
            return Some(Guidance::Hold);
        }
        Some(Guidance::Shift(shift_drive_speed(cfg)))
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
        let clear = !cfg.world_map.assist_only
            && path_clear_to(pose, target.position, target.id, world, now, cfg);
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
        if cfg.world_map.assist_only {
            return self.turn_to_view(target, omega, now, cfg);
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

    fn turn_to_view(
        &mut self,
        target: NavigationTarget,
        omega: f32,
        now: Instant,
        cfg: &Config,
    ) -> Guidance {
        let angle = wrap_angle(target.bearing_rad - cfg.camera.yaw_deg.to_radians()).to_degrees();
        if !angle.is_finite() || !omega.is_finite() {
            self.clear_search();
            return Guidance::Hold;
        }
        if self.assist_turn.is_none_or(|turn| turn.id != target.id) {
            self.assist_turn = Some(AssistTurn {
                id: target.id,
                since: now,
                direction: if angle > 0. { -1 } else { 1 },
                brake_since: None,
                resumes: 0,
                slow: false,
            });
            if cfg.navigation.scan_speed > 0 {
                eprintln!("[map-turn] start kind={:?} id={} angle_deg={angle:.1} distance_mm={:.0}", target.kind, target.id, target.distance_mm);
            }
        }
        let turn = self.assist_turn.as_mut().unwrap();
        let elapsed = now.saturating_duration_since(turn.since);
        let nav = cfg.navigation;
        let toward = -turn.direction as f32;
        let overshot = angle * toward < 0. && angle.abs() < 90.;
        let forward_angle = if overshot {
            0.
        } else if angle * toward >= 0. {
            angle.abs()
        } else {
            360. - angle.abs()
        };
        let closing = (omega.to_degrees() * toward).max(0.);
        let remaining = forward_angle - closing * nav.turn_brake_ms as f32 * 0.001;
        if turn.brake_since.is_some()
            && !overshot
            && closing < 10.
            && forward_angle > nav.visual_align_angle_deg + 10.
            && turn.resumes < 2
        {
            // Premature brake (e.g. noisy omega spike or high-friction under-coast) stopped
            // well short of camera view: resume in the same direction without reversing.
            turn.brake_since = None;
            turn.resumes = turn.resumes.saturating_add(1);
        }
        if overshot || remaining <= nav.visual_align_angle_deg {
            turn.brake_since.get_or_insert(now);
        }
        let reached = turn.brake_since.is_some_and(|start| {
            let settle = nav.turn_brake_ms.max(180);
            let wait = now.saturating_duration_since(start);
            if nav.scan_speed > 0 {
                omega.abs() <= 0.25
                    && wait >= Duration::from_millis(settle + cfg.localization.frame_delay_ms)
            } else {
                wait >= Duration::from_millis(settle)
            }
        });
        if elapsed >= Duration::from_millis(nav.search_timeout_ms) || reached {
            if nav.scan_speed > 0 {
                eprintln!("[map-turn] fallback kind={:?} id={} reached={reached} angle_deg={angle:.1} elapsed_ms={}", target.kind, target.id, elapsed.as_millis());
            }
            self.clear_target();
            self.reached_view = reached;
            self.lost = Some(target.id);
            return Guidance::Hold;
        }
        if turn.brake_since.is_some() {
            return Guidance::Hold;
        }
        let cruise = match target.kind {
            Kind::Ball => cfg.chassis.idle_speed,
            Kind::Bucket => cfg.bucket.search_speed,
        };
        let speed = if nav.scan_speed > 0 {
            // Account for both coast and map error. Latch the reduction so a slower
            // angular velocity cannot accelerate the robot at the edge of the image.
            let half_view = (cfg.camera.image_width * 0.5 / cfg.camera.fx).atan().to_degrees();
            let error = target.uncertainty.atan2(target.distance_mm.max(1.)).to_degrees();
            turn.slow |= remaining <= (half_view + error).max(nav.slow_turn_angle_deg);
            if !turn.slow {
                cruise
            } else if target.kind == Kind::Ball {
                nav.scan_speed.min(cruise)
            } else {
                (cruise * 3 / 4).max(1)
            }
        } else if elapsed < Duration::from_millis(150) && omega.abs() < 0.4 {
            (cruise + 22).min(85.max(cruise)).min(100)
        } else if remaining <= nav.slow_turn_angle_deg {
            (cruise * 3 / 4).max(1)
        } else {
            cruise
        };
        Guidance::Rotate(turn.direction * speed)
    }

    pub fn explore(
        &mut self,
        pose: Pose,
        world: &WorldMap,
        now: Instant,
        cfg: &Config,
        kind: Kind,
    ) -> Guidance {
        if cfg.world_map.assist_only && !cfg.chassis.allow_assist_explore {
            return Guidance::Legacy;
        }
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
