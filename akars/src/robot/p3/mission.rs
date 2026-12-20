use super::super::field;
use super::*;
use crate::{detector::Detection, frame_feed::Stamp, odometry::ResetCause};

// Relative to the initial encoder heading: left 90°, then right 180°.
// Missing a bucket is not permission to extend the opening into another sweep.
const HEADINGS: [i32; 7] = [0, 45, 90, 45, 0, -45, -90];
const PHOTOS: [&str; HEADINGS.len()] = [
    "front",
    "left45",
    "left90",
    "left45-return",
    "front-return",
    "right45",
    "right90",
];

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Opening {
    start: Option<(Instant, f32)>,
    index: usize,
    brake: Option<Instant>,
    samples: u8,
    last: Option<u64>,
    pub done: bool,
}

pub(super) fn stationary(s: &Spatial, since: Instant, now: Instant, cfg: &Config) -> bool {
    let o = &s.local.odom;
    o.velocity_updated_after(since)
        && o.is_physically_stopped(cfg.chassis.stop_v_mm_s, now)
        && o.wheels_stopped(cfg.chassis.stop_v_mm_s)
}

pub(super) fn after_brake(
    s: &Spatial,
    stamp: Stamp,
    since: Instant,
    now: Instant,
    cfg: &Config,
) -> bool {
    stamp.requested.saturating_duration_since(since)
        >= Duration::from_millis(cfg.localization.frame_delay_ms)
        && stationary(s, since, now, cfg)
}

pub(super) fn turn(angle: f32, omega: f32, cfg: &Config) -> Guidance {
    let coast = omega * cfg.navigation.turn_brake_ms as f32 / 1000.;
    if angle.abs() < 0.067 || (angle * coast > 0. && angle.abs() <= coast.abs() + 0.018) {
        return Guidance::Hold;
    }
    let speed = if angle.abs() > 0.44 {
        cfg.bucket.search_speed
    } else {
        cfg.navigation.scan_speed
    };
    Guidance::Rotate(if angle > 0. { -speed } else { speed })
}

impl Opening {
    fn step(
        &mut self,
        s: &Spatial,
        stamp: Stamp,
        has_red: bool,
        now: Instant,
        cfg: &Config,
    ) -> Result<(Guidance, Option<&'static str>), &'static str> {
        let pose = s.local.odom.pose();
        let (start, yaw) = *self.start.get_or_insert((now, pose.heading));
        if now.saturating_duration_since(start) > Duration::from_millis(cfg.navigation.max_scan_ms)
        {
            return Err("p3_opening_timeout");
        }
        let heading = HEADINGS[self.index];
        let error = wrap_angle(yaw + (heading as f32).to_radians() - pose.heading);
        let command = turn(error, s.local.odom.omega_rad_s, cfg);
        if command != Guidance::Hold {
            self.samples = 0;
            self.brake = None;
            return Ok((command, None));
        }
        let since = *self.brake.get_or_insert(now);
        if error.abs() > 0.07
            || !after_brake(s, stamp, since, now, cfg)
            || self.last.is_some_and(|prev| stamp.sequence <= prev)
        {
            self.samples = 0;
            return Ok((Guidance::Hold, None));
        }
        self.last = Some(stamp.sequence);
        self.samples += 1;
        // Four consecutive exposures per crop. Alternating crops interrupts
        // confirmation for a ball that is invisible in the full frame.
        let required = if cfg.chassis.far_ball_review { 8 } else { 4 };
        if self.samples < required {
            return Ok((Guidance::Hold, None));
        }
        let label = PHOTOS[self.index];
        eprintln!("[p3-scan] seq={} ms={} index={} photo={label} target_deg={heading} actual_deg={:.2} frames={} confirmed_red={has_red} objects={}",
            stamp.sequence,now.saturating_duration_since(start).as_millis(),self.index,wrap_angle(pose.heading-yaw).to_degrees(),self.samples,s.world.objects().count());
        self.index += 1;
        self.done = self.index == HEADINGS.len();
        self.samples = 0;
        self.brake = None;
        Ok((Guidance::Hold, Some(label)))
    }
}

#[derive(Clone, Copy, Debug)]
struct Review {
    heading: f32,
    started: Instant,
    brake: Option<Instant>,
    samples: u8,
    sequence: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub(in crate::robot) struct Mission {
    pub(super) memory: Memory,
    pub(super) pair: Option<plan::Pair>,
    pub(in crate::robot) photo: Option<&'static str>,
    opening: Opening,
    group: plan::Group,
    epoch: Option<u32>,
    pub(super) stamp: Option<Stamp>,
    problem: &'static str,
    since: Option<Instant>,
    retry: Option<Instant>,
    waiting: Option<Instant>,
    exit_photos: u8,
    retreat_view: Option<Instant>,
    retreat_pause: Duration,
    review: Option<Review>,
    reviewed: [Option<f32>; 2],
}

impl Mission {
    pub(in crate::robot) fn court_active(&self) -> bool {
        self.memory.court == Court::Active
    }

    pub(in crate::robot) fn scanning(&self) -> bool {
        !self.opening.done
    }

    pub(in crate::robot) fn surveying(&self) -> bool {
        self.scanning() || self.review.is_some()
    }

    pub(in crate::robot) fn survey_right(&self) -> bool {
        self.review.map_or(self.opening.samples, |r| r.samples) >= 4
    }
    pub(in crate::robot) fn release(
        &mut self,
        s: &Spatial,
        stopped: bool,
        now: Instant,
        cfg: &Config,
    ) {
        self.memory.release(s, stopped, now, cfg);
    }
    pub(in crate::robot) fn next_trip(&mut self) {
        self.pair = None;
        self.retry = None;
        self.waiting = None;
        self.exit_photos = 0;
        self.retreat_view = None;
        self.retreat_pause = Duration::ZERO;
        self.review = None;
        self.reviewed = [None; 2];
    }

    // Drop the failed leg, not the confirmed landmarks or the ball in the claw.
    // No recovery may authorize a release from the obsolete lock.
    pub(in crate::robot) fn race_retry(
        &mut self,
        s: &Spatial,
        carrying: bool,
        reason: &'static str,
        now: Instant,
        cfg: &Config,
    ) {
        let failed = s.plan.locked.or_else(|| self.pair.and_then(|p| p.bucket));
        self.next_trip();
        self.problem = "";
        self.since = None;
        self.stamp = None;
        self.photo = None;
        if self.opening.start.is_some() || reason.starts_with("p3_opening_") {
            self.opening.done = true;
        }
        if carrying && self.epoch == Some(s.local.resets) {
            // An alternative is only a bearing preference. Search::command still
            // requires a confirmed live component and Guard checks both paths.
            if let Some(id) = failed {
                let pose = s.local.odom.pose();
                if let Some(other) = s
                    .world
                    .objects()
                    .filter(|b| b.kind == Kind::Bucket && b.id != id && b.eligible(now, cfg))
                    .filter(|b| self.memory.court.corner(b.position))
                    .min_by(|a, b| {
                        pose.position
                            .distance(a.position)
                            .total_cmp(&pose.position.distance(b.position))
                    })
                {
                    self.pair = Some(plan::Pair {
                        bucket: Some(other.id),
                        key: self.memory.mapped(other.id).map(|r| r.key),
                        ..Default::default()
                    });
                    eprintln!("[p3-race] retry bucket={} previous={id}", other.id);
                }
            }
        }
    }

    // All race escape pulses require a fresh stationary scene. With an unknown
    // court origin, permit a guarded pivot but no exploratory translation.
    pub(in crate::robot) fn race_clear(
        &self,
        s: &Spatial,
        mm: f32,
        now: Instant,
        cfg: &Config,
    ) -> bool {
        let Some(stamp) = self.stamp else {
            return false;
        };
        if Spatial::expired(stamp, now)
            || s.alignment != Alignment::Ok
            || s.quality != Quality::Good
            || s.local.quality(now, cfg) != Quality::Good
            || self.epoch != Some(s.local.resets)
        {
            return false;
        }
        let scene = Scene::build(
            s,
            &self.memory,
            now,
            super::super::image_age_ms(stamp, cfg),
            cfg,
        );
        if scene.unknown || scene.court == Court::Lost {
            return false;
        }
        let end = scene.pose.project(Point::polar(mm, 0.));
        if !scene.court.fits(end, scene.margin)
            || clearance(end, cfg.planner.arena_bounds_mm).is_some_and(|gap| gap < scene.margin)
        {
            return false;
        }
        if mm == 0. {
            return scene.turn_clear(cfg);
        }
        scene.court == Court::Active
            && !scene.discs.iter().any(|d| {
                let (along, gap) = segment_distance(scene.pose.position, end, d.center);
                along > 0. && gap <= d.radius
            })
    }

    // A repeated, recent bearing deserves a stopped review before sign-off,
    // even if it has no map coordinate yet.
    pub(in crate::robot) fn race_survey_clear(&self, s: &Spatial, now: Instant) -> bool {
        !self.surveying()
            && !self.memory.unknown
            && self.memory.court != Court::Lost
            && self.epoch == Some(s.local.resets)
            && self.stamp.is_some_and(|f| !Spatial::expired(f, now))
            && !self.memory.hints.iter().flatten().any(|h| {
                (h.strong || h.hits >= 3)
                    && now.saturating_duration_since(h.seen) <= Duration::from_secs(12)
            })
    }

    pub(in crate::robot) fn retry_exit_view(&mut self) {
        self.stamp = None;
        self.exit_photos = 0;
        self.retreat_view = None;
    }

    // Capture at rest before releasing, then refresh the retreat scene at a
    // cadence shorter than the 120 ms control-frame freshness budget.
    pub(in crate::robot) fn exit_view(
        &mut self,
        phase: crate::bucket::BucketPhase,
        backed: f32,
        now: Instant,
        cfg: &Config,
    ) -> Option<&'static str> {
        use crate::bucket::BucketPhase;
        let (mask, label) = match phase {
            BucketPhase::DepositRelease { until }
                if until.saturating_duration_since(now) > Duration::from_millis(150) =>
            {
                (1, "deposit")
            }
            BucketPhase::Backoff { until }
                if (backed < cfg.bucket.deposit_backoff_dist_mm || cfg.race_recovery)
                    && now < until
                    && self.retreat_view.is_none_or(|last| {
                        now.saturating_duration_since(last) >= Duration::from_millis(90)
                    }) =>
            {
                (2, "retreat")
            }
            _ => return None,
        };
        if self.exit_photos & mask != 0 {
            return None;
        }
        if mask == 1 {
            self.exit_photos |= mask;
        } else {
            self.retreat_view = Some(now);
        }
        Some(label)
    }

    // Acquisition runs under brake. Count only its actual duration, with a
    // finite wall-clock cap even if the camera keeps taking longer than usual.
    pub(in crate::robot) fn retreat_captured(&mut self, stamp: Stamp, now: Instant) -> Duration {
        self.retreat_view = Some(stamp.delivered);
        let pause = now
            .saturating_duration_since(stamp.requested)
            .min(Duration::from_secs(1).saturating_sub(self.retreat_pause));
        self.retreat_pause += pause;
        pause
    }

    pub(in crate::robot) fn retreat_clear(
        &self,
        s: &Spatial,
        backed: f32,
        now: Instant,
        cfg: &Config,
    ) -> bool {
        let o = &s.local.odom;
        let horizon = (cfg.bucket.deposit_backoff_dist_mm - backed).max(0.)
            + o.reverse_braking_mm(
                cfg.chassis.brake_decel_mm_s2,
                cfg.chassis.brake_lookahead_ms,
            );
        let pose = o.pose();
        let end = pose.project(Point::polar(-horizon, 0.));
        let scene = Scene::build(s, &self.memory, now, 0, cfg);
        self.stamp
            .is_some_and(|frame| !Spatial::expired(frame, now))
            && self.epoch == Some(s.local.resets)
            && !scene.unknown
            && s.alignment == Alignment::Ok
            && s.quality == Quality::Good
            && s.local.quality(now, cfg) == Quality::Good
            && scene.court.fits(end, scene.margin)
            && clearance(end, cfg.planner.arena_bounds_mm).is_none_or(|gap| gap >= scene.margin)
            && !scene.discs.iter().any(|d| {
                let (fraction, gap) = segment_distance(pose.position, end, d.center);
                fraction > 0. && gap <= d.radius
            })
    }

    pub(in crate::robot) fn observe(
        &mut self,
        s: &mut Spatial,
        input: Sightings<'_>,
        raw: &[Detection],
        now: Instant,
        cfg: &Config,
    ) {
        let epoch = *self.epoch.get_or_insert(s.local.resets);
        if epoch != s.local.resets {
            eprintln!(
                "[p3-quality] seq={} epoch={} previous={} reset={:?} action=rebuild",
                input.stamp.sequence, s.local.resets, epoch, s.local.last_reset
            );
            // Drift renewal retains wheel coordinates. Old objects can only
            // veto a manoeuvre, never authorize a target in the new epoch.
            let continuous = s.local.last_reset == ResetCause::Drift
                && s.local.resets == epoch.saturating_add(1);
            self.memory.renew(continuous, now, cfg);
            self.group = Default::default();
            self.next_trip();
            if cfg.race_recovery && !continuous {
                // The initial axle no longer defines the field. In race mode,
                // stop geometric planning until a surveyed origin is restored.
                self.memory.court = Court::Lost;
                self.opening.done = true;
                self.problem = "";
                self.since = None;
                eprintln!("[p3-race] court origin lost, stopping geometric planning");
            } else if !self.opening.done && self.opening.start.is_some() && !continuous {
                self.problem = "p3_opening_origin_lost";
            }
            self.epoch = Some(s.local.resets);
        }
        self.stamp = Some(input.stamp);
        self.memory.observe(s, input, raw, now, cfg);
    }

    pub(in crate::robot) fn stale(&mut self, s: &Spatial, now: Instant) -> bool {
        self.report("p3_stale_image", s, now);
        now.saturating_duration_since(*self.since.get_or_insert(now)) > Duration::from_secs(3)
    }

    fn report(&mut self, issue: &'static str, s: &Spatial, now: Instant) {
        if self.problem != issue {
            eprintln!("[p3-quality] seq={} reason={issue} observed={:?} alignment={:?} error_mm={:.1} error_deg={:.2} epoch={} reset={:?} duration_ms={}",
                self.stamp.map_or(0,|f|f.sequence),s.quality,s.alignment,s.local.error_mm,s.local.error_deg,
                s.local.resets,s.local.last_reset,self.since.map_or(0,|t|now.saturating_duration_since(t).as_millis()));
            self.problem = issue;
        }
    }

    pub(super) fn ready(
        &mut self,
        s: &mut Spatial,
        encoder: bool,
        now: Instant,
        cfg: &Config,
    ) -> Result<bool, &'static str> {
        if self.problem == "p3_opening_origin_lost" {
            return Err(self.problem);
        }
        if self.memory.court == Court::Lost {
            return Err("p3_court_origin_lost");
        }
        let drift = s.local.error_mm > cfg.localization.max_pose_error_mm * 0.68
            || s.local.error_deg > cfg.localization.max_heading_error_deg * 0.68;
        let issue = if !encoder {
            "p3_encoder_link"
        } else if self.stamp.is_none_or(|f| Spatial::expired(f, now))
            || s.alignment == Alignment::StaleImage
        {
            "p3_stale_image"
        } else if !s
            .local
            .odom
            .has_fresh_velocity(now, Duration::from_millis(125))
        {
            "p3_encoder_age"
        } else if drift {
            "p3_drift"
        } else if s.alignment != Alignment::Ok {
            "p3_pose_alignment"
        } else if s.quality != Quality::Good || s.local.quality(now, cfg) != Quality::Good {
            "p3_pose_history"
        } else {
            "ready"
        };
        self.report(issue, s, now);
        if issue == "ready" {
            self.since = None;
            return Ok(true);
        }
        self.opening.samples = 0;
        let since = *self.since.get_or_insert(now);
        let elapsed = now.saturating_duration_since(since);
        let rebase = (issue == "p3_drift" && elapsed > Duration::from_millis(420))
            || (issue == "p3_pose_history"
                && s.quality == Quality::Limited
                && elapsed > Duration::from_millis(700));
        if rebase && stationary(s, since, now, cfg) {
            s.local.rebase_drift();
            s.forget();
            self.report("p3_drift_rebuild", s, now);
        }
        if elapsed > Duration::from_secs(3) {
            return Err(issue);
        }
        Ok(false)
    }

    // When all known pairs fail, take a stopped look at the uncertain
    // obstruction. This is also the only use of an unconfirmed weak bearing.
    // Two distinct directions per trip; no translation, no second opening.
    pub(super) fn review_heading(
        &self,
        s: &Spatial,
        scene: &Scene,
        now: Instant,
        cfg: &Config,
        weak_only: bool,
    ) -> Option<f32> {
        if self.reviewed.iter().all(Option::is_some) {
            return None;
        }
        if scene.unknown || !scene.turn_clear(cfg) {
            return None;
        }
        let pose = scene.pose;
        let fresh = |yaw: f32| {
            self.reviewed
                .iter()
                .flatten()
                .all(|prior| wrap_angle(yaw - *prior).abs() > 0.38)
        };
        let weak = self
            .memory
            .hints
            .iter()
            .flatten()
            .filter(|h| {
                h.hits >= 3
                    && now.saturating_duration_since(h.seen) <= Duration::from_secs(12)
                    && !h
                        .mapped
                        .and_then(|id| s.world.get(id))
                        .is_some_and(|o| o.eligible(now, cfg))
            })
            .map(|h| (pose.position.bearing(h.center), h.error))
            .filter(|(yaw, _)| fresh(*yaw));
        let objects = s
            .world
            .objects()
            .filter(|o| {
                !weak_only
                    && !matches!(
                        o.state,
                        State::Deposited | State::PendingGrab | State::Carried
                    )
            })
            .map(|o| {
                (
                    pose.position.bearing(o.position),
                    o.uncertainty(now) + if o.kind == Kind::Ball { 250. } else { 0. },
                )
            })
            .filter(|(yaw, _)| fresh(*yaw));
        let (heading, _) = weak.chain(objects).max_by(|a, b| a.1.total_cmp(&b.1))?;
        Some(heading)
    }

    pub(super) fn reserve_review_heading(&mut self, heading: f32) -> bool {
        let Some(slot) = self.reviewed.iter().position(Option::is_none) else {
            return false;
        };
        self.reviewed[slot] = Some(heading);
        true
    }

    fn start_review(
        &mut self,
        s: &Spatial,
        scene: &Scene,
        now: Instant,
        cfg: &Config,
        weak_only: bool,
    ) -> bool {
        let Some(heading) = self.review_heading(s, scene, now, cfg, weak_only) else {
            return false;
        };
        if !self.reserve_review_heading(heading) {
            return false;
        }
        let slot = self
            .reviewed
            .iter()
            .position(|value| *value == Some(heading))
            .unwrap_or(0);
        let pose = scene.pose;
        self.review = Some(Review {
            heading,
            started: now,
            brake: None,
            samples: 0,
            sequence: 0,
        });
        self.waiting = None;
        self.retry = None;
        eprintln!(
            "[p3-review] index={slot} weak_only={weak_only} relative_deg={:.1}",
            wrap_angle(heading - pose.heading).to_degrees()
        );
        true
    }

    pub(super) fn choose_ball(
        &mut self,
        s: &mut Spatial,
        dets: &[Detection],
        near: bool,
        now: Instant,
        cfg: &Config,
    ) -> Result<Guidance, &'static str> {
        let stamp = self.stamp.ok_or("p3_no_frame")?;
        let scene = Scene::build(
            s,
            &self.memory,
            now,
            super::super::image_age_ms(stamp, cfg),
            cfg,
        );
        if !self.opening.done {
            let (command, photo) =
                self.opening
                    .step(s, stamp, self.memory.reds().any(|r| r.confirmed), now, cfg)?;
            if matches!(command, Guidance::Rotate(_)) {
                if scene.unknown {
                    s.reason = "p3_opening_review";
                    return Ok(Guidance::Hold);
                }
                if !scene.turn_clear(cfg) {
                    return Err("p3_opening_blocked");
                }
            }
            self.photo = photo;
            s.reason = if self.opening.done {
                "p3_opening_done"
            } else {
                "p3_opening"
            };
            return Ok(command);
        }
        let pose = scene.pose;
        if let Some(view) = &mut self.review {
            if near || now.saturating_duration_since(view.started) > Duration::from_secs(4) {
                self.review = None;
                s.reason = "p3_review_end";
                return Ok(Guidance::Hold);
            }
            let error = wrap_angle(view.heading - pose.heading);
            let command = turn(error, s.local.odom.omega_rad_s, cfg);
            s.reason = "p3_review_turn";
            if command != Guidance::Hold {
                view.samples = 0;
                view.brake = None;
                if scene.unknown || !scene.turn_clear(cfg) {
                    s.reason = "p3_review_blocked";
                    return Ok(Guidance::Hold);
                }
                return Ok(command);
            }
            let brake = *view.brake.get_or_insert(now);
            s.reason = "p3_review_observe";
            if error.abs() < 0.07
                && stamp.sequence > view.sequence
                && after_brake(s, stamp, brake, now, cfg)
            {
                view.sequence = stamp.sequence;
                view.samples += 1;
                if view.samples >= 8 {
                    self.photo = Some("review");
                    self.review = None;
                }
            }
            return Ok(Guidance::Hold);
        }
        let locked = self
            .pair
            .and_then(|pair| s.world.get(pair.ball))
            .filter(|o| {
                s.plan.locked == Some(o.id)
                    && (o.eligible(now, cfg)
                        || (o.visible()
                            && matches!(o.state, State::Selected | State::Approaching)
                            && o.source.and_then(|i| dets.get(i)).is_some_and(|d| {
                                d.cls == 0 && d.score >= cfg.world_map.min_confidence
                            })))
            });
        if locked.is_none() {
            if near {
                s.reason = "p3_pick_lost";
                if now.saturating_duration_since(*self.waiting.get_or_insert(now))
                    > Duration::from_millis(900)
                {
                    return Err("p3_pick_reacquire_timeout");
                }
                return Ok(Guidance::Hold);
            }
            if self.pair.is_some() {
                s.end_selection();
                self.next_trip();
            }
            let has_ball = s
                .world
                .objects()
                .any(|b| b.kind == Kind::Ball && b.eligible(now, cfg));
            let candidate = dets.iter().any(|o| o.cls == 0);
            let since = *self.waiting.get_or_insert(now);
            let elapsed = now.saturating_duration_since(since);
            if !has_ball && (!candidate || elapsed > Duration::from_millis(650)) {
                if self.start_review(s, &scene, now, cfg, true) {
                    s.reason = "p3_review_weak";
                    return Ok(Guidance::Hold);
                }
                if !scene.turn_clear(cfg) || scene.unknown {
                    s.reason = "p3_rescan_blocked";
                    if elapsed > Duration::from_secs(3) {
                        return Err("p3_rescan_blocked");
                    }
                    return Ok(Guidance::Hold);
                }
                self.waiting = None;
                s.reason = "p3_rescan";
                return Ok(Guidance::Search);
            }
            s.reason = "p3_plan_stop";
            if elapsed > Duration::from_secs(4) {
                return Err("p3_no_feasible_pair");
            }
            if !has_ball
                || !after_brake(s, stamp, since, now, cfg)
                || self.retry.is_some_and(|t| now < t)
            {
                return Ok(Guidance::Hold);
            }
            self.retry = Some(now + Duration::from_millis(330));
            let Some(pair) = self
                .group
                .choose(s, &self.memory, &scene, now, cfg, stamp.sequence)
            else {
                s.reason = "p3_path_review";
                if elapsed >= Duration::from_millis(400) {
                    self.start_review(s, &scene, now, cfg, false);
                }
                return Ok(Guidance::Hold);
            };
            self.pair = Some(pair);
            self.retry = None;
            self.waiting = None;
            s.end_selection();
            s.plan.force_target(pair.ball);
            s.world.change(pair.ball).unwrap().state = State::Selected;
            s.reason = "p3_selected";
            // The global solve runs with the brake engaged. Consume a new
            // image after it, even if the TPU frame was still within budget.
            return Ok(Guidance::Hold);
        }
        let item = locked.unwrap();
        let id = item.id;
        let mut target = crate::planner::Planner::target(item, &s.world, pose, now, cfg);
        // When ranging more than one object the original indices must remain
        // unambiguous, especially near the gripper.
        target.source = target
            .source
            .filter(|i| dets.get(*i).is_some_and(|d| d.cls == 0));
        s.target = Some(target);
        if scene
            .blocker(pose.position, item.position, Some(id))
            .is_some()
            || scene.unknown
        {
            s.reason = "p3_pickup_blocked";
            if now.saturating_duration_since(*self.waiting.get_or_insert(now))
                > Duration::from_millis(450)
            {
                s.end_selection();
                self.pair = None;
            }
            return Ok(Guidance::Hold);
        }
        if near && target.source.is_none() {
            // Hold on a fresh view when the range is already in pickup reach.
            // If it cannot be reacquired, release the stale ID and replan only
            // after the surrounding turn clearance has been checked.
            let since = *self.waiting.get_or_insert(now);
            if now.saturating_duration_since(since) > Duration::from_millis(900) {
                return Err(if scene.turn_clear(cfg) && !scene.unknown {
                    "p3_pick_reacquire_timeout"
                } else {
                    "p3_pick_reacquire_blocked"
                });
            }
            s.reason = "p3_pick_lost";
            return Ok(Guidance::Hold);
        }
        self.waiting = None;
        let command =
            s.nav
                .guide_with_world(target, pose, &s.world, s.local.odom.omega_rad_s, now, cfg);
        if let Some(lost) = s.nav.lost.take() {
            s.world.lose_target(lost);
            s.end_selection();
            self.next_trip();
            s.reason = "p3_unseen";
            return Ok(Guidance::Hold);
        }
        if matches!(command, Guidance::Rotate(_)) && !scene.turn_clear(cfg) {
            return Err("p3_pick_turn_blocked");
        }
        s.reason = if matches!(command, Guidance::Visual(_)) {
            "p3_pick_visual"
        } else {
            "p3_pick_turn"
        };
        Ok(command)
    }
}

pub(in crate::robot) fn ball_command(
    robot: &mut RobotState,
    motor: &mut Motor,
    dets: &[Detection],
    near: bool,
    now: Instant,
    cfg: &Config,
) -> Guidance {
    let s = &mut robot.spatial;
    let m = &mut robot.mission;
    let scanning = m.scanning();
    let result = match m.ready(s, motor.encoder_healthy(), now, cfg) {
        Ok(true) => m.choose_ball(s, dets, near, now, cfg),
        Ok(false) => {
            s.reason = m.problem;
            Ok(Guidance::Hold)
        }
        Err(e) => Err(e),
    };
    if scanning
        || (cfg.race_recovery
            && robot.scan.active()
            && (!matches!(result, Ok(Guidance::Search)) || m.surveying()))
    {
        // Interrupted turns/reviews must not join two partial sweeps.
        robot.scan = field::Scan::default();
    }
    let command = match result {
        Ok(cmd) if !m.stamp.is_some_and(|v| Spatial::expired(v, Instant::now())) => cmd,
        Ok(_) => {
            s.reason = "p3_stale_image";
            Guidance::Hold
        }
        Err(reason) => {
            robot.field_abort = Some(reason);
            s.reason = reason;
            Guidance::Hold
        }
    };
    s.guidance = command;
    robot.action = s.reason;
    command
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geometry::Measurement, world_map::Observation};

    #[test]
    fn opening_stops_at_right_90_with_or_without_red_and_never_repeats() {
        let cfg: Config = toml::from_str(include_str!("../../../profiles/09-p3.toml")).unwrap();
        for has_red in [false, true] {
            let mut s = Spatial::default();
            let mut m = Mission::default();
            let mut now = Instant::now();
            let mut sequence = 0;
            let mut labels = Vec::new();
            for (index, heading) in HEADINGS.into_iter().enumerate() {
                for sample in 0..=9 {
                    sequence += 1;
                    now += Duration::from_millis(50);
                    s.local.odom.theta_rad = (heading as f32).to_radians();
                    s.local.sample((0, 0), now, false, &cfg);
                    let stamp = Stamp {
                        sequence,
                        requested: now,
                        delivered: now,
                    };
                    assert!(!m.opening.done);
                    let (cmd, photo) = m.opening.step(&s, stamp, has_red, now, &cfg).unwrap();
                    assert_eq!(cmd, Guidance::Hold);
                    if let Some(photo) = photo {
                        assert_eq!(sample, 9);
                        labels.push(photo);
                    }
                }
                if let Some(next) = HEADINGS.get(index + 1) {
                    sequence += 1;
                    now += Duration::from_millis(60);
                    s.local.sample((0, 0), now, false, &cfg);
                    let stamp = Stamp {
                        sequence,
                        requested: now,
                        delivered: now,
                    };
                    let command = m.opening.step(&s, stamp, has_red, now, &cfg).unwrap().0;
                    let yaw = m.opening.start.unwrap().1;
                    let error =
                        wrap_angle(yaw + (*next as f32).to_radians() - s.local.odom.pose().heading);
                    assert!(
                        matches!(command, Guidance::Rotate(speed) if (speed < 0) == (error > 0.)),
                        "after {heading}°, next {next}°, error {error:.3}, command {command:?}"
                    );
                }
                if !m.opening.done {
                    assert_eq!(m.opening.index, index + 1);
                }
            }
            assert_eq!(
                labels,
                [
                    "front",
                    "left45",
                    "left90",
                    "left45-return",
                    "front-return",
                    "right45",
                    "right90"
                ]
            );
            m.next_trip();
            assert!(!m.scanning());
        }
    }
    #[test]
    fn live_ball_cannot_interrupt_startup() {
        let cfg: Config = toml::from_str(include_str!("../../../profiles/09-p3.toml")).unwrap();
        let mut s = Spatial::default();
        let mut m = Mission::default();
        let mut now = Instant::now();
        let visible = [Detection {
            bbox: crate::detector::Box2d {
                x: 330.,
                y: 191.,
                w: 30.,
                h: 30.,
            },
            score: 0.9,
            ..Default::default()
        }];
        for sequence in 1..=8 {
            now += Duration::from_millis(50);
            s.local.sample((0, 0), now, false, &cfg);
            let stamp = Stamp {
                sequence,
                requested: now,
                delivered: now,
            };
            m.stamp = Some(stamp);
            let command = m.choose_ball(&mut s, &visible, false, now, &cfg).unwrap();
            assert!(matches!(command, Guidance::Hold | Guidance::Rotate(_)));
            assert!(m.pair.is_none() && s.plan.locked.is_none());
        }
    }

    #[test]
    fn nearby_lost_ball_holds_for_reacquisition_then_aborts_without_searching() {
        let cfg: Config = toml::from_str(include_str!("../../../profiles/09-p3.toml")).unwrap();
        let start = Instant::now();
        let mut s = Spatial::default();
        s.local.sample((0, 0), start, false, &cfg);
        let observation = Observation {
            measurement: Measurement {
                local: Point::polar(150., 0.),
                confidence: 0.92,
                error_mm: 25.,
            },
            width: 40.,
            source: 0,
        };
        s.world.begin_frame(start, &cfg);
        s.world
            .observe(Kind::Ball, &[observation], Pose::default(), start, &cfg);
        let id = s.world.objects().next().unwrap().id;
        s.plan.force_target(id);
        let target = s.world.change(id).unwrap();
        target.state = State::Lost;
        target.source = None;
        let mut mission = Mission::default();
        mission.opening.done = true;
        mission.pair = Some(plan::Pair {
            ball: id,
            ..Default::default()
        });
        for (seq, advance) in [(1, 0), (2, 950)] {
            let now = start + Duration::from_millis(advance);
            let stamp = Stamp {
                sequence: seq,
                requested: now,
                delivered: now,
            };
            mission.stamp = Some(stamp);
            if seq == 1 {
                assert_eq!(
                    mission.choose_ball(&mut s, &[], true, now, &cfg).unwrap(),
                    Guidance::Hold
                );
                assert_eq!(s.reason, "p3_pick_lost");
            } else {
                assert_eq!(
                    mission.choose_ball(&mut s, &[], true, now, &cfg),
                    Err("p3_pick_reacquire_timeout")
                );
            }
        }
    }

    #[test]
    fn retreat_scene_is_refreshed_before_reverse_and_near_completion() {
        use crate::bucket::BucketPhase;

        let cfg: Config = toml::from_str(include_str!("../../../profiles/09-p3.toml")).unwrap();
        let now = Instant::now();
        let mut mission = Mission::default();
        let release = BucketPhase::DepositRelease {
            until: now + Duration::from_secs(2),
        };
        assert_eq!(mission.exit_view(release, 0., now, &cfg), Some("deposit"));
        assert_eq!(mission.exit_view(release, 0., now, &cfg), None);

        let retreat = BucketPhase::Backoff {
            until: now + Duration::from_secs(1),
        };
        assert_eq!(mission.exit_view(retreat, 0., now, &cfg), Some("retreat"));
        assert_eq!(
            mission.exit_view(retreat, 0., now + Duration::from_millis(89), &cfg),
            None
        );
        assert_eq!(
            mission.exit_view(retreat, 0., now + Duration::from_millis(90), &cfg),
            Some("retreat")
        );
        assert_eq!(
            mission.exit_view(
                retreat,
                cfg.bucket.deposit_backoff_dist_mm - 40.,
                now + Duration::from_millis(180),
                &cfg
            ),
            Some("retreat")
        );
        assert_eq!(
            mission.exit_view(
                BucketPhase::Backoff {
                    until: now + Duration::from_millis(400)
                },
                cfg.bucket.deposit_backoff_dist_mm - 1.,
                now + Duration::from_millis(270),
                &cfg
            ),
            Some("retreat")
        );
        assert_eq!(
            mission.exit_view(
                retreat,
                cfg.bucket.deposit_backoff_dist_mm,
                now + Duration::from_millis(380),
                &cfg
            ),
            None
        );
        assert_eq!(
            mission.exit_view(retreat, 100., now + Duration::from_secs(1), &cfg),
            None
        );
        let stamp = Stamp {
            sequence: 1,
            requested: now,
            delivered: now + Duration::from_millis(40),
        };
        let credit: Duration = (0..30)
            .map(|_| mission.retreat_captured(stamp, now + Duration::from_millis(58)))
            .sum();
        assert_eq!(credit, Duration::from_secs(1));
    }
}
