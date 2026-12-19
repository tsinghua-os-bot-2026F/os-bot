use super::*;
use crate::{bucket::BucketResult, frame_feed::Stamp};

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Search {
    started: Option<Instant>,
    previous: Option<f32>,
    travel: f32,
    aim: Option<f32>,
    phase: usize,
    brake: Option<Instant>,
    key: Option<u32>,
    checking: Option<(u32, Instant, u64, u8)>,
    pub tracking: Option<u32>,
    last: Option<Instant>,
    progress: Option<(Instant, f32)>,
    pub reason: &'static str,
}

impl Search {
    pub fn degrees(&self) -> f32 {
        self.travel.to_degrees()
    }
    pub fn begin(
        &mut self,
        s: &mut Spatial,
        mem: &Memory,
        pair: Option<plan::Pair>,
        now: Instant,
        cfg: &Config,
    ) {
        let pose = s.local.odom.pose();
        let planned = pair
            .and_then(|p| p.bucket)
            .and_then(|id| s.world.get(id))
            .filter(|o| {
                o.kind == Kind::Bucket && o.eligible(now, cfg) && mem.court.corner(o.position)
            });
        let direction = pair
            .and_then(|p| p.key)
            .and_then(|k| mem.by_key(k))
            .filter(|r| r.confirmed);
        let nearest = s
            .world
            .objects()
            .filter(|o| o.kind == Kind::Bucket && o.eligible(now, cfg))
            .filter(|o| mem.court.corner(o.position))
            .min_by(|a, b| {
                pose.position
                    .distance(a.position)
                    .total_cmp(&pose.position.distance(b.position))
            });
        let bucket = planned
            .or_else(|| direction.and_then(|r| r.coordinate(s, now, cfg)))
            .or_else(|| if direction.is_none() { nearest } else { None });
        let landmark = match bucket {
            Some(b) => mem.mapped(b.id),
            None => direction.or_else(|| mem.reds().filter(|r| r.confirmed).max_by_key(|r| r.seen)),
        };
        let bearing = bucket
            .map(|b| pose.relative(b.position).1)
            .or_else(|| landmark.map(|r| r.direction(pose, s, now, cfg)));
        let id = bucket.map(|o| o.id);
        self.key = landmark.map(|r| r.key);
        self.aim = bearing.map(|b| wrap_angle(pose.heading + b));
        self.started = Some(now);
        self.previous = Some(pose.heading);
        self.phase = if self.aim.is_some() { 0 } else { 3 };
        s.end_selection();
        if let Some(id) = id {
            s.plan.force_target(id);
        }
        eprintln!(
            "[p3-seek] bucket={id:?} red={:?} pose={pose:?} relative_deg={:?} travel_deg={:.2}",
            self.key,
            bearing.map(f32::to_degrees),
            self.travel.to_degrees()
        );
    }

    pub fn restart(&mut self) {
        *self = Self {
            travel: self.travel,
            ..Default::default()
        };
    }

    fn integrate(&mut self, yaw: f32) {
        if let Some(prev) = self.previous.replace(yaw) {
            self.travel += wrap_angle(yaw - prev).abs();
        }
    }

    fn sweep(
        &mut self,
        s: &Spatial,
        stamp: Stamp,
        now: Instant,
        cfg: &Config,
    ) -> Result<Guidance, &'static str> {
        let pose = s.local.odom.pose();
        let omega = s.local.odom.omega_rad_s;
        let elapsed = now.saturating_duration_since(self.started.unwrap_or(now));
        if self.travel >= std::f32::consts::TAU - 0.055
            || elapsed >= Duration::from_millis(cfg.navigation.max_scan_ms)
        {
            self.reason = "p3_full_turn_review";
            if now.saturating_duration_since(*self.brake.get_or_insert(now))
                >= Duration::from_millis(850)
            {
                return Err("p3_bucket_not_confirmed");
            }
            return Ok(Guidance::Hold);
        }
        if self.phase < 3 {
            let wanted = self.aim.unwrap_or(pose.heading) + [0., 0.31, -0.31][self.phase];
            let angle = wrap_angle(wanted - pose.heading);
            let cmd = mission::turn(angle, omega, cfg);
            self.reason = if self.phase == 0 {
                "p3_to_bucket"
            } else {
                "p3_local_sweep"
            };
            if cmd == Guidance::Hold {
                let since = *self.brake.get_or_insert(now);
                if mission::after_brake(s, stamp, since, now, cfg)
                    && now.saturating_duration_since(since) >= SETTLE
                {
                    self.phase += 1;
                    self.brake = None;
                }
            } else {
                self.brake = None;
            }
            return Ok(cmd);
        }
        self.reason = "p3_sweep";
        self.brake = None;
        // Continue in the direction of the last local sweep.
        Ok(Guidance::Rotate(cfg.bucket.search_speed))
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "The search state machine consumes the current frame, bucket track and control state"
    )]
    pub fn command(
        &mut self,
        s: &mut Spatial,
        mission: &Mission,
        input: Sightings<'_>,
        previous: Option<BucketResult>,
        near: bool,
        now: Instant,
        cfg: &Config,
    ) -> Result<Guidance, &'static str> {
        let mem = &mission.memory;
        if self.started.is_none() {
            self.begin(s, mem, mission.pair, now, cfg);
        }
        let pose = s.local.odom.pose();
        self.integrate(pose.heading);
        let locked = s
            .plan
            .locked
            .and_then(|id| s.world.get(id))
            .filter(|o| o.kind == Kind::Bucket && o.eligible(now, cfg));
        s.target = locked.map(|o| crate::planner::Planner::target(o, &s.world, pose, now, cfg));
        if self.phase == 0 && self.tracking.is_none() {
            if let Some(t) = s.target {
                self.aim = Some(pose.position.bearing(t.position));
            }
        }
        let boxes = input.buckets.unwrap_or_default();
        let matching = |b: BucketResult| {
            previous.is_some_and(|p| {
                b.w * 2 >= p.w
                    && b.w <= p.w * 2
                    && crate::detector::cal_iou(p.bounds(), b.bounds()) > 0.28
            })
        };
        let unique = boxes.iter().filter(|b| matching(**b)).count() == 1;
        if self.tracking.is_some() {
            if let Some((i, b)) = boxes.iter().enumerate().find(|(i, b)| {
                let Some(red) = mem.visible(*i) else {
                    return false;
                };
                // Pixel overlap alone cannot move the lock to another bucket.
                // A re-associated component must pass stopped verification.
                Some(red.key) == self.tracking
                    && !red.id.zip(s.plan.locked).is_some_and(|(a, b)| a != b)
                    && (previous.is_none() || (unique && matching(**b)))
            }) {
                self.last = Some(now);
                self.reason = "p3_bucket_visual";
                if let Some(r) = mem.visible(i) {
                    self.tracking = Some(r.key);
                    // Upgrade a visual track only after range and identity have
                    // both been confirmed on the same component.
                    if let Some(t) = r.coordinate(s, now, cfg).filter(|o| o.source == Some(i)) {
                        if locked.is_none() {
                            let target =
                                crate::planner::Planner::target(t, &s.world, pose, now, cfg);
                            s.end_selection();
                            s.plan.force_target(target.id);
                            s.target = Some(target);
                        }
                    }
                }
                // A stationary red patch or a steering loop cannot keep the
                // loaded vehicle running indefinitely.
                let (time, area) = *self.progress.get_or_insert((now, b.area_ratio));
                if b.area_ratio > area * 1.16 + 0.002 {
                    self.progress = Some((now, b.area_ratio));
                } else if now.saturating_duration_since(time) > Duration::from_secs(9) {
                    return Err("p3_bucket_no_progress");
                }
                return Ok(Guidance::Visual(i));
            }
            self.reason = "p3_bucket_lost";
            let gap = now.saturating_duration_since(self.last.unwrap_or(now));
            if near && gap > Duration::from_secs(2) {
                return Err("p3_rim_lost");
            }
            if near || gap < Duration::from_millis(330) {
                return Ok(Guidance::Hold);
            }
            self.tracking = None;
            self.progress = None;
            self.checking = None;
            self.brake = None;
            self.phase = 1;
            self.aim = Some(pose.heading);
        }
        let best = mem
            .reds()
            .filter(|r| r.source.is_some())
            .min_by_key(|r| {
                let wanted = Some(r.key) == self.key || (r.id.is_some() && r.id == s.plan.locked);
                (
                    !wanted,
                    !r.confirmed,
                    std::cmp::Reverse(r.streak),
                    r.last.cx.abs_diff(input.frame.width / 2),
                )
            })
            .copied();
        let elapsed = now.saturating_duration_since(self.started.unwrap_or(now));
        if elapsed > Duration::from_millis(cfg.navigation.max_scan_ms + 2200) {
            return Err("p3_search_deadline");
        }
        if let Some(r) = best {
            let same = self.key == Some(r.key) || (r.id.is_some() && r.id == s.plan.locked);
            let predicted = self
                .aim
                .map(|yaw| wrap_angle(yaw - r.yaw).abs())
                .unwrap_or(0.);
            let designated = same
                || self.phase >= 3
                || self.aim.is_none()
                || (predicted < 0.57 && !r.id.zip(s.plan.locked).is_some_and(|(a, b)| a != b));
            let b = r.last;
            let full = b.x > 2 && b.x + b.w < input.frame.width - 2;
            let capped = self.travel >= std::f32::consts::TAU - 0.055;
            if designated && !full && !near && !capped && b.w < input.frame.width * 3 / 4 {
                self.checking = None;
                self.reason = "p3_center_red";
                let angle = memory::bearing(b, input.frame.width, cfg);
                // This red-centering branch used to bypass `sweep`'s full-turn
                // limit. A clipped candidate could therefore command turns
                // indefinitely while encoder drift accumulated.
                if self.travel < std::f32::consts::TAU - 0.055 {
                    return Ok(Guidance::Rotate(if angle > 0. {
                        -cfg.navigation.scan_speed
                    } else {
                        cfg.navigation.scan_speed
                    }));
                }
            }
            if designated && (full || r.confirmed) && (r.streak >= 2 || r.confirmed || capped) {
                self.reason = "p3_red_review";
                let (key, since, mut last, mut count) = self
                    .checking
                    .filter(|v| v.0 == r.key)
                    .unwrap_or((r.key, now, 0, 0));
                if mission::after_brake(s, input.stamp, since, now, cfg)
                    && last != input.stamp.sequence
                {
                    last = input.stamp.sequence;
                    count += 1;
                }
                self.checking = Some((key, since, last, count));
                if count >= 3 && r.confirmed && r.streak >= 3 {
                    let id = r.coordinate(s, now, cfg).map(|b| b.id);
                    if id != s.plan.locked {
                        s.end_selection();
                        if let Some(id) = id {
                            s.plan.force_target(id);
                        }
                    }
                    s.target = r
                        .coordinate(s, now, cfg)
                        .map(|o| crate::planner::Planner::target(o, &s.world, pose, now, cfg));
                    self.tracking = Some(key);
                    self.last = Some(now);
                    self.reason = "p3_red_confirmed";
                    eprintln!("[p3-seek] seq={} verified={key} map={id:?} stopped_frames={count} travel_deg={:.1}",
                        input.stamp.sequence,self.travel.to_degrees());
                    return Ok(Guidance::Visual(r.source.unwrap()));
                }
                return Ok(Guidance::Hold);
            }
        }
        self.checking = None;
        let mut cmd = self.sweep(s, input.stamp, now, cfg)?;
        if let (Some(_), Guidance::Rotate(speed)) = (best, cmd) {
            cmd = Guidance::Rotate(speed.signum() * cfg.navigation.scan_speed);
        }
        Ok(cmd)
    }
}
