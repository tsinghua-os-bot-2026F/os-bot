use super::*;
use crate::{
    bucket::BucketResult,
    detector::Detection,
    world_map::{BALLS, BUCKETS},
};

/// An angular observation can steer a search. Only a separately confirmed
/// world id can authorize a geometric route or a detour.
#[derive(Clone, Copy, Debug)]
pub(super) struct Red {
    pub key: u32,
    pub id: Option<Id>,
    pub last: BucketResult,
    pub seen: Instant,
    pub origin: Point,
    pub yaw: f32,
    pub width_ratio: f32,
    pub streak: u16,
    pub sequence: u64,
    pub confirmed: bool,
    pub source: Option<usize>,
    pub anchor: Option<(Point, f32, Instant, i32)>,
}

impl Red {
    pub fn coordinate<'a>(&self, s: &'a Spatial, now: Instant, cfg: &Config) -> Option<&'a Object> {
        self.id
            .and_then(|id| s.world.get(id))
            .filter(|b| b.kind == Kind::Bucket && b.eligible(now, cfg))
    }

    pub fn direction(&self, pose: Pose, s: &Spatial, now: Instant, cfg: &Config) -> f32 {
        if let Some(b) = self.coordinate(s, now, cfg) {
            return pose.relative(b.position).1;
        }
        // Width gives an approximate parallax correction only. Never publish
        // this projection as an object, or use it to authorize translation.
        if self.width_ratio > 0. {
            let rough = (cfg.camera.fx * cfg.camera.bucket_diameter_mm
                / (self.width_ratio * cfg.camera.image_width))
                .clamp(350., 4200.);
            let guess = Pose {
                position: self.origin,
                heading: self.yaw,
            }
            .project(Point::polar(rough, 0.));
            if pose.position.distance(guess) > 300. {
                return pose.relative(guess).1;
            }
        }
        wrap_angle(self.yaw - pose.heading)
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Hint {
    pub center: Point,
    pub error: f32,
    pub width: f32,
    pub seen: Instant,
    pub hits: u16,
    pub mapped: Option<Id>,
    pub source: Option<usize>,
    pub strong: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Memory {
    pub court: Court,
    reds: [Option<Red>; BUCKETS],
    pub hints: [Option<Hint>; BALLS],
    next_key: u32,
    first: Option<Instant>,
    previous_seq: Option<u64>,
    pub contact: Option<(Id, Point, Instant)>,
    pub unknown: bool,
}

pub(super) fn bearing(b: BucketResult, w: i32, cfg: &Config) -> f32 {
    let c = cfg.camera;
    c.yaw_deg.to_radians() + ((c.cx - b.cx as f32 * c.image_width / w.max(1) as f32) / c.fx).atan()
}

impl Memory {
    // Only a single drift renewal guarantees the same wheel coordinate frame.
    // A bearing may seed a search, but must not revive an old ID or certify a
    // direction as clear. No evidence crosses an encoder reset.
    pub fn renew(&mut self, continuous: bool, now: Instant, cfg: &Config) {
        let old = *self;
        *self = Self {
            court: if continuous || old.court == Court::Off {
                old.court
            } else {
                Court::Lost
            },
            next_key: old.next_key,
            first: old.first,
            ..Default::default()
        };
        if !continuous {
            return;
        }
        self.hints = old.hints;
        for h in self.hints.iter_mut().flatten() {
            h.mapped = None;
            h.source = None;
            h.error += 45.;
        }
        for (slot, old) in self.reds.iter_mut().zip(old.reds) {
            if let Some(r) = old.filter(|r| {
                r.confirmed
                    && now.saturating_duration_since(r.seen)
                        < Duration::from_secs(cfg.world_map.bucket_memory_sec)
            }) {
                *slot = Some(Red {
                    id: None,
                    anchor: None,
                    source: None,
                    streak: 0,
                    ..r
                });
            }
        }
        eprintln!(
            "[p3-red] drift_bearings={} coordinates=0",
            self.reds().count()
        );
    }

    // A completed, stationary release provides a local observation of the
    // rim. Do not apply accumulated global yaw/position error twice when
    // deciding whether the robot has backed far enough to pivot away.
    pub(in crate::robot) fn release(
        &mut self,
        s: &Spatial,
        stopped: bool,
        now: Instant,
        cfg: &Config,
    ) {
        self.contact = None;
        if !stopped || s.quality != Quality::Good || s.alignment != Alignment::Ok {
            return;
        }
        let pose = s.local.odom.pose();
        let mut matches = self.reds().filter(|r| {
            r.confirmed
                && r.source.is_some()
                && r.last.area_ratio >= cfg.bucket.area_brake
                && r.streak >= 3
                && now.saturating_duration_since(r.seen) < Duration::from_millis(150)
        });
        let id = matches.next().and_then(|r| r.id);
        if matches.next().is_some() {
            return;
        }
        drop(matches);
        let Some(id) = id.filter(|id| s.plan.locked.is_none_or(|locked| locked == *id)) else {
            return;
        };
        let Some(item) = s.world.get(id) else {
            return;
        };
        let (range, angle) = pose.relative(item.position);
        if item.kind != Kind::Bucket || !(150.0..=620.).contains(&range) || angle.abs() > 0.40 {
            return;
        }
        let center = pose.project(Point::polar(
            cfg.camera.deposit_rim_mm + cfg.camera.bucket_diameter_mm * 0.5,
            0.,
        ));
        self.contact = Some((id, center, now));
        eprintln!("[p3-exit] contact={id} center={center:?} range_mm={range:.0}");
    }

    pub fn reds(&self) -> impl Iterator<Item = &Red> {
        self.reds.iter().flatten()
    }

    pub fn visible(&self, index: usize) -> Option<&Red> {
        self.reds().find(|r| r.source == Some(index))
    }

    pub fn by_key(&self, key: u32) -> Option<&Red> {
        self.reds().find(|r| r.key == key)
    }

    pub fn mapped(&self, id: Id) -> Option<&Red> {
        self.reds()
            .filter(|r| r.id == Some(id))
            .max_by_key(|r| r.seen)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Association compares an observation against time- and pose-dependent tracks"
    )]
    fn associate(
        &self,
        s: &Spatial,
        pose: Pose,
        yaw: f32,
        b: BucketResult,
        id: Option<Id>,
        now: Instant,
        cfg: &Config,
    ) -> Option<usize> {
        let mut best = None;
        let mut cost = f32::INFINITY;
        for (i, r) in self.reds.iter().enumerate() {
            let Some(r) = r else { continue };
            if r.source.is_some() || (id.is_some() && r.id.is_some() && r.id != id) {
                continue;
            }
            let close = pose.position.distance(r.origin) < 160.;
            let predicted = if close {
                r.yaw
            } else {
                pose.heading + r.direction(pose, s, now, cfg)
            };
            let angle = wrap_angle(yaw - predicted).abs();
            let fresh = now.saturating_duration_since(r.seen) <= Duration::from_millis(220);
            let overlap = crate::detector::cal_iou(b.bounds(), r.last.bounds());
            let same = id.is_some() && r.id == id;
            let ratio = b.w as f32 / r.last.w.max(1) as f32;
            // Across a translation the old pixels and raw world yaw are
            // stale. Require agreement in both new bearing and apparent size.
            let revisit = !close && r.confirmed && r.width_ratio > 0. && angle < 0.08 && {
                let k = cfg.camera.fx * cfg.camera.bucket_diameter_mm;
                let center = r
                    .coordinate(s, now, cfg)
                    .map(|o| o.position)
                    .unwrap_or_else(|| {
                        Pose {
                            position: r.origin,
                            heading: r.yaw,
                        }
                        .project(Point::polar(
                            k / (r.width_ratio * cfg.camera.image_width),
                            0.,
                        ))
                    });
                let expected = k / pose.position.distance(center).max(1.);
                (0.67..=1.5).contains(&(b.w as f32 / expected))
            };
            if !same
                && !revisit
                && !(fresh && overlap > 0.18 && angle < 0.32)
                && !(close && angle < 0.16 && (0.35..=2.8).contains(&ratio))
            {
                continue;
            }
            let score = angle + 0.04 * ratio.ln().abs()
                - if fresh { overlap * 0.14 } else { 0. }
                - if same { 1. } else { 0. };
            if score < cost {
                cost = score;
                best = Some(i);
            }
        }
        best
    }

    pub fn observe(
        &mut self,
        s: &mut Spatial,
        input: Sightings<'_>,
        raw: &[Detection],
        now: Instant,
        cfg: &Config,
    ) {
        let seq = input.stamp.sequence;
        let ms = now
            .saturating_duration_since(*self.first.get_or_insert(now))
            .as_millis();
        let previous_seq = self.previous_seq.replace(seq);
        let (w, h) = (input.frame.width, input.frame.height);
        let pose = exposed(s, input, cfg);
        for slot in &mut self.reds {
            if let Some(r) = slot {
                r.source = None;
                if now.saturating_duration_since(r.seen)
                    > if r.confirmed {
                        Duration::from_secs(cfg.world_map.bucket_memory_sec)
                    } else {
                        Duration::from_millis(1300)
                    }
                {
                    *slot = None;
                }
            }
        }
        for slot in &mut self.hints {
            if let Some(hint) = slot {
                hint.source = None;
                let ttl = if hint.hits >= 2 {
                    Duration::from_secs(16)
                } else {
                    Duration::from_millis(750)
                };
                if now.saturating_duration_since(hint.seen) > ttl
                    || hint.mapped.is_some_and(|id| {
                        s.world.get(id).is_some_and(|b| {
                            matches!(
                                b.state,
                                State::Carried | State::PendingGrab | State::Deposited
                            )
                        })
                    })
                {
                    *slot = None;
                }
            }
        }
        self.unknown = pose.is_none() || input.balls.is_none();
        let buckets = input.buckets.unwrap_or_default();
        let mut pose = pose;
        let mut corrected = false;
        for (i, &b) in buckets.iter().enumerate() {
            let relative = bearing(b, w, cfg);
            let measured = cfg
                .camera
                .map_measurement_reason(Kind::Bucket, b.bounds(), w, h, 0.95);
            let range = measured.map(|m| m.local.distance(Point::default()));
            let mapped = s
                .world
                .objects()
                .find(|o| o.kind == Kind::Bucket && o.source == Some(i));
            let id = mapped.map(|o| o.id);
            let Some(at) = pose else {
                eprintln!("[p3-red] seq={seq} ms={ms} index={i} box={},{},{},{} cx={} cy={} area={:.5} bearing_deg={:.2} range_mm={:.1} range_reason={} reject={:?}",b.x,b.y,b.w,b.h,b.cx,b.cy,b.area_ratio,relative.to_degrees(),range.unwrap_or(-1.),range.err().unwrap_or("ok"),s.alignment);
                continue;
            };
            let yaw = wrap_angle(at.heading + relative);
            let matched = self.associate(s, at, yaw, b, id, now, cfg);
            let slot = matched
                .or_else(|| self.reds.iter().position(Option::is_none))
                .or_else(|| {
                    self.reds
                        .iter()
                        .enumerate()
                        .filter_map(|(i, r)| {
                            r.filter(|r| r.source.is_none())
                                .map(|r| ((r.confirmed, r.seen), i))
                        })
                        .min()
                        .map(|(_, i)| i)
                });
            let mut reason = if id.is_none() {
                "bearing_only"
            } else {
                "confirming_map"
            };
            let mut key = 0;
            let mut streak = 0;
            let mut angle = yaw;
            let mut confirmed = false;
            if let Some(index) = slot {
                let previous = matched.and_then(|j| self.reds[j]);
                let mut r = previous.unwrap_or_else(|| {
                    self.next_key = self.next_key.wrapping_add(1).max(1);
                    Red {
                        key: self.next_key,
                        id: None,
                        last: b,
                        seen: now,
                        origin: at.position,
                        yaw,
                        width_ratio: 0.,
                        streak: 0,
                        sequence: seq,
                        confirmed: false,
                        source: None,
                        anchor: None,
                    }
                });
                let contiguous = previous_seq == Some(r.sequence)
                    && seq > r.sequence
                    && now.saturating_duration_since(r.seen) < Duration::from_millis(220)
                    && wrap_angle(yaw - r.yaw).abs() < 0.22
                    && (crate::detector::cal_iou(b.bounds(), r.last.bounds()) > 0.15
                        || wrap_angle(yaw - r.yaw).abs() < 0.085);
                streak = if contiguous {
                    r.streak.saturating_add(1)
                } else {
                    1
                };
                let complete = b.x > 2 && b.x + b.w < w - 2;
                confirmed = r.confirmed
                    || (complete && streak >= cfg.world_map.bucket_confirm_frames.max(3));
                if complete && streak >= 3 && s.local.odom.omega_rad_s.abs() < 0.22 && b.w >= w / 16
                {
                    // Revisit the same landmark from the same pivot. Never use
                    // a single new blob or a translated camera as a yaw anchor.
                    if let Some((origin, reference, time, span)) = r.anchor {
                        let delta = wrap_angle(reference - yaw);
                        if !corrected
                            && buckets.len() == 1
                            && origin.distance(at.position) < 45.
                            && (0.78..1.28).contains(&(b.w as f32 / span.max(1) as f32))
                            && now.saturating_duration_since(time) > Duration::from_millis(650)
                            && (0.014..0.14).contains(&delta.abs())
                            && self
                                .reds()
                                .all(|t| t.key == r.key || wrap_angle(yaw - t.yaw).abs() > 0.31)
                        {
                            let turn = (delta * 0.45).clamp(-0.045, 0.045);
                            s.local.lock_heading(turn);
                            s.heading_locks = s.heading_locks.saturating_add(1);
                            s.corrections = s.corrections.saturating_add(1);
                            pose = exposed(s, input, cfg);
                            corrected = true;
                            angle = wrap_angle(yaw + turn);
                            eprintln!(
                                "[p3-heading] seq={seq} red={} correction_deg={:.2}",
                                r.key,
                                turn.to_degrees()
                            );
                            r.anchor = Some((origin, reference, now, span));
                        } else if origin.distance(at.position) > 160. {
                            r.anchor = Some((at.position, yaw, now, b.w));
                        }
                    } else {
                        r.anchor = Some((at.position, yaw, now, b.w));
                    }
                }
                let keep_ray = !complete && r.confirmed;
                if keep_ray {
                    angle = r.yaw;
                }
                if complete {
                    r.width_ratio = b.w as f32 / w.max(1) as f32;
                }
                key = r.key;
                r = Red {
                    source: Some(i),
                    sequence: seq,
                    id: id.or(r.id),
                    seen: now,
                    origin: if keep_ray { r.origin } else { at.position },
                    yaw: angle,
                    last: b,
                    confirmed,
                    streak,
                    ..r
                };
                // A unique, stable observation with unavailable depth is not
                // evidence of absence. Do not move the coordinate, refresh its
                // timestamp, or assign a visual source to an unmeasured range.
                if id.is_none() && r.confirmed && complete && streak >= 3 {
                    let mut candidates = s.world.objects().filter(|o| {
                        if o.kind != Kind::Bucket || !o.eligible(now, cfg) || o.visible() {
                            return false;
                        }
                        let (distance, expected) = at.relative(o.position);
                        let ratio = r.width_ratio * cfg.camera.image_width * distance
                            / (cfg.camera.fx * cfg.camera.bucket_diameter_mm);
                        wrap_angle(relative - expected).abs() < 0.085
                            && (0.65..=1.55).contains(&ratio)
                    });
                    let support = candidates
                        .next()
                        .map(|o| o.id)
                        .filter(|key| Some(*key) == r.id && candidates.next().is_none());
                    drop(candidates);
                    if let Some(item) = support.and_then(|key| s.world.change(key)) {
                        item.missed_count = 0;
                    }
                }
                if r.confirmed && r.coordinate(s, now, cfg).is_none() {
                    reason = "bearing_only";
                }
                if r.coordinate(s, now, cfg).is_some() {
                    reason = "coordinate";
                } else if !confirmed {
                    reason = "candidate";
                }
                self.reds[index] = Some(r);
            } else {
                reason = "capacity";
            }
            eprintln!("[p3-red] seq={seq} ms={ms} index={i} red={key} map={} box={},{},{},{} cx={} cy={} area={:.5} bearing_deg={:.2} yaw_deg={:.2} range_mm={:.1} range_reason={} streak={streak} confirmed={confirmed} state={reason}",
                id.unwrap_or(0),b.x,b.y,b.w,b.h,b.cx,b.cy,b.area_ratio,relative.to_degrees(),angle.to_degrees(),range.unwrap_or(-1.),range.err().unwrap_or("ok"));
        }
        if let Some(at) = pose {
            self.obstacles(s, input, raw, at, now, cfg);
        }
    }

    fn obstacles(
        &mut self,
        s: &Spatial,
        input: Sightings<'_>,
        raw: &[Detection],
        at: Pose,
        now: Instant,
        cfg: &Config,
    ) {
        let (w, h) = (input.frame.width, input.frame.height);
        let c = cfg.camera;
        let held = s.world.carried.and_then(|id| s.world.get(id));
        let mut held_count = 0;
        for (source, det) in raw.iter().enumerate() {
            if det.cls != 0 || det.score < super::super::field::HINT_CONF {
                continue;
            }
            let b = det.bbox;
            if !det.score.is_finite()
                || !b.x.is_finite()
                || !b.y.is_finite()
                || !(b.w > 0. && b.h > 0.)
            {
                self.unknown = true;
                continue;
            }
            let strong = det.score >= input.ball_conf;
            let scale = c.image_width / w as f32;
            let floor = (b.y + b.h * 0.5) * c.image_height / h as f32;
            if floor < c.cy - 3. {
                continue;
            }
            if b.x - b.w * 0.5 <= 1.
                || b.x + b.w * 0.5 >= w as f32 - 1.
                || !(0.5..=1.8).contains(&(b.w / b.h))
            {
                // A small peripheral fragment only blocks translation when it
                // could be inside the braking horizon. Keep it in the trace.
                if b.w.max(b.h) > w as f32 * 0.05 || floor > c.cy + 24. {
                    self.unknown = true;
                }
                eprintln!(
                    "[p3-ball] seq={} source={source} clipped=true unknown={}",
                    input.stamp.sequence, self.unknown
                );
                continue;
            }
            let depth = c.fx * c.ball_diameter_mm / (b.w * scale);
            if !(1.0..=4600.).contains(&depth) {
                continue;
            }
            let local = Pose {
                position: Point {
                    forward: c.forward_mm,
                    left: c.left_mm,
                },
                heading: c.yaw_deg.to_radians(),
            }
            .project(Point {
                forward: depth,
                left: (c.cx - b.x * scale) * depth / c.fx,
            });
            let projected = at.project(local);
            let mut error = 38. + depth * 0.12;
            let mut center = projected;
            if let Some(m) = c.map_measurement(Kind::Ball, b, w, h, det.score) {
                center = at.project(m.local);
                error = m.error_mm.max(25.);
            }
            if input.carrying
                && c.in_claw(b, w, h)
                && held.is_some_and(|item| {
                    let (dist, angle) = at.relative(item.position);
                    let width = c.fx * c.ball_diameter_mm / dist.max(1.) / scale;
                    let px =
                        (c.cx - c.fx * wrap_angle(angle - c.yaw_deg.to_radians()).tan()) / scale;
                    width >= 24.
                        && (b.x - px).abs() <= (width * 0.35).max(20.)
                        && (0.72 * width..=1.45 * width).contains(&b.w)
                        && b.y >= h as f32 * 0.25
                        && item.position.distance(projected) <= 138.
                })
            {
                held_count += 1;
                if held_count > 1 {
                    self.unknown = true;
                }
                continue;
            }
            if !input.carrying
                && !crate::navigation::outside_buckets(b, input.buckets.unwrap_or_default())
            {
                continue;
            }
            // One-to-one assignments, including weak observations. Never merge
            // two different frame sources into the same obstacle.
            let map = s
                .world
                .objects()
                .filter(|o| {
                    o.kind == Kind::Ball
                        && !matches!(
                            o.state,
                            State::Lost | State::Carried | State::PendingGrab | State::Deposited
                        )
                        && !self
                            .hints
                            .iter()
                            .flatten()
                            .any(|t| t.source.is_some() && t.mapped == Some(o.id))
                })
                .filter(|o| {
                    let diff =
                        wrap_angle(at.position.bearing(o.position) - at.position.bearing(center))
                            .abs();
                    let lateral = diff
                        * at.position
                            .distance(center)
                            .min(at.position.distance(o.position));
                    lateral < (38. + depth * 0.024).min(93.)
                        && o.position.distance(center) < (o.error_mm + error + 30.).min(330.)
                })
                .min_by(|a, b| {
                    a.position
                        .distance(center)
                        .total_cmp(&b.position.distance(center))
                })
                .map(|o| o.id);
            let best = self
                .hints
                .iter()
                .enumerate()
                .filter_map(|(index, h)| {
                    let hint = (*h)?;
                    if hint.source.is_some() {
                        return None;
                    }
                    let range = at.position.distance(hint.center);
                    let offset =
                        wrap_angle(at.position.bearing(hint.center) - at.position.bearing(center))
                            .abs();
                    let diff = hint.center.distance(center);
                    let size_ratio = b.w / hint.width;
                    let same = map.is_some() && map == hint.mapped;
                    if !same
                        && (offset * range.min(depth) > 52. + depth * 0.022
                            || diff > (error + hint.error).clamp(105., 360.)
                            || !(0.44..=2.3).contains(&size_ratio))
                    {
                        return None;
                    }
                    Some((
                        index,
                        diff + offset * range + size_ratio.ln().abs() * 15.
                            - if same { 500. } else { 0. },
                    ))
                })
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|t| t.0);
            let prev = best.and_then(|k| self.hints[k]);
            let slot = best
                .or_else(|| self.hints.iter().position(Option::is_none))
                .or_else(|| {
                    self.hints
                        .iter()
                        .enumerate()
                        .filter_map(|(i, h)| h.filter(|t| t.source.is_none()).map(|h| (h.seen, i)))
                        .min()
                        .map(|x| x.1)
                });
            let Some(k) = slot else {
                self.unknown = true;
                continue;
            };
            let mapped = map.or_else(|| {
                prev.and_then(|p| p.mapped).filter(|id| {
                    s.world.get(*id).is_some_and(|o| {
                        !o.visible()
                            && o.position.distance(center) < (error + o.error_mm).clamp(110., 340.)
                    })
                })
            });
            let hits = prev
                .filter(|p| now.saturating_duration_since(p.seen) < Duration::from_millis(250))
                .map_or(1, |p| p.hits.saturating_add(1));
            self.hints[k] = Some(Hint {
                center,
                error,
                width: b.w,
                seen: now,
                hits,
                mapped,
                source: Some(source),
                strong,
            });
            if !strong || input.carrying {
                eprintln!("[p3-ball] seq={} hint={k} id={} score={:.3} x={:.1} y={:.1} w={:.1} h={:.1} hits={hits} obstacle_mm={:.0},{:.0} error_mm={error:.0}",input.stamp.sequence,mapped.unwrap_or(0),det.score,b.x,b.y,b.w,b.h,center.forward,center.left);
            }
        }
    }
}

pub(super) fn exposed(s: &Spatial, input: Sightings<'_>, cfg: &Config) -> Option<Pose> {
    if s.alignment != Alignment::Ok || s.quality == Quality::Lost {
        return None;
    }
    let mid = input.stamp.requested
        + input
            .stamp
            .delivered
            .saturating_duration_since(input.stamp.requested)
            / 2;
    s.local.pose_at(
        mid.checked_sub(Duration::from_millis(cfg.localization.frame_delay_ms))?,
        cfg,
    )
}
