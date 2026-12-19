use crate::{
    config::Config,
    geometry::{Kind, Measurement, Point, Pose},
    odometry::wrap_angle,
};
use std::time::{Duration, Instant};

pub const BALLS: usize = 24;
pub const BUCKETS: usize = 8;
pub const CAPACITY: usize = BALLS + BUCKETS;
pub type Id = u32;

#[derive(Clone, Copy, Default)]
pub(crate) struct Visibility {
    pub omega_rad_s: f32,
    pub clipped_bearing: Option<f32>,
    pub defer_miss: Option<Id>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Tentative,
    Confirmed,
    Selected,
    Approaching,
    PendingGrab,
    Carried,
    Deposited,
    Lost,
    Cooldown,
}

#[derive(Clone, Copy, Debug)]
struct Contact {
    pose: Pose,
    anchor: Option<Point>,
}

impl Contact {
    fn residual(self, current: Self) -> Option<Point> {
        let angle = wrap_angle(current.pose.heading - self.pose.heading).abs();
        let mut first = self.pose.position;
        let mut second = current.pose.position;
        if angle <= 10_f32.to_radians() {
            if first.distance(second) > 120. {
                return None;
            }
        } else {
            let (first_anchor, second_anchor) = (self.anchor?, current.anchor?);
            if angle < 30_f32.to_radians() || first_anchor.distance(second_anchor) > 120. {
                return None;
            }
            let forward = self.pose.heading.cos() - current.pose.heading.cos();
            let left = self.pose.heading.sin() - current.pose.heading.sin();
            let radius = ((second.forward - first.forward) * forward
                + (second.left - first.left) * left)
                / (forward * forward + left * left);
            if !(170.0..=550.).contains(&radius) {
                return None;
            }
            first = self.pose.project(Point::polar(radius, 0.));
            second = current.pose.project(Point::polar(radius, 0.));
            if first.distance(second) > 50.
                || first.distance(first_anchor) > 100.
                || second.distance(second_anchor) > 100.
            {
                return None;
            }
        }
        Some(Point {
            forward: (first.forward - second.forward) * 0.20,
            left: (first.left - second.left) * 0.20,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Object {
    pub id: Id,
    pub kind: Kind,
    pub position: Point,
    pub confidence: f32,
    pub error_mm: f32,
    pub first_seen: Instant,
    pub last_seen: Instant,
    pub observations: u32,
    pub missed_count: u16,
    pub failures: u16,
    pub deposits: u8,
    pub state: State,
    pub cooldown_until: Option<Instant>,
    pub source: Option<usize>,
    pub last_width: f32,
    anchor: Option<Point>,
    contact: Option<Contact>,
    last_range: f32,
    streak: u16,
    relocation: Option<(Point, u16)>,
}

impl Object {
    pub fn eligible(&self, now: Instant, cfg: &Config) -> bool {
        let conf_floor = if self.kind == Kind::Ball && cfg.world_map.far_ball_min_confidence > 0.0 {
            cfg.world_map
                .min_confidence
                .min(cfg.world_map.far_ball_min_confidence)
        } else {
            cfg.world_map.min_confidence
        };
        matches!(
            self.state,
            State::Confirmed | State::Selected | State::Approaching
        ) && self.relocation.is_none()
            && self.confidence >= conf_floor
            && !self.expired(now, cfg)
    }
    pub(crate) fn awaiting_confirmation(&self) -> bool {
        matches!(self.state, State::Tentative | State::Lost) || self.relocation.is_some()
    }

    fn confirm_position(
        &mut self,
        point: Point,
        merge: f32,
        error: f32,
        frames: u16,
        now: Instant,
    ) -> bool {
        let anchor_limit = 100.0_f32.max((self.error_mm + error) * 1.15);
        let jump = self.position.distance(point)
            > (merge * 0.8).max((self.error_mm + error) * 0.85)
            || self
                .anchor
                .is_some_and(|anchor| anchor.distance(point) > anchor_limit);
        if !jump
            || !matches!(
                self.state,
                State::Confirmed | State::Selected | State::Approaching
            )
        {
            self.relocation = None;
            return true;
        }
        let (candidate, count) = self
            .relocation
            .filter(|(candidate, _)| {
                candidate.distance(point) < merge * 0.65
                    && now.saturating_duration_since(self.last_seen) <= Duration::from_millis(700)
            })
            .unwrap_or((point, 0));
        let count = count.saturating_add(1);
        let candidate = candidate.blend(point, 1. / f32::from(count));
        if count < frames.max(2) {
            self.relocation = Some((candidate, count));
            return false;
        }
        self.position = candidate;
        self.contact = None;
        self.error_mm = error;
        self.anchor = None;
        self.streak = 0;
        self.relocation = None;
        true
    }
    fn expired(&self, now: Instant, cfg: &Config) -> bool {
        if matches!(self.state, State::Carried | State::PendingGrab) {
            return false;
        }
        let ttl = match self.kind {
            Kind::Ball => cfg.world_map.ball_memory_sec,
            Kind::Bucket => cfg.world_map.bucket_memory_sec,
        };
        now.saturating_duration_since(self.last_seen) >= Duration::from_secs(ttl)
    }
    pub fn visible(&self) -> bool {
        self.source.is_some()
    }
    pub fn uncertainty(&self, now: Instant) -> f32 {
        self.error_mm
            + now
                .saturating_duration_since(self.last_seen)
                .as_secs_f32()
                .min(60.)
                * if self.kind == Kind::Ball { 2. } else { 0.35 }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Observation {
    pub measurement: Measurement,
    pub width: f32,
    pub source: usize,
}

fn assign(costs: &[[f32; CAPACITY]; BALLS], count: usize) -> [Option<usize>; BALLS] {
    const COLUMNS: usize = CAPACITY + BALLS + 1;
    const NEW_TRACK: f32 = 100_000.;
    let mut row_price = [0.; BALLS + 1];
    let mut column_price = [0.; COLUMNS];
    let mut owner = [0; COLUMNS];
    let mut previous = [0; COLUMNS];
    for row in 1..=count {
        owner[0] = row;
        let mut best = [f32::INFINITY; COLUMNS];
        let mut visited = [false; COLUMNS];
        let mut column = 0;
        loop {
            visited[column] = true;
            let current = owner[column];
            let mut step = f32::INFINITY;
            let mut next = 0;
            for candidate in 1..=CAPACITY + count {
                if visited[candidate] {
                    continue;
                }
                let cost = if candidate <= CAPACITY {
                    costs[current - 1][candidate - 1]
                } else {
                    NEW_TRACK
                };
                let reduced = cost - row_price[current] - column_price[candidate];
                if reduced < best[candidate] {
                    best[candidate] = reduced;
                    previous[candidate] = column;
                }
                if best[candidate] < step {
                    step = best[candidate];
                    next = candidate;
                }
            }
            for index in 0..=CAPACITY + count {
                if visited[index] {
                    row_price[owner[index]] += step;
                    column_price[index] -= step;
                } else {
                    best[index] -= step;
                }
            }
            column = next;
            if owner[column] == 0 {
                break;
            }
        }
        while column != 0 {
            let from = previous[column];
            owner[column] = owner[from];
            column = from;
        }
    }
    let mut matches = [None; BALLS];
    for (slot, &row) in owner[1..=CAPACITY].iter().enumerate() {
        if row != 0 {
            matches[row - 1] = Some(slot);
        }
    }
    matches
}

#[derive(Clone, Copy, Debug, Default)]
pub struct WorldMap {
    slots: [Option<Object>; CAPACITY],
    next_id: Id,
    pub carried: Option<Id>,
    pub releases: u32,
    pub match_started: Option<Instant>,
}

impl WorldMap {
    pub fn objects(&self) -> impl Iterator<Item = &Object> + Clone {
        self.slots.iter().flatten()
    }
    pub fn get(&self, id: Id) -> Option<&Object> {
        self.objects().find(|item| item.id == id)
    }
    pub fn change(&mut self, id: Id) -> Option<&mut Object> {
        self.slots.iter_mut().flatten().find(|item| item.id == id)
    }

    pub fn follow_claw(&mut self, pose: Pose) {
        if let Some(item) = self.carried.and_then(|id| self.change(id)) {
            item.position = pose.project(Point::polar(180., 0.));
        }
    }

    pub fn continue_visual(&mut self, kind: Kind, id: Id, source: usize, now: Instant) {
        let Some(previous) = self.get(id) else {
            return;
        };
        if previous.kind != kind
            || previous.visible()
            || !matches!(
                previous.state,
                State::Approaching | State::Selected | State::Confirmed
            )
            || now.saturating_duration_since(previous.last_seen) > Duration::from_millis(400)
        {
            return;
        }
        if let Some(slot) = self
            .slots
            .iter_mut()
            .find(|slot| slot.is_some_and(|item| item.kind == kind && item.source == Some(source)))
        {
            if !slot.is_some_and(|other| {
                other.first_seen == now
                    && other.observations == 1
                    && other.state == State::Tentative
            }) {
                return;
            }
            *slot = None;
        }
        if let Some(item) = self.change(id) {
            item.state = State::Approaching;
            item.missed_count = 0;
            item.last_seen = now;
            item.source = Some(source);
        }
    }

    pub fn reset_coordinates(&mut self) {
        for entry in &mut self.slots {
            if !entry.is_some_and(|item| matches!(item.state, State::Carried | State::PendingGrab))
            {
                *entry = None;
            }
        }
    }

    /// Soft-degrade map tracks when odometry drift hits the reset ceiling instead of wiping all memory.
    pub fn degrade_on_drift(&mut self) {
        for entry in &mut self.slots {
            let Some(item) = entry else {
                continue;
            };
            if matches!(item.state, State::Carried | State::Deposited | State::PendingGrab) {
                continue;
            }
            item.confidence = (item.confidence * 0.65).max(0.05);
            item.error_mm = (item.error_mm * 1.5 + 140.0).min(450.0);
            item.anchor = None;
            item.contact = None;
            item.relocation = None;
            item.source = None;
        }
    }

    pub fn begin_frame(&mut self, now: Instant, cfg: &Config) {
        for slot in &mut self.slots {
            let Some(item) = slot else {
                continue;
            };
            if item.expired(now, cfg) {
                *slot = None;
                continue;
            }
            item.source = None;
            if item.cooldown_until.is_some_and(|end| now >= end) {
                item.cooldown_until = None;
                item.state = State::Confirmed;
                item.failures = 0;
            }
        }
    }

    fn slot(&self, kind: Kind, cfg: &Config) -> Option<usize> {
        let range = match kind {
            Kind::Ball => 0..cfg.world_map.max_balls.min(BALLS),
            Kind::Bucket => BALLS..BALLS + cfg.world_map.max_buckets.min(BUCKETS),
        };
        if let Some(index) = range.clone().find(|index| self.slots[*index].is_none()) {
            return Some(index);
        }
        range
            .filter_map(|index| {
                let item = self.slots[index]?;
                if item.visible() {
                    return None;
                }
                let priority = match item.state {
                    State::Deposited => 0,
                    State::Lost => 1,
                    State::Cooldown => 2,
                    State::Tentative => 3,
                    State::Confirmed if item.missed_count >= 3 => 4,
                    State::Confirmed => 5,
                    _ => return None,
                };
                Some((priority, item.last_seen, index))
            })
            .min()
            .map(|(_, _, index)| index)
    }

    pub fn observe(
        &mut self,
        kind: Kind,
        observations: &[Observation],
        pose: Pose,
        now: Instant,
        cfg: &Config,
    ) {
        self.observe_motion(kind, observations, pose, Visibility::default(), now, cfg);
    }

    pub(crate) fn observe_motion(
        &mut self,
        kind: Kind,
        observations: &[Observation],
        pose: Pose,
        view: Visibility,
        now: Instant,
        cfg: &Config,
    ) {
        self.match_started.get_or_insert(now);
        let count = observations
            .len()
            .min(if kind == Kind::Ball { BALLS } else { BUCKETS });
        let frames = if kind == Kind::Ball {
            cfg.world_map.ball_confirm_frames
        } else {
            cfg.world_map.bucket_confirm_frames
        }
        .max(1);
        let merge = if kind == Kind::Ball {
            cfg.world_map.ball_merge_radius_mm
        } else {
            cfg.world_map.bucket_merge_radius_mm
        };
        if !(10.0..=600.).contains(&merge) {
            return;
        }
        let mut points = [Point::default(); BALLS];
        let mut costs = [[f32::INFINITY; CAPACITY]; BALLS];
        for (index, obs) in observations.iter().take(count).enumerate() {
            if !(0.01..=1.).contains(&obs.measurement.confidence)
                || !obs.width.is_finite()
                || obs.width <= 0.
                || !obs.measurement.error_mm.is_finite()
                || obs.measurement.error_mm < 0.
            {
                continue;
            }
            let local = obs.measurement.local;
            let world = pose.project(local);
            points[index] = world;
            let range = Point::default().distance(local);
            for (slot, entry) in self.slots.iter().enumerate() {
                let Some(item) = entry else {
                    continue;
                };
                if item.kind != kind
                    || matches!(
                        item.state,
                        State::Carried | State::Deposited | State::PendingGrab
                    )
                {
                    continue;
                }
                let distance = item.position.distance(world);
                let error = obs.measurement.error_mm + item.uncertainty(now);
                let (expected, angle) = pose.relative(item.position);
                let far_scale = if kind == Kind::Bucket && cfg.world_map.far_bucket_range_scale > 0.0 {
                    1.0 + cfg.world_map.far_bucket_range_scale
                        * (range.min(expected).max(0.) / 1000.0)
                } else {
                    1.0
                };
                let radius = if item.state == State::Cooldown {
                    (merge * 0.85).max(50.)
                } else {
                    (merge * 0.55 + error * 0.65 * far_scale).clamp(
                        merge * 0.58,
                        merge * if kind == Kind::Ball { 2. } else { 1.5 * far_scale },
                    )
                };
                let bearing = Point::default().bearing(local);
                let lateral = wrap_angle(angle - bearing).abs() * range.min(expected);
                let scale =
                    (obs.width * range / (item.last_width * item.last_range).max(1.)).max(0.001);
                if distance <= radius && lateral <= radius && (0.32..3.2).contains(&scale) {
                    costs[index][slot] = distance + 0.3 * lateral + scale.ln().abs() * 20.;
                }
            }
        }
        let matches = {
            let mut m = assign(&costs, count);
            // For buckets with far_bucket_range_scale enabled, prevent drifted unseen copies from
            // spawning duplicate phantom bucket tracks by allowing re-association to a nearby unseen
            // bucket track that has already missed frames.
            if kind == Kind::Bucket && cfg.world_map.far_bucket_range_scale > 0.0 {
                for index in 0..count {
                    if m[index].is_some() {
                        continue;
                    }
                    let snapshot = m;
                    let world = points[index];
                    let range = Point::default().distance(observations[index].measurement.local);
                    let far_scale = 1.0 + cfg.world_map.far_bucket_range_scale * (range / 1000.0);
                    let max_reassoc = (merge * 1.4 * far_scale).min(680.);
                    let best_stale = self
                        .slots
                        .iter()
                        .enumerate()
                        .filter_map(|(slot, entry)| {
                            let item = entry.as_ref()?;
                            if item.kind != Kind::Bucket
                                || item.source.is_some()
                                || snapshot[..count].contains(&Some(slot))
                                || !matches!(item.state, State::Confirmed | State::Lost)
                                || now.saturating_duration_since(item.last_seen)
                                    < Duration::from_millis(400)
                            {
                                return None;
                            }
                            let dist = item.position.distance(world);
                            (dist <= max_reassoc).then_some((dist, slot))
                        })
                        .min_by(|a, b| a.0.total_cmp(&b.0));
                    if let Some((_, slot)) = best_stale {
                        m[index] = Some(slot);
                    }
                }
            }
            m
        };
        for (slot, entry) in self.slots.iter_mut().enumerate() {
            let Some(item) = entry else {
                continue;
            };
            if item.kind != kind
                || view.defer_miss == Some(item.id)
                || matches[..count].contains(&Some(slot))
                || matches!(
                    item.state,
                    State::Deposited | State::Carried | State::PendingGrab
                )
            {
                continue;
            }
            item.relocation = None;
            let (distance, angle) = pose.relative(item.position);
            let half = (cfg.camera.image_width * 0.4 / cfg.camera.fx).atan();
            let fast_spin = view.omega_rad_s.is_finite() && view.omega_rad_s.abs() >= 1.2;
            if item.contact.is_some()
                && distance <= 800.
                && view
                    .clipped_bearing
                    .is_some_and(|bearing| wrap_angle(angle - bearing).abs() < 0.25)
            {
                continue;
            }
            if wrap_angle(angle - cfg.camera.yaw_deg.to_radians()).abs() < half
                && (350.0..2200.).contains(&distance)
            {
                if matches!(item.state, State::Tentative | State::Lost) {
                    item.streak = 0;
                }
                if !fast_spin
                    || !matches!(
                        item.state,
                        State::Confirmed | State::Selected | State::Approaching
                    )
                {
                    item.missed_count = item.missed_count.saturating_add(1);
                    if item.missed_count >= 6 {
                        item.state = State::Lost;
                        item.cooldown_until = None;
                        item.anchor = None;
                        item.contact = None;
                        item.streak = 0;
                    }
                }
            }
        }
        for matched in [true, false] {
            for (index, obs) in observations.iter().take(count).enumerate() {
                if matches[index].is_some() != matched {
                    continue;
                }
                let measurement = obs.measurement;
                let point = points[index];
                if !point.forward.is_finite()
                    || !point.left.is_finite()
                    || !(0.01..=1.).contains(&measurement.confidence)
                    || !measurement.error_mm.is_finite()
                    || measurement.error_mm < 0.
                    || !obs.width.is_finite()
                    || obs.width <= 0.
                {
                    continue;
                }
                let range = Point::default().distance(measurement.local);
                if let Some(slot) = matches[index] {
                    let item = self.slots[slot].as_mut().unwrap();
                    let reloc_frames = if kind == Kind::Bucket && cfg.world_map.far_bucket_range_scale > 0.0 {
                        frames.saturating_add(2)
                    } else {
                        frames
                    };
                    if !item.confirm_position(point, merge, measurement.error_mm, reloc_frames, now) {
                        item.last_seen = now;
                        item.source = Some(obs.source);
                        continue;
                    }
                    let residual = item.position.distance(point);
                    let gain = (item.error_mm / (item.error_mm + measurement.error_mm).max(1.)
                        * measurement.confidence)
                        .clamp(0.12, 0.70);
                    let anchor_limit = 100.0_f32.max((item.error_mm + measurement.error_mm) * 1.15);
                    if item.anchor.is_some_and(|anchor| {
                        anchor.distance(point) > anchor_limit || residual > merge * 0.9
                    }) {
                        item.anchor = None;
                        item.contact = None;
                        if !(kind == Kind::Bucket && cfg.world_map.far_bucket_range_scale > 0.0) {
                            item.state = State::Tentative;
                            item.streak = 0;
                        }
                    }
                    item.position = item.position.blend(point, gain);
                    item.error_mm = (1. - gain) * item.error_mm
                        + gain * (measurement.error_mm + 0.3 * residual);
                    item.confidence = 0.6 * item.confidence + 0.4 * measurement.confidence;
                    item.observations = item.observations.saturating_add(1);
                    if now.saturating_duration_since(item.last_seen) > Duration::from_millis(700) {
                        item.streak = 0;
                    }
                    item.streak = item.streak.saturating_add(1);
                    item.last_seen = now;
                    item.source = Some(obs.source);
                    item.missed_count = 0;
                    item.last_width = obs.width;
                    item.last_range = range;
                    if item.streak >= frames && matches!(item.state, State::Tentative | State::Lost)
                    {
                        item.state = State::Confirmed;
                    }
                    if kind == Kind::Bucket
                        && item.streak >= frames.saturating_add(3)
                        && measurement.confidence >= 0.8
                        && residual < merge * 0.3
                    {
                        item.anchor.get_or_insert(item.position);
                    }
                } else if let Some(slot) = self.slot(kind, cfg) {
                    self.next_id = self.next_id.wrapping_add(1).max(1);
                    self.slots[slot] = Some(Object {
                        id: self.next_id,
                        kind,
                        position: point,
                        confidence: measurement.confidence,
                        error_mm: measurement.error_mm,
                        first_seen: now,
                        last_seen: now,
                        observations: 1,
                        missed_count: 0,
                        failures: 0,
                        deposits: 0,
                        state: if frames == 1 {
                            State::Confirmed
                        } else {
                            State::Tentative
                        },
                        cooldown_until: None,
                        source: Some(obs.source),
                        last_width: obs.width,
                        last_range: range,
                        streak: 1,
                        anchor: None,
                        contact: None,
                        relocation: None,
                    });
                }
            }
        }
    }

    pub(crate) fn bearing_update(
        &self,
        pose: Pose,
        observed: f32,
        now: Instant,
        cfg: &Config,
    ) -> Option<f32> {
        let camera = Pose {
            position: pose.project(Point {
                forward: cfg.camera.forward_mm,
                left: cfg.camera.left_mm,
            }),
            heading: pose.heading,
        };
        let mut candidates = self.objects().filter_map(|item| {
            if item.kind != Kind::Bucket
                || !item.eligible(now, cfg)
                || item.missed_count > 1
                || now.saturating_duration_since(item.last_seen) > Duration::from_millis(500)
            {
                return None;
            }
            let (range, angle) = camera.relative(item.anchor.unwrap_or(item.position));
            let difference = wrap_angle(angle - observed);
            ((550.0..=2000.).contains(&range) && difference.abs() < 12_f32.to_radians())
                .then_some((item.anchor, difference))
        });
        let (anchor, difference) = candidates.next()?;
        anchor?;
        if candidates.next().is_some() || difference.abs() > 7_f32.to_radians() {
            return None;
        }
        Some((difference * 0.14).clamp(-0.0087, 0.0087))
    }

    pub(crate) fn contact_update(
        &mut self,
        id: Id,
        pose: Pose,
        now: Instant,
        cfg: &Config,
    ) -> Option<Point> {
        let relaxed = cfg.planner.contact_decay_ema;
        let item = self.change(id)?;
        let (range, angle) = pose.relative(item.position);
        let max_range = if relaxed { 580. } else { 550. };
        let min_range = if relaxed { 140. } else { 170. };
        let max_angle = if relaxed { 0.42 } else { 0.30 };
        let max_seen_ms = if relaxed { 350 } else { 150 };
        let min_obs = if relaxed {
            u32::from(cfg.world_map.bucket_confirm_frames.max(2))
        } else {
            u32::from(cfg.world_map.bucket_confirm_frames.max(3))
        };
        if item.kind != Kind::Bucket
            || !item.eligible(now, cfg)
            || (!relaxed && !item.visible())
            || item.observations < min_obs
            || now.saturating_duration_since(item.last_seen) > Duration::from_millis(max_seen_ms)
            || !(min_range..=max_range).contains(&range)
            || angle.abs() > max_angle
        {
            return None;
        }
        let current = Contact {
            pose,
            anchor: item.anchor,
        };
        let Some(previous) = item.contact else {
            item.contact = Some(current);
            return None;
        };
        let residual = previous.residual(current);
        if previous.anchor.is_none() && current.anchor.is_some() {
            item.contact = Some(current);
        }
        residual
    }

    pub fn correction(
        &self,
        observations: &[Observation],
        pose: Pose,
        now: Instant,
        cfg: &Config,
    ) -> Option<(Point, f32, bool)> {
        if !cfg.localization.vision_correction
            || cfg.world_map.assist_only
            || !cfg.camera.calibrated
        {
            return None;
        }
        let mut anchors = [None; BUCKETS];
        let mut count = 0;
        for obs in observations.iter().take(BUCKETS) {
            if obs.measurement.confidence < 0.8 {
                continue;
            }
            let observed = pose.project(obs.measurement.local);
            let mut candidates = self.objects().filter(|item| {
                item.kind == Kind::Bucket
                    && item.eligible(now, cfg)
                    && item.position.distance(observed) < cfg.world_map.bucket_merge_radius_mm
            });
            let Some(item) = candidates.next() else {
                continue;
            };
            let Some(anchor) = item.anchor else {
                continue;
            };
            if candidates.next().is_some()
                || item.missed_count > 1
                || anchor.distance(observed) > 100.
                || obs.measurement.error_mm > 105.
                || pose.position.distance(anchor) < 350.
            {
                continue;
            }
            if anchors[..count]
                .iter()
                .flatten()
                .any(|(other, _)| *other == anchor)
            {
                return None;
            }
            anchors[count] = Some((anchor, observed));
            count += 1;
        }
        let single_correction = |first: Point, actual: Point| {
            let error = wrap_angle(pose.position.bearing(first) - pose.position.bearing(actual));
            if error.abs() > 0.16
                || error.abs() < 0.001
                || (pose.position.distance(first) - pose.position.distance(actual)).abs() > 45.
            {
                return None;
            }
            Some((Point::default(), (error * 0.12).clamp(-0.012, 0.012), false))
        };
        if count == 0 {
            return None;
        }
        if count == 1 {
            let (first, actual) = anchors[0]?;
            return single_correction(first, actual);
        }
        // Pick the longest geometrically consistent anchor baseline when >=2 buckets are visible.
        let active = &anchors[..count];
        let mut best_pair: Option<(f32, usize, usize)> = None;
        for (i, first_slot) in active.iter().enumerate() {
            let Some((first, actual)) = *first_slot else {
                continue;
            };
            for (offset, second_slot) in active[i + 1..].iter().enumerate() {
                let Some((second, seen)) = *second_slot else {
                    continue;
                };
                let baseline = first.distance(second);
                if baseline < 400. || (baseline - actual.distance(seen)).abs() > 50. {
                    continue;
                }
                if best_pair.is_none_or(|(best, _, _)| baseline > best) {
                    best_pair = Some((baseline, i, i + 1 + offset));
                }
            }
        }
        let Some((_, i, j)) = best_pair else {
            let (first, actual) = anchors[0]?;
            return single_correction(first, actual);
        };
        let (first, actual) = anchors[i]?;
        let (second, seen) = anchors[j]?;
        let angle = wrap_angle(first.bearing(second) - actual.bearing(seen));
        if angle.abs() > 0.14 {
            return None;
        }
        let mut shift = Point::default();
        for (anchor, observation) in anchors.iter().flatten() {
            let (range, bearing) = pose.relative(*observation);
            let aligned = pose.project(Point::polar(range, bearing + angle));
            let delta = Point {
                forward: anchor.forward - aligned.forward,
                left: anchor.left - aligned.left,
            };
            if delta.distance(Point::default()) > 100. {
                return None;
            }
            shift.forward += delta.forward / count as f32;
            shift.left += delta.left / count as f32;
        }
        if angle.abs() < 0.001 && shift.distance(Point::default()) < 1. {
            return None;
        }
        let turn = (angle * 0.12).clamp(-0.012, 0.012);
        let gain = if angle.abs() > 1e-4 {
            (turn / angle).abs().min(0.12)
        } else {
            0.12
        };
        Some((Point::default().blend(shift, gain), turn, true))
    }

    pub(crate) fn lose_target(&mut self, id: Id) {
        if let Some(item) = self.change(id) {
            item.state = State::Lost;
            item.streak = 0;
            item.anchor = None;
            item.contact = None;
            item.relocation = None;
        }
    }

    pub fn miss(&mut self, id: Id, now: Instant, cfg: &Config) {
        if let Some(item) = self.change(id).filter(|item| {
            item.kind == Kind::Ball && !matches!(item.state, State::Carried | State::Deposited)
        }) {
            item.failures = item.failures.saturating_add(1);
            item.state = State::Confirmed;
            if item.failures >= cfg.planner.max_grab_retries.max(1) {
                item.state = State::Cooldown;
                item.cooldown_until =
                    Some(now + Duration::from_secs(cfg.planner.failed_ball_cooldown_sec.min(600)));
            }
        }
    }
    pub fn force_cooldown(&mut self, id: Id, now: Instant, cfg: &Config) {
        if let Some(item) = self.change(id).filter(|item| {
            item.kind == Kind::Ball && !matches!(item.state, State::Carried | State::Deposited)
        }) {
            item.failures = item
                .failures
                .saturating_add(1)
                .max(cfg.planner.max_grab_retries.max(1));
            item.state = State::Cooldown;
            item.cooldown_until =
                Some(now + Duration::from_secs(cfg.planner.failed_ball_cooldown_sec.clamp(1, 600)));
        }
    }

    /// Put the obstructing bucket ahead of `pose` into cooldown so multi-ball transport routes to another bucket.
    pub fn force_bucket_cooldown(&mut self, pose: Pose, now: Instant, cfg: &Config) -> Option<Id> {
        let target_id = self
            .objects()
            .filter(|item| {
                item.kind == Kind::Bucket
                    && item.eligible(now, cfg)
                    && (cfg.planner.bucket_capacity == 0
                        || item.deposits < cfg.planner.bucket_capacity)
            })
            .filter_map(|item| {
                let (range, angle) = pose.relative(item.position);
                let ahead = range < 900. && angle.abs() < 1.1;
                ahead.then_some((range, item.id))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, id)| id)
            .or_else(|| {
                self.objects()
                    .filter(|item| {
                        item.kind == Kind::Bucket
                            && item.eligible(now, cfg)
                            && (cfg.planner.bucket_capacity == 0
                                || item.deposits < cfg.planner.bucket_capacity)
                    })
                    .filter_map(|item| {
                        let (range, _) = pose.relative(item.position);
                        (range < 1600.).then_some((range, item.id))
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .map(|(_, id)| id)
            });
        if let Some(id) = target_id {
            if let Some(item) = self.change(id) {
                item.failures = item.failures.saturating_add(1);
                item.state = State::Cooldown;
                item.anchor = None;
                item.contact = None;
                item.cooldown_until = Some(
                    now + Duration::from_secs(cfg.planner.failed_ball_cooldown_sec.clamp(8, 600)),
                );
            }
        }
        target_id
    }
    pub fn held(&mut self, id: Id) {
        let picked_pos = self
            .get(id)
            .filter(|item| item.kind == Kind::Ball && item.state == State::PendingGrab)
            .map(|item| item.position);
        if let Some(item) = self
            .change(id)
            .filter(|item| item.kind == Kind::Ball && item.state == State::PendingGrab)
        {
            item.state = State::Carried;
            item.source = None;
            self.carried = Some(id);
        }
        // Clear any drifted unseen duplicate ball tracks sitting directly on top of the just-grabbed ball.
        if let Some(pos) = picked_pos {
            for entry in &mut self.slots {
                let Some(other) = entry else {
                    continue;
                };
                if other.kind == Kind::Ball
                    && other.id != id
                    && other.source.is_none()
                    && matches!(other.state, State::Confirmed | State::Tentative | State::Lost)
                    && other.position.distance(pos) <= 135.
                {
                    other.state = State::Deposited;
                    other.missed_count = 10;
                }
            }
        }
    }
    pub fn dropped(&mut self, pose: Pose, now: Instant) {
        if let Some(item) = self.carried.take().and_then(|id| self.change(id)) {
            item.state = State::Lost;
            item.streak = 0;
            item.last_seen = now;
            item.position = pose.project(Point::polar(180., 0.));
            item.error_mm = 160.;
        }
    }
    pub fn release(&mut self, bucket: Option<Id>, pose: Pose, cfg: &Config) {
        let mut position = pose.project(Point::polar(
            cfg.camera.deposit_rim_mm + cfg.camera.bucket_diameter_mm * 0.5,
            0.,
        ));
        if let Some(item) = bucket
            .and_then(|id| self.change(id))
            .filter(|item| item.kind == Kind::Bucket)
        {
            if (!cfg.world_map.assist_only || cfg.planner.contact_decay_ema)
                && item.position.distance(position) <= cfg.world_map.bucket_merge_radius_mm
            {
                let weight = if cfg.world_map.assist_only { 0.25 } else { 0.4 };
                item.position = item.position.blend(position, weight);
            }
            item.deposits = item.deposits.saturating_add(1);
            item.anchor = None;
            if cfg.assist() && cfg.planner.contact_loop {
                item.streak = 0;
            }
            item.state = State::Confirmed;
            position = item.position;
        }
        if let Some(item) = self.carried.take().and_then(|id| self.change(id)) {
            item.state = State::Deposited;
            item.position = position;
        }
        self.releases = self.releases.saturating_add(1);
    }
}
