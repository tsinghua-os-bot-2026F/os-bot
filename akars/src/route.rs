use crate::{
    config::Config,
    geometry::{Kind, Point, Pose},
    odometry::wrap_angle,
    planner::clearance,
    world_map::{Id, Object, WorldMap},
};
use std::time::Instant;

const BALL_LIMIT: usize = 10;
const BUCKET_LIMIT: usize = 4;
const OBJECT_LIMIT: usize = BALL_LIMIT + BUCKET_LIMIT;
type Continuations = [[f32; BUCKET_LIMIT]; BALL_LIMIT];

#[derive(Clone, Copy, Debug, Default)]
pub struct Leg {
    pub distance_mm: f32,
    pub turn_rad: f32,
    pub seconds: f32,
    pub exit: Pose,
    risk: f32,
    blocking: u16,
    left: u16,
    right: u16,
}

impl Leg {
    fn add_turn(&mut self, angle: f32, cfg: &Config) {
        let angle = wrap_angle(angle).abs();
        self.turn_rad += angle;
        if angle > 18_f32.to_radians() {
            self.seconds += 0.25 + angle.to_degrees() / cfg.planner.turn_deg_s;
        }
    }

    fn cost(&self, remaining: usize) -> f32 {
        let mask = remaining as u16;
        let crowded = self.left & mask != 0 && self.right & mask != 0;
        let blocked = self.blocking & mask;
        self.seconds
            + self.risk
            + if blocked == 0 {
                0.
            } else {
                2.5 * blocked.count_ones() as f32
            }
            + if crowded { 1.2 } else { 0. }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Choice {
    pub ball: Option<Id>,
    pub bucket: Id,
    pub cost: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Cache {
    keys: [(Id, Point, u16); OBJECT_LIMIT],
    choices: [Choice; BALL_LIMIT],
    future: Continuations,
    pub solves: u32,
}

impl Cache {
    pub fn invalidate(&mut self) {
        self.keys = Default::default();
        self.choices = Default::default();
    }

    pub fn refresh(
        &mut self,
        world: &WorldMap,
        pose: Pose,
        kind: Kind,
        now: Instant,
        cfg: &Config,
    ) {
        let layout = Layout::new(world, pose, now, cfg);
        let mut keys = [(0, Point::default(), 0); OBJECT_LIMIT];
        for (slot, item) in keys
            .iter_mut()
            .zip(layout.balls.iter().chain(&layout.buckets))
        {
            *slot = (item.id, item.position, item.failures);
        }
        self.choices = Default::default();
        if layout.buckets.is_empty() || (kind == Kind::Ball && layout.balls.is_empty()) {
            self.invalidate();
            return;
        }
        let unchanged = self
            .keys
            .iter()
            .zip(keys)
            .all(|(old, new)| old.0 == new.0 && old.2 == new.2 && old.1.distance(new.1) < 150.);
        let urgency = if cfg.planner.time_budget_sec > 0.0 {
            world.match_started.map_or_else(
                || layout.urgency(world.releases),
                |started| {
                    (now.saturating_duration_since(started).as_secs_f32()
                        / cfg.planner.time_budget_sec)
                        .clamp(0.0, 1.0)
                },
            )
        } else {
            0.0
        };
        if !unchanged {
            self.keys = keys;
            self.solves = self.solves.saturating_add(1);
            self.future = layout.continuations(pose, urgency);
        }
        layout.rank(pose, kind, urgency, &self.future, &mut self.choices);
    }

    pub fn choice(&self, id: Id) -> Option<Choice> {
        self.choices
            .iter()
            .copied()
            .find(|entry| entry.bucket != 0 && entry.ball.unwrap_or(entry.bucket) == id)
    }

    pub fn best(&self) -> Option<Choice> {
        self.choices
            .iter()
            .copied()
            .filter(|entry| entry.bucket != 0)
            .min_by(|first, second| first.cost.total_cmp(&second.cost))
    }
}

pub fn solve(
    world: &WorldMap,
    pose: Pose,
    kind: Kind,
    now: Instant,
    cfg: &Config,
) -> Option<Choice> {
    let mut cache = Cache::default();
    cache.refresh(world, pose, kind, now, cfg);
    cache.best()
}

pub(crate) fn segment_distance(start: Point, end: Point, point: Point) -> (f32, f32) {
    let forward = end.forward - start.forward;
    let left = end.left - start.left;
    let fraction = ((point.forward - start.forward) * forward + (point.left - start.left) * left)
        / (forward * forward + left * left).max(0.001);
    (
        fraction,
        point.distance(start.blend(end, fraction.clamp(0., 1.))),
    )
}

pub(crate) fn radius(item: &Object, cfg: &Config) -> f32 {
    cfg.camera.bucket_diameter_mm * 0.5 + cfg.planner.clearance_mm.max(150.) + item.error_mm
}

pub fn detour_length(start: Point, end: Point, center: Point, radius: f32) -> Option<f32> {
    let direct = start.distance(end);
    let first = start.distance(center);
    let last = end.distance(center);
    if first < radius || last < radius || radius <= 0. {
        return None;
    }
    if segment_distance(start, end, center).1 >= radius {
        return Some(direct);
    }
    let angle = wrap_angle(center.bearing(end) - center.bearing(start)).abs();
    let arc = (angle - (radius / first).acos() - (radius / last).acos()).max(0.);
    Some(
        (first * first - radius * radius).sqrt()
            + (last * last - radius * radius).sqrt()
            + radius * arc,
    )
}

pub fn tangent_waypoint(
    start: Point,
    end: Point,
    center: Point,
    safe: f32,
    side: f32,
) -> Option<Point> {
    let first = start.distance(center);
    let last = end.distance(center);
    if first <= safe || last <= safe || safe <= 0. || side.abs() != 1. {
        return None;
    }
    let entering = center.bearing(start) + side * (safe / first).acos();
    let leaving = center.bearing(end) - side * (safe / last).acos();
    let sweep = (side * (leaving - entering)).rem_euclid(std::f32::consts::TAU);
    if sweep >= 2.8 {
        return None;
    }
    let offset = Point::polar(safe / (0.5 * sweep).cos(), entering + side * 0.5 * sweep);
    let waypoint = Point {
        forward: center.forward + offset.forward,
        left: center.left + offset.left,
    };
    (segment_distance(start, waypoint, center).1 >= safe - 0.1
        && segment_distance(waypoint, end, center).1 >= safe - 0.1)
        .then_some(waypoint)
}

struct Layout<'a> {
    balls: Vec<&'a Object>,
    buckets: Vec<&'a Object>,
    now: Instant,
    cfg: &'a Config,
}

impl<'a> Layout<'a> {
    fn new(world: &'a WorldMap, pose: Pose, now: Instant, cfg: &'a Config) -> Self {
        let urgency = match (cfg.planner.time_budget_sec > 0.0, world.match_started) {
            (true, Some(started)) => (now.saturating_duration_since(started).as_secs_f32()
                / cfg.planner.time_budget_sec)
                .clamp(0.0, 1.0),
            _ => 0.0,
        };
        let cap = cfg.planner.bucket_capacity;
        let select = |kind, limit| {
            let mut items: Vec<_> = world
                .objects()
                .filter(|item| {
                    item.kind == kind
                        && item.eligible(now, cfg)
                        && !clearance(item.position, cfg.planner.arena_bounds_mm)
                            .is_some_and(|margin| margin < -item.error_mm)
                })
                .collect();
            if items.len() > limit {
                items.sort_by(|first, second| {
                    let score = |item: &Object| {
                        let dist = pose.position.distance(item.position);
                        if kind == Kind::Bucket && cap > 0 && item.deposits >= cap {
                            dist + 5000. + f32::from(item.deposits) * 500.
                        } else {
                            dist + f32::from(item.failures) * (400. + 300. * urgency)
                                + f32::from(item.missed_count) * 180.
                                + (1.0 - item.confidence) * (600. + 900. * urgency)
                        }
                    };
                    score(first).total_cmp(&score(second))
                });
                items.truncate(limit);
            }
            items.sort_by_key(|item| item.id);
            items
        };
        Self {
            balls: select(Kind::Ball, BALL_LIMIT),
            buckets: select(Kind::Bucket, BUCKET_LIMIT),
            now,
            cfg,
        }
    }

    fn pickup_overhead_sec(&self) -> f32 {
        let cfg = self.cfg;
        if cfg.grab.settled_pickup {
            let lower = if cfg.arm.pre_lower_area > 0.0 {
                cfg.arm.pre_lower_settle_ms as f32 * 0.001 + 0.35
            } else {
                cfg.arm.grab_settle_pre_close_ms as f32 * 0.001
            };
            let close = cfg.arm.grab_settle_close_ms.min(550) as f32 * 0.001;
            let lift = cfg.arm.grab_settle_lift_ms.min(600) as f32 * 0.001;
            lower + close + lift
        } else {
            (cfg.arm.grab_settle_pre_close_ms
                + cfg.arm.grab_settle_close_ms
                + cfg.arm.grab_settle_lift_ms) as f32
                * 0.001
        }
    }

    fn urgency(&self, world_releases: u32) -> f32 {
        if self.cfg.planner.time_budget_sec <= 0.0 {
            return 0.0;
        }
        (world_releases as f32 / 10.0).clamp(0.0, 1.0)
    }

    fn travel(&self, start: Point, target: &Object) -> f32 {
        let direct = start.distance(target.position);
        let mut length = direct;
        for bucket in &self.buckets {
            if bucket.id == target.id {
                continue;
            }
            let safe = radius(bucket, self.cfg);
            let (along, distance) = segment_distance(start, target.position, bucket.position);
            if distance >= safe || along <= 0. || along >= 1. {
                continue;
            }
            let detour = detour_length(start, target.position, bucket.position, safe);
            length += detour.map_or(1200., |value| (value - direct).max(0.));
        }
        length
    }

    fn exit(&self, start: Point, bucket: &Object) -> Pose {
        let heading = start.bearing(bucket.position);
        let back = self.cfg.bucket.deposit_backoff_dist_mm;
        let gap = self.cfg.camera.deposit_rim_mm
            + self.cfg.camera.bucket_diameter_mm * 0.5
            + if back > 0. {
                back
            } else {
                0.12 * self.cfg.bucket.deposit_backoff_ms as f32
            };
        let facing = Pose {
            position: bucket.position,
            heading,
        };
        Pose {
            position: facing.project(Point::polar(-gap, 0.)),
            heading,
        }
    }

    fn leg(&self, start: Pose, ball: Option<&Object>, bucket: &Object, urgency: f32) -> Leg {
        let cfg = self.cfg;
        let speed = cfg.planner.travel_mm_s;
        let origin = ball.map_or(start.position, |item| item.position);
        let exit = self.exit(origin, bucket);
        let first = ball.map_or(exit.heading, |item| start.position.bearing(item.position));
        let mut leg = Leg {
            exit,
            ..Default::default()
        };
        leg.add_turn(first - start.heading, cfg);
        leg.add_turn(exit.heading - first, cfg);
        leg.distance_mm = self.travel(origin, bucket);
        let risk_scale = 1.0 + 1.5 * urgency;
        leg.risk = (bucket.uncertainty(self.now) / speed + (1. - bucket.confidence)) * risk_scale;
        if cfg.planner.bucket_capacity > 0 {
            let cap = cfg.planner.bucket_capacity;
            let has_open = self.buckets.iter().any(|other| other.deposits < cap);
            if has_open && bucket.deposits >= cap {
                let overflow = f32::from(bucket.deposits - cap + 1);
                leg.risk += 8.0 + 3.0 * overflow;
            } else if bucket.deposits + 1 == cap {
                // Mild preference to finish almost-full buckets only when ball is close to them.
                leg.risk += 0.25;
            }
        }
        for (index, other) in self.balls.iter().enumerate() {
            if ball.is_some_and(|item| item.id == other.id) {
                continue;
            }
            let (along, distance) = segment_distance(origin, bucket.position, other.position);
            if along > 0. && along < 1. && distance < 140. {
                leg.blocking |= 1 << index;
            }
            if ball.is_some() && origin.distance(other.position) < 160. {
                if wrap_angle(origin.bearing(other.position) - first) > 0. {
                    leg.left |= 1 << index;
                } else {
                    leg.right |= 1 << index;
                }
            }
        }
        if let Some(item) = ball {
            leg.distance_mm += self.travel(start.position, item);
            leg.risk += (item.failures as f32 * 2.5
                + item.uncertainty(self.now) / speed
                + (1. - item.confidence))
                * risk_scale;
            leg.seconds += self.pickup_overhead_sec();
        }
        if [origin, exit.position].iter().any(|point| {
            clearance(*point, cfg.planner.arena_bounds_mm).is_some_and(|margin| margin < 200.)
        }) {
            leg.risk += 1.5;
        }
        leg.seconds += leg.distance_mm / speed
            + (cfg.bucket.deposit_ms + cfg.bucket.brake_ms + cfg.bucket.deposit_backoff_ms) as f32
                * 0.001;
        leg
    }

    fn continuations(&self, pose: Pose, urgency: f32) -> Continuations {
        let count = self.balls.len();
        let width = self.buckets.len();
        let pairs = count * width;
        let all = (1usize << count) - 1;
        let discount = (self.cfg.planner.discount - 0.08 * urgency).max(0.85);
        let mut deliveries = Vec::with_capacity(pairs);
        for ball in &self.balls {
            for bucket in &self.buckets {
                deliveries.push(self.leg(pose, Some(ball), bucket, urgency));
            }
        }
        let pickup_distances: Vec<_> = self
            .balls
            .iter()
            .map(|ball| self.travel(pose.position, ball))
            .collect();
        let mut transitions = Vec::with_capacity(pairs * pairs);
        for previous in &deliveries {
            let start = previous.exit;
            for (index, ball) in self.balls.iter().enumerate() {
                let first = start.position.bearing(ball.position);
                let distance = self.travel(start.position, ball);
                let mut left = 0;
                let mut right = 0;
                for (slot, other) in self.balls.iter().enumerate() {
                    if index == slot || ball.position.distance(other.position) >= 160. {
                        continue;
                    }
                    if wrap_angle(ball.position.bearing(other.position) - first) > 0. {
                        left |= 1 << slot;
                    } else {
                        right |= 1 << slot;
                    }
                }
                for delivery in &deliveries[index * width..(index + 1) * width] {
                    let mut leg = *delivery;
                    leg.left = left;
                    leg.right = right;
                    leg.distance_mm += distance - pickup_distances[index];
                    leg.turn_rad = 0.;
                    leg.seconds = leg.distance_mm / self.cfg.planner.travel_mm_s
                        + self.pickup_overhead_sec()
                        + (self.cfg.bucket.deposit_ms
                            + self.cfg.bucket.brake_ms
                            + self.cfg.bucket.deposit_backoff_ms) as f32
                            * 0.001;
                    leg.add_turn(first - start.heading, self.cfg);
                    leg.add_turn(leg.exit.heading - first, self.cfg);
                    transitions.push(leg);
                }
            }
        }
        let mut cost = vec![0_f32; (all + 1) * pairs];
        let best_next = |remaining: usize, legs: &[Leg], costs: &[f32]| {
            let mut best = f32::INFINITY;
            let mut pending = remaining;
            while pending != 0 {
                let index = pending.trailing_zeros() as usize;
                pending &= pending - 1;
                let after = remaining ^ (1 << index);
                for pair in index * width..(index + 1) * width {
                    let price = legs[pair].cost(after) + discount * costs[after * pairs + pair];
                    best = best.min(price);
                }
            }
            best
        };
        for remaining in 1..all {
            for previous in 0..pairs {
                if remaining & (1 << (previous / width)) != 0 {
                    continue;
                }
                let row = &transitions[previous * pairs..(previous + 1) * pairs];
                cost[remaining * pairs + previous] = best_next(remaining, row, &cost);
            }
        }
        let mut future = Continuations::default();
        for (index, row) in future.iter_mut().enumerate().take(count) {
            let after = all ^ (1 << index);
            let start = after * pairs + index * width;
            row[..width].copy_from_slice(&cost[start..start + width]);
        }
        future
    }

    fn pickup(&self, pose: Pose, index: usize, future: &Continuations, urgency: f32) -> Choice {
        let ball = self.balls[index];
        let after = ((1 << self.balls.len()) - 1) ^ (1 << index);
        let discount = (self.cfg.planner.discount - 0.08 * urgency).max(0.85);
        let mut best = Choice {
            cost: f32::INFINITY,
            ..Default::default()
        };
        for (slot, bucket) in self.buckets.iter().enumerate() {
            let first = self.leg(pose, Some(ball), bucket, urgency);
            let price = first.cost(after) + discount * future[index][slot];
            if price < best.cost {
                best = Choice {
                    ball: Some(ball.id),
                    bucket: bucket.id,
                    cost: price,
                };
            }
        }
        best
    }

    fn rank(
        &self,
        pose: Pose,
        kind: Kind,
        urgency: f32,
        future: &Continuations,
        choices: &mut [Choice; BALL_LIMIT],
    ) {
        let discount = (self.cfg.planner.discount - 0.08 * urgency).max(0.85);
        if kind == Kind::Bucket {
            let all = (1 << self.balls.len()) - 1;
            for (index, bucket) in self.buckets.iter().enumerate() {
                let first = self.leg(pose, None, bucket, urgency);
                let next = (0..self.balls.len())
                    .map(|ball| self.pickup(first.exit, ball, future, urgency).cost)
                    .reduce(f32::min)
                    .unwrap_or(0.);
                choices[index] = Choice {
                    ball: None,
                    bucket: bucket.id,
                    cost: first.cost(all) + discount * next,
                };
            }
        } else {
            for (index, choice) in choices.iter_mut().enumerate().take(self.balls.len()) {
                *choice = self.pickup(pose, index, future, urgency);
            }
        }
    }
}

pub fn evaluate(
    world: &WorldMap,
    pose: Pose,
    ball: Id,
    bucket: Id,
    now: Instant,
    cfg: &Config,
) -> Option<Leg> {
    let layout = Layout::new(world, pose, now, cfg);
    let target = layout.balls.iter().find(|item| item.id == ball)?;
    let goal = layout.buckets.iter().find(|item| item.id == bucket)?;
    Some(layout.leg(pose, Some(target), goal, 0.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geometry::Measurement, world_map::Observation};

    fn enumerate(layout: &Layout<'_>, pose: Pose, mask: usize) -> f32 {
        if mask == 0 {
            return 0.;
        }
        let mut best = f32::INFINITY;
        for (index, ball) in layout.balls.iter().enumerate() {
            if mask & (1 << index) == 0 {
                continue;
            }
            let after = mask ^ (1 << index);
            for bucket in &layout.buckets {
                let leg = layout.leg(pose, Some(ball), bucket, 0.0);
                best = best.min(
                    leg.cost(after)
                        + layout.cfg.planner.discount * enumerate(layout, leg.exit, after),
                );
            }
        }
        best
    }

    #[test]
    fn discounted_route_matches_enumeration_empty_and_loaded() {
        let now = Instant::now();
        let mut cfg: Config = toml::from_str(include_str!("../profiles/07-p1.toml")).unwrap();
        cfg.world_map.ball_confirm_frames = 1;
        cfg.world_map.bucket_confirm_frames = 1;
        cfg.planner.arena_bounds_mm = [-200., -1100., 2200., 1100.];
        let mut world = WorldMap::default();
        for (kind, points) in [
            (
                Kind::Ball,
                &[(460., 80.), (520., -30.), (550., 190.), (1870., 60.)][..],
            ),
            (Kind::Bucket, &[(1020., 90.), (1650., -770.)][..]),
        ] {
            let observations: Vec<_> = points
                .iter()
                .enumerate()
                .map(|(source, &(forward, left))| Observation {
                    source,
                    width: 70.,
                    measurement: Measurement {
                        local: Point { forward, left },
                        error_mm: 18.,
                        confidence: 0.95,
                    },
                })
                .collect();
            world.observe(kind, &observations, Pose::default(), now, &cfg);
        }
        world.change(4).unwrap().failures = 1;
        for discount in [0.90, 0.95, 1.0] {
            cfg.planner.discount = discount;
            let mut cache = Cache::default();
            for heading in [-1.2, 0.1, 2.8] {
                let pose = Pose {
                    position: Point {
                        forward: 30. + heading * 70.,
                        left: -250.,
                    },
                    heading,
                };
                let layout = Layout::new(&world, pose, now, &cfg);
                assert_eq!((layout.balls.len(), layout.buckets.len()), (4, 2));
                let optimum = enumerate(&layout, pose, 15);
                let result = solve(&world, pose, Kind::Ball, now, &cfg).unwrap();
                let index = layout
                    .balls
                    .iter()
                    .position(|item| Some(item.id) == result.ball)
                    .unwrap();
                let first = layout.leg(
                    pose,
                    Some(layout.balls[index]),
                    world.get(result.bucket).unwrap(),
                    0.0,
                );
                let after = 15 ^ (1 << index);
                let achieved = first.cost(after) + discount * enumerate(&layout, first.exit, after);
                assert!(
                    (optimum - result.cost).abs() < 0.001 && (optimum - achieved).abs() < 0.001
                );
                let loaded = solve(&world, pose, Kind::Bucket, now, &cfg).unwrap();
                let exact = layout
                    .buckets
                    .iter()
                    .map(|bucket| {
                        let first = layout.leg(pose, None, bucket, 0.0);
                        (
                            first.cost(15) + discount * enumerate(&layout, first.exit, 15),
                            bucket.id,
                        )
                    })
                    .min_by(|first, second| first.0.total_cmp(&second.0))
                    .unwrap();
                assert_eq!(loaded.bucket, exact.1);
                assert!((loaded.cost - exact.0).abs() < 0.001);
                for (kind, expected) in [(Kind::Ball, result), (Kind::Bucket, loaded)] {
                    cache.refresh(&world, pose, kind, now, &cfg);
                    let cached = cache.best().unwrap();
                    assert_eq!(cache.solves, 1);
                    assert_eq!(
                        (cached.ball, cached.bucket),
                        (expected.ball, expected.bucket)
                    );
                    assert!((cached.cost - expected.cost).abs() < 0.001);
                }
            }
        }
    }
}
