use crate::{
    config::{Config, Strategy},
    geometry::{Kind, Point, Pose},
    odometry::{wrap_angle, Quality},
    world_map::{Id, Object, State, WorldMap},
};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug)]
pub struct NavigationTarget {
    pub id: Id,
    pub kind: Kind,
    pub position: Point,
    pub distance_mm: f32,
    pub bearing_rad: f32,
    pub confidence: f32,
    pub source: Option<usize>,
    pub cost: f32,
    pub uncertainty: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Planner {
    pub locked: Option<Id>,
    challenger: Option<Id>,
    streak: u16,
    pub switches: u32,
    route: crate::route::Cache,
}

pub(crate) fn clearance(point: Point, bounds: [f32; 4]) -> Option<f32> {
    let [min_x, min_y, max_x, max_y] = bounds;
    (max_x > min_x && max_y > min_y).then(|| {
        (point.forward - min_x)
            .min(max_x - point.forward)
            .min(point.left - min_y)
            .min(max_y - point.left)
    })
}

pub fn shift_clear(pose: Pose, world: &WorldMap, cfg: &Config) -> bool {
    shift_clear_heading(pose, 0., world, cfg)
}

/// Check whether translating 300 mm along `pose.heading + rel_heading_rad` clears known
/// buckets/balls (and arena bounds if configured). Used by resilient multi-ball search recovery
/// when absolute arena corner coordinates are not known (`arena_bounds_mm == [0.; 4]`).
pub fn shift_clear_objects(
    pose: Pose,
    rel_heading_rad: f32,
    world: &WorldMap,
    cfg: &Config,
) -> bool {
    let params = cfg.planner;
    let heading = pose.heading + rel_heading_rad;
    let dir = Pose {
        position: pose.position,
        heading,
    };
    let end = dir.project(Point::polar(300., 0.));
    let bounds_ok = params.arena_bounds_mm == [0.; 4]
        || [pose.position, end].iter().all(|position| {
            clearance(*position, params.arena_bounds_mm)
                .is_some_and(|distance| distance > params.clearance_mm.max(150.))
        });
    bounds_ok
        && !world.objects().any(|item| {
            if matches!(
                item.state,
                State::Carried | State::Deposited | State::Lost
            ) {
                return false;
            }
            let (range, angle) = dir.relative(item.position);
            let along = (range * angle.cos()).clamp(0., 300.);
            let closest = dir.project(Point::polar(along, 0.));
            closest.distance(item.position)
                < params.clearance_mm.max(180.)
                    + item.error_mm
                    + if item.kind == Kind::Bucket {
                        cfg.camera.bucket_diameter_mm * 0.5
                    } else {
                        50.
                    }
        })
}

/// Check whether translating 300 mm along `pose.heading + rel_heading_rad` clears walls/buckets/balls.
pub fn shift_clear_heading(pose: Pose, rel_heading_rad: f32, world: &WorldMap, cfg: &Config) -> bool {
    let params = cfg.planner;
    let heading = pose.heading + rel_heading_rad;
    let dir = Pose {
        position: pose.position,
        heading,
    };
    let end = dir.project(Point::polar(300., 0.));
    [pose.position, end].iter().all(|position| {
        clearance(*position, params.arena_bounds_mm)
            .is_some_and(|distance| distance > params.clearance_mm.max(150.))
    }) && !world.objects().any(|item| {
        let (range, angle) = dir.relative(item.position);
        let along = (range * angle.cos()).clamp(0., 300.);
        let closest = dir.project(Point::polar(along, 0.));
        !matches!(item.state, State::Carried | State::Deposited)
            && closest.distance(item.position)
                < params.clearance_mm.max(180.)
                    + item.error_mm
                    + if item.kind == Kind::Bucket {
                        cfg.camera.bucket_diameter_mm * 0.5
                    } else {
                        50.
                    }
    })
}

pub fn path_clear_to(
    pose: Pose,
    target: Point,
    target_id: Id,
    world: &WorldMap,
    now: Instant,
    cfg: &Config,
) -> bool {
    let (distance, bearing) = pose.relative(target);
    let span = distance.min(1200.);
    if span <= 1. {
        return true;
    }
    let lookahead = pose.project(Point::polar(span.min(400.), bearing));
    if clearance(lookahead, cfg.planner.arena_bounds_mm)
        .is_some_and(|margin| margin < cfg.planner.clearance_mm.max(150.))
    {
        return false;
    }
    !world.objects().any(|other| {
        if other.kind != Kind::Bucket || other.id == target_id || !other.eligible(now, cfg) {
            return false;
        }
        let (range, direction) = pose.relative(other.position);
        let diff = wrap_angle(direction - bearing);
        let along = range * diff.cos();
        along > 0.
            && along < span
            && (range * diff.sin()).abs()
                < cfg.planner.clearance_mm.max(150.)
                    + other.error_mm
                    + cfg.camera.bucket_diameter_mm * 0.5
    })
}

pub(crate) fn first_obstruction<'world>(
    pose: Pose,
    target: Point,
    target_id: Id,
    world: &'world WorldMap,
    now: Instant,
    cfg: &Config,
) -> Option<&'world Object> {
    if pose.position.distance(target) < 450. {
        return None;
    }
    world
        .objects()
        .filter(|item| item.kind == Kind::Bucket && item.id != target_id && item.eligible(now, cfg))
        .filter_map(|item| {
            let (along, gap) = crate::route::segment_distance(pose.position, target, item.position);
            (along > 0. && along < 1. && gap < crate::route::radius(item, cfg))
                .then_some((along, item))
        })
        .min_by(|first, second| first.0.total_cmp(&second.0))
        .map(|(_, item)| item)
}

impl Planner {
    pub fn clear(&mut self) {
        self.locked = None;
        self.challenger = None;
        self.streak = 0;
        self.route.invalidate();
    }

    pub fn route_solves(&self) -> u32 {
        self.route.solves
    }

    pub fn planned_bucket(&self) -> Option<Id> {
        self.route.choice(self.locked?).map(|choice| choice.bucket)
    }

    fn target(
        item: &Object,
        world: &WorldMap,
        pose: Pose,
        now: Instant,
        cfg: &Config,
    ) -> NavigationTarget {
        let params = cfg.planner;
        let (distance, bearing) = pose.relative(item.position);
        let strategy = if item.kind == Kind::Ball {
            params.ball_strategy
        } else {
            params.bucket_strategy
        };
        let speed = params.travel_mm_s.max(1.);
        let per_rad = speed / params.turn_deg_s.max(1.).to_radians();
        let uncertainty = item.uncertainty(now);
        let mut cost = distance;
        if item.kind == Kind::Ball
            && matches!(strategy, Strategy::RoundTrip | Strategy::EstimatedTime)
        {
            let best_bucket = world
                .objects()
                .filter(|other| other.kind == Kind::Bucket && other.eligible(now, cfg))
                .map(|bucket| {
                    let drive = item.position.distance(bucket.position);
                    let turn =
                        wrap_angle(item.position.bearing(bucket.position) - pose.heading - bearing)
                            .abs();
                    let ret = drive
                        + if strategy == Strategy::EstimatedTime {
                            turn * per_rad
                        } else {
                            0.
                        };
                    (ret, bucket.position)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((return_cost, bucket_pos)) = best_bucket {
                cost += return_cost;
                // 2-step lookahead: gently prefer balls whose deposit bucket sits close to the next ball.
                if strategy == Strategy::EstimatedTime {
                    if let Some(next_ball_dist) = world
                        .objects()
                        .filter(|other| {
                            other.kind == Kind::Ball
                                && other.id != item.id
                                && other.eligible(now, cfg)
                        })
                        .map(|next_ball| bucket_pos.distance(next_ball.position))
                        .min_by(f32::total_cmp)
                    {
                        cost += 0.35 * next_ball_dist;
                    }
                }
            }
        }
        if strategy == Strategy::EstimatedTime {
            let crowded = world.objects().any(|other| {
                other.id != item.id
                    && other.eligible(now, cfg)
                    && other.position.distance(item.position) < 180.
            });
            let wall = clearance(item.position, params.arena_bounds_mm)
                .is_some_and(|distance| distance < params.clearance_mm);
            let blocked = world.objects().any(|other| {
                if other.kind != Kind::Bucket || other.id == item.id || !other.eligible(now, cfg) {
                    return false;
                }
                let (range, direction) = pose.relative(other.position);
                let diff = direction - bearing;
                let along = range * diff.cos();
                along > 0.
                    && along < distance
                    && (range * diff.sin()).abs()
                        < params.clearance_mm + cfg.camera.bucket_diameter_mm * 0.5
            });
            cost += bearing.abs() * per_rad
                + uncertainty
                + speed
                    * (item.failures as f32 * 1.5 + 1. - item.confidence
                        + if crowded { 0.6 } else { 0. }
                        + if wall { 0.9 } else { 0. }
                        + if blocked { 2.5 } else { 0. });
        }
        let visual_source = if item.kind == Kind::Ball
            && cfg.world_map.far_ball_min_confidence > 0.0
            && cfg.world_map.far_ball_min_confidence < cfg.world_map.min_confidence
            && item.confidence < cfg.world_map.min_confidence
        {
            None
        } else {
            item.source
        };
        NavigationTarget {
            id: item.id,
            kind: item.kind,
            position: item.position,
            distance_mm: distance,
            bearing_rad: bearing,
            confidence: item.confidence,
            source: visual_source,
            cost,
            uncertainty,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn choose(
        &mut self,
        world: &WorldMap,
        kind: Kind,
        pose: Pose,
        quality: Quality,
        now: Instant,
        freeze: bool,
        cfg: &Config,
    ) -> Option<NavigationTarget> {
        let global = match kind {
            Kind::Ball => cfg.planner.ball_strategy,
            Kind::Bucket => cfg.planner.bucket_strategy,
        } == Strategy::Global;
        let freeze = freeze
            || (global
                && self
                    .locked
                    .and_then(|id| world.get(id))
                    .is_some_and(|item| {
                        item.visible()
                            && item.eligible(now, cfg)
                            && item.kind == kind
                            && pose.position.distance(item.position) < 450.
                    }));
        if global && quality == Quality::Good && !freeze {
            self.route.refresh(world, pose, kind, now, cfg);
        } else if quality != Quality::Good || !global {
            self.route.invalidate();
        }
        let use_route =
            global && quality == Quality::Good && !freeze && self.route.best().is_some();
        let valid = |item: &&Object| {
            let freeze_grace = freeze
                && Some(item.id) == self.locked
                && quality == Quality::Limited
                && now.saturating_duration_since(item.last_seen) <= Duration::from_millis(250);
            let low_conf_far = item.kind == Kind::Ball
                && cfg.world_map.far_ball_min_confidence > 0.0
                && cfg.world_map.far_ball_min_confidence < cfg.world_map.min_confidence
                && item.confidence < cfg.world_map.min_confidence;
            item.kind == kind
                && item.eligible(now, cfg)
                && quality != Quality::Lost
                && ((item.visible() && !low_conf_far)
                    || freeze_grace
                    || (quality == Quality::Good && cfg.navigation.memory_guided_search))
                && !clearance(item.position, cfg.planner.arena_bounds_mm)
                    .is_some_and(|distance| distance < -item.error_mm)
        };
        let clear = |item: &Object| {
            first_obstruction(pose, item.position, item.id, world, now, cfg).is_none()
        };
        let prefer_clear = !freeze
            && quality == Quality::Good
            && cfg.planner.tangent_avoidance
            && cfg.map_control()
            && (cfg.assist() || cfg.planner.arena_bounds_mm == [0.; 4])
            && world.objects().filter(valid).any(clear);
        let reachable = |item: &&Object| valid(item) && (!prefer_clear || clear(item));
        let ranked = use_route
            && world
                .objects()
                .filter(reachable)
                .any(|item| self.route.choice(item.id).is_some());
        let candidates = world.objects().filter(reachable).filter_map(|item| {
            let mut target = Self::target(item, world, pose, now, cfg);
            if ranked {
                target.cost = self.route.choice(item.id)?.cost * cfg.planner.travel_mm_s;
            }
            Some(target)
        });
        let current = candidates.clone().find(|item| Some(item.id) == self.locked);
        if freeze && self.locked.is_some() {
            self.challenger = None;
            self.streak = 0;
            return current;
        }
        let Some(minimum) = candidates
            .clone()
            .min_by(|first, second| first.cost.total_cmp(&second.cost))
        else {
            self.clear();
            return None;
        };
        let best = candidates
            .filter(|item| {
                if ranked {
                    item.cost == minimum.cost
                } else {
                    item.cost - minimum.cost <= minimum.uncertainty.max(item.uncertainty)
                }
            })
            .min_by(|first, second| {
                second
                    .source
                    .is_some()
                    .cmp(&first.source.is_some())
                    .then(first.bearing_rad.abs().total_cmp(&second.bearing_rad.abs()))
                    .then(second.confidence.total_cmp(&first.confidence))
                    .then(first.cost.total_cmp(&second.cost))
                    .then(first.id.cmp(&second.id))
            })
            .unwrap_or(minimum);
        if let Some(old) = current.filter(|_| cfg.planner.target_lock) {
            let relative = old.cost * cfg.planner.switch_advantage.clamp(0., 1.);
            let threshold = if ranked {
                relative.min(0.6 * cfg.planner.travel_mm_s)
            } else {
                relative.max(old.uncertainty.max(best.uncertainty))
            };
            if best.id == old.id
                || old.cost - best.cost < threshold
                || (!ranked && best.source.is_none())
            {
                self.challenger = None;
                self.streak = 0;
                return Some(old);
            }
            if self.challenger != Some(best.id) {
                self.challenger = Some(best.id);
                self.streak = 0;
            }
            self.streak = self.streak.saturating_add(1);
            if self.streak < cfg.planner.switch_confirm_frames.max(1) {
                return Some(old);
            }
        }
        if self.locked.is_some() && self.locked != Some(best.id) {
            self.switches = self.switches.saturating_add(1);
        }
        self.challenger = None;
        self.streak = 0;
        self.locked = Some(best.id);
        Some(best)
    }
}
