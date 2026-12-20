//! Loaded P3 only. A route score is never permission to drive through an obstacle.
use super::{config::Config, Guidance, Kind, Motor, RobotState, Sightings, Spatial};
use crate::{
    geometry::{Point, Pose},
    odometry::{wrap_angle, Alignment, Quality},
    planner::clearance,
    route::segment_distance,
    world_map::{Id, Object, State},
};
use std::time::{Duration, Instant};

mod court;
mod memory;
mod mission;
mod plan;
#[cfg(test)]
mod regression;
mod search;
#[cfg(test)]
use crate::route::tangent_waypoint;
use court::Court;
use memory::Memory;
pub(super) use mission::{ball_command, Mission};

const FINAL_MM: f32 = 450.;
const STEP_MM: f32 = 60.;
const STEP_ENVELOPE_MM: f32 = 120.;
const TURN_SPEED: i32 = 22;
const MAX_SIDE_MM: f32 = 1000.;
const MAX_LEG_MM: f32 = 2200.;
const SETTLE: Duration = Duration::from_millis(140);

#[derive(Clone, Copy, Debug)]
struct Disc {
    id: Option<Id>,
    center: Point,
    radius: f32,
    ball: bool,
}

#[derive(Clone)]
struct Scene {
    court: Court,
    visual_goal: Option<Point>,
    pose: Pose,
    discs: Vec<Disc>,
    stop: f32,
    margin: f32,
    unknown: bool,
}

impl Scene {
    #[cfg(test)]
    fn new(spatial: &Spatial, input: Sightings<'_>, now: Instant, cfg: &Config) -> Self {
        let mut s = *spatial;
        s.observe(input, now, cfg);
        let mut memory = Memory::default();
        memory.observe(&mut s, input, input.balls.unwrap_or_default(), now, cfg);
        Self::build(&s, &memory, now, super::image_age_ms(input.stamp, cfg), cfg)
    }

    fn build(s: &Spatial, memory: &Memory, now: Instant, age: u64, cfg: &Config) -> Self {
        let local = &s.local;
        let stop = local.odom.braking_distance_mm(
            cfg.chassis.brake_decel_mm_s2,
            age.saturating_add(cfg.chassis.brake_lookahead_ms),
        );
        let margin = cfg.planner.clearance_mm + local.error_mm + 20.;
        let mut scene = Self {
            court: memory.court,
            pose: local.odom.pose(),
            discs: Vec::with_capacity(crate::world_map::CAPACITY),
            stop,
            margin,
            visual_goal: None,
            unknown: memory.unknown || age > 220,
        };
        for item in s.world.objects() {
            if Some(item.id) == s.world.carried
                || matches!(
                    item.state,
                    State::PendingGrab | State::Carried | State::Deposited
                )
            {
                continue;
            }
            let ball = item.kind == Kind::Ball;
            let diameter = if ball {
                cfg.camera.ball_diameter_mm
            } else {
                cfg.camera.bucket_diameter_mm
            };
            let mut disc = Disc {
                id: Some(item.id),
                center: item.position,
                ball,
                radius: margin + diameter * 0.5 + item.uncertainty(now),
            };
            if let Some((id, center, at)) = memory.contact {
                if !ball
                    && id == item.id
                    && now.saturating_duration_since(at) < Duration::from_secs(7)
                    && center.distance(item.position) < 180.
                    && scene.pose.position.distance(center) < 850.
                {
                    disc.center = center;
                    disc.radius = cfg.planner.clearance_mm + diameter * 0.5 + 55.;
                }
            }
            scene.discs.push(disc);
        }
        for h in memory.hints.iter().flatten() {
            // Keep independent sources even when their uncertainty discs overlap.
            if h.mapped.is_some_and(|id| {
                s.world.get(id).is_some_and(|o| {
                    matches!(
                        o.state,
                        State::PendingGrab | State::Carried | State::Deposited
                    )
                })
            }) {
                continue;
            }
            scene.discs.push(Disc {
                id: h.mapped,
                center: h.center,
                ball: true,
                radius: margin
                    + cfg.camera.ball_diameter_mm * 0.5
                    + h.error
                    + if h.strong { 0. } else { 25. },
            });
        }
        scene
    }

    fn blocker(&self, a: Point, b: Point, target: Option<Id>) -> Option<Disc> {
        self.discs
            .iter()
            .copied()
            .filter(|d| target.is_none() || d.id != target)
            .filter_map(|d| {
                let (along, gap) = segment_distance(a, b, d.center);
                // A pickup/deposit is a finite segment, not an infinite ray.
                // Keep the endpoint caps: a ball just behind the target can
                // still touch the chassis envelope, while a distant ball on
                // the same ray must not veto this approach.
                (gap <= d.radius
                    && ((0.0..=1.0).contains(&along)
                        || a.distance(d.center) <= d.radius
                        || b.distance(d.center) <= d.radius))
                    .then_some((along, d))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, d)| d)
    }

    fn emergency(&self) -> bool {
        let end = self.pose.project(Point::polar(self.stop + 80., 0.));
        self.unknown
            || self.discs.iter().any(|d| {
                d.ball && segment_distance(self.pose.position, end, d.center).1 <= d.radius
            })
    }

    fn turn_clear(&self, cfg: &Config) -> bool {
        self.pivot(self.pose.position, cfg)
    }

    // Include the end of the reverse and the next pivot in a prospective
    // delivery. Only the receiving rim gets the local contact allowance.
    fn exit_point(from: Point, goal: &Object, cfg: &Config) -> Point {
        let reach = cfg.camera.deposit_rim_mm
            + cfg.camera.bucket_diameter_mm * 0.5
            + cfg.bucket.deposit_backoff_dist_mm;
        Pose {
            position: goal.position,
            heading: goal.position.bearing(from),
        }
        .project(Point::polar(reach, 0.))
    }

    fn exit_clear(&self, from: Point, goal: &Object, cfg: &Config) -> bool {
        let exit = Self::exit_point(from, goal, cfg);
        if !self.court.fits(exit, self.margin)
            || clearance(exit, cfg.planner.arena_bounds_mm).is_some_and(|gap| gap < self.margin)
        {
            return false;
        }
        self.discs.iter().all(|d| {
            d.id == Some(goal.id)
                || exit.distance(d.center) > d.radius + cfg.chassis.wheel_base_mm * 0.5
        })
    }

    fn delivery_blocker(&self, from: Point, goal: &Object, cfg: &Config) -> Option<Disc> {
        self.blocker(from, goal.position, Some(goal.id))
            .or_else(|| {
                let exit = Self::exit_point(from, goal, cfg);
                self.discs.iter().copied().find(|d| {
                    d.id != Some(goal.id)
                        && exit.distance(d.center) <= d.radius + cfg.chassis.wheel_base_mm * 0.5
                })
            })
    }

    fn inside(&self, p: Point, start: Point, goal: Point, cfg: &Config) -> bool {
        if !self.court.fits(p, self.margin + self.stop) {
            return false;
        }
        if cfg.planner.arena_bounds_mm != [0.; 4] {
            return clearance(p, cfg.planner.arena_bounds_mm)
                .is_some_and(|gap| gap >= self.margin + self.stop);
        }
        // No surveyed world frame: bound the excursion relative to the ORIGINAL
        // sight line. Never slide the corridor forward with each encoder pulse.
        let (along, lateral) = segment_distance(start, goal, p);
        // Allow the measured pivot to drift slightly about its start.
        along * start.distance(goal) >= -25.
            && along <= 1.
            && lateral <= MAX_SIDE_MM
            && start.distance(p) <= MAX_LEG_MM
    }

    fn pivot(&self, p: Point, cfg: &Config) -> bool {
        self.discs
            .iter()
            .all(|d| p.distance(d.center) > d.radius + cfg.chassis.wheel_base_mm * 0.5 + self.stop)
    }

    fn clear_waypoint(&self, m: &Maneuver, target: &Object, cfg: &Config) -> bool {
        let valid = |point: Point| {
            self.inside(point, m.start, m.goal, cfg)
                && point.distance(target.position) > FINAL_MM
                && self.pivot(point, cfg)
        };
        let direct = |p| {
            self.blocker(p, target.position, Some(target.id)).is_none()
                && self.exit_clear(p, target, cfg)
        };
        self.inside(self.pose.position, m.start, m.goal, cfg)
            && (cfg.planner.arena_bounds_mm == [0.; 4]
                || self.inside(target.position, m.start, m.goal, cfg))
            && valid(m.via)
            && self.blocker(self.pose.position, m.via, None).is_none()
            && (direct(m.via)
                || (!m.second_leg
                    && valid(m.second)
                    && self.blocker(m.via, m.second, None).is_none()
                    && direct(m.second)))
    }

    fn bypass(&self, target: &Object, now: Instant, cfg: &Config) -> Option<Maneuver> {
        let start = self.pose.position;
        let goal = target.position;
        if self.unknown || !self.turn_clear(cfg) || start.distance(goal) <= FINAL_MM {
            return None;
        }
        let heading = start.bearing(goal);
        let mut best = None;
        let mut cost = f32::INFINITY;
        // A straight delivery may trap the car between a rim and another
        // ball. Change the entry angle before reaching the final approach.
        if self.blocker(start, goal, Some(target.id)).is_none() {
            let obstacle = self.delivery_blocker(start, target, cfg)?;
            if !obstacle.ball {
                return None;
            }
            let approach = Pose {
                position: start,
                heading,
            };
            for forward in [180., 330., 490.] {
                for left in [-210., 210., -360., 360., -510., 510.] {
                    let via = approach.project(Point { forward, left });
                    let exit = Self::exit_point(via, target, cfg);
                    let route = Maneuver {
                        bucket: target.id,
                        start,
                        goal,
                        via,
                        second: via,
                        second_leg: true,
                        obstacle,
                        returning: false,
                        started: now,
                        last: None,
                    };
                    if route.length() < cost
                        && obstacle.center.distance(exit)
                            > obstacle.radius + cfg.chassis.wheel_base_mm * 0.5 + STEP_MM
                        && self.clear_waypoint(&route, target, cfg)
                    {
                        best = Some(route);
                        cost = route.length();
                    }
                }
            }
            return best;
        }
        for &obstacle in self
            .discs
            .iter()
            .filter(|d| d.ball && segment_distance(start, goal, d.center).1 <= d.radius)
        {
            let reach = obstacle.radius + self.stop + cfg.chassis.wheel_base_mm * 0.5 + 85.;
            for side in [-1., 1.] {
                for offset in [1., 1.3, 1.6] {
                    let waypoint = |along: f32| {
                        Pose {
                            position: obstacle.center,
                            heading,
                        }
                        .project(Point {
                            forward: along * reach,
                            left: side * offset * reach,
                        })
                    };
                    let via = waypoint(-0.60);
                    let second = waypoint(0.65);
                    let route = Maneuver {
                        bucket: target.id,
                        start,
                        goal,
                        via,
                        second,
                        second_leg: false,
                        obstacle,
                        returning: false,
                        started: now,
                        last: None,
                    };
                    let length = route.length();
                    if length < cost
                        && self.clear_waypoint(&route, target, cfg)
                        && self.inside(second, start, goal, cfg)
                        && self.pivot(second, cfg)
                        && self.blocker(via, second, None).is_none()
                        && self.blocker(second, goal, Some(target.id)).is_none()
                    {
                        cost = length;
                        best = Some(route);
                    }
                }
            }
        }
        best
    }
}

#[derive(Clone, Copy, Debug)]
struct Maneuver {
    bucket: Id,
    start: Point,
    goal: Point,
    via: Point,
    second: Point,
    second_leg: bool,
    obstacle: Disc,
    returning: bool,
    started: Instant,
    last: Option<(Pose, Guidance)>,
}

impl Maneuver {
    fn length(&self) -> f32 {
        self.start.distance(self.via)
            + self.via.distance(self.second)
            + self.second.distance(self.goal)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Guard {
    search: search::Search,
    holding: Option<Instant>,
    protected: Option<Disc>,
    epoch: Option<u32>,
    stopped_since: Option<Instant>,
    clear: u8,
    maneuver: Option<Maneuver>,
    switched: bool,
    reason: &'static str,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Action {
    Follow,
    Detour,
    Hold(&'static str),
    Switch(Id),
    ReviewBearing(u32),
    Scan(i32),
    Pulse(Guidance),
    Abort(&'static str),
}

impl Guard {
    pub(super) fn detouring(&self) -> bool {
        self.maneuver.is_some()
    }

    // A second bearing is a reason to look, never permission to advance.
    // Allow one switch per trip, preserving the search's cumulative turn.
    fn review_alternative(
        &mut self,
        action: Action,
        scene: &Scene,
        s: &Spatial,
        memory: &Memory,
        now: Instant,
        cfg: &Config,
    ) -> Action {
        if !matches!(action, Action::Hold("p3_bearing_blocked" | "p3_no_path"))
            || self.switched
            || scene.unknown
            || !scene.turn_clear(cfg)
            || !self.settled(s, now, cfg)
        {
            return action;
        }
        let Some(current) = self.search.tracking.and_then(|key| memory.by_key(key)) else {
            return action;
        };
        let pose = scene.pose;
        let heading = current.direction(pose, s, now, cfg);
        let next = memory
            .reds()
            .filter(|r| {
                r.confirmed
                    && r.key != current.key
                    && r.coordinate(s, now, cfg).is_none()
                    && (r.id.is_none() || r.id != current.id)
            })
            .filter(|r| {
                let bearing = r.direction(pose, s, now, cfg);
                if wrap_angle(bearing - heading).abs() < 0.45 {
                    return false;
                }
                let end = pose.project(Point::polar(1100., bearing));
                scene.blocker(pose.position, end, r.id).is_none()
            })
            .max_by_key(|r| r.seen);
        if let Some(other) = next {
            self.switched = true;
            eprintln!(
                "[p3-seek] blocked_red={} review_red={}",
                current.key, other.key
            );
            return Action::ReviewBearing(other.key);
        }
        action
    }

    fn settled(&self, s: &Spatial, now: Instant, cfg: &Config) -> bool {
        let odom = &s.local.odom;
        let threshold = cfg.chassis.stop_v_mm_s;
        self.stopped_since.is_some_and(|since| {
            now.saturating_duration_since(since) >= SETTLE
                && odom.velocity_updated_after(since)
                && odom.is_physically_stopped(threshold, now)
                && odom.wheels_stopped(threshold)
        })
    }

    fn decide(
        &mut self,
        scene: &Scene,
        s: &Spatial,
        near: bool,
        command: Guidance,
        now: Instant,
        cfg: &Config,
    ) -> Action {
        let origin = scene.pose.position;
        let target = s
            .plan
            .locked
            .and_then(|id| s.world.get(id))
            .filter(|o| o.kind == Kind::Bucket && o.eligible(now, cfg));
        let near = near || target.is_some_and(|o| origin.distance(o.position) <= FINAL_MM);
        let blocked = target
            .and_then(|t| {
                if near {
                    scene.blocker(origin, t.position, Some(t.id))
                } else {
                    scene.delivery_blocker(origin, t, cfg)
                }
            })
            .or_else(|| {
                scene
                    .visual_goal
                    .and_then(|p| scene.blocker(origin, p, target.map(|t| t.id)))
            });
        // A clear inbound segment is not enough: a direct run must also leave
        // room to reverse away from the rim and pivot back into the court.
        let exit_blocked = target.is_some_and(|t| !scene.exit_clear(origin, t, cfg));
        let emergency = scene.emergency();
        if let Some(mut m) = self.maneuver {
            if near
                || !cfg.planner.carry_detour
                || self.epoch != Some(s.local.resets)
                || now.saturating_duration_since(m.started) > Duration::from_secs(55)
            {
                return Action::Abort("p3_interrupted");
            }
            let Some(goal) = target.filter(|t| t.id == m.bucket) else {
                return Action::Abort("p3_lost_bucket");
            };
            if scene.unknown {
                return Action::Hold("p3_unknown_scene");
            }
            if !self.settled(s, now, cfg) {
                return Action::Hold("p3_settle");
            }
            if let Some((start, command)) = m.last {
                let turn = wrap_angle(scene.pose.heading - start.heading);
                let progress = match command {
                    Guidance::Shift(_) => {
                        (2.0..=STEP_ENVELOPE_MM).contains(&-start.backed_mm(origin))
                            && turn.abs() < 0.14
                            && origin.distance(m.via) < start.position.distance(m.via)
                    }
                    Guidance::Rotate(speed) => {
                        let physical =
                            speed.signum() as f32 * if cfg.chassis.turn_reverse { 1. } else { -1. };
                        (0.01..=0.45).contains(&(turn * physical))
                            && start.position.distance(origin) < 25.
                    }
                    _ => false,
                };
                if !progress {
                    return Action::Abort("p3_no_progress");
                }
            }
            if !scene.inside(origin, m.start, m.goal, cfg) {
                return Action::Abort("p3_detour_invalid");
            }
            // Re-evaluate to the live bucket coordinate, not a synthetic exit.
            let direct = scene.delivery_blocker(origin, goal, cfg).is_none()
                && scene.exit_clear(origin, goal, cfg);
            if !m.returning && origin.distance(m.via) <= STEP_MM {
                if direct {
                    m.returning = true;
                } else if !m.second_leg {
                    m.second_leg = true;
                    m.via = m.second;
                } else {
                    return Action::Abort("p3_exit_blocked");
                }
            }
            if (m.returning && !direct) || (!m.returning && !scene.clear_waypoint(&m, goal, cfg)) {
                return Action::Abort("p3_path_changed");
            }
            let (_, angle) = scene
                .pose
                .relative(if m.returning { goal.position } else { m.via });
            let command = if angle.abs() > 0.10 {
                if !scene.turn_clear(cfg) {
                    return Action::Abort("p3_turn_blocked");
                }
                Guidance::Rotate(if angle > 0. { -TURN_SPEED } else { TURN_SPEED })
            } else if !m.returning {
                let step = scene
                    .pose
                    .project(Point::polar(STEP_ENVELOPE_MM + scene.stop, 0.));
                if emergency
                    || !scene.inside(step, m.start, m.goal, cfg)
                    || scene.blocker(origin, step, None).is_some()
                {
                    return Action::Abort("p3_step_blocked");
                }
                Guidance::Shift(cfg.bucket.search_speed)
            } else {
                if emergency {
                    self.maneuver = Some(Maneuver { last: None, ..m });
                    return Action::Hold("p3_unconfirmed");
                }
                self.protected = Some(m.obstacle);
                self.maneuver = None;
                self.clear = 0;
                return Action::Hold("p3_reacquire");
            };
            self.maneuver = Some(Maneuver {
                last: Some((scene.pose, command)),
                ..m
            });
            return Action::Pulse(command);
        }

        let scan = if let Guidance::Rotate(speed) = command {
            Some(speed)
        } else {
            None
        };
        let tracking = matches!(command, Guidance::Visual(_));
        let seeking_view = scan.is_some() && !near;
        if !emergency
            && ((blocked.is_none() && !exit_blocked) || seeking_view)
            && (tracking || scan.is_some())
        {
            if scan.is_some() && !scene.turn_clear(cfg) {
                self.clear = 0;
                return Action::Hold("p3_turn_blocked");
            }
            if self.stopped_since.is_some() {
                if !self.settled(s, now, cfg) {
                    return Action::Hold("p3_settle");
                }
                self.clear = self.clear.saturating_add(1);
                if self.clear < 3 {
                    return Action::Hold("p3_confirm_clear");
                }
            }
            self.stopped_since = None;
            self.clear = 0;
            return scan.map_or(Action::Follow, Action::Scan);
        }
        self.clear = 0;
        if !self.settled(s, now, cfg) {
            return Action::Hold("p3_brake");
        }
        if near || scene.unknown {
            return Action::Hold("p3_hold");
        }
        if target.is_none() && blocked.is_none() {
            return Action::Hold("p3_wait_bucket");
        }
        if blocked.is_none() && !exit_blocked {
            return Action::Hold("p3_wait_clear");
        }
        if let Some(other) = s.world.objects().find(|other| {
            !self.switched
                && other.kind == Kind::Bucket
                && target.is_none_or(|goal| other.id != goal.id)
                && other.eligible(now, cfg)
                && scene.court.corner(other.position)
                && origin.distance(other.position) > FINAL_MM
                && scene.exit_clear(origin, other, cfg)
                && scene
                    .blocker(origin, other.position, Some(other.id))
                    .is_none()
        }) {
            self.switched = true;
            return Action::Switch(other.id);
        }
        let Some(goal) = target else {
            return Action::Hold("p3_bearing_blocked");
        };
        if cfg.planner.carry_detour
            && self.epoch == Some(s.local.resets)
            && goal.visible()
            && self.protected.is_none()
        {
            if let Some(route) = scene.bypass(goal, now, cfg) {
                self.maneuver = Some(route);
                return Action::Detour;
            }
        }
        Action::Hold("p3_no_path")
    }
}

// One bounded P3 pulse, never a general map-shift permission for assist-only.
// Brake before the next capture, check both signed progress and fresh vision afterwards.
fn pulse(
    spatial: &mut Spatial,
    fresh_capture: &mut bool,
    motor: &mut Motor,
    cfg: &Config,
    command: Guidance,
) -> bool {
    let start = spatial.local.odom.pose();
    let epoch = spatial.local.resets;
    let (left, right) = match command {
        Guidance::Rotate(speed) => {
            if cfg.chassis.turn_reverse {
                (-speed, speed)
            } else {
                (speed, -speed)
            }
        }
        Guidance::Shift(speed)
            if speed == cfg.bucket.search_speed
                && cfg.planner.carry_detour
                && cfg.assist()
                && cfg.planner.carry_guard =>
        {
            (speed, speed)
        }
        _ => return false,
    };
    let deadline = Instant::now() + Duration::from_millis(135);
    motor.drive(left, right);
    let ok = loop {
        let now = Instant::now();
        if super::stop_requested()
            || !motor.encoder_healthy()
            || spatial.local.resets != epoch
            || spatial.local.quality(now, cfg) != Quality::Good
        {
            break false;
        }
        let pose = spatial.local.odom.pose();
        if now >= deadline
            || start.position.distance(pose.position) >= STEP_MM
            || wrap_angle(pose.heading - start.heading).abs() >= 0.105
        {
            break true;
        }
        std::thread::sleep(Duration::from_millis(10));
        if motor.encoder_poll_ready() {
            if let Ok(ticks) = motor.read_encoder() {
                spatial.encoder_wheels_guarded(
                    ticks,
                    motor.encoder_sample_time.unwrap_or(now),
                    motor.commanded_wheels(),
                    false,
                    cfg,
                );
            }
        }
    };
    motor.brake();
    *fresh_capture = true;
    ok
}

#[cfg(test)]
#[allow(clippy::items_after_test_module)]
mod tests {
    use super::*;
    use crate::{
        bucket::FrameView,
        camera::PlanarFormat,
        detector::{Box2d, Detection},
        frame_feed::Stamp,
        geometry::Measurement,
        world_map::Observation,
    };

    fn fixture() -> (Config, Spatial, Guard, Scene, Instant) {
        let cfg: Config = toml::from_str(include_str!("../../profiles/09-p3.toml")).unwrap();
        let mut s = Spatial::default();
        let now = Instant::now();
        for ms in [160, 80, 0] {
            let at = now - Duration::from_millis(ms);
            s.local.sample((0, 0), at, false, &cfg);
            s.world.begin_frame(at, &cfg);
            s.world.observe(
                Kind::Bucket,
                &[Observation {
                    measurement: Measurement {
                        local: Point::polar(3000., 0.),
                        confidence: 0.95,
                        error_mm: 80.,
                    },
                    width: 82.,
                    source: 0,
                }],
                Pose::default(),
                at,
                &cfg,
            );
        }
        let id = s.world.objects().next().unwrap().id;
        s.plan.force_target(id);
        // B120-0-box.jpg: measured centre x=330, bottom=205, 32x29 px.
        let detections = [Detection {
            bbox: Box2d {
                x: 330.,
                y: 190.5,
                w: 32.,
                h: 29.,
            },
            score: 0.9,
            ..Default::default()
        }];
        let scene = Scene::new(
            &s,
            Sightings {
                stamp: Stamp {
                    sequence: 1,
                    requested: now,
                    delivered: now,
                },
                frame: FrameView {
                    pixels: &[],
                    width: 640,
                    height: 360,
                    planar: PlanarFormat::I422,
                },
                buckets: Some(&[]),
                balls: Some(&detections),
                ball_conf: 0.5,
                carrying: true,
            },
            now,
            &cfg,
        );
        let guard = Guard {
            epoch: Some(0),
            stopped_since: Some(now - SETTLE),
            ..Default::default()
        };
        (cfg, s, guard, scene, now)
    }

    #[test]
    fn loaded_bypass_turns_steps_returns_and_resumes_visual_tracking() {
        let (cfg, mut s, mut guard, mut scene, mut now) = fixture();
        assert_eq!(
            guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
            Action::Detour
        );
        let route = guard.maneuver.unwrap();
        let mut ticks = (0, 0);
        let mut stepped = false;
        let mut turned_back = false;
        for _ in 0..175 {
            let action = guard.decide(&scene, &s, false, Guidance::Hold, now, &cfg);
            match action {
                Action::Pulse(Guidance::Rotate(speed)) => {
                    turned_back |= stepped && guard.maneuver.unwrap().returning;
                    ticks.0 -= speed.signum() * 270;
                    ticks.1 -= speed.signum() * 270;
                }
                Action::Pulse(Guidance::Shift(speed)) => {
                    assert_eq!(speed, cfg.bucket.search_speed);
                    stepped = true;
                    ticks.0 -= 840;
                    ticks.1 += 840;
                }
                Action::Hold("p3_reacquire") => break,
                unexpected => panic!("{unexpected:?} pose={:?} via={:?}", scene.pose, route.via),
            }
            now += Duration::from_millis(130);
            s.local.sample(ticks, now, true, &cfg);
            guard.stopped_since = Some(now);
            now += SETTLE;
            s.local.sample(ticks, now, false, &cfg);
            scene.pose = s.local.odom.pose();
            assert!(scene.pose.position.distance(route.obstacle.center) > route.obstacle.radius);
            let in_view = scene
                .pose
                .relative(s.world.get(route.bucket).unwrap().position)
                .1
                .abs()
                < 0.55;
            s.world.change(route.bucket).unwrap().source = in_view.then_some(0);
        }
        assert!(stepped && turned_back && guard.maneuver.is_none());
        assert!(scene.pose.relative(route.goal).1.abs() <= 0.10);
        for _ in 0..2 {
            assert_eq!(
                guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
                Action::Hold("p3_confirm_clear")
            );
        }
        assert_eq!(
            guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
            Action::Follow
        );
    }

    #[test]
    fn selects_free_side_and_refuses_both_sides_blocked() {
        let (cfg, s, mut guard, mut scene, now) = fixture();
        let goal = s.world.get(s.plan.locked.unwrap()).unwrap();
        let first = scene.bypass(goal, now, &cfg).unwrap();
        let obstacle = Disc {
            center: first.via,
            id: None,
            radius: 300.,
            ball: true,
        };
        scene.discs.push(obstacle);
        let other = scene.bypass(goal, now, &cfg).unwrap();
        assert!(first.via.left * other.via.left < 0.);
        scene.discs.push(Disc {
            center: other.via,
            ..obstacle
        });
        assert_eq!(
            guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
            Action::Hold("p3_no_path")
        );
    }

    #[test]
    fn a_direct_bucket_run_stops_when_the_reverse_exit_is_outside_bounds() {
        let (mut cfg, mut s, mut guard, _, now) = fixture();
        cfg.planner.arena_bounds_mm = [1480., -1000., 2300., 1000.];
        let id = s.plan.locked.unwrap();
        s.world.change(id).unwrap().position = Point {
            forward: 2000.,
            left: 0.,
        };
        s.local.odom.x_mm = 1500.;
        let scene = Scene::build(&s, &Memory::default(), now, 80, &cfg);
        let goal = s.world.get(id).unwrap();
        assert!(scene
            .blocker(scene.pose.position, goal.position, Some(id))
            .is_none());
        assert!(!scene.exit_clear(scene.pose.position, goal, &cfg));
        assert_eq!(
            guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
            Action::Hold("p3_no_path")
        );
    }

    #[test]
    fn bypass_requires_stop_and_progress_and_excludes_final_approach() {
        let (cfg, s, mut guard, scene, now) = fixture();
        guard.stopped_since = None;
        assert_eq!(
            guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
            Action::Hold("p3_brake")
        );
        guard.stopped_since = Some(now - SETTLE);
        assert_eq!(
            guard.decide(&scene, &s, true, Guidance::Visual(0), now, &cfg),
            Action::Hold("p3_hold")
        );
        assert_eq!(
            guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
            Action::Detour
        );
        assert!(matches!(
            guard.decide(&scene, &s, false, Guidance::Hold, now, &cfg),
            Action::Pulse(Guidance::Rotate(_))
        ));
        assert_eq!(
            guard.decide(&scene, &s, false, Guidance::Hold, now, &cfg),
            Action::Abort("p3_no_progress")
        );
    }

    #[test]
    fn unobstructed_search_does_not_pulse_or_clamp_p2_speed() {
        let (cfg, _, _, mut scene, now) = fixture();
        scene.discs.clear();
        let mut guard = Guard::default();
        assert_eq!(
            guard.decide(
                &scene,
                &Spatial::default(),
                false,
                Guidance::Rotate(42),
                now,
                &cfg
            ),
            Action::Scan(42)
        );
        for command in [Guidance::Legacy, Guidance::Search] {
            assert!(matches!(
                guard.decide(&scene, &Spatial::default(), false, command, now, &cfg),
                Action::Hold(_)
            ));
        }
    }

    #[test]
    fn tangent_detour_has_clearance_on_both_legs() {
        let start = Point {
            forward: 0.,
            left: 0.,
        };
        let target = Point {
            forward: 1000.,
            left: 0.,
        };
        let obstacle = Point {
            forward: 500.,
            left: 0.,
        };
        let point = tangent_waypoint(start, target, obstacle, 250., 1.).unwrap();
        assert!(segment_distance(start, point, obstacle).1 >= 249.9);
        assert!(segment_distance(point, target, obstacle).1 >= 249.9);
    }

    #[test]
    fn loaded_profile_matches_p2_except_guard_and_sampling() {
        let cfg: Config = toml::from_str(include_str!("../../profiles/09-p3.toml")).unwrap();
        assert!(cfg.planner.carry_guard);
        assert!(cfg.planner.carry_detour);
        assert!(!cfg.localization.calibrated);
        assert_eq!(cfg.planner.arena_bounds_mm, [0.; 4]);
        let p2: toml::Value = toml::from_str(include_str!("../../profiles/08-p2.toml")).unwrap();
        let mut p3: toml::Value =
            toml::from_str(include_str!("../../profiles/09-p3.toml")).unwrap();
        let p2_table = p2.as_table().unwrap();
        let p3_table = p3.as_table_mut().unwrap();
        let p3_planner = p3_table.get_mut("planner").unwrap().as_table_mut().unwrap();
        p3_planner.remove("carry_guard");
        p3_planner.remove("carry_detour");
        p3_table["world_map"]["transport_ball_interval"] =
            p2_table["world_map"]["transport_ball_interval"].clone();
        assert_eq!(p3, p2, "P3 shared settings must stay in sync with P2");
        assert_eq!(cfg.world_map.transport_ball_interval, 1);
        assert!(cfg.mapping_valid());
    }
}

pub(super) fn guide(
    robot: &mut RobotState,
    motor: &mut Motor,
    input: Sightings<'_>,
    near: bool,
    cfg: &Config,
) -> bool {
    let now = Instant::now();
    let guard = &mut robot.transport.guard;
    let s = &mut robot.spatial;
    let mission = &mut robot.mission;
    mission.observe(s, input, input.balls.unwrap_or_default(), now, cfg);
    let mut scene = Scene::build(
        s,
        &mission.memory,
        now,
        super::image_age_ms(input.stamp, cfg),
        cfg,
    );
    let buckets = input.buckets.unwrap_or_default();
    let mut command = Guidance::Hold;
    let epoch = *guard.epoch.get_or_insert(s.local.resets);
    let before = guard.maneuver;
    let previous = robot.bucket.previous_result();
    let tracking = guard.search.tracking;
    let ready = mission.ready(s, motor.encoder_healthy(), now, cfg);
    if ready != Ok(true) || scene.emergency() || robot.pending_lift_verify.is_some() {
        motor.brake();
    }
    if let Some(d) = guard.maneuver.map(|m| m.obstacle).or(guard.protected) {
        scene.discs.push(d);
    }
    let mut action = if epoch != s.local.resets {
        if before.is_some() {
            Action::Abort("p3_origin_lost")
        } else {
            guard.epoch = Some(s.local.resets);
            guard.search.restart();
            guard.switched = false;
            if s.local.last_reset != crate::odometry::ResetCause::Drift {
                guard.protected = None;
            }
            robot.bucket.start();
            Action::Hold("p3_rebuild")
        }
    } else if let Err(reason) = ready {
        Action::Abort(reason)
    } else if ready != Ok(true) || robot.pending_lift_verify.is_some() {
        guard.clear = 0;
        if before.is_some() {
            Action::Abort("p3_feedback_lost")
        } else if robot.pending_lift_verify.is_some() {
            Action::Hold("p3_lift_verify")
        } else {
            Action::Hold("p3_feedback")
        }
    } else if before.is_some() {
        guard.decide(&scene, s, near, command, now, cfg)
    } else {
        match guard
            .search
            .command(s, mission, input, previous, near, now, cfg)
        {
            Err(reason) => Action::Abort(reason),
            Ok(Guidance::Hold) => Action::Hold(guard.search.reason),
            Ok(cmd) => {
                command = cmd;
                if let Guidance::Visual(index) = cmd {
                    let b = buckets[index];
                    if tracking.is_none() {
                        mission.photo = Some("red-verified");
                    }
                    // For a direction-only track, use the width as a conservative
                    // collision horizon. This point never enters the planner.
                    let yaw = memory::bearing(b, input.frame.width, cfg);
                    if s.target.is_none()
                        || s.plan.locked.is_none()
                        || s.target.is_some_and(|o| {
                            o.source != Some(index) || wrap_angle(o.bearing_rad - yaw).abs() > 0.05
                        })
                    {
                        let scale = cfg.camera.image_width / input.frame.width as f32;
                        let width = b.w.max(1) as f32 * scale;
                        let depth = cfg.camera.fx * cfg.camera.bucket_diameter_mm / width;
                        let range = (depth * 1.25 / yaw.cos().max(0.5) + cfg.camera.forward_mm)
                            .max(scene.stop + 260.)
                            .min(5000.);
                        scene.visual_goal = Some(scene.pose.project(Point::polar(range, yaw)));
                        // Exempt only the selected red component itself.
                        if let Some(id) = mission.memory.visible(index).and_then(|r| r.id) {
                            scene.discs.retain(|d| d.ball || d.id != Some(id));
                        }
                    }
                }
                if Spatial::expired(input.stamp, Instant::now())
                    || s.local.quality(Instant::now(), cfg) != Quality::Good
                {
                    Action::Hold("p3_frame_expired")
                } else {
                    let decision = guard.decide(&scene, s, near, cmd, now, cfg);
                    guard.review_alternative(decision, &scene, s, &mission.memory, now, cfg)
                }
            }
        }
    };
    if tracking.is_some() && guard.search.tracking.is_none() && !near {
        robot.bucket.start();
    }
    if let Action::Hold(reason) = action {
        if matches!(
            reason,
            "p3_red_review"
                | "p3_local_sweep"
                | "p3_to_bucket"
                | "p3_full_turn_review"
                | "p3_bucket_lost"
        ) {
            guard.clear = 0;
        }
        if now.saturating_duration_since(*guard.holding.get_or_insert(now)) > Duration::from_secs(4)
        {
            action = Action::Abort("p3_review_timeout");
        }
    } else {
        guard.holding = None;
    }
    if let Some(m) = guard.maneuver {
        if before.is_none() {
            mission.photo = Some("detour-before");
            eprintln!(
                "[p3-route] seq={} bucket={} start={:?} A={:?} B={:?} real_goal={:?} obstacle={:?}",
                input.stamp.sequence, m.bucket, m.start, m.via, m.second, m.goal, m.obstacle
            );
        } else if before.is_some_and(|b| !b.second_leg && m.second_leg) {
            mission.photo = Some("detour-B");
        } else if before.is_some_and(|b| !b.returning && m.returning) {
            mission.photo = Some("detour-exit");
        } else if matches!(action, Action::Pulse(Guidance::Shift(_))) && guard.reason != "p3_step" {
            mission.photo = Some(if m.second_leg {
                "detour-drive-B"
            } else {
                "detour-drive-A"
            });
        }
    } else if before.is_some() {
        mission.photo = Some("detour-after");
        guard.search = Default::default();
        mission.pair = Some(plan::Pair {
            bucket: s.plan.locked,
            ..Default::default()
        });
    }
    if matches!(action, Action::Scan(_) | Action::Follow) {
        s.guidance = command;
        s.reason = guard.search.reason;
    }
    if let Action::Scan(speed) = action {
        guard.stopped_since = None;
        if guard.reason != guard.search.reason {
            eprintln!(
                "[p3-seek] seq={} phase={} spin={} travel_deg={:.1}",
                input.stamp.sequence,
                guard.search.reason,
                speed,
                guard.search.degrees()
            );
        }
        guard.reason = guard.search.reason;
        s.guidance = Guidance::Rotate(speed);
        return super::follow_bucket(
            robot,
            motor,
            buckets,
            near,
            Guidance::Rotate(speed),
            now,
            cfg,
        );
    }
    if action == Action::Follow {
        guard.reason = "";
        return super::follow_bucket(robot, motor, buckets, near, command, now, cfg);
    }
    motor.brake();
    guard.stopped_since.get_or_insert(now);
    let reason = match action {
        Action::Hold(reason) => reason,
        Action::Detour => {
            s.nav.clear_search();
            robot.bucket.start();
            "p3_detour"
        }
        Action::Abort(reason) => {
            robot.field_abort = Some(reason);
            reason
        }
        Action::Switch(id) => {
            guard.search.restart();
            mission.pair = Some(plan::Pair {
                bucket: Some(id),
                ..Default::default()
            });
            s.end_selection();
            s.plan.force_target(id);
            s.plan.switches = s.plan.switches.saturating_add(1);
            robot.bucket.start();
            "p3_switch_bucket"
        }
        Action::ReviewBearing(key) => {
            guard.search.restart();
            mission.pair = Some(plan::Pair {
                key: Some(key),
                ..Default::default()
            });
            s.end_selection();
            s.plan.switches = s.plan.switches.saturating_add(1);
            robot.bucket.start();
            "p3_review_second_bucket"
        }
        Action::Pulse(Guidance::Rotate(_)) if guard.maneuver.is_some_and(|m| m.returning) => {
            "p3_turn_back"
        }
        Action::Pulse(Guidance::Rotate(_)) => "p3_turn",
        Action::Pulse(_) => "p3_step",
        Action::Follow | Action::Scan(_) => unreachable!(),
    };
    if guard.reason != reason {
        eprintln!(
            "[p3] seq={} action={reason} bucket={:?} stop_mm={:.0} quality={:?} waypoint={:?} travel_deg={:.2}",
            input.stamp.sequence,
            s.plan.locked,
            scene.stop,
            s.quality,
            guard.maneuver.map(|m| m.via),guard.search.degrees()
        );
        guard.reason = reason;
    }
    robot.action = reason;
    s.reason = reason;
    s.guidance = Guidance::Hold;
    if let Action::Pulse(command) = action {
        if !guard.settled(s, Instant::now(), cfg) {
            return true;
        }
        s.guidance = command;
        if Spatial::expired(input.stamp, Instant::now())
            || !pulse(s, &mut robot.needs_fresh_capture, motor, cfg, command)
        {
            robot.field_abort = Some("p3_pulse_interrupted");
        }
        guard.stopped_since = Some(Instant::now());
    }
    true
}
