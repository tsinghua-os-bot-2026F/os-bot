use akars::{
    config::{Config, Strategy},
    geometry::{Kind, Measurement, Point, Pose},
    odometry::Quality,
    planner::Planner,
    route,
    world_map::{Observation, State, WorldMap},
};
use std::time::Instant;

pub fn layout(count: usize, now: Instant, cfg: &Config) -> WorldMap {
    let balls = [
        (380., 370.),
        (410., 1020.),
        (420., 1690.),
        (850., 780.),
        (880., 2010.),
        (1310., 1180.),
        (1440., 420.),
        (1610., 1770.),
        (1990., 620.),
        (2070., 1470.),
    ];
    let buckets = [(270., 2110.), (2110., 2110.), (1090., 230.), (2140., 1040.)];
    let mut world = WorldMap::default();
    for (kind, points) in [(Kind::Ball, &balls[..]), (Kind::Bucket, &buckets[..count])] {
        let observations: Vec<_> = points
            .iter()
            .enumerate()
            .map(|(source, &(forward, left))| Observation {
                source,
                width: 75.,
                measurement: Measurement {
                    local: Point { forward, left },
                    error_mm: 25.,
                    confidence: 0.95,
                },
            })
            .collect();
        for _ in 0..cfg
            .world_map
            .ball_confirm_frames
            .max(cfg.world_map.bucket_confirm_frames)
        {
            world.observe(kind, &observations, Pose::default(), now, cfg);
        }
    }
    world.begin_frame(now, cfg);
    world
}

pub fn simulate(count: usize, strategy: Strategy, cfg: &Config) -> (f32, f32, f32) {
    let now = Instant::now();
    let mut cfg = *cfg;
    cfg.planner.ball_strategy = strategy;
    cfg.planner.bucket_strategy = strategy;
    cfg.planner.arena_bounds_mm = [0., 0., 2400., 2400.];
    let mut pose = Pose {
        position: Point {
            forward: 200.,
            left: 1200.,
        },
        heading: 0.,
    };
    let mut world = layout(count, now, &cfg);
    let mut distance = 0.;
    let mut turns = 0.;
    let mut seconds = 0.;
    for _ in 0..10 {
        let mut planner = Planner::default();
        let ball = planner
            .choose(&world, Kind::Ball, pose, Quality::Good, now, false, &cfg)
            .unwrap();
        let mut loaded = world;
        loaded.change(ball.id).unwrap().state = State::PendingGrab;
        loaded.held(ball.id);
        let at_ball = Pose {
            position: ball.position,
            heading: pose.position.bearing(ball.position),
        };
        let bucket = Planner::default()
            .choose(
                &loaded,
                Kind::Bucket,
                at_ball,
                Quality::Good,
                now,
                false,
                &cfg,
            )
            .unwrap();
        let leg = route::evaluate(&world, pose, ball.id, bucket.id, now, &cfg).unwrap();
        distance += leg.distance_mm;
        turns += leg.turn_rad.to_degrees();
        seconds += leg.seconds;
        pose = leg.exit;
        world.change(ball.id).unwrap().state = State::Deposited;
    }
    assert_eq!(
        world
            .objects()
            .filter(|item| item.state == State::Deposited)
            .count(),
        10
    );
    (distance, turns, seconds)
}
