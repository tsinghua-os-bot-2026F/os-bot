#[path = "../tests/support/routes.rs"]
mod routes;

use akars::{
    config::{Config, Strategy},
    geometry::{Kind, Pose},
    odometry::Quality,
    planner::Planner,
    route,
};
use std::time::Instant;

fn main() {
    let cfg: Config = toml::from_str(include_str!("../profiles/07-p1.toml")).unwrap();
    for count in 1..=4 {
        let now = Instant::now();
        let world = routes::layout(count, now, &cfg);
        let mut elapsed = Vec::new();
        for _ in 0..21 {
            let start = Instant::now();
            let choice = route::solve(
                std::hint::black_box(&world),
                Pose::default(),
                Kind::Ball,
                now,
                &cfg,
            )
            .unwrap();
            std::hint::black_box(choice);
            elapsed.push(start.elapsed().as_micros());
        }
        elapsed.sort_unstable();
        println!(
            "buckets={count} cold_solve_us p50={} p95={} max={}",
            elapsed[10], elapsed[19], elapsed[20]
        );
        for kind in [Kind::Ball, Kind::Bucket] {
            let mut planner = Planner::default();
            let mut cfg = cfg;
            cfg.planner.target_lock = false;
            planner
                .choose(
                    &world,
                    kind,
                    Pose::default(),
                    Quality::Good,
                    now,
                    false,
                    &cfg,
                )
                .unwrap();
            elapsed.clear();
            for index in 0..101 {
                let pose = Pose {
                    heading: index as f32 * 0.06 - 3.,
                    ..Default::default()
                };
                let start = Instant::now();
                let target = planner
                    .choose(&world, kind, pose, Quality::Good, now, false, &cfg)
                    .unwrap();
                std::hint::black_box(target);
                elapsed.push(start.elapsed().as_micros());
            }
            elapsed.sort_unstable();
            assert_eq!(planner.route_solves(), 1);
            println!(
                "buckets={count} {kind:?} cached_plan_us p50={} p95={} max={}",
                elapsed[50], elapsed[95], elapsed[100]
            );
        }
        for strategy in [Strategy::Nearest, Strategy::RoundTrip, Strategy::Global] {
            let (mm, degrees, seconds) = routes::simulate(count, strategy, &cfg);
            println!("buckets={count} {strategy:?} drive_mm={mm:.0} turns_deg={degrees:.0} model_s={seconds:.2}");
        }
    }
}
