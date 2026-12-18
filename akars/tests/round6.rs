use akars::{
    bucket::{BucketResult, BucketVision, FrameView},
    camera::PlanarFormat,
    config::{self, Config, ScanMode, Strategy},
    detector::{Box2d, Detection},
    frame_feed::Stamp,
    geometry::{Kind, Measurement, Point, Pose},
    navigation::{ExitCommand, Guidance, Navigation, Sightings, Spatial},
    odometry::{Alignment, Localizer, Quality},
    planner::{shift_clear, Planner},
    world_map::{Observation, State, WorldMap},
};
#[path = "support/routes.rs"]
mod routes;

#[test]
fn p1_ten_ball_benchmark_with_replanning_and_single_multi_bucket_layouts() {
    let cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    assert!(cfg.assist());
    let mut totals = [0.; 3];
    for count in 1..=3 {
        for (index, strategy) in [Strategy::Nearest, Strategy::RoundTrip, Strategy::Global]
            .into_iter()
            .enumerate()
        {
            let (distance, turn, seconds) = routes::simulate(count, strategy, &cfg);
            println!("buckets={count} {strategy:?} drive_mm={distance:.0} turns_deg={turn:.0} model_s={seconds:.2}");
            assert!(distance.is_finite() && seconds.is_finite() && turn.is_finite());
            totals[index] += seconds;
        }
    }
    assert!(totals[2] < totals[0] && totals[2] < totals[1], "{totals:?}");
}

#[test]
fn p1_route_cache_invalidates_on_motion_new_target_and_cooldown() {
    let mut cfg = profile();
    cfg.planner.ball_strategy = Strategy::Global;
    let now = Instant::now();
    let mut world = WorldMap::default();
    let mut planner = Planner::default();
    batch(
        &mut world,
        Kind::Ball,
        &[(850., 200.), (1260., -490.)],
        now,
        &cfg,
    );
    batch(&mut world, Kind::Bucket, &[(1900., 430.)], now, &cfg);
    let select = |planner: &mut Planner, world: &WorldMap, freeze| {
        planner
            .choose(
                world,
                Kind::Ball,
                Pose::default(),
                Quality::Good,
                now,
                freeze,
                &cfg,
            )
            .unwrap()
            .id
    };
    let old = select(&mut planner, &world, false);
    assert_eq!(planner.planned_bucket(), Some(3));
    for _ in 0..5 {
        assert_eq!(select(&mut planner, &world, false), old);
    }
    assert_eq!(planner.route_solves(), 1);
    world.change(old).unwrap().position.forward += 165.;
    assert_eq!(select(&mut planner, &world, true), old);
    assert_eq!(planner.route_solves(), 1);
    select(&mut planner, &world, false);
    assert_eq!(planner.route_solves(), 2);
    batch(&mut world, Kind::Ball, &[(500., -500.)], now, &cfg);
    select(&mut planner, &world, false);
    assert_eq!(planner.route_solves(), 3);
    world.force_cooldown(old, now, &cfg);
    assert_ne!(select(&mut planner, &world, false), old);
    assert_eq!(planner.route_solves(), 4);
    world.begin_frame(now, &cfg);
    assert!(planner
        .choose(
            &world,
            Kind::Ball,
            Pose::default(),
            Quality::Limited,
            now,
            false,
            &cfg
        )
        .is_none());
}

#[test]
fn p1_assist_retargets_a_blocked_lane_without_forgetting_the_ball() {
    let mut cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    cfg.world_map.ball_confirm_frames = 1;
    cfg.world_map.bucket_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    spatial.alignment = Alignment::Ok;
    batch(&mut spatial.world, Kind::Ball, &[(1250., 0.)], now, &cfg);
    assert_eq!(
        spatial.decide(Kind::Ball, false, now, &cfg),
        Guidance::Visual(0)
    );
    let initial = spatial.plan.locked.unwrap();
    batch(&mut spatial.world, Kind::Bucket, &[(760., 0.)], now, &cfg);
    assert_eq!(
        spatial.decide(Kind::Ball, false, now, &cfg),
        Guidance::Search
    );
    assert!(spatial.world.get(initial).unwrap().eligible(now, &cfg));
    spatial.world.begin_frame(at(now, 60), &cfg);
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(1250., 0.), (1550., 1440.)],
        at(now, 60),
        &cfg,
    );
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 60), &cfg),
        Guidance::Visual(1)
    );
    assert_ne!(spatial.plan.locked, Some(initial));
    assert!(spatial
        .world
        .get(initial)
        .unwrap()
        .eligible(at(now, 60), &cfg));
}

#[test]
fn p1_tangent_stays_outside_and_requires_calibration_for_translation() {
    use akars::route::{detour_length, tangent_waypoint};
    let start = point(0., 0.);
    let end = point(1600., 0.);
    let center = point(800., 0.);
    let distance = detour_length(start, end, center, 400.).unwrap();
    assert!((distance - (2. * 480000_f32.sqrt() + 400. * PI / 3.)).abs() < 0.1);
    assert!(detour_length(center, end, center, 400.).is_none());
    let left = tangent_waypoint(start, end, center, 400., -1.).unwrap();
    let right = tangent_waypoint(start, end, center, 400., 1.).unwrap();
    assert!((left.left + right.left).abs() < 0.1 && left.left.abs() > 400.);
    let now = Instant::now();
    let mut cfg = profile();
    cfg.planner.tangent_avoidance = true;
    cfg.planner.arena_bounds_mm = [-500., -1100., 1900., 1100.];
    let mut world = WorldMap::default();
    batch(&mut world, Kind::Ball, &[(1600., 0.)], now, &cfg);
    batch(&mut world, Kind::Bucket, &[(800., 0.)], now, &cfg);
    let target = Planner::default()
        .choose(
            &world,
            Kind::Ball,
            Pose::default(),
            Quality::Good,
            now,
            false,
            &cfg,
        )
        .unwrap();
    let mut nav = Navigation::default();
    let Some(Guidance::Rotate(speed)) = nav.bypass(target, Pose::default(), &world, now, &cfg)
    else {
        panic!("detour must turn first")
    };
    let pose = Pose {
        position: start,
        heading: -speed.signum() as f32 * 0.53,
    };
    assert!(matches!(
        nav.bypass(target, pose, &world, now, &cfg),
        Some(Guidance::Shift(_))
    ));
    let tangent = -speed.signum() as f32 * (354.0_f32 / 800.).asin();
    let approaching = |distance| Pose {
        position: Point::polar(distance, tangent),
        heading: tangent,
    };
    let mut stalled = nav;
    assert_eq!(
        stalled.bypass(target, pose, &world, at(now, 3801), &cfg),
        Some(Guidance::Hold)
    );
    assert_eq!(stalled.lost, Some(target.id));
    let mut crawling = nav;
    for step in 1..=4 {
        let guidance = crawling.bypass(
            target,
            approaching(50. * step as f32),
            &world,
            at(now, step * 3000),
            &cfg,
        );
        if step < 4 {
            assert!(matches!(guidance, Some(Guidance::Shift(_))));
        } else {
            assert_eq!(guidance, Some(Guidance::Hold));
            assert_eq!(crawling.lost, Some(target.id));
        }
    }
    for (time, distance) in [(2200, 160.), (4100, 320.)] {
        assert!(matches!(
            nav.bypass(target, approaching(distance), &world, at(now, time), &cfg),
            Some(Guidance::Shift(_))
        ));
        assert!(nav.lost.is_none());
    }
    let yaw_error = Pose {
        heading: tangent + 0.18,
        ..approaching(320.)
    };
    assert!(matches!(
        nav.bypass(target, yaw_error, &world, at(now, 4400), &cfg),
        Some(Guidance::Rotate(_))
    ));
    assert_eq!(
        nav.bypass(target, approaching(250.), &world, at(now, 8000), &cfg),
        Some(Guidance::Hold)
    );
    assert_eq!(nav.lost, Some(target.id));
    cfg.world_map.assist_only = true;
    cfg.chassis.use_encoder_odom = false;
    cfg.chassis.explore_drive_ms = 0;
    assert!(cfg.assist());
    assert_eq!(
        nav.bypass(target, pose, &world, now, &cfg),
        Some(Guidance::Search)
    );
}

#[test]
fn p01_replay_stationary_board_detections_keep_visual_control() {
    for profile in ["06-p0.toml", "07-p1.toml"] {
        let cfg = config::checked(&Path::new("profiles").join(profile)).unwrap();
        assert_eq!(cfg.bucket.stop_after_deposit, profile == "06-p0.toml");
        for (run, expected) in [("field-86137229", 200), ("field-b0b4d4be", 360)] {
            let path =
                format!("calibration/field-data/map-observe-20261213/{run}/static-samples.csv");
            let data = std::fs::read_to_string(path).unwrap();
            let mut spatial = Spatial::default();
            let mut now = Instant::now();
            let mut visual = 0;
            let mut valid = 0;
            for row in data.lines().skip(1) {
                let fields: Vec<_> = row.split(',').collect();
                let number = |index: usize| fields[index].parse::<u64>().unwrap();
                let pixel = |index: usize| fields[index].parse::<f32>().unwrap();
                assert_eq!(fields[5], "Ball");
                let ticks = (fields[1].parse().unwrap(), fields[2].parse().unwrap());
                if number(0) == 1 {
                    spatial.encoder(ticks, now, false, &cfg);
                }
                now += Duration::from_micros(number(20));
                spatial.encoder(ticks, now, false, &cfg);
                let delivered = now - Duration::from_micros(number(19) / 2);
                let decision = delivered + Duration::from_micros(number(25));
                let balls = [Detection {
                    bbox: Box2d {
                        x: pixel(7),
                        y: pixel(8),
                        w: pixel(9),
                        h: pixel(10),
                    },
                    score: pixel(11),
                    ..Default::default()
                }];
                spatial.observe(
                    Sightings {
                        stamp: Stamp {
                            requested: delivered - Duration::from_micros(number(18)),
                            delivered,
                            sequence: number(0),
                        },
                        frame: FrameView {
                            width: 640,
                            height: 360,
                            pixels: &[],
                            planar: PlanarFormat::I422,
                        },
                        balls: Some(&balls),
                        buckets: Some(&[]),
                        ball_conf: 0.5,
                        carrying: false,
                    },
                    decision,
                    &cfg,
                );
                let guidance = spatial.decide(Kind::Ball, false, decision, &cfg);
                if spatial.alignment == Alignment::Ok {
                    valid += 1;
                }
                if guidance == Guidance::Visual(0) {
                    visual += 1;
                }
                assert!(!matches!(
                    guidance,
                    Guidance::Shift(_) | Guidance::Arc(_, _) | Guidance::Rotate(_)
                ));
            }
            println!("{profile} {run} aligned={valid} visual={visual} frames={expected}");
            assert_eq!(spatial.frames, expected);
            assert!(
                visual * 100 >= expected * 95,
                "{profile} {run} visual={visual}/{expected}"
            );
            assert_eq!(spatial.local.resets, 0);
            assert_eq!(spatial.plan.switches, 0);
        }
    }
}

#[test]
fn p1_reset_diagnostics_distinguish_sample_gap_jump_and_link_failure() {
    use akars::odometry::ResetCause;
    let cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    let mut local = Localizer::default();
    let now = Instant::now();
    local.sample_wheels((0, 0), now, [false; 2], &cfg);
    local.sample_wheels((0, 0), at(now, 500), [false; 2], &cfg);
    assert_eq!(local.last_reset, ResetCause::Startup);
    local.sample_wheels((-300, 300), at(now, 1000), [true; 2], &cfg);
    assert_eq!(local.last_reset, ResetCause::SampleGap);
    local.sample_wheels((-22000, 22000), at(now, 1020), [true; 2], &cfg);
    assert_eq!(local.last_reset, ResetCause::EncoderJump);
    local.invalidate();
    assert_eq!(local.last_reset, ResetCause::EncoderLink);
    assert_eq!(local.resets, 3);
}

#[test]
fn p1_heading_only_needs_a_unique_anchor_clear_edges_and_slow_motion() {
    let cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    let start = Instant::now();
    let mut source = Spatial::default();
    for step in 0..7 {
        let now = at(start, step * 40);
        source.encoder((0, 0), now, false, &cfg);
        source.world.begin_frame(now, &cfg);
        batch(&mut source.world, Kind::Bucket, &[(1000., 0.)], now, &cfg);
    }
    source.local.error_mm = 82.;
    let now = at(start, 240);
    let bucket = BucketResult {
        x: 265,
        y: 80,
        w: 150,
        h: 155,
        cx: 340,
        cy: 157,
        area_ratio: 0.10,
    };
    let observe = |spatial: &mut Spatial, buckets: &[BucketResult]| {
        spatial.observe(
            Sightings {
                stamp: Stamp {
                    requested: now,
                    delivered: now,
                    sequence: 8,
                },
                frame: FrameView {
                    width: 640,
                    height: 360,
                    pixels: &[],
                    planar: PlanarFormat::I422,
                },
                balls: None,
                buckets: Some(buckets),
                ball_conf: 0.5,
                carrying: true,
            },
            now,
            &cfg,
        );
    };
    let mut good = source;
    observe(&mut good, &[bucket]);
    assert_eq!(good.heading_locks, 1);
    assert!((0.001..=0.0087).contains(&good.local.odom.theta_rad));
    assert_eq!(good.local.odom.pose().position, Point::default());
    assert_eq!(good.local.error_mm, 82.);
    let mut unsafe_view = source;
    observe(&mut unsafe_view, &[bucket, bucket]);
    assert_eq!(unsafe_view.heading_locks, 0);
    let mut edge = source;
    observe(&mut edge, &[BucketResult { x: 0, ..bucket }]);
    assert_eq!(edge.heading_locks, 0);
    let mut turning = source;
    turning.local.odom.omega_rad_s = 1.5;
    observe(&mut turning, &[bucket]);
    assert_eq!(turning.heading_locks, 0);
    let mut ambiguous = source;
    for _ in 0..7 {
        batch(
            &mut ambiguous.world,
            Kind::Bucket,
            &[(1000., 0.), (1700., 65.)],
            now,
            &cfg,
        );
    }
    observe(&mut ambiguous, &[bucket]);
    assert_eq!(ambiguous.heading_locks, 0);
}

#[test]
fn p1_contact_requires_repeated_stopped_verified_delivery_and_fresh_identity() {
    let mut cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    cfg.world_map.ball_confirm_frames = 1;
    let start = Instant::now();
    let mut spatial = Spatial::default();
    for step in 0..6 {
        let now = at(start, step * 40);
        spatial.encoder((0, 0), now, false, &cfg);
        spatial.world.begin_frame(now, &cfg);
        batch(&mut spatial.world, Kind::Bucket, &[(325., 0.)], now, &cfg);
    }
    spatial.alignment = Alignment::Ok;
    let now = at(start, 200);
    let carry = |test: &mut Spatial, time| {
        batch(&mut test.world, Kind::Ball, &[(145., 0.)], time, &cfg);
        test.start_grab();
        test.verify(true, time, &cfg);
        assert!(test.world.carried.is_some());
    };
    carry(&mut spatial, now);
    spatial.release_at(now, true, &cfg);
    assert_eq!(spatial.contact_loops, 0);
    spatial.local.odom.x_mm = 30.;
    spatial.local.error_mm = 105.;
    let mut empty = spatial;
    empty.release_at(now, true, &cfg);
    assert_eq!(empty.contact_loops, 0);
    carry(&mut spatial, now);
    for (late, stopped, heading, offset) in [
        (0, false, 0., 30.),
        (180, true, 0., 30.),
        (0, true, 0.22, 30.),
        (0, true, 0., 135.),
    ] {
        let mut rejected = spatial;
        rejected.local.odom.theta_rad = heading;
        rejected.local.odom.x_mm = offset;
        rejected.release_at(at(now, late), stopped, &cfg);
        assert_eq!(rejected.contact_loops, 0);
        assert_eq!(rejected.local.error_mm, 105.);
    }
    spatial.release_at(now, true, &cfg);
    assert_eq!(spatial.contact_loops, 1);
    assert!((spatial.local.odom.x_mm - 24.).abs() < 0.01);
    assert!(spatial.local.error_mm <= 70.01);
    for step in 1..=8 {
        let time = at(now, step * 100);
        spatial.local.error_mm += 85.;
        spatial.encoder((0, 0), time, false, &cfg);
        spatial.world.begin_frame(time, &cfg);
        batch(&mut spatial.world, Kind::Bucket, &[(325., 0.)], time, &cfg);
        carry(&mut spatial, time);
        spatial.release_at(time, true, &cfg);
    }
    assert_eq!(spatial.world.releases, 10);
    assert_eq!(spatial.contact_loops, 9);
    assert_eq!(spatial.local.resets, 0);
}

#[test]
fn p1_cross_angle_contact_requires_reobserved_anchor_and_consistent_centers() {
    let mut cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    cfg.world_map.ball_confirm_frames = 1;
    let start = Instant::now();
    let mut spatial = Spatial::default();
    let observe = |test: &mut Spatial, time| {
        test.encoder((0, 0), time, false, &cfg);
        test.world.begin_frame(time, &cfg);
        batch(&mut test.world, Kind::Bucket, &[(325., 0.)], time, &cfg);
        test.alignment = Alignment::Ok;
    };
    let carry = |test: &mut Spatial, time| {
        batch(&mut test.world, Kind::Ball, &[(145., 0.)], time, &cfg);
        test.start_grab();
        test.verify(true, time, &cfg);
        assert!(test.world.carried.is_some());
    };
    for step in 0..6 {
        observe(&mut spatial, at(start, step * 40));
    }
    carry(&mut spatial, at(start, 200));
    spatial.release_at(at(start, 200), true, &cfg);
    carry(&mut spatial, at(start, 200));
    for step in 6..12 {
        let time = at(start, step * 40);
        observe(&mut spatial, time);
        for (offset, valid) in [(-295., true), (-240., false)] {
            let mut test = spatial;
            test.local.odom.x_mm = 325.;
            test.local.odom.y_mm = offset;
            test.local.odom.theta_rad = PI / 2.;
            test.local.error_mm = 105.;
            test.release_at(time, true, &cfg);
            if valid && step == 11 {
                assert_eq!(test.contact_loops, 1);
                assert!((test.local.odom.x_mm - 322.).abs() < 0.01);
                assert!((test.local.odom.y_mm + 298.).abs() < 0.01);
                assert!(test.local.error_mm <= 70.01);
            } else {
                assert_eq!(test.contact_loops, 0, "step={step} offset={offset}");
                assert_eq!(test.local.error_mm, 105.);
            }
        }
    }
}

#[test]
fn p1_arc_requires_clearance_distance_time_and_recent_reverse_encoder() {
    let mut cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    cfg.world_map.ball_confirm_frames = 1;
    let mut spatial = Spatial::default();
    let start = Instant::now();
    for step in 0..=4 {
        spatial.encoder(
            (step * 100, -step * 100),
            at(start, step as u64 * 40),
            false,
            &cfg,
        );
    }
    let now = at(start, 160);
    batch(&mut spatial.world, Kind::Ball, &[(0., 900.)], now, &cfg);
    spatial.exit_target = Some(1);
    let elapsed = Duration::from_millis(500);
    assert_eq!(
        spatial.exit_command(109., elapsed, now, &cfg),
        ExitCommand::Straight
    );
    assert_eq!(
        spatial.exit_command(140., Duration::from_millis(350), now, &cfg),
        ExitCommand::Straight
    );
    assert_eq!(
        spatial.exit_command(140., elapsed, now, &cfg),
        ExitCommand::Arc(-32, 0)
    );
    spatial.world.change(1).unwrap().position.left = -900.;
    assert_eq!(
        spatial.exit_command(140., elapsed, now, &cfg),
        ExitCommand::Arc(0, -32)
    );
    assert_eq!(
        spatial.exit_command(140., elapsed, at(now, 300), &cfg),
        ExitCommand::FeedbackLost
    );
    spatial.forget();
    assert_eq!(
        spatial.exit_command(140., elapsed, now, &cfg),
        ExitCommand::Straight
    );
}

#[test]
fn p1_exit_rejects_obstacles_inside_braking_distance_and_short_retreat() {
    let mut cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    cfg.world_map.ball_confirm_frames = 1;
    let mut spatial = Spatial::default();
    let start = Instant::now();
    let now = at(start, 60);
    spatial.encoder((0, 0), start, false, &cfg);
    spatial.encoder((0, 0), now, false, &cfg);
    let elapsed = Duration::from_millis(500);
    let limit = Duration::from_millis(cfg.bucket.deposit_backoff_ms);
    let check =
        |state: &Spatial, distance, duration| state.exit_command(distance, duration, now, &cfg);
    assert_eq!(
        check(&spatial, 109., limit),
        ExitCommand::InsufficientDistance
    );
    assert_eq!(check(&spatial, 125., limit), ExitCommand::Straight);
    assert_eq!(
        check(&spatial, f32::NAN, elapsed),
        ExitCommand::FeedbackLost
    );
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(0., 900.), (-110., -196.)],
        now,
        &cfg,
    );
    spatial.exit_target = Some(1);
    spatial.local.odom.v_mm_s = -188.;
    assert_eq!(check(&spatial, 120., elapsed), ExitCommand::Straight);
    spatial.world.change(2).unwrap().position = point(-305., 0.);
    assert_eq!(check(&spatial, 120., elapsed), ExitCommand::Blocked);
    spatial.local.odom.v_mm_s = -10.;
    assert_eq!(check(&spatial, 120., elapsed), ExitCommand::Arc(-32, 0));
    spatial.exit_target = None;
    assert_eq!(check(&spatial, 0., Duration::ZERO), ExitCommand::Blocked);
    spatial.world.change(2).unwrap().state = State::Deposited;
    assert_eq!(check(&spatial, 0., Duration::ZERO), ExitCommand::Straight);
    cfg.planner.arena_bounds_mm = [-300., -1200., 2100., 1200.];
    assert_eq!(
        spatial.exit_command(0., Duration::ZERO, now, &cfg),
        ExitCommand::Blocked
    );
    spatial.local.resets = 1;
    assert_eq!(
        spatial.exit_command(0., Duration::ZERO, now, &cfg),
        ExitCommand::Straight
    );
    let origin = Pose {
        position: point(300., 800.),
        heading: FRAC_PI_2,
    };
    assert!((origin.backed_mm(point(520., 800.))).abs() < 0.01);
    assert!(origin.backed_mm(point(300., 810.)) < 0.);
    assert!((origin.backed_mm(point(360., 690.)) - 110.).abs() < 0.01);
}
use std::{
    f32::consts::{FRAC_PI_2, PI},
    path::Path,
    time::{Duration, Instant},
};

fn profile() -> Config {
    let mut cfg = config::checked(Path::new("profiles/04-map-observe.toml")).unwrap();
    cfg.world_map.observe_only = false;
    cfg.localization.calibrated = true;
    cfg.camera.calibrated = true;
    cfg.world_map.ball_confirm_frames = 1;
    cfg.world_map.bucket_confirm_frames = 1;
    assert!(cfg.smart());
    cfg
}

fn assist_profile() -> Config {
    let cfg = config::checked(Path::new("profiles/05-map-smart.toml")).unwrap();
    assert!(cfg.assist());
    cfg
}

fn point(forward: f32, left: f32) -> Point {
    Point { forward, left }
}
fn at(start: Instant, ms: u64) -> Instant {
    start + Duration::from_millis(ms)
}
fn observation(forward: f32, left: f32, source: usize) -> Observation {
    Observation {
        measurement: Measurement {
            local: point(forward, left),
            error_mm: 24.,
            confidence: 0.95,
        },
        source,
        width: 34000. / forward.hypot(left).max(1.),
    }
}
fn batch(map: &mut WorldMap, kind: Kind, points: &[(f32, f32)], now: Instant, cfg: &Config) {
    let list: Vec<_> = points
        .iter()
        .enumerate()
        .map(|(index, (forward, left))| observation(*forward, *left, index))
        .collect();
    map.observe(kind, &list, Pose::default(), now, cfg);
}

fn p2() -> Config {
    config::checked(Path::new("profiles/08-p2.toml")).unwrap()
}

#[test]
fn p2_differs_from_p1_only_in_dual_red_bucket_settings() {
    let cfg = p2();
    let mut p1 = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    assert!(cfg.assist() && cfg.dual_bucket() && !cfg.smart() && !p1.dual_bucket());
    p1.world_map.max_buckets = 2;
    p1.world_map.dual_red_buckets = true;
    assert_eq!(cfg, p1);
    assert_eq!(cfg.planner.ball_strategy, Strategy::Global);
    assert_eq!(cfg.planner.bucket_strategy, Strategy::Global);
    assert_eq!(cfg.grab.grab_offset_px, 64);
    assert_eq!(cfg.world_map.max_buckets, 2);
    assert!(!cfg.bucket.stop_after_deposit);
    let mut bad = cfg;
    bad.world_map.max_buckets = 3;
    assert!(!bad.map_control());
    bad = cfg;
    bad.bucket.bucket_color = config::BucketColor::Blue;
    assert!(!bad.map_control());
    bad = cfg;
    bad.planner.ball_strategy = Strategy::Nearest;
    assert!(!bad.map_control());
    bad = cfg;
    bad.planner.bucket_strategy = Strategy::Nearest;
    assert!(!bad.map_control());
}

#[test]
fn p2_red_camera_frame_selects_nearer_bucket_in_either_detection_order() {
    let cfg = p2();
    let mut pixels = vec![128u8; 640 * 360 * 2];
    for (xs, ys) in [(80..204, 80..204), (400..580, 32..212)] {
        for row in ys {
            for col in xs.clone() {
                let uv = row * 320 + col / 2;
                pixels[row * 640 + col] = 76;
                pixels[640 * 360 + uv] = 85;
                pixels[640 * 360 * 3 / 2 + uv] = 255;
            }
        }
    }
    let frame = FrameView {
        width: 640,
        height: 360,
        pixels: &pixels,
        planar: PlanarFormat::I422,
    };
    let mut results = vec![];
    BucketVision::default().detect_all(frame, &cfg.bucket, &mut results);
    assert_eq!(results.len(), 2);
    let start = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), start, false, &cfg);
    for step in 1..=6 {
        let time = at(start, step * 60);
        spatial.encoder((0, 0), time, false, &cfg);
        results.reverse();
        spatial.observe(
            Sightings {
                frame,
                stamp: Stamp {
                    requested: time,
                    delivered: time,
                    sequence: step,
                },
                balls: None,
                buckets: Some(&results),
                ball_conf: 0.5,
                carrying: true,
            },
            time,
            &cfg,
        );
        let cmd = spatial.decide(Kind::Bucket, false, time, &cfg);
        if step >= 4 {
            assert_eq!(spatial.world.objects().count(), 2);
            let nearer = results.iter().position(|b| b.cx > 320).unwrap();
            assert_eq!(cmd, Guidance::Visual(nearer));
            assert!(spatial.plan.locked.is_some());
        }
    }
}

#[test]
fn p2_reordered_landmarks_remain_distinct_and_ignore_a_transient_third_return() {
    let cfg = p2();
    let start = Instant::now();
    let mut world = WorldMap::default();
    let pair = [(1600., 600.), (820., -450.)];
    for i in 0..3 {
        let now = at(start, i * 60);
        world.begin_frame(now, &cfg);
        batch(&mut world, Kind::Bucket, &pair, now, &cfg);
    }
    let now = at(start, 180);
    world.begin_frame(now, &cfg);
    batch(
        &mut world,
        Kind::Bucket,
        &[pair[1], (1600., -600.)],
        now,
        &cfg,
    );
    assert_eq!(world.objects().count(), 2);
    assert_eq!(world.get(1).unwrap().source, None);
    assert_eq!(world.get(2).unwrap().source, Some(0));
    let now = at(start, 240);
    world.begin_frame(now, &cfg);
    batch(&mut world, Kind::Bucket, &[pair[1], pair[0]], now, &cfg);
    assert_eq!(world.get(1).unwrap().source, Some(1));
    let choose = |pose, quality, world: &WorldMap| {
        Planner::default()
            .choose(world, Kind::Bucket, pose, quality, now, false, &cfg)
            .map(|target| target.id)
    };
    assert_eq!(choose(Pose::default(), Quality::Good, &world), Some(2));
    let moved = Pose {
        position: point(900., 500.),
        heading: 0.,
    };
    assert_eq!(choose(moved, Quality::Good, &world), Some(1));
    world.begin_frame(now, &cfg);
    batch(&mut world, Kind::Bucket, &[pair[0]], now, &cfg);
    assert_eq!(choose(Pose::default(), Quality::Good, &world), Some(2));
    assert_eq!(choose(Pose::default(), Quality::Limited, &world), Some(1));
    assert_eq!(choose(Pose::default(), Quality::Lost, &world), None);
    world.begin_frame(
        now + Duration::from_secs(cfg.world_map.bucket_memory_sec),
        &cfg,
    );
    assert_eq!(world.objects().count(), 0);
}

#[test]
fn p2_needs_consistent_advantage_and_holds_the_bucket_at_the_rim() {
    let mut cfg = p2();
    cfg.world_map.bucket_confirm_frames = 1;
    let start = Instant::now();
    let mut world = WorldMap::default();
    let mut planner = Planner::default();
    batch(
        &mut world,
        Kind::Bucket,
        &[(900., 500.), (900., -500.)],
        start,
        &cfg,
    );
    let mut choose = |left, elapsed| {
        let pose = Pose {
            position: point(0., left),
            heading: 0.,
        };
        planner
            .choose(
                &world,
                Kind::Bucket,
                pose,
                Quality::Good,
                at(start, elapsed),
                false,
                &cfg,
            )
            .unwrap()
            .id
    };
    assert_eq!(choose(300., 0), 1);
    assert_eq!(choose(-50., 60), 1);
    assert_eq!(choose(-400., 120), 1);
    assert_eq!(choose(-400., 180), 1);
    assert_eq!(choose(-400., 240), 2);
    world.change(2).unwrap().position = point(0., -410.);
    world.change(1).unwrap().position = point(260., 0.);
    for i in 5..10 {
        let target = planner
            .choose(
                &world,
                Kind::Bucket,
                Pose::default(),
                Quality::Good,
                at(start, i * 60),
                false,
                &cfg,
            )
            .unwrap();
        assert_eq!(target.id, 2);
    }
    assert_eq!(planner.route_solves(), 1);
}

#[test]
fn p2_falls_back_after_a_single_memory_turn_then_uses_one_visible_bucket() {
    let mut cfg = p2();
    cfg.world_map.bucket_confirm_frames = 1;
    let start = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    batch(
        &mut spatial.world,
        Kind::Bucket,
        &[(0., 850.), (1650., 0.)],
        start,
        &cfg,
    );
    spatial.world.begin_frame(at(start, 60), &cfg);
    assert!(
        matches!(spatial.decide(Kind::Bucket, false, at(start, 60), &cfg),
                     Guidance::Rotate(speed) if speed < 0)
    );
    spatial.local.odom.theta_rad = FRAC_PI_2;
    for ms in [720, 1040] {
        assert_eq!(
            spatial.decide(Kind::Bucket, false, at(start, ms), &cfg),
            Guidance::Hold
        );
    }
    assert_eq!(spatial.reason, "assist_unseen");
    assert_eq!(
        spatial.decide(Kind::Bucket, false, at(start, 1100), &cfg),
        Guidance::Legacy
    );
    spatial.local.odom.theta_rad = 0.;
    let now = at(start, 1200);
    spatial.world.begin_frame(now, &cfg);
    batch(&mut spatial.world, Kind::Bucket, &[(1650., 0.)], now, &cfg);
    assert_eq!(
        spatial.decide(Kind::Bucket, false, now, &cfg),
        Guidance::Visual(0)
    );
    assert_eq!(spatial.plan.locked, Some(2));
}

#[test]
fn p2_waits_for_new_near_bucket_before_turning_to_the_far_one() {
    let cfg = p2();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    let start = Instant::now();
    for index in 0..3 {
        let time = at(start, 60 * index);
        spatial.world.begin_frame(time, &cfg);
        batch(&mut spatial.world, Kind::Bucket, &[(0., 1700.)], time, &cfg);
    }
    for index in 3..6 {
        let time = at(start, 60 * index);
        spatial.world.begin_frame(time, &cfg);
        batch(&mut spatial.world, Kind::Bucket, &[(850., 0.)], time, &cfg);
        let command = spatial.decide(Kind::Bucket, false, time, &cfg);
        if index < 5 {
            assert_eq!(command, Guidance::Hold);
            assert_eq!(spatial.reason, "pair_confirm");
        } else {
            assert_eq!(command, Guidance::Visual(0));
            assert_eq!(spatial.plan.locked, Some(2));
        }
    }
}

#[test]
fn p2_ten_ball_sequence_matches_p1_global_planning_for_both_legs() {
    let cfg = p2();
    let p1 = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    let now = Instant::now();
    let mut world = routes::layout(2, now, &cfg);
    let mut pose = Pose {
        position: point(200., 1200.),
        heading: 0.,
    };
    let mut planner = Planner::default();
    let mut baseline = Planner::default();
    let mut used = std::collections::HashSet::new();
    for _ in 0..10 {
        let ball = planner
            .choose(&world, Kind::Ball, pose, Quality::Good, now, false, &cfg)
            .unwrap();
        let expected = baseline
            .choose(&world, Kind::Ball, pose, Quality::Good, now, false, &p1)
            .unwrap();
        assert_eq!((ball.id, ball.cost), (expected.id, expected.cost));
        assert!(planner.planned_bucket().is_some());
        assert_eq!(planner.planned_bucket(), baseline.planned_bucket());
        let pickup = Pose {
            position: ball.position,
            heading: pose.position.bearing(ball.position),
        };
        let before_pickup = world;
        world.change(ball.id).unwrap().state = State::PendingGrab;
        world.held(ball.id);
        planner.clear();
        baseline.clear();
        let bucket = planner
            .choose(
                &world,
                Kind::Bucket,
                pickup,
                Quality::Good,
                now,
                false,
                &cfg,
            )
            .unwrap();
        let expected = baseline
            .choose(&world, Kind::Bucket, pickup, Quality::Good, now, false, &p1)
            .unwrap();
        assert_eq!((bucket.id, bucket.cost), (expected.id, expected.cost));
        let leg =
            akars::route::evaluate(&before_pickup, pose, ball.id, bucket.id, now, &cfg).unwrap();
        world.release(Some(bucket.id), leg.exit, &cfg);
        used.insert(bucket.id);
        pose = leg.exit;
        planner.clear();
        baseline.clear();
    }
    assert_eq!(used.len(), 2);
    assert_eq!(world.releases, 10);
    assert_eq!(
        world
            .objects()
            .filter(|obj| obj.state == State::Deposited)
            .count(),
        10
    );
    assert!(planner
        .choose(&world, Kind::Ball, pose, Quality::Good, now, false, &cfg)
        .is_none());
    assert_eq!(planner.route_solves(), baseline.route_solves());
    assert!(planner.route_solves() > 0);
}

#[test]
fn p2_loaded_choice_accounts_for_the_next_ball_and_replans_when_it_is_gone() {
    let mut cfg = p2();
    cfg.world_map.ball_confirm_frames = 1;
    cfg.world_map.bucket_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    batch(
        &mut spatial.world,
        Kind::Bucket,
        &[(950., 500.), (1100., -600.)],
        now,
        &cfg,
    );
    batch(&mut spatial.world, Kind::Ball, &[(590., -900.)], now, &cfg);
    // The second bucket is farther away but its exit is closer to the remaining ball.
    assert_eq!(
        spatial.decide(Kind::Bucket, false, now, &cfg),
        Guidance::Visual(1)
    );
    assert_eq!(spatial.reason, "global");
    spatial.end_selection();
    spatial.world.change(3).unwrap().state = State::Deposited;
    assert_eq!(
        spatial.decide(Kind::Bucket, false, now, &cfg),
        Guidance::Visual(0)
    );
}

#[test]
fn p2_smart_exit_uses_p1_global_pick_at_the_predicted_reverse_position() {
    let now = Instant::now();
    let mut cfg = p2();
    cfg.world_map.ball_confirm_frames = 1;
    cfg.world_map.bucket_confirm_frames = 1;
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(600., 0.), (-1000., 400.), (365., 0.)],
        now,
        &cfg,
    );
    batch(
        &mut spatial.world,
        Kind::Bucket,
        &[(1000., 540.), (1700., -630.)],
        now,
        &cfg,
    );
    spatial.world.change(3).unwrap().state = State::PendingGrab;
    spatial.world.held(3);
    spatial.local.odom.x_mm = cfg.bucket.deposit_backoff_dist_mm;
    let mut baseline = spatial;
    let p1 = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
    baseline.release_at(now, true, &p1);
    spatial.release_at(now, true, &cfg);
    // At the predicted exit (0, 0), ball 1 is closer, but starting with 2 costs less overall.
    assert_eq!(baseline.exit_target, Some(2));
    assert_eq!(spatial.exit_target, baseline.exit_target);
    assert_eq!(spatial.world.get(3).unwrap().state, State::Deposited);
}

#[test]
fn p2_picks_the_farther_ball_first_and_can_reuse_a_bucket() {
    let mut cfg = p2();
    cfg.world_map.ball_confirm_frames = 1;
    cfg.world_map.bucket_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(600., 0.), (-1000., 400.)],
        now,
        &cfg,
    );
    batch(
        &mut spatial.world,
        Kind::Bucket,
        &[(1000., 540.), (1700., -630.)],
        now,
        &cfg,
    );
    for ball in [2, 1] {
        assert_eq!(
            spatial.decide(Kind::Ball, false, now, &cfg),
            Guidance::Visual(ball - 1)
        );
        spatial.start_grab();
        spatial.verify(true, now, &cfg);
        assert_eq!(spatial.world.carried, Some(ball as u32));
        assert_eq!(
            spatial.decide(Kind::Bucket, false, now, &cfg),
            Guidance::Visual(0)
        );
        assert_eq!(spatial.plan.locked, Some(3));
        spatial.delivered(&cfg);
        assert_eq!(
            spatial.world.get(ball as u32).unwrap().state,
            State::Deposited
        );
        assert_eq!(spatial.exit_target, (ball == 2).then_some(1));
    }
    assert_eq!(spatial.world.releases, 2);
    assert!(spatial.plan.route_solves() > 0);
}

#[test]
fn profiles_fail_closed_without_calibration_and_preserve_base_controller() {
    let base = config::checked(Path::new("profiles/01-safe-baseline.toml")).unwrap();
    let observe = config::checked(Path::new("profiles/04-map-observe.toml")).unwrap();
    let mut assist = config::checked(Path::new("profiles/05-map-smart.toml")).unwrap();
    assert!(!base.mapping() && !base.smart());
    assert!(observe.mapping() && observe.world_map.observe_only && !observe.smart());
    assert!(!observe.map_control());
    assert!(assist.assist() && !assist.smart());
    assert!(!assist.camera.calibrated && !assist.localization.calibrated);
    assert_eq!(assist.arm, observe.arm);
    assert_eq!(assist.grab, observe.grab);
    assert_eq!(assist.motor, observe.motor);
    assist.arm.grab_verify = false;
    assert!(!assist.map_control());
    assist.arm.grab_verify = true;
    assist.world_map.assist_only = false;
    assert!(!assist.map_control());
    assert_eq!(base.chassis, observe.chassis);
    assert_eq!(base.grab, observe.grab);
    assert_eq!(base.arm, observe.arm);
    assert_eq!(base.bucket, observe.bucket);
    assert_eq!(base.motor, observe.motor);
    let mut cfg = profile();
    cfg.arm.grab_verify = false;
    assert!(!cfg.smart());
    cfg = profile();
    cfg.camera.fx = f32::NAN;
    assert!(!cfg.smart());
    cfg = profile();
    cfg.world_map.ball_merge_radius_mm = -1.;
    assert!(!cfg.smart());
}

#[test]
fn assist_uses_five_retained_turns_and_preserves_body_coordinates() {
    let cfg = assist_profile();
    let now = Instant::now();
    for (left, right, degrees) in [
        (-2931, -3022, -70.),
        (2996, 2973, 69.),
        (-2972, -2998, -70.),
        (3009, 2984, 70.),
        (-2981, -3038, -71.),
    ] {
        let mut spatial = Spatial::default();
        spatial.encoder((0, 0), now, false, &cfg);
        spatial.encoder((left, right), at(now, 100), true, &cfg);
        assert_eq!(spatial.quality, Quality::Good);
        assert!((spatial.local.odom.theta_rad.to_degrees() - degrees).abs() < 1.);
        assert!(spatial.local.path_mm < 2.);
    }
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    spatial.encoder((-19000, 19000), at(now, 300), true, &cfg);
    assert!((spatial.local.odom.x_mm - 800.).abs() < 1.);
    assert!(spatial.local.odom.theta_rad.abs() < 0.001);
}

#[test]
fn assist_prefers_nearest_visible_then_turns_to_memory_until_visual_handoff() {
    let cfg = assist_profile();
    let now = Instant::now();
    for kind in [Kind::Ball, Kind::Bucket] {
        for side in [-1., 1.] {
            let mut spatial = Spatial::default();
            spatial.quality = Quality::Good;
            for frame in 0..3 {
                let stamp = at(now, frame * 50);
                spatial.world.begin_frame(stamp, &cfg);
                batch(
                    &mut spatial.world,
                    kind,
                    &[(1700., -200.), (850., 0.)],
                    stamp,
                    &cfg,
                );
            }
            assert_eq!(
                spatial.decide(kind, false, at(now, 100), &cfg),
                Guidance::Visual(1)
            );
            let id = spatial.plan.locked.unwrap();
            spatial.world.begin_frame(at(now, 150), &cfg);
            spatial.local.odom.theta_rad = -side * FRAC_PI_2;
            let turn = spatial.decide(kind, false, at(now, 150), &cfg);
            assert_eq!(turn, Guidance::Rotate(-85 * side as i32));
            assert_eq!(spatial.reason, "assist_turn");
            spatial.local.odom.theta_rad = -side * 22f32.to_radians();
            let slow = spatial.decide(kind, false, at(now, 400), &cfg);
            assert_eq!(slow, Guidance::Rotate(-47 * side as i32));
            spatial.local.odom.theta_rad = -side * 4f32.to_radians();
            assert_eq!(
                spatial.decide(kind, false, at(now, 480), &cfg),
                Guidance::Hold
            );
            spatial.local.odom.theta_rad = 0.;
            spatial.world.begin_frame(at(now, 520), &cfg);
            batch(
                &mut spatial.world,
                kind,
                &[(850., 0.), (1700., -200.)],
                at(now, 520),
                &cfg,
            );
            assert_eq!(
                spatial.decide(kind, false, at(now, 520), &cfg),
                Guidance::Visual(0)
            );
            assert_eq!(spatial.plan.locked, Some(id));
            spatial.world.change(id).unwrap().position = point(1950., 0.);
            for step in 0..4 {
                assert_eq!(
                    spatial.decide(kind, true, at(now, 530 + step), &cfg),
                    Guidance::Visual(0)
                );
            }
            assert_eq!(spatial.plan.locked, Some(id));
        }
    }
}

#[test]
fn assist_ends_a_turn_without_reversing_or_driving_toward_missing_targets() {
    let mut cfg = assist_profile();
    cfg.world_map.ball_confirm_frames = 1;
    cfg.planner.arena_bounds_mm = [-2000., -2000., 2000., 2000.];
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    assert_eq!(
        spatial.decide(Kind::Ball, false, now, &cfg),
        Guidance::Legacy
    );
    batch(&mut spatial.world, Kind::Ball, &[(900., 0.)], now, &cfg);
    spatial.world.begin_frame(at(now, 50), &cfg);
    spatial.local.odom.theta_rad = -179f32.to_radians();
    let decide = |map: &mut Spatial, elapsed| map.decide(Kind::Ball, false, at(now, elapsed), &cfg);
    assert_eq!(decide(&mut spatial, 50), Guidance::Rotate(-85));
    spatial.local.odom.theta_rad = 179f32.to_radians();
    assert_eq!(decide(&mut spatial, 350), Guidance::Rotate(-63));
    spatial.local.odom.theta_rad = -20f32.to_radians();
    spatial.local.odom.omega_rad_s = 1.5;
    assert_eq!(decide(&mut spatial, 600), Guidance::Hold);
    spatial.local.odom.theta_rad = 18f32.to_radians();
    spatial.local.odom.omega_rad_s = 0.;
    assert_eq!(decide(&mut spatial, 710), Guidance::Hold);
    assert_eq!(decide(&mut spatial, 820), Guidance::Hold);
    assert_eq!(spatial.world.get(1).unwrap().state, State::Lost);
    assert_eq!(decide(&mut spatial, 900), Guidance::Legacy);
    assert!(spatial.plan.locked.is_none());
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(900., 0.)],
        at(now, 1000),
        &cfg,
    );
    spatial.world.begin_frame(at(now, 1100), &cfg);
    spatial.local.odom.theta_rad = -FRAC_PI_2;
    assert_eq!(decide(&mut spatial, 1100), Guidance::Rotate(-85));
    assert_eq!(
        decide(&mut spatial, 1100 + cfg.navigation.search_timeout_ms),
        Guidance::Hold
    );
    assert_eq!(spatial.reason, "search_timeout");
    assert!(spatial.plan.locked.is_none());
}

#[test]
fn assist_lost_pose_and_final_alignment_never_turn_to_memory() {
    let mut cfg = assist_profile();
    cfg.world_map.bucket_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    batch(&mut spatial.world, Kind::Bucket, &[(900., 700.)], now, &cfg);
    spatial.decide(Kind::Bucket, false, now, &cfg);
    spatial.world.begin_frame(at(now, 60), &cfg);
    assert_eq!(
        spatial.decide(Kind::Bucket, true, at(now, 60), &cfg),
        Guidance::Search
    );
    for quality in [Quality::Limited, Quality::Lost] {
        spatial.quality = quality;
        assert_eq!(
            spatial.decide(Kind::Bucket, false, at(now, 100), &cfg),
            Guidance::Legacy
        );
        assert!(spatial.plan.locked.is_none());
    }
    spatial.alignment = Alignment::StaleImage;
    assert_eq!(
        spatial.decide(Kind::Bucket, false, at(now, 120), &cfg),
        Guidance::Hold
    );
    assert_eq!(spatial.reason, "frame_rejected");
}

#[test]
fn assist_differentiates_encoder_gap_from_old_image_and_disables_blind_travel() {
    let mut cfg = assist_profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    spatial.encoder((0, 0), at(now, 50), false, &cfg);
    let input = Sightings {
        stamp: Stamp {
            requested: at(now, 125),
            delivered: at(now, 160),
            sequence: 3,
        },
        frame: FrameView {
            pixels: &[],
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        },
        balls: Some(&[]),
        buckets: None,
        carrying: false,
        ball_conf: 0.5,
    };
    spatial.observe(input, at(now, 170), &cfg);
    assert_eq!(spatial.alignment, Alignment::PoseGap);
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 170), &cfg),
        Guidance::Legacy
    );
    spatial.observe(input, at(now, 300), &cfg);
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 300), &cfg),
        Guidance::Hold
    );
    cfg.chassis.explore_drive_ms = 250;
    assert!(!cfg.map_control());
    cfg.chassis.explore_drive_ms = 0;
    cfg.camera.calibrated = true;
    cfg.localization.calibrated = true;
    assert!(cfg.assist() && !cfg.smart());
    cfg.world_map.observe_only = true;
    assert!(!cfg.map_control());
}

#[test]
fn assist_real_geometry_selects_ball_then_bucket_and_accepts_clipped_visual() {
    let cfg = assist_profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    let frame = FrameView {
        width: 640,
        height: 360,
        pixels: &[],
        planar: PlanarFormat::I422,
    };
    let balls = [
        Detection {
            score: 0.94,
            bbox: Box2d {
                x: 456.,
                y: 191.,
                w: 30.,
                h: 30.,
            },
            ..Default::default()
        },
        Detection {
            score: 0.96,
            bbox: Box2d {
                x: 81.,
                y: 191.,
                w: 50.,
                h: 50.,
            },
            ..Default::default()
        },
    ];
    let buckets = [
        BucketResult {
            x: 95,
            y: 84,
            cx: 157,
            cy: 143,
            w: 124,
            h: 118,
            area_ratio: 0.055,
        },
        BucketResult {
            x: 395,
            y: 27,
            cx: 489,
            cy: 121,
            w: 188,
            h: 188,
            area_ratio: 0.14,
        },
    ];
    let observe =
        |map: &mut Spatial, elapsed, carrying, balls: &[Detection], buckets: &[BucketResult]| {
            let time = at(now, elapsed);
            map.encoder((0, 0), time, false, &cfg);
            map.observe(
                Sightings {
                    stamp: Stamp {
                        requested: time,
                        delivered: time,
                        sequence: elapsed,
                    },
                    frame,
                    balls: Some(balls),
                    buckets: Some(buckets),
                    ball_conf: 0.5,
                    carrying,
                },
                time,
                &cfg,
            );
            map.decide(
                if carrying { Kind::Bucket } else { Kind::Ball },
                false,
                time,
                &cfg,
            )
        };
    for elapsed in [50, 100, 150] {
        observe(&mut spatial, elapsed, false, &balls, &[]);
    }
    assert_eq!(spatial.guidance, Guidance::Visual(1));
    let ball_id = spatial.plan.locked.unwrap();
    spatial.start_grab();
    spatial.verify(true, at(now, 170), &cfg);
    assert_eq!(spatial.world.carried, Some(ball_id));
    for elapsed in [200, 250, 300] {
        observe(&mut spatial, elapsed, true, &[], &buckets);
    }
    assert_eq!(spatial.guidance, Guidance::Visual(1));
    let bucket_id = spatial.plan.locked.unwrap();
    let position = spatial.world.get(bucket_id).unwrap().position;
    spatial.delivered(&cfg);
    assert_eq!(spatial.world.get(bucket_id).unwrap().position, position);
    assert_eq!(spatial.world.get(ball_id).unwrap().state, State::Deposited);
    let clipped = Detection {
        score: 0.95,
        bbox: Box2d {
            x: 336.,
            y: 180.,
            w: 548.,
            h: 360.,
        },
        ..Default::default()
    };
    assert_eq!(
        observe(&mut spatial, 350, false, &[clipped], &[]),
        Guidance::Visual(0)
    );
    assert!(spatial.plan.locked.is_none());
}

#[test]
fn assist_visual_close_marks_grabbed_ball_carried_and_deposited() {
    let mut cfg = assist_profile();
    cfg.world_map.ball_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    let t1 = at(now, 50);
    spatial.encoder((0, 0), t1, false, &cfg);
    // Confirm a ball right in front at (280, 0) and another ball behind at (-220, 0).
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(280., 0.), (-220., 0.)],
        t1,
        &cfg,
    );
    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    let clipped = [Detection {
        score: 0.95,
        bbox: Box2d {
            x: 320.,
            y: 300.,
            w: 180.,
            h: 120.,
        },
        ..Default::default()
    }];
    let t2 = at(now, 100);
    spatial.encoder((0, 0), t2, false, &cfg);
    spatial.observe(
        Sightings {
            stamp: Stamp {
                requested: t2,
                delivered: t2,
                sequence: 2,
            },
            frame,
            balls: Some(&clipped),
            buckets: None,
            ball_conf: 0.5,
            carrying: false,
        },
        t2,
        &cfg,
    );
    assert_eq!(
        spatial.decide(Kind::Ball, false, t2, &cfg),
        Guidance::Visual(0)
    );
    assert_eq!(spatial.reason, "visual_close");
    assert!(spatial.plan.locked.is_none());

    // Two misses via visual_close must still increment failures and cool down ball 1 (not ball 2 behind).
    for _ in 0..2 {
        spatial.start_grab();
        assert_eq!(spatial.world.get(1).unwrap().state, State::PendingGrab);
        assert_eq!(spatial.world.get(2).unwrap().state, State::Confirmed);
        spatial.verify(false, t2, &cfg);
    }
    assert_eq!(spatial.world.get(1).unwrap().state, State::Cooldown);

    // After cooldown expires, grabbing via visual_close marks ball 1 Carried -> Deposited (no ghost!).
    let t3 = at(now, 11_000);
    spatial.encoder((0, 0), t3, false, &cfg);
    spatial.world.begin_frame(t3, &cfg);
    assert_eq!(spatial.world.get(1).unwrap().state, State::Confirmed);
    spatial.start_grab();
    assert_eq!(spatial.world.get(1).unwrap().state, State::PendingGrab);
    spatial.verify(true, t3, &cfg);
    assert_eq!(spatial.world.carried, Some(1));
    spatial.delivered(&cfg);
    assert_eq!(spatial.world.get(1).unwrap().state, State::Deposited);
    assert!(spatial.world.carried.is_none());

    // With only the ball BEHIND at (-220, 0) remaining, start_grab must NOT falsely grab it.
    spatial.start_grab();
    assert_eq!(spatial.world.get(2).unwrap().state, State::Confirmed);
    assert!(spatial.pending.is_none());
}

#[test]
fn assist_near_clipped_target_wins_with_second_background_candidate() {
    let cfg = assist_profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    let t1 = at(now, 50);
    spatial.encoder((0, 0), t1, false, &cfg);
    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    // Close bottom-clipped ball (index 0) plus a distant background ball (index 1).
    let balls = [
        Detection {
            score: 0.95,
            bbox: Box2d {
                x: 320.,
                y: 300.,
                w: 190.,
                h: 120.,
            },
            ..Default::default()
        },
        Detection {
            score: 0.92,
            bbox: Box2d {
                x: 490.,
                y: 195.,
                w: 28.,
                h: 28.,
            },
            ..Default::default()
        },
    ];
    spatial.observe(
        Sightings {
            stamp: Stamp {
                requested: t1,
                delivered: t1,
                sequence: 1,
            },
            frame,
            balls: Some(&balls),
            buckets: None,
            ball_conf: 0.5,
            carrying: false,
        },
        t1,
        &cfg,
    );
    assert_eq!(
        spatial.decide(Kind::Ball, false, t1, &cfg),
        Guidance::Visual(0)
    );
    assert_eq!(spatial.reason, "visual_close");

    // Same for buckets: close clipped bucket (index 0) wins even when a far bucket (index 1) is visible.
    let t2 = at(now, 100);
    spatial.encoder((0, 0), t2, false, &cfg);
    let buckets = [
        BucketResult {
            x: 160,
            y: 120,
            w: 320,
            h: 240,
            cx: 320,
            cy: 240,
            area_ratio: 0.33,
        },
        BucketResult {
            x: 520,
            y: 130,
            w: 70,
            h: 70,
            cx: 555,
            cy: 165,
            area_ratio: 0.02,
        },
    ];
    spatial.observe(
        Sightings {
            stamp: Stamp {
                requested: t2,
                delivered: t2,
                sequence: 2,
            },
            frame,
            balls: None,
            buckets: Some(&buckets),
            ball_conf: 0.5,
            carrying: true,
        },
        t2,
        &cfg,
    );
    assert_eq!(
        spatial.decide(Kind::Bucket, false, t2, &cfg),
        Guidance::Visual(0)
    );
    assert_eq!(spatial.reason, "visual_close");

    // Two distant unprojectable balls (neither near) still reject ambiguity cleanly.
    let mut far_spatial = Spatial::default();
    far_spatial.encoder((0, 0), now, false, &cfg);
    let far_balls = [
        Detection {
            score: 0.95,
            bbox: Box2d {
                x: 200.,
                y: 80.,
                w: 30.,
                h: 30.,
            },
            ..Default::default()
        },
        Detection {
            score: 0.95,
            bbox: Box2d {
                x: 440.,
                y: 80.,
                w: 30.,
                h: 30.,
            },
            ..Default::default()
        },
    ];
    for step in 1..=4 {
        let t = at(now, step * 50);
        far_spatial.encoder((0, 0), t, false, &cfg);
        far_spatial.observe(
            Sightings {
                stamp: Stamp {
                    requested: t,
                    delivered: t,
                    sequence: step,
                },
                frame,
                balls: Some(&far_balls),
                buckets: None,
                ball_conf: 0.5,
                carrying: false,
            },
            t,
            &cfg,
        );
    }
    assert_eq!(
        far_spatial.decide(Kind::Ball, false, at(now, 200), &cfg),
        Guidance::Legacy
    );
}

#[test]
fn assist_freeze_with_near_clipped_bucket_stays_visual_instead_of_blinding() {
    let mut cfg = assist_profile();
    cfg.world_map.bucket_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    let t1 = at(now, 50);
    spatial.encoder((0, 0), t1, false, &cfg);
    batch(&mut spatial.world, Kind::Bucket, &[(600., 0.)], t1, &cfg);
    assert_eq!(
        spatial.decide(Kind::Bucket, false, t1, &cfg),
        Guidance::Visual(0)
    );
    assert_eq!(spatial.plan.locked, Some(1));

    // >400ms later (past continue_visual grace), the bucket fills the bottom edge of the frame.
    let t2 = at(now, 520);
    spatial.encoder((0, 0), at(now, 300), false, &cfg);
    spatial.encoder((0, 0), t2, false, &cfg);
    let close_bucket = [BucketResult {
        x: 120,
        y: 80,
        w: 400,
        h: 280,
        cx: 320,
        cy: 220,
        area_ratio: 0.48,
    }];
    spatial.observe(
        Sightings {
            stamp: Stamp {
                requested: t2,
                delivered: t2,
                sequence: 2,
            },
            frame: FrameView {
                pixels: &[],
                width: 640,
                height: 360,
                planar: PlanarFormat::I422,
            },
            balls: None,
            buckets: Some(&close_bucket),
            ball_conf: 0.5,
            carrying: true,
        },
        t2,
        &cfg,
    );
    assert_eq!(
        spatial.decide(Kind::Bucket, true, t2, &cfg),
        Guidance::Visual(0)
    );
    assert_eq!(spatial.reason, "visual_close");
}

#[test]
fn assist_turn_resumes_same_direction_after_premature_brake_and_clamps_speeds() {
    let mut cfg = assist_profile();
    cfg.world_map.ball_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    batch(&mut spatial.world, Kind::Ball, &[(900., 0.)], now, &cfg);

    // Target is 60 deg to the left -> turn left (-85).
    spatial.world.begin_frame(at(now, 50), &cfg);
    spatial.local.odom.theta_rad = -60f32.to_radians();
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 50), &cfg),
        Guidance::Rotate(-85)
    );
    // Transient noisy omega spike latches brake_since early while still 52 deg short.
    spatial.local.odom.theta_rad = -52f32.to_radians();
    spatial.local.odom.omega_rad_s = 7.0;
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 100), &cfg),
        Guidance::Hold
    );
    // Robot comes to rest at -50 deg (NOT overshot, still well outside FOV):
    // must resume turning in the SAME direction (-), never reverse and never mark Lost!
    spatial.local.odom.theta_rad = -50f32.to_radians();
    spatial.local.odom.omega_rad_s = 0.0;
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 180), &cfg),
        Guidance::Rotate(-85)
    );
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 220), &cfg),
        Guidance::Rotate(-63)
    );
    assert_eq!(spatial.world.get(1).unwrap().state, State::Selected);

    // Verify startup speed never drops below cruise when cruise > 85, and slow turn >= 1 when cruise is tiny.
    let mut fast_cfg = cfg;
    fast_cfg.chassis.idle_speed = 92;
    let mut nav = Navigation::default();
    let far_target = akars::planner::NavigationTarget {
        id: 1,
        kind: Kind::Ball,
        position: point(900., 0.),
        distance_mm: 900.,
        bearing_rad: FRAC_PI_2,
        confidence: 0.95,
        source: None,
        cost: 900.,
        uncertainty: 20.,
    };
    assert_eq!(
        nav.guide(far_target, 0., now, &fast_cfg),
        Guidance::Rotate(-92)
    );

    let mut slow_cfg = cfg;
    slow_cfg.chassis.idle_speed = 2;
    let mut slow_nav = Navigation::default();
    let near_target = akars::planner::NavigationTarget {
        bearing_rad: 22f32.to_radians(),
        ..far_target
    };
    assert_eq!(
        slow_nav.guide(near_target, 0.5, at(now, 200), &slow_cfg),
        Guidance::Rotate(-1)
    );
}

#[test]
fn assist_fast_spin_does_not_lose_confirmed_target_before_brake_settle() {
    let mut cfg = assist_profile();
    cfg.world_map.ball_confirm_frames = 1;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    let t1 = at(now, 50);
    spatial.encoder((0, 0), t1, false, &cfg);
    batch(&mut spatial.world, Kind::Ball, &[(900., 0.)], t1, &cfg);
    assert_eq!(spatial.world.get(1).unwrap().state, State::Confirmed);

    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    // 6 empty frames during fast spin (motion blur): confirmed target must NOT be dropped as Lost!
    for step in 2..=7 {
        let t = at(now, step * 50);
        spatial.encoder((0, 0), t, false, &cfg);
        spatial.local.odom.omega_rad_s = 2.5;
        spatial.observe(
            Sightings {
                stamp: Stamp {
                    requested: t,
                    delivered: t,
                    sequence: step,
                },
                frame,
                balls: Some(&[]),
                buckets: None,
                ball_conf: 0.5,
                carrying: false,
            },
            t,
            &cfg,
        );
    }
    assert_eq!(spatial.world.get(1).unwrap().state, State::Confirmed);

    // Once stationary (omega = 0), 6 empty frames DO mark the missing ball Lost.
    for step in 8..=13 {
        let t = at(now, step * 50);
        spatial.encoder((0, 0), t, false, &cfg);
        spatial.local.odom.omega_rad_s = 0.0;
        spatial.observe(
            Sightings {
                stamp: Stamp {
                    requested: t,
                    delivered: t,
                    sequence: step,
                },
                frame,
                balls: Some(&[]),
                buckets: None,
                ball_conf: 0.5,
                carrying: false,
            },
            t,
            &cfg,
        );
    }
    assert_eq!(spatial.world.get(1).unwrap().state, State::Lost);
}

#[test]
fn assist_uncalibrated_camera_never_runs_vision_correction() {
    let mut cfg = assist_profile();
    assert!(!cfg.localization.vision_correction);
    // Even if a user manually enables vision_correction on an uncalibrated assist profile,
    // WorldMap::correction must fail closed to protect calibrated wheel odometry.
    cfg.localization.vision_correction = true;
    let now = Instant::now();
    let mut world = WorldMap::default();
    for step in 0..7 {
        let t = at(now, step * 40);
        world.begin_frame(t, &cfg);
        batch(&mut world, Kind::Bucket, &[(900., 0.)], t, &cfg);
    }
    assert!(world
        .correction(
            &[observation(900., 30., 0)],
            Pose::default(),
            at(now, 300),
            &cfg
        )
        .is_none());
}

#[test]
fn pose_transform_and_time_alignment_across_pi() {
    let origin = Pose {
        position: point(500., 300.),
        heading: 30_f32.to_radians(),
    };
    let target = origin.project(Point::polar(1000., 20_f32.to_radians()));
    let (distance, angle) = Pose {
        position: point(900., 600.),
        heading: 120_f32.to_radians(),
    }
    .relative(target);
    assert!((distance - 525.5).abs() < 1. && (angle.to_degrees() + 57.52).abs() < 0.5);
    let mut before = origin;
    before.heading = 179_f32.to_radians();
    let mut after = origin;
    after.heading = -179_f32.to_radians();
    assert!((before.interpolate(after, 0.5).heading.abs() - PI).abs() < 0.001);
    let cfg = profile();
    let mut local = Localizer::default();
    let now = Instant::now();
    local.sample((0, 0), now, false, &cfg);
    local.sample((2400, 2400), at(now, 100), true, &cfg);
    assert!((local.pose_at(at(now, 50), &cfg).unwrap().position.forward - 50.).abs() < 1.);
    assert!(local.pose_at(at(now, 140), &cfg).is_none());
    assert_eq!(local.quality(at(now, 110), &cfg), Quality::Good);
    assert_eq!(local.quality(at(now, 250), &cfg), Quality::Limited);
    assert_eq!(local.quality(at(now, 400), &cfg), Quality::Lost);
}

#[test]
fn odometry_straight_reverse_rotation_rectangle_and_discontinuities() {
    let cfg = profile();
    let now = Instant::now();
    let mut local = Localizer::default();
    let tick = PI * cfg.chassis.wheel_diameter_mm / cfg.motor.ppr as f32;
    let mut left = 0;
    let mut right = 0;
    let mut elapsed = 0;
    local.sample((0, 0), now, false, &cfg);
    let mut segment = |distance: f32, angle: f32| {
        let dl = ((distance - angle * cfg.chassis.wheel_base_mm * 0.5) / tick / 10.).round() as i32;
        let dr = ((distance + angle * cfg.chassis.wheel_base_mm * 0.5) / tick / 10.).round() as i32;
        for _ in 0..10 {
            left += dl;
            right += dr;
            elapsed += 70;
            local.sample((left, right), at(now, elapsed), true, &cfg);
        }
        local.odom.pose()
    };
    assert!((segment(500., 0.).position.forward - 500.).abs() < 1.);
    assert!(segment(-500., 0.).position.forward.abs() < 1.);
    assert!((segment(1000., 0.).position.forward - 1000.).abs() < 1.);
    assert!(segment(-1000., 0.).position.forward.abs() < 1.);
    for angle in [FRAC_PI_2, -FRAC_PI_2, PI, 2. * PI] {
        assert!((segment(0., angle).heading.cos() - angle.cos()).abs() < 0.01);
        assert!(segment(0., -angle).heading.abs() < 0.01);
    }
    for distance in [1000., 500., 1000., 500.] {
        segment(distance, 0.);
        segment(0., FRAC_PI_2);
    }
    assert!(local.odom.pose().position.distance(Point::default()) < 15.);
    assert_eq!(local.resets, 0);
    local.sample((i32::MAX, 0), at(now, elapsed + 20), true, &cfg);
    assert_eq!(local.resets, 1);
    assert_eq!(local.quality(at(now, elapsed + 21), &cfg), Quality::Lost);
}

#[test]
fn ground_projection_scale_offset_clipping_and_mismatched_estimates() {
    let mut camera = profile().camera;
    camera.pitch_deg = 0.;
    camera.fx = 500.;
    camera.fy = 500.;
    camera.height_mm = 150.;
    camera.forward_mm = 40.;
    camera.left_mm = -5.;
    camera.yaw_deg = 5.;
    let ball = Box2d {
        x: 320.,
        y: 238.5,
        w: 33.,
        h: 33.,
    };
    let expected = Pose {
        position: point(40., -5.),
        heading: 5_f32.to_radians(),
    }
    .project(point(1000., 0.));
    assert!(
        camera
            .measure(Kind::Ball, ball, 640, 360, 0.95)
            .unwrap()
            .local
            .distance(expected)
            < 1.
    );
    let bucket = Box2d {
        x: 320.,
        y: 180. + 75000. / 880. - 62.5,
        w: 120.,
        h: 125.,
    };
    assert!(
        camera
            .measure(Kind::Bucket, bucket, 640, 360, 0.95)
            .unwrap()
            .local
            .distance(expected)
            < 1.
    );
    assert!(camera
        .measure(Kind::Ball, Box2d { x: 5., ..ball }, 640, 360, 0.97)
        .is_none());
    assert!(camera
        .measure(Kind::Ball, Box2d { y: 189., ..ball }, 640, 360, 0.97)
        .is_none());
    assert!(camera
        .measure(Kind::Ball, Box2d { y: 345., ..ball }, 640, 360, 0.97)
        .is_some());
    assert!(camera.measure(Kind::Ball, ball, 640, 480, 0.95).is_none());
    camera.ground_h = [0., 0., 75000., -150., 0., 48000., 0., 1., -180.];
    assert!(
        camera
            .measure(Kind::Ball, ball, 640, 360, 0.95)
            .unwrap()
            .local
            .distance(expected)
            < 1.
    );
}

#[test]
fn bucket_with_visible_base_and_mild_top_crop_needs_matching_width_and_ground() {
    let mut camera = profile().camera;
    camera.pitch_deg = 0.;
    camera.height_mm = 80.;
    camera.fx = 500.;
    camera.fy = 500.;
    camera.bucket_diameter_mm = 240.;
    camera.bucket_height_mm = 280.;
    let bottom = 180. + 40000. / (500. - 120.);
    let bounds = Box2d {
        x: 320.,
        y: bottom * 0.5,
        w: 240.,
        h: bottom,
    };
    let sample = camera
        .map_measurement(Kind::Bucket, bounds, 640, 360, 0.95)
        .unwrap();
    assert!((sample.local.forward - 500. - camera.forward_mm).abs() < 1.);
    assert!(sample.confidence < 0.8 && sample.error_mm > 55.);
    for bad in [
        Box2d { x: 120., ..bounds },
        Box2d {
            y: 110.,
            h: 220.,
            ..bounds
        },
        Box2d {
            y: 180.,
            h: 360.,
            ..bounds
        },
        Box2d { w: 380., ..bounds },
    ] {
        assert!(camera
            .map_measurement(Kind::Bucket, bad, 640, 360, 0.95)
            .is_none());
    }
    assert!(camera
        .map_measurement(Kind::Ball, bounds, 640, 360, 0.95)
        .is_none());
}

#[test]
fn missed_visible_frame_breaks_initial_confirmation_streak() {
    let mut cfg = profile();
    cfg.world_map.ball_confirm_frames = 3;
    let mut world = WorldMap::default();
    let start = Instant::now();
    for sequence in 0..6 {
        let time = at(start, sequence * 50);
        world.begin_frame(time, &cfg);
        let points: &[(f32, f32)] = if sequence == 2 { &[] } else { &[(850., 0.)] };
        batch(&mut world, Kind::Ball, points, time, &cfg);
        assert_eq!(world.get(1).unwrap().eligible(time, &cfg), sequence == 5);
    }
}

#[test]
fn crowded_targets_keep_both_ids_when_the_closest_pair_is_ambiguous() {
    let cfg = profile();
    let now = Instant::now();
    for kind in [Kind::Ball, Kind::Bucket] {
        let distance = if kind == Kind::Ball { 80. } else { 135. };
        for reverse in [true, false] {
            let mut world = WorldMap::default();
            batch(&mut world, kind, &[(850., 0.), (850., distance)], now, &cfg);
            let next = at(now, 50);
            world.begin_frame(next, &cfg);
            let mut positions = [(850., -0.61 * distance), (850., 0.39 * distance)];
            if reverse {
                positions.reverse();
            }
            batch(&mut world, kind, &positions, next, &cfg);
            assert_eq!(world.objects().count(), 2);
            assert_eq!(world.get(1).unwrap().source, Some(usize::from(reverse)));
            assert_eq!(world.get(2).unwrap().source, Some(usize::from(!reverse)));
        }
    }
}

#[test]
fn a_jump_requires_repeated_evidence_and_lost_targets_wait_for_reconfirmation() {
    let mut cfg = profile();
    cfg.world_map.ball_confirm_frames = 3;
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    let now = Instant::now();
    let observe = |spatial: &mut Spatial, sequence: u64, samples: &[(f32, f32)]| {
        let time = at(now, sequence * 50);
        spatial.world.begin_frame(time, &cfg);
        batch(&mut spatial.world, Kind::Ball, samples, time, &cfg);
        spatial.decide(Kind::Ball, false, time, &cfg)
    };
    for sequence in 0..3 {
        observe(&mut spatial, sequence, &[(800., 0.)]);
    }
    assert_eq!(spatial.plan.locked, Some(1));
    assert_eq!(observe(&mut spatial, 3, &[(884., 0.)]), Guidance::Hold);
    assert_eq!(spatial.world.get(1).unwrap().position, point(800., 0.));
    assert_eq!(observe(&mut spatial, 4, &[(800., 0.)]), Guidance::Visual(0));
    for sequence in 5..8 {
        observe(&mut spatial, sequence, &[(884., 0.)]);
    }
    assert_eq!(spatial.plan.locked, Some(1));
    assert!(spatial.world.get(1).unwrap().position.forward > 875.);
    for sequence in 8..14 {
        observe(&mut spatial, sequence, &[]);
    }
    assert_eq!(spatial.world.get(1).unwrap().state, State::Lost);
    assert_eq!(observe(&mut spatial, 14, &[(884., 0.)]), Guidance::Hold);
    observe(&mut spatial, 15, &[(884., 0.)]);
    assert_eq!(
        observe(&mut spatial, 16, &[(884., 0.)]),
        Guidance::Visual(0)
    );
    assert_eq!(spatial.plan.locked, Some(1));
}

#[test]
fn three_balls_two_buckets_keep_ids_after_spin_move_and_reorder() {
    let cfg = profile();
    let mut world = WorldMap::default();
    let now = Instant::now();
    batch(
        &mut world,
        Kind::Ball,
        &[(800., 0.), (800., 76.), (1300., -100.)],
        now,
        &cfg,
    );
    batch(
        &mut world,
        Kind::Bucket,
        &[(810., 500.), (1510., -320.)],
        now,
        &cfg,
    );
    let original: Vec<_> = world.objects().copied().collect();
    assert_eq!(original.len(), 5);
    let pose = Pose {
        position: point(180., 220.),
        heading: FRAC_PI_2,
    };
    world.begin_frame(at(now, 200), &cfg);
    for kind in [Kind::Ball, Kind::Bucket] {
        let samples: Vec<_> = original
            .iter()
            .rev()
            .filter(|item| item.kind == kind)
            .enumerate()
            .map(|(index, item)| {
                let (range, bearing) = pose.relative(item.position);
                let local = Point::polar(range, bearing);
                observation(local.forward + 3., local.left - 2., index)
            })
            .collect();
        world.observe(kind, &samples, pose, at(now, 200), &cfg);
    }
    assert_eq!(world.objects().count(), 5);
    for item in original {
        let next = world.get(item.id).unwrap();
        assert!(next.position.distance(item.position) < 5.);
        assert_eq!(next.observations, 2);
    }
    assert_eq!(world.get(1).unwrap().source, Some(2));
    assert_eq!(world.get(2).unwrap().source, Some(1));
    world.begin_frame(at(now, 46000), &cfg);
    assert_eq!(world.objects().count(), 2);
    world.begin_frame(at(now, 301000), &cfg);
    assert_eq!(world.objects().count(), 0);
}

#[test]
fn nearest_remembered_behind_and_limited_pose_only_uses_current_frame() {
    let cfg = profile();
    let now = Instant::now();
    for kind in [Kind::Ball, Kind::Bucket] {
        let mut spatial = Spatial::default();
        spatial.quality = Quality::Good;
        batch(
            &mut spatial.world,
            kind,
            &[(-450., 80.), (1200., 0.)],
            now,
            &cfg,
        );
        spatial.world.begin_frame(at(now, 50), &cfg);
        batch(&mut spatial.world, kind, &[(1200., 0.)], at(now, 50), &cfg);
        assert!(
            matches!(spatial.decide(kind,false,at(now,50),&cfg),Guidance::Rotate(speed) if speed<0)
        );
        assert_eq!(spatial.target.unwrap().id, 1);
        spatial.quality = Quality::Limited;
        assert_eq!(
            spatial.decide(kind, false, at(now, 100), &cfg),
            Guidance::Visual(0)
        );
        assert_eq!(spatial.target.unwrap().id, 2);
        spatial.quality = Quality::Lost;
        assert_eq!(
            spatial.decide(kind, false, at(now, 130), &cfg),
            Guidance::Legacy
        );
        assert!(spatial.target.is_none());
    }
}

#[test]
fn ranking_over_rotated_layouts_and_moving_robot() {
    let cfg = profile();
    let now = Instant::now();
    let mut correct = 0;
    let mut unambiguous = 0;
    for index in 0..100 {
        let mut world = WorldMap::default();
        let mut plan = Planner::default();
        let pose = Pose {
            position: point(index as f32 * 3., -20.),
            heading: index as f32 * 0.06 - PI,
        };
        let kind = if index % 2 == 0 {
            Kind::Ball
        } else {
            Kind::Bucket
        };
        batch(
            &mut world,
            kind,
            &[(900., 400.), (-750., 0.), (1940., 0.)],
            now,
            &cfg,
        );
        let nearest = world
            .objects()
            .min_by(|first, other| {
                pose.position
                    .distance(first.position)
                    .total_cmp(&pose.position.distance(other.position))
            })
            .unwrap();
        let answer = plan
            .choose(&world, kind, pose, Quality::Good, now, false, &cfg)
            .unwrap();
        if world
            .objects()
            .filter(|item| item.id != nearest.id)
            .all(|item| {
                pose.position.distance(item.position) - pose.position.distance(nearest.position)
                    > item.uncertainty(now) + nearest.uncertainty(now)
            })
        {
            unambiguous += 1;
            if answer.id == nearest.id {
                correct += 1;
            }
        }
    }
    assert!(unambiguous >= 75);
    assert_eq!(correct, unambiguous);
}

#[test]
fn challengers_must_persist_and_final_alignment_cannot_switch() {
    let cfg = profile();
    let now = Instant::now();
    let mut world = WorldMap::default();
    let mut plan = Planner::default();
    batch(&mut world, Kind::Ball, &[(1100., 0.)], now, &cfg);
    let select = |plan: &mut Planner, world: &WorldMap, near| {
        plan.choose(
            world,
            Kind::Ball,
            Pose::default(),
            Quality::Good,
            now,
            near,
            &cfg,
        )
        .unwrap()
        .id
    };
    assert_eq!(select(&mut plan, &world, false), 1);
    batch(&mut world, Kind::Ball, &[(510., 120.)], now, &cfg);
    for _ in 0..5 {
        assert_eq!(select(&mut plan, &world, true), 1);
    }
    for _ in 0..2 {
        assert_eq!(select(&mut plan, &world, false), 1);
    }
    assert_eq!(select(&mut plan, &world, false), 2);
    assert_eq!(plan.switches, 1);
    world.change(1).unwrap().position = point(490., 0.);
    for _ in 0..4 {
        assert_eq!(select(&mut plan, &world, false), 2);
    }
}

#[test]
fn retries_pending_hold_transport_drop_and_delivery_are_id_scoped() {
    let cfg = profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(222., 0.), (222., 70.)],
        now,
        &cfg,
    );
    for attempt in 0..2 {
        spatial.plan.locked = Some(1);
        spatial.start_grab();
        assert_eq!(spatial.world.get(1).unwrap().state, State::PendingGrab);
        assert!(spatial.world.carried.is_none());
        spatial.verify(false, now, &cfg);
        assert_eq!(
            spatial.world.get(1).unwrap().state,
            if attempt == 0 {
                State::Confirmed
            } else {
                State::Cooldown
            }
        );
        assert!(spatial.world.get(2).unwrap().eligible(now, &cfg));
    }
    spatial.plan.locked = Some(2);
    spatial.start_grab();
    spatial.verify(true, now, &cfg);
    assert_eq!(spatial.world.carried, Some(2));
    spatial.drop_ball(now);
    assert_eq!(spatial.world.get(2).unwrap().state, State::Lost);
    assert_eq!(spatial.drops, 1);
    spatial.world.begin_frame(at(now, 11000), &cfg);
    assert_eq!(spatial.world.get(1).unwrap().state, State::Confirmed);
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(222., 0.)],
        at(now, 11000),
        &cfg,
    );
    spatial.plan.locked = Some(1);
    spatial.start_grab();
    spatial.verify(true, now, &cfg);
    batch(
        &mut spatial.world,
        Kind::Bucket,
        &[(285., 0.), (800., 120.)],
        now,
        &cfg,
    );
    spatial.plan.locked = Some(3);
    spatial.delivered(&cfg);
    assert_eq!(spatial.world.get(1).unwrap().state, State::Deposited);
    assert_eq!(spatial.world.get(4).unwrap().position, point(800., 120.));
    assert_eq!(spatial.world.releases, 1);
    assert!(spatial.world.carried.is_none());
}

#[test]
fn observed_sectors_resist_oscillation_and_shift_requires_clear_space() {
    let mut cfg = profile();
    cfg.navigation.initial_scan = ScanMode::Full;
    let now = Instant::now();
    let mut nav = Navigation::default();
    let mut pose = Pose::default();
    for index in 0..100 {
        pose.heading = if index % 2 == 0 { 0.2 } else { -0.2 };
        nav.observe(pose, now, false, false, &cfg);
    }
    assert!(nav.start_full(now, &cfg));
    assert!(nav.covered.count_ones() < 10);
    for index in 0..24 {
        pose.heading = index as f32 * PI / 12.;
        nav.observe(pose, now, false, false, &cfg);
    }
    assert!(!nav.start_full(at(now, 5000), &cfg));
    assert_eq!(nav.covered.count_ones(), 24);
    let mut world = WorldMap::default();
    assert!(!shift_clear(pose, &world, &cfg));
    cfg.planner.arena_bounds_mm = [-1200., -1200., 1200., 1200.];
    assert!(shift_clear(pose, &world, &cfg));
    batch(&mut world, Kind::Bucket, &[(300., 0.)], now, &cfg);
    assert!(!shift_clear(pose, &world, &cfg));
}

#[test]
fn roundtrip_and_time_costs_prefer_shorter_delivery_route() {
    let mut cfg = profile();
    let now = Instant::now();
    let mut world = WorldMap::default();
    batch(
        &mut world,
        Kind::Ball,
        &[(-500., 0.), (800., 0.)],
        now,
        &cfg,
    );
    batch(&mut world, Kind::Bucket, &[(1400., 0.)], now, &cfg);
    for (strategy, wanted) in [
        (Strategy::Nearest, 1),
        (Strategy::RoundTrip, 2),
        (Strategy::EstimatedTime, 2),
    ] {
        cfg.planner.ball_strategy = strategy;
        let chosen = Planner::default()
            .choose(
                &world,
                Kind::Ball,
                Pose::default(),
                Quality::Good,
                now,
                false,
                &cfg,
            )
            .unwrap();
        assert_eq!(chosen.id, wanted);
    }
}

#[test]
fn one_and_two_landmarks_correct_only_bounded_consistent_residuals() {
    let cfg = profile();
    let now = Instant::now();
    let mut world = WorldMap::default();
    for sample in 0..7 {
        world.begin_frame(at(now, sample), &cfg);
        batch(
            &mut world,
            Kind::Bucket,
            &[(850., 300.), (950., -350.)],
            at(now, sample),
            &cfg,
        );
    }
    let views = [observation(830., 290., 0), observation(930., -360., 1)];
    let single = world
        .correction(&views[..1], Pose::default(), at(now, 9), &cfg)
        .unwrap();
    assert!(!single.2 && single.1.abs() <= 0.012);
    let pair = world
        .correction(&views, Pose::default(), at(now, 9), &cfg)
        .unwrap();
    assert!(pair.2 && pair.0.distance(point(2.4, 1.2)) < 0.1);
    assert!(world
        .correction(&[views[0], views[0]], Pose::default(), at(now, 9), &cfg)
        .is_none());
    assert!(world
        .correction(
            &[observation(1350., 300., 0)],
            Pose::default(),
            at(now, 9),
            &cfg
        )
        .is_none());
}

#[test]
fn hsv_separates_two_red_buckets_and_ignores_empty_pixels() {
    let cfg = profile();
    let mut pixels = vec![128; 640 * 360 * 2];
    let mut vision = BucketVision::default();
    let mut results = Vec::new();
    for column in (60..160).chain(380..550) {
        for row in 100..260 {
            pixels[row * 640 + column] = 76;
            let offset = row * 320 + column / 2;
            pixels[640 * 360 + offset] = 85;
            pixels[640 * 360 * 3 / 2 + offset] = 255;
        }
    }
    vision.detect_all(
        FrameView {
            pixels: &pixels,
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        },
        &cfg.bucket,
        &mut results,
    );
    results.sort_by_key(|result| result.cx);
    assert_eq!(results.len(), 2);
    assert_eq!((results[0].cx, results[1].cx), (110, 465));
    vision.detect_all(
        FrameView {
            pixels: &[],
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        },
        &cfg.bucket,
        &mut results,
    );
    assert!(results.is_empty());
}

#[test]
fn real_frame_path_masks_claw_and_rejects_stale_frames_in_shadow_mode() {
    let mut cfg = profile();
    cfg.camera.pitch_deg = 0.;
    cfg.camera.height_mm = 150.;
    cfg.camera.fx = 500.;
    cfg.camera.fy = 500.;
    cfg.world_map.observe_only = true;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    spatial.encoder((0, 0), at(now, 80), false, &cfg);
    let balls = [
        Detection {
            score: 0.95,
            bbox: Box2d {
                x: 320.,
                y: 238.5,
                w: 33.,
                h: 33.,
            },
            ..Detection::default()
        },
        Detection {
            score: 0.94,
            bbox: Box2d {
                x: 510.,
                y: 238.5,
                w: 33.,
                h: 33.,
            },
            ..Detection::default()
        },
    ];
    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    let input = |carrying| Sightings {
        stamp: Stamp {
            requested: at(now, 15),
            delivered: at(now, 50),
            sequence: 1,
        },
        frame,
        balls: Some(&balls),
        buckets: None,
        ball_conf: 0.5,
        carrying,
    };
    spatial.observe(input(true), at(now, 95), &cfg);
    assert_eq!(spatial.world.objects().count(), 1);
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 95), &cfg),
        Guidance::Legacy
    );
    assert!(spatial.target.is_some());
    spatial.observe(input(false), at(now, 185), &cfg);
    assert_eq!(spatial.quality, Quality::Lost);
    assert_eq!(spatial.alignment, Alignment::StaleImage);
    assert!(!spatial.world.objects().any(|item| item.visible()));
    assert_eq!(spatial.world.objects().count(), 1);
    spatial.encoder((100000, 0), at(now, 200), true, &cfg);
    assert_eq!(spatial.world.objects().count(), 0);
}

#[test]
fn alignment_reports_bad_clock_missing_history_and_long_gaps_then_recovers() {
    let mut cfg = profile();
    let mut spatial = Spatial::default();
    let now = Instant::now();
    let input = |requested, delivered| Sightings {
        stamp: Stamp {
            requested: at(now, requested),
            delivered: at(now, delivered),
            sequence: delivered,
        },
        frame: FrameView {
            pixels: &[],
            width: 640,
            height: 480,
            planar: PlanarFormat::I422,
        },
        balls: Some(&[]),
        buckets: None,
        ball_conf: 0.5,
        carrying: false,
    };
    spatial.observe(input(0, 0), now, &cfg);
    assert_eq!(spatial.alignment, Alignment::NoPose);
    spatial.encoder((0, 0), at(now, 5), false, &cfg);
    spatial.observe(input(5, 5), at(now, 6), &cfg);
    assert_eq!(spatial.alignment, Alignment::LostPose);
    spatial.encoder((0, 0), at(now, 25), false, &cfg);
    spatial.observe(input(30, 25), at(now, 32), &cfg);
    assert_eq!(spatial.alignment, Alignment::FutureImage);
    cfg.localization.frame_delay_ms = 40;
    spatial.observe(input(25, 27), at(now, 35), &cfg);
    assert_eq!(spatial.alignment, Alignment::OutOfHistory);
    spatial.encoder((0, 0), at(now, 270), false, &cfg);
    spatial.observe(input(250, 270), at(now, 311), &cfg);
    assert_eq!(spatial.alignment, Alignment::PoseGap);
    spatial.encoder((0, 0), at(now, 325), false, &cfg);
    spatial.observe(input(315, 325), at(now, 360), &cfg);
    assert_eq!(spatial.alignment, Alignment::Ok);
    assert_eq!(spatial.quality, Quality::Good);
}

#[test]
fn freeze_is_latched_per_commanded_wheel_and_recovers_only_after_motion() {
    let cfg = profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    batch(&mut spatial.world, Kind::Ball, &[(800., 0.)], now, &cfg);
    for step in 0..=12 {
        spatial.encoder((step * 100, 0), at(now, step as u64 * 80), true, &cfg);
    }
    assert_eq!(spatial.local.resets, 1);
    assert_eq!(
        spatial.local.last_reset,
        akars::odometry::ResetCause::WheelStall
    );
    assert_eq!(spatial.quality, Quality::Lost);
    assert_eq!(spatial.world.objects().count(), 0);
    spatial.encoder((1200, 0), at(now, 1040), false, &cfg);
    spatial.encoder((1200, 1), at(now, 1120), false, &cfg);
    assert_eq!(spatial.quality, Quality::Lost);
    spatial.encoder((1300, 100), at(now, 1200), true, &cfg);
    spatial.encoder((1400, 200), at(now, 1280), true, &cfg);
    assert_eq!(spatial.quality, Quality::Good);
    for step in 1..=10 {
        spatial.encoder_wheels(
            (1400 + step * 100, 200),
            at(now, 1280 + step as u64 * 80),
            [true, false],
            &cfg,
        );
    }
    assert_eq!(spatial.local.resets, 1);
}

#[test]
fn uncertain_pose_discards_targets_preserves_path_and_recovers() {
    let mut cfg = profile();
    cfg.localization.max_pose_error_mm = 2.;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    batch(&mut spatial.world, Kind::Bucket, &[(400., 0.)], now, &cfg);
    for step in 1..=5 {
        spatial.encoder(
            (step * 1000, step * 1000),
            at(now, step as u64 * 70),
            true,
            &cfg,
        );
    }
    assert_eq!(spatial.local.resets, 1);
    assert_eq!(spatial.world.objects().count(), 0);
    assert!(spatial.local.path_mm > 200.);
    assert!(spatial.local.odom.pose().position.forward > 200.);
    for step in 6..=7 {
        spatial.encoder((5000, 5000), at(now, step * 70), false, &cfg);
    }
    assert_eq!(spatial.quality, Quality::Good);
}

#[test]
fn near_field_continuity_does_not_steal_a_different_ball_or_make_ghosts() {
    let mut cfg = profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(310., 0.), (620., 90.)],
        now,
        &cfg,
    );
    spatial.quality = Quality::Good;
    assert_eq!(
        spatial.decide(Kind::Ball, false, now, &cfg),
        Guidance::Visual(0)
    );
    let next = at(now, 70);
    spatial.world.begin_frame(next, &cfg);
    cfg.world_map.ball_confirm_frames = 3;
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(620., 90.), (120., 0.)],
        next,
        &cfg,
    );
    spatial.near_match(Kind::Ball, Some(0), next);
    assert_eq!(spatial.world.get(1).unwrap().source, None);
    spatial.near_match(Kind::Ball, Some(1), next);
    assert_eq!(spatial.world.objects().count(), 2);
    assert_eq!(
        spatial.decide(Kind::Ball, true, next, &cfg),
        Guidance::Visual(1)
    );
    assert_eq!(spatial.world.get(1).unwrap().position, point(310., 0.));
    spatial.world.begin_frame(at(now, 150), &cfg);
    assert_eq!(
        spatial.decide(Kind::Ball, true, at(now, 150), &cfg),
        Guidance::Hold
    );
    spatial.near_match(Kind::Ball, Some(0), at(now, 700));
    assert!(!spatial.world.get(1).unwrap().visible());
}

#[test]
fn balls_inside_a_bucket_do_not_reappear_as_loose_targets() {
    let mut cfg = profile();
    cfg.camera.pitch_deg = 0.;
    cfg.camera.height_mm = 150.;
    cfg.camera.fx = 500.;
    cfg.camera.fy = 500.;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    let balls = [
        Detection {
            score: 0.95,
            bbox: Box2d {
                x: 320.,
                y: 238.5,
                w: 33.,
                h: 33.,
            },
            ..Default::default()
        },
        Detection {
            score: 0.95,
            bbox: Box2d {
                x: 225.,
                y: 238.5,
                w: 33.,
                h: 33.,
            },
            ..Default::default()
        },
    ];
    let buckets = [akars::bucket::BucketResult {
        cx: 320,
        cy: 210,
        x: 240,
        y: 140,
        w: 160,
        h: 140,
        area_ratio: 0.09,
    }];
    spatial.encoder((0, 0), now, false, &cfg);
    let time = at(now, 80);
    spatial.encoder((0, 0), time, false, &cfg);
    let input = Sightings {
        stamp: Stamp {
            requested: time,
            delivered: time,
            sequence: 1,
        },
        frame,
        balls: Some(&balls),
        buckets: Some(&buckets),
        ball_conf: 0.5,
        carrying: false,
    };
    spatial.observe(input, time, &cfg);
    let tracked: Vec<_> = spatial
        .world
        .objects()
        .filter(|item| item.kind == Kind::Ball)
        .collect();
    assert_eq!(tracked.len(), 1);
    assert_eq!(tracked[0].source, Some(1));
    assert_eq!(
        spatial.decide(Kind::Ball, false, time, &cfg),
        Guidance::Visual(1)
    );
}

#[test]
fn distant_unprojectable_detection_needs_consistent_frames_and_stays_out_of_map() {
    let mut cfg = profile();
    cfg.world_map.ball_confirm_frames = 3;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    let balls = [Detection {
        score: 0.797,
        bbox: Box2d {
            x: 308.,
            y: 180.,
            w: 32.,
            h: 30.,
        },
        ..Default::default()
    }];
    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    spatial.encoder((0, 0), now, false, &cfg);
    for sequence in 1..=3 {
        let time = at(now, sequence * 60);
        spatial.encoder((0, 0), time, false, &cfg);
        let input = Sightings {
            stamp: Stamp {
                requested: time,
                delivered: time,
                sequence,
            },
            frame,
            balls: Some(&balls),
            buckets: None,
            ball_conf: 0.5,
            carrying: false,
        };
        spatial.observe(input, time, &cfg);
        let command = spatial.decide(Kind::Ball, false, time, &cfg);
        assert_eq!(matches!(command, Guidance::Visual(0)), sequence == 3);
        assert!(spatial.world.objects().next().is_none());
    }
}

#[test]
fn clipped_visual_never_updates_world_coordinates_or_overrides_cooldown() {
    let cfg = profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    spatial.encoder((0, 0), at(now, 80), false, &cfg);
    let balls = [Detection {
        score: 0.95,
        bbox: Box2d {
            x: 320.,
            y: 310.,
            w: 180.,
            h: 100.,
        },
        ..Detection::default()
    }];
    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    let input = || Sightings {
        stamp: Stamp {
            requested: at(now, 10),
            delivered: at(now, 60),
            sequence: 1,
        },
        frame,
        balls: Some(&balls),
        buckets: None,
        ball_conf: 0.5,
        carrying: false,
    };
    spatial.observe(input(), at(now, 95), &cfg);
    assert_eq!(spatial.world.objects().count(), 0);
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 95), &cfg),
        Guidance::Visual(0)
    );
    batch(&mut spatial.world, Kind::Ball, &[(190., 0.)], now, &cfg);
    spatial.world.miss(1, now, &cfg);
    spatial.world.miss(1, now, &cfg);
    spatial.observe(input(), at(now, 100), &cfg);
    assert!(!matches!(
        spatial.decide(Kind::Ball, false, at(now, 100), &cfg),
        Guidance::Visual(_)
    ));
}

#[test]
fn shadow_uses_actual_pick_and_drop_has_priority_over_far_targets() {
    let mut cfg = profile();
    cfg.world_map.observe_only = true;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(710., 0.), (960., -140.)],
        now,
        &cfg,
    );
    assert_eq!(
        spatial.decide(Kind::Ball, false, now, &cfg),
        Guidance::Legacy
    );
    assert_eq!(spatial.plan.locked, Some(1));
    spatial.watch_pick(Some(1));
    spatial.start_grab();
    spatial.verify(true, now, &cfg);
    assert_eq!(spatial.world.carried, Some(2));
    cfg.world_map.observe_only = false;
    spatial.drop_ball(now);
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 120), &cfg),
        Guidance::Hold
    );
    assert!(matches!(
        spatial.decide(Kind::Ball, false, at(now, 350), &cfg),
        Guidance::Rotate(speed) if speed >= 24
    ));
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 1100), &cfg),
        Guidance::Visual(0)
    );
}

#[test]
fn six_layouts_replan_after_pick_and_release_and_never_reselect_delivered_ids() {
    let cfg = profile();
    let now = Instant::now();
    for (balls, buckets) in [(1, 1), (1, 2), (3, 1), (3, 2), (5, 2), (10, 3)] {
        let mut spatial = Spatial::default();
        spatial.quality = Quality::Good;
        let ball_positions: Vec<_> = (0..balls)
            .map(|index| {
                (
                    500. + (index % 5) as f32 * 330.,
                    (index / 5) as f32 * 930. - 360.,
                )
            })
            .collect();
        let bucket_positions = [(260., -1050.), (1990., 910.), (1890., -910.)];
        batch(&mut spatial.world, Kind::Ball, &ball_positions, now, &cfg);
        batch(
            &mut spatial.world,
            Kind::Bucket,
            &bucket_positions[..buckets],
            now,
            &cfg,
        );
        let mut delivered = Vec::new();
        for cycle in 0..balls {
            for kind in [Kind::Ball, Kind::Bucket] {
                let time = at(
                    now,
                    cycle * 4200 + if kind == Kind::Bucket { 2400 } else { 0 },
                );
                let pose = spatial.local.odom.pose();
                let remaining: Vec<_> = spatial
                    .world
                    .objects()
                    .filter(|item| item.kind == kind && item.eligible(time, &cfg))
                    .copied()
                    .collect();
                let nearest = remaining
                    .iter()
                    .map(|item| pose.position.distance(item.position))
                    .min_by(f32::total_cmp)
                    .unwrap();
                spatial.world.begin_frame(time, &cfg);
                let direction = spatial.decide(kind, false, time, &cfg);
                assert!(matches!(
                    direction,
                    Guidance::Rotate(_) | Guidance::Arc(_, _) | Guidance::Hold
                ));
                let target = spatial.target.unwrap();
                assert!(target.distance_mm - nearest <= target.uncertainty + 0.01);
                assert!(!delivered.contains(&target.id));
                let stop = if kind == Kind::Ball { 180. } else { 280. };
                let heading = pose.position.bearing(target.position);
                spatial.local.odom.theta_rad = heading;
                spatial.local.odom.x_mm = target.position.forward - stop * heading.cos();
                spatial.local.odom.y_mm = target.position.left - stop * heading.sin();
                let seen = at(time, 1000);
                spatial.world.begin_frame(seen, &cfg);
                spatial.world.observe(
                    kind,
                    &[observation(stop, 0., 0)],
                    spatial.local.odom.pose(),
                    seen,
                    &cfg,
                );
                assert_eq!(spatial.decide(kind, true, seen, &cfg), Guidance::Visual(0));
                assert_eq!(spatial.plan.locked, Some(target.id));
                if kind == Kind::Ball {
                    spatial.start_grab();
                    spatial.verify(true, seen, &cfg);
                    assert_eq!(spatial.world.carried, Some(target.id));
                    delivered.push(target.id);
                } else {
                    spatial.delivered(&cfg);
                    assert!(spatial.world.carried.is_none());
                    assert_eq!(spatial.world.releases as u64, cycle + 1);
                }
            }
        }
        assert_eq!(delivered.len(), balls as usize);
        assert!(delivered
            .iter()
            .all(|id| spatial.world.get(*id).unwrap().state == State::Deposited));
    }
}

#[test]
fn off_center_angular_width_projection_eliminates_edge_foreshortening_and_guards_singularities() {
    let mut camera = profile().camera;
    camera.pitch_deg = 0.;
    camera.height_mm = 150.;
    camera.fx = 500.;
    camera.fy = 500.;
    camera.forward_mm = 0.;
    camera.left_mm = 0.;
    camera.yaw_deg = 0.;
    // Ball at forward=1500mm, left=750mm (~26.57 deg off-axis, true range ~1677mm).
    // Exact horizontal tangent edges on the image plane:
    let theta = (750.0_f32 / 1500.0).atan();
    let range = 1500.0_f32.hypot(750.0);
    let alpha = (33.0 / range).atan();
    let u_left = 320. - 500. * (theta + alpha).tan();
    let u_right = 320. - 500. * (theta - alpha).tan();
    let v_bottom = 180. + 500. * (150. / 1500.);
    let h_px = u_right - u_left;
    let ball = Box2d {
        x: 0.5 * (u_left + u_right),
        y: v_bottom - 0.5 * h_px,
        w: h_px,
        h: h_px,
    };
    let est = camera.measure(Kind::Ball, ball, 640, 360, 0.95).unwrap();
    assert!(
        est.local.distance(point(1500., 750.)) < 12.,
        "edge projection drifted too far: {:?}",
        est.local
    );
    // Singular/inverted distortion must return None instead of inf/NaN.
    camera.distortion = [-100., 0., 0., 0., 0.];
    assert!(camera.measure(Kind::Ball, ball, 640, 360, 0.95).is_none());
}

#[test]
fn single_bucket_and_deposit_anchor_bound_pose_error_and_defer_renew_protects_approach() {
    let mut cfg = profile();
    cfg.localization.max_pose_error_mm = 100.;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    spatial.encoder((0, 0), at(now, 40), false, &cfg);
    // Anchor a single bucket.
    for step in 0..7 {
        spatial.world.begin_frame(at(now, 50 + step * 30), &cfg);
        batch(
            &mut spatial.world,
            Kind::Bucket,
            &[(900., 0.)],
            at(now, 50 + step * 30),
            &cfg,
        );
    }
    spatial.local.error_mm = 80.;
    spatial.local.error_deg = 10.;
    // Single-bucket visual correction reduces both error_deg and error_mm.
    let single = spatial
        .world
        .correction(
            &[observation(900., 30., 0)],
            Pose::default(),
            at(now, 300),
            &cfg,
        )
        .unwrap();
    assert!(!single.2);
    spatial
        .local
        .correct(Pose::default(), single.0, single.1, single.2);
    assert!(spatial.local.error_mm < 80.);
    // Deposit into a bucket sharply contracts accumulated drift.
    spatial.local.error_mm = 95.;
    spatial.local.error_deg = 12.;
    spatial.plan.locked = Some(1);
    spatial.delivered(&cfg);
    assert!(spatial.local.error_mm <= 36.);
    assert!(spatial.local.error_deg <= 6.);
    // Deferred origin renewal preserves map during critical near-field phases.
    spatial.local.error_mm = 120.;
    spatial.encoder_wheels_guarded((10, 10), at(now, 360), [true, true], true, &cfg);
    assert_eq!(spatial.local.resets, 0);
    assert_eq!(spatial.world.objects().count(), 1);
    spatial.encoder_wheels_guarded((20, 20), at(now, 400), [true, true], false, &cfg);
    assert_eq!(spatial.local.resets, 1);
    assert_eq!(spatial.local.last_reset, akars::odometry::ResetCause::Drift);
    assert_eq!(spatial.world.objects().count(), 0);
}

#[test]
fn three_buckets_pick_longest_baseline_and_consistent_clamped_step() {
    let cfg = profile();
    let now = Instant::now();
    let mut world = WorldMap::default();
    // Anchors 0 and 1 are < 400mm apart, but 0 and 2 are 1000mm apart.
    for step in 0..7 {
        world.begin_frame(at(now, step * 30), &cfg);
        batch(
            &mut world,
            Kind::Bucket,
            &[(900., 500.), (900., 250.), (900., -500.)],
            at(now, step * 30),
            &cfg,
        );
    }
    // Slight translation + yaw residual across all 3 anchors.
    let views = [
        observation(885., 495., 0),
        observation(885., 245., 1),
        observation(885., -505., 2),
    ];
    let fix = world
        .correction(&views, Pose::default(), at(now, 300), &cfg)
        .unwrap();
    assert!(fix.2, "expected paired correction using longest baseline");
    assert!(fix.0.forward > 1.0 && fix.0.forward < 3.0);
}

#[test]
fn distant_bucket_jitter_and_limited_freeze_grace_do_not_drop_lock() {
    let mut cfg = profile();
    cfg.world_map.bucket_confirm_frames = 3;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    // Establish an anchored bucket with realistic far-range error_mm ~ 85mm.
    for step in 0..7 {
        let t = at(now, step * 40);
        spatial.world.begin_frame(t, &cfg);
        spatial.world.observe(
            Kind::Bucket,
            &[Observation {
                measurement: Measurement {
                    local: point(1700., 0.),
                    error_mm: 85.,
                    confidence: 0.92,
                },
                width: 72.,
                source: 0,
            }],
            Pose::default(),
            t,
            &cfg,
        );
    }
    assert!(matches!(
        spatial.decide(Kind::Bucket, false, at(now, 280), &cfg),
        Guidance::Visual(0)
    ));
    // Single frame 115mm jitter at 1.7m is within scaled error threshold -> stays eligible & locked.
    spatial.world.begin_frame(at(now, 330), &cfg);
    spatial.world.observe(
        Kind::Bucket,
        &[Observation {
            measurement: Measurement {
                local: point(1815., 0.),
                error_mm: 90.,
                confidence: 0.90,
            },
            width: 68.,
            source: 0,
        }],
        Pose::default(),
        at(now, 330),
        &cfg,
    );
    assert!(matches!(
        spatial.decide(Kind::Bucket, true, at(now, 330), &cfg),
        Guidance::Visual(0)
    ));
    // Under Quality::Limited + freeze, a single missed frame holds lock for <= 250ms grace.
    spatial.quality = Quality::Limited;
    spatial.world.begin_frame(at(now, 390), &cfg);
    assert_eq!(
        spatial.decide(Kind::Bucket, true, at(now, 390), &cfg),
        Guidance::Hold
    );
    assert_eq!(spatial.plan.locked, Some(1));
    // After > 250ms unseen under Limited, lock is released cleanly.
    spatial.world.begin_frame(at(now, 660), &cfg);
    assert_eq!(
        spatial.decide(Kind::Bucket, true, at(now, 660), &cfg),
        Guidance::Hold
    );
    assert!(spatial.plan.locked.is_none());
}

#[test]
fn distant_cooldown_does_not_block_front_visual_only_and_blocked_clip_cools_down() {
    let cfg = profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.encoder((0, 0), now, false, &cfg);
    spatial.encoder((0, 0), at(now, 80), false, &cfg);
    // Cooled-down ball BEHIND the robot at (-800, 0).
    batch(&mut spatial.world, Kind::Ball, &[(-800., 0.)], now, &cfg);
    spatial.world.force_cooldown(1, now, &cfg);
    // Brand-new clipped ball directly in front of the robot.
    let balls = [Detection {
        score: 0.95,
        bbox: Box2d {
            x: 320.,
            y: 310.,
            w: 180.,
            h: 100.,
        },
        ..Detection::default()
    }];
    let frame = FrameView {
        pixels: &[],
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    let input = Sightings {
        stamp: Stamp {
            requested: at(now, 10),
            delivered: at(now, 60),
            sequence: 1,
        },
        frame,
        balls: Some(&balls),
        buckets: None,
        ball_conf: 0.5,
        carrying: false,
    };
    spatial.observe(input, at(now, 95), &cfg);
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 95), &cfg),
        Guidance::Visual(0)
    );
    // Blocked-clip abort immediately cools down locked ball so planner moves on to ball 2.
    batch(
        &mut spatial.world,
        Kind::Ball,
        &[(260., 0.), (900., 120.)],
        at(now, 120),
        &cfg,
    );
    spatial.plan.locked = Some(2);
    spatial.cooldown_blocked(at(now, 130), &cfg);
    assert_eq!(spatial.world.get(2).unwrap().state, State::Cooldown);
    assert!(spatial.plan.locked.is_none());
}

#[test]
fn arc_approach_uses_clear_path_avoids_obstacles_and_formats_csv_safely() {
    let mut cfg = profile();
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    // Clear distant ball at ~20 deg left, 1100mm away (memorized, not visible this frame).
    batch(&mut spatial.world, Kind::Ball, &[(1040., 380.)], now, &cfg);
    spatial.world.begin_frame(at(now, 60), &cfg);
    let guidance = spatial.decide(Kind::Ball, false, at(now, 60), &cfg);
    assert!(
        matches!(guidance, Guidance::Arc(l, r) if r > l && l >= 24),
        "expected left-curving Arc, got {guidance:?}"
    );
    assert!(!guidance.to_string().contains(','));
    // Place a bucket directly on the line to the ball -> falls back to in-place Rotate.
    batch(
        &mut spatial.world,
        Kind::Bucket,
        &[(520., 190.)],
        at(now, 60),
        &cfg,
    );
    spatial.world.begin_frame(at(now, 120), &cfg);
    let blocked_guidance = spatial.decide(Kind::Ball, false, at(now, 120), &cfg);
    assert!(
        matches!(blocked_guidance, Guidance::Rotate(s) if s <= -24),
        "expected in-place Rotate around obstacle, got {blocked_guidance:?}"
    );
    // Verify 2-step lookahead under EstimatedTime favors bucket near the next ball cluster.
    cfg.planner.ball_strategy = Strategy::EstimatedTime;
    let mut world = WorldMap::default();
    // Ball 1 (+left) -> Bucket 1 (+left) -> Ball 3 right next to Bucket 1;
    // Ball 2 (-right, symmetric distance) -> Bucket 2 (-right) with no nearby follow-up ball.
    batch(
        &mut world,
        Kind::Ball,
        &[(700., 400.), (700., -400.), (1150., 500.)],
        now,
        &cfg,
    );
    batch(
        &mut world,
        Kind::Bucket,
        &[(1100., 450.), (1100., -450.)],
        now,
        &cfg,
    );
    let pick = Planner::default()
        .choose(
            &world,
            Kind::Ball,
            Pose::default(),
            Quality::Good,
            now,
            false,
            &cfg,
        )
        .unwrap();
    assert_eq!(pick.id, 1);
}

#[test]
fn full_scan_preserves_covered_sectors_across_transient_lost_frame_and_rolled_ball_reassociates() {
    let mut cfg = profile();
    cfg.navigation.initial_scan = ScanMode::Full;
    let now = Instant::now();
    let mut spatial = Spatial::default();
    spatial.quality = Quality::Good;
    spatial
        .nav
        .observe(Pose::default(), now, false, false, &cfg);
    let before = spatial.nav.covered;
    assert!(before.count_ones() > 0);
    // Transient Quality::Lost frame must NOT wipe scan sector progress.
    spatial.quality = Quality::Lost;
    assert_eq!(
        spatial.decide(Kind::Ball, false, at(now, 50), &cfg),
        Guidance::Legacy
    );
    assert_eq!(spatial.nav.covered, before);

    // A ball bumped >85mm away from a cooled-down spot forms a fresh selectable track.
    let mut world = WorldMap::default();
    batch(&mut world, Kind::Ball, &[(600., 0.)], now, &cfg);
    world.force_cooldown(1, now, &cfg);
    world.begin_frame(at(now, 100), &cfg);
    batch(&mut world, Kind::Ball, &[(740., 0.)], at(now, 100), &cfg);
    assert_eq!(world.objects().count(), 2);
    assert!(world.get(2).unwrap().eligible(at(now, 100), &cfg));
}
