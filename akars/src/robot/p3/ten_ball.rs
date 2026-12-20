//! P3 closed-loop evidence and ideal-coordinate route checks. No motor I/O.
use super::*;

fn observe_reds(
    s: &mut Spatial,
    m: &mut Mission,
    seq: u64,
    now: Instant,
    boxes: &[BucketResult],
    cfg: &Config,
) {
    s.local.sample((0, 0), now, false, cfg);
    let mut view = sight(seq, now, &[], boxes);
    view.carrying = true;
    s.observe(view, now, cfg);
    m.observe(s, view, &[], now, cfg);
}

#[test]
fn unique_bearing_support_does_not_forge_depth_or_observation_time() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let t = Instant::now();
    prepare(&mut s, t, &cfg);
    // With this calibration a 90px bucket at 1.8m has bottom y=201.
    let measured = BucketResult {
        y: 105,
        cy: 153,
        ..red(329)
    };
    for seq in 1..=5 {
        observe_reds(
            &mut s,
            &mut m,
            seq,
            t + Duration::from_millis(50 * seq),
            &[measured],
            &cfg,
        );
    }
    let r = *m.memory.visible(0).unwrap();
    let first = *r
        .coordinate(&s, t + Duration::from_millis(250), &cfg)
        .unwrap();
    for seq in 6..=21 {
        let now = t + Duration::from_millis(50 * seq);
        observe_reds(&mut s, &mut m, seq, now, &[red(329)], &cfg);
        let support = m.memory.visible(0).unwrap();
        assert_eq!(support.key, r.key);
        let obj = support
            .coordinate(&s, now, &cfg)
            .expect("bearing still present");
        assert_eq!(obj.last_seen, first.last_seen);
        assert_eq!(obj.position, first.position);
        assert!(!obj.visible());
    }
    // Six actual in-view misses must invalidate the coordinate.
    for seq in 22..=28 {
        observe_reds(
            &mut s,
            &mut m,
            seq,
            t + Duration::from_millis(50 * seq),
            &[],
            &cfg,
        );
    }
    assert_eq!(s.world.get(first.id).unwrap().state, State::Lost);
    assert!(m.memory.by_key(r.key).unwrap().confirmed);
}

#[test]
fn drift_saves_only_confirmed_directions_encoder_jump_forgets_them() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let t = Instant::now();
    prepare(&mut s, t, &cfg);
    for seq in 1..=5 {
        observe_reds(
            &mut s,
            &mut m,
            seq,
            t + Duration::from_millis(50 * seq),
            &[red(167), red(489)],
            &cfg,
        );
    }
    let key = m.memory.visible(0).unwrap().key;
    s.local.rebase_drift();
    s.forget();
    let later = t + Duration::from_secs(175);
    prepare(&mut s, later, &cfg);
    observe_reds(&mut s, &mut m, 6, later, &[], &cfg);
    assert_eq!(m.memory.reds().count(), 2);
    assert!(m.memory.reds().all(|r| r.confirmed
        && r.id.is_none()
        && r.source.is_none()
        && r.anchor.is_none()
        && r.streak == 0));
    let pair = plan::Pair {
        key: Some(key),
        ..Default::default()
    };
    let mut search = search::Search::default();
    search.begin(&mut s, &m.memory, Some(pair), later, &cfg);
    assert!(s.plan.locked.is_none());
    assert!(
        matches!(search.command(&mut s,&m,sight(6,later,&[],&[]),None,false,later,&cfg),Ok(Guidance::Rotate(k)) if k<0)
    );
    let mut expired = m;
    expired
        .memory
        .renew(true, t + Duration::from_secs(301), &cfg);
    assert_eq!(expired.memory.reds().count(), 0);
    s.local.resets += 1;
    s.local.last_reset = crate::odometry::ResetCause::EncoderJump;
    observe_reds(
        &mut s,
        &mut m,
        7,
        later + Duration::from_millis(50),
        &[],
        &cfg,
    );
    assert_eq!(m.memory.reds().count(), 0);
}

#[test]
fn bearing_only_switch_is_single_stopped_review_without_blind_drive() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let t = Instant::now();
    prepare(&mut s, t, &cfg);
    for seq in 1..=6 {
        observe_reds(
            &mut s,
            &mut m,
            seq,
            t + Duration::from_millis(seq * 50),
            &[red(153), red(506)],
            &cfg,
        );
    }
    let now = t + Duration::from_millis(300);
    let first = m.memory.visible(0).unwrap();
    let second = m.memory.visible(1).unwrap();
    let mut guard = Guard::default();
    guard.search.tracking = Some(first.key);
    let mut scene = Scene::build(&s, &m.memory, now, 80, &cfg);
    let yaw = first.direction(scene.pose, &s, now, &cfg);
    scene.visual_goal = Some(Point::polar(1800., yaw));
    scene.discs.push(Disc {
        center: Point::polar(860., yaw),
        radius: 280.,
        id: None,
        ball: true,
    });
    let blocked = Action::Hold("p3_bearing_blocked");
    assert_eq!(
        guard.review_alternative(blocked, &scene, &s, &m.memory, now, &cfg),
        blocked
    );
    guard.stopped_since = Some(now - SETTLE);
    assert_eq!(
        guard.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
        blocked
    );
    assert_eq!(
        guard.review_alternative(blocked, &scene, &s, &m.memory, now, &cfg),
        Action::ReviewBearing(second.key)
    );
    assert_eq!(
        guard.review_alternative(blocked, &scene, &s, &m.memory, now, &cfg),
        blocked
    );
    let mut search = search::Search::default();
    search.begin(
        &mut s,
        &m.memory,
        Some(plan::Pair {
            key: Some(second.key),
            ..Default::default()
        }),
        now,
        &cfg,
    );
    let later = now + Duration::from_millis(50);
    observe_reds(&mut s, &mut m, 7, later, &[], &cfg);
    assert!(
        matches!(search.command(&mut s,&m,sight(7,later,&[],&[]),None,false,later,&cfg),Ok(Guidance::Rotate(k)) if k>0)
    );
    assert!(s.plan.locked.is_none() && s.target.is_none());
}

#[test]
fn reprojected_bearing_survives_translation_and_partial_red_does_not_move_the_ray() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let t = Instant::now();
    prepare(&mut s, t, &cfg);
    for seq in 1..=4 {
        observe_reds(
            &mut s,
            &mut m,
            seq,
            t + Duration::from_millis(seq * 50),
            &[red(329)],
            &cfg,
        );
    }
    let r = *m.memory.visible(0).unwrap();
    s.local.odom.y_mm = 430.;
    for seq in 5..=12 {
        let now = t + Duration::from_millis(seq * 50);
        let boxes = [red(446)];
        observe_reds(
            &mut s,
            &mut m,
            seq,
            now,
            if seq < 10 { &[] } else { &boxes },
            &cfg,
        );
    }
    let current = *m.memory.visible(0).unwrap();
    assert_eq!(current.key, r.key);
    assert_eq!(m.memory.reds().count(), 1);
    assert!(current.confirmed && current.yaw < -0.20);
    let edge = BucketResult {
        x: 558,
        w: 82,
        cx: 599,
        ..red(599)
    };
    s.local.odom.theta_rad = 0.26;
    for seq in 13..=16 {
        let boxes = [edge];
        observe_reds(
            &mut s,
            &mut m,
            seq,
            t + Duration::from_millis(seq * 50),
            if seq < 16 { &[] } else { &boxes },
            &cfg,
        );
    }
    let clipped = m.memory.visible(0).unwrap();
    assert_eq!(clipped.key, r.key);
    assert_eq!(clipped.yaw, current.yaw);
    assert_eq!(clipped.width_ratio, current.width_ratio);
}

type Diagram = ([(f32, f32); 10], [(f32, f32); 2]);

fn diagram(field: usize) -> Diagram {
    // Approximate pixels from the two courts in the supplied schematic.
    // Interpolate the two axes separately; use the axle as the origin.
    let (x0, span, x, y, bx, by) = if field == 1 {
        (
            432.,
            716.,
            [252., 612., 252., 432., 612., 185., 309., 432., 555., 679.],
            [313., 313., 455., 457., 457., 602., 602., 602., 602., 602.],
            [121., 749.],
            [207., 207.],
        )
    } else {
        (
            1150.,
            735.,
            [
                981., 1320., 981., 1150., 1320., 904., 1027., 1150., 1274., 1398.,
            ],
            [315., 315., 455., 452., 452., 602., 602., 602., 602., 602.],
            [846., 1468.],
            [208., 202.],
        )
    };
    let point = |x: f32, y: f32| ((y - 165.) * 2400. / 590. - 165., (x - x0) * 2400. / span);
    (
        std::array::from_fn(|i| point(x[i], y[i])),
        std::array::from_fn(|i| point(bx[i], by[i])),
    )
}

fn fixture(field: usize, error: f32, now: Instant) -> (Spatial, Mission) {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    m.configure_court(&cfg, Some(10));
    let (balls, buckets) = diagram(field);
    seed(&mut s, Kind::Ball, &balls, now, &cfg);
    seed(&mut s, Kind::Bucket, &buckets, now, &cfg);
    for id in 1..=12 {
        s.world.change(id).unwrap().error_mm = error;
    }
    (s, m)
}

fn round(field: usize, error: f32, race: bool) -> usize {
    let mut cfg = config();
    cfg.race_recovery = race;
    let now = Instant::now();
    let (mut s, mut m) = fixture(field, error, now);
    let mut group = plan::Group::default();
    let mut path = Vec::new();
    for seq in 1..=10 {
        let scene = Scene::build(&s, &m.memory, now, 80, &cfg);
        assert!(scene.turn_clear(&cfg), "pivot after {path:?}");
        let Some(p) = group.choose(&s, &m.memory, &scene, now, &cfg, seq) else {
            break;
        };
        let target = s.world.get(p.ball).unwrap().position;
        let goal = s.world.get(p.bucket.unwrap()).unwrap();
        let (range, angle) = scene.pose.relative(target);
        let axle = scene.pose.project(Point::polar(
            (range - cfg.camera.forward_mm - 115.).max(0.),
            angle,
        ));
        let mut loaded = scene.clone();
        loaded.discs.retain(|d| d.id != Some(p.ball));
        loaded.pose = Pose {
            position: axle,
            heading: scene.pose.heading + angle,
        };
        assert!(loaded.turn_clear(&cfg));
        assert!(loaded.blocker(scene.pose.position, target, None).is_none());
        assert!(loaded.court.fits(axle, loaded.margin));
        let last = if p.class == 1 {
            let route = loaded.bypass(goal, now, &cfg).unwrap();
            if loaded.delivery_blocker(route.via, goal, &cfg).is_none() {
                route.via
            } else {
                route.second
            }
        } else {
            axle
        };
        assert!(loaded.delivery_blocker(last, goal, &cfg).is_none());
        assert!(loaded.exit_clear(last, goal, &cfg));
        let heading = last.bearing(goal.position);
        let exit = Scene::exit_point(last, goal, &cfg);
        s.local.odom.x_mm = exit.forward;
        s.local.odom.y_mm = exit.left;
        s.local.odom.theta_rad = heading;
        m.memory.contact = Some((goal.id, goal.position, now));
        assert!(!path.iter().any(|&(id, _)| id == p.ball));
        path.push((p.ball, goal.id));
        s.world.change(p.ball).unwrap().state = State::Deposited;
    }
    eprintln!(
        "[p3-diagram] field={field} error={error} picked={} order={path:?}",
        path.len()
    );
    path.len()
}

#[test]
fn both_235_courts_complete_ten_distinct_planned_deliveries() {
    for field in [1, 2] {
        for error in [25., 85.] {
            for race in [false, true] {
                assert_eq!(
                    round(field, error, race),
                    10,
                    "field={field} error={error} race={race}"
                );
            }
        }
    }
}

#[test]
fn adjacent_corner_is_not_a_third_bucket_and_ten_ball_guard_is_scoped() {
    let cfg = config();
    let t = Instant::now();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    s.local.odom.theta_rad = std::f32::consts::FRAC_PI_2;
    prepare(&mut s, t, &cfg);
    s.local.sample((0, 0), t, false, &cfg);
    let stamp = sight(1, t, &[], &[]).stamp;
    let bucket = |w: i32| BucketResult {
        x: 329 - w / 2,
        w,
        y: 60,
        h: 128,
        cx: 329,
        cy: 124,
        area_ratio: 0.083,
    };
    let mut both = vec![bucket(121), bucket(161)];
    m.configure_court(&cfg, Some(3));
    m.screen_reds(&s, stamp, 640, 360, &mut both, &cfg);
    assert_eq!(both.len(), 2);
    m.configure_court(&cfg, Some(10));
    m.screen_reds(&s, stamp, 640, 360, &mut both, &cfg);
    assert_eq!(both.len(), 1);
    assert_eq!(both[0].w, 161);
    let mut outside = vec![bucket(121)];
    m.screen_reds(&s, stamp, 640, 360, &mut outside, &cfg);
    assert!(outside.is_empty());
    assert!(!m.memory.court.fits(
        Point {
            forward: 900.,
            left: 1130.
        },
        cfg.planner.clearance_mm
    ));
    assert!(m.memory.court.fits(
        Point {
            forward: 900.,
            left: 600.
        },
        cfg.planner.clearance_mm
    ));
    m.memory.renew(false, t, &cfg);
    assert_eq!(m.ready(&mut s, true, t, &cfg), Err("p3_court_origin_lost"));
}

#[test]
fn clear_inbound_with_blocked_exit_gets_a_different_approach() {
    let cfg = config();
    let t = Instant::now();
    let mut s = Spatial::default();
    seed(&mut s, Kind::Ball, &[(500., -800.)], t, &cfg);
    seed(&mut s, Kind::Bucket, &[(0., -990.)], t, &cfg);
    s.local.odom.x_mm = 505.;
    s.world.change(1).unwrap().error_mm = 85.;
    let goal = s.world.get(2).unwrap();
    let scene = Scene::build(&s, &Memory::default(), t, 80, &cfg);
    assert!(scene
        .blocker(scene.pose.position, goal.position, Some(2))
        .is_none());
    assert!(!scene.exit_clear(scene.pose.position, goal, &cfg));
    let m = scene.bypass(goal, t, &cfg).unwrap();
    assert!(scene.exit_clear(m.via, goal, &cfg));
    assert!(scene.clear_waypoint(&m, goal, &cfg));
}

// Pinhole boxes and opaque nearer balls; no classifier or actuator model.
fn camera_view(
    pose: Pose,
    balls: &[(f32, f32)],
    buckets: &[(f32, f32)],
    cfg: &Config,
) -> (Vec<Detection>, Vec<BucketResult>) {
    let lens = pose.project(Point {
        forward: cfg.camera.forward_mm,
        left: 0.,
    });
    let project = |(forward, left): (f32, f32), diameter: f32| {
        let point = Point { forward, left };
        let (range, yaw) = Pose {
            position: lens,
            heading: pose.heading,
        }
        .relative(point);
        let z = range * yaw.cos();
        if z < 100. || yaw.abs() > 0.64 {
            return None;
        }
        let x = cfg.camera.cx - cfg.camera.fx * yaw.tan();
        let w = cfg.camera.fx * diameter / (z * yaw.cos());
        if x - w * 0.5 < 2. || x + w * 0.5 > 638. {
            return None;
        }
        Some((x, w, z, range))
    };
    let mut hits = balls
        .iter()
        .filter_map(|&p| project(p, 60.))
        .collect::<Vec<_>>();
    hits.sort_by(|a, b| a.3.total_cmp(&b.3));
    let mut seen = Vec::<Detection>::new();
    for (x, w, z, _) in hits {
        if seen
            .iter()
            .any(|d| (x - d.bbox.x).abs() < (w + d.bbox.w) * 0.43)
        {
            continue;
        }
        seen.push(ball(
            x,
            cfg.camera.cy + 10. * cfg.camera.fy / z,
            w,
            60. * cfg.camera.fy / z,
            0.83,
        ));
    }
    let reds = buckets
        .iter()
        .filter_map(|&p| {
            let (x, w, z, range) = project(p, 330.)?;
            let bottom = (cfg.camera.cy + 40. * cfg.camera.fy / (range - 165.)).round() as i32;
            let h = (340. * cfg.camera.fy / z).round() as i32;
            Some(BucketResult {
                x: (x - w * 0.5).round() as i32,
                y: bottom - h,
                w: w.round() as i32,
                h,
                cx: x.round() as i32,
                cy: bottom - h / 2,
                area_ratio: w * h as f32 / 230400.,
            })
        })
        .collect();
    (seen, reds)
}

#[expect(
    clippy::too_many_arguments,
    reason = "Synthetic camera replay keeps pose, targets, time and config explicit"
)]
fn expose(
    s: &mut Spatial,
    m: &mut Mission,
    seq: &mut u64,
    t: &mut Instant,
    pose: Pose,
    balls: &[(f32, f32)],
    buckets: &[(f32, f32)],
    cfg: &Config,
) {
    s.local.odom.x_mm = pose.position.forward;
    s.local.odom.y_mm = pose.position.left;
    s.local.odom.theta_rad = pose.heading;
    *t += Duration::from_millis(250);
    prepare(s, *t, cfg);
    let (hits, reds) = camera_view(pose, balls, buckets, cfg);
    for _ in 0..8 {
        *seq += 1;
        *t += Duration::from_millis(50);
        s.local.sample((0, 0), *t, false, cfg);
        let mut boxes = reds.clone();
        let stamp = sight(*seq, *t, &[], &[]).stamp;
        m.screen_reds(s, stamp, 640, 360, &mut boxes, cfg);
        let input = sight(*seq, *t, &hits, &boxes);
        s.observe(input, *t, cfg);
        m.observe(s, input, &hits, *t, cfg);
    }
}

#[test]
fn survey_with_collinear_occlusion_rediscovers_back_row_after_viewpoint_change() {
    for field in [1, 2] {
        let cfg = config();
        let (mut s, mut m) = (Spatial::default(), Mission::default());
        m.configure_court(&cfg, Some(10));
        let (balls, buckets) = diagram(field);
        let mut t = Instant::now();
        let mut seq = 0;
        for angle in [0f32, 45., 90., 45., 0., -45., -90.] {
            expose(
                &mut s,
                &mut m,
                &mut seq,
                &mut t,
                Pose {
                    heading: angle.to_radians(),
                    ..Default::default()
                },
                &balls,
                &buckets,
                &cfg,
            );
        }
        let count = |s: &Spatial, kind: Kind, t| {
            s.world
                .objects()
                .filter(|o| o.kind == kind && o.eligible(t, &cfg))
                .count()
        };
        let initial = count(&s, Kind::Ball, t);
        eprintln!(
            "[p3-camera] field={field} opening={initial} buckets={} red_tracks={}",
            count(&s, Kind::Bucket, t),
            m.memory.reds().filter(|r| r.confirmed).count()
        );
        assert_eq!(count(&s, Kind::Bucket, t), 2);
        assert_eq!(m.memory.reds().filter(|r| r.confirmed).count(), 2);
        assert!((6..10).contains(&initial));
        let scene = Scene::build(&s, &m.memory, t, 80, &cfg);
        let first = plan::Group::default()
            .choose(&s, &m.memory, &scene, t, &cfg, seq)
            .expect("safe opening pair");
        let p = s.world.get(first.ball).unwrap().position;
        eprintln!("[p3-camera] field={field} first={p:?}");
        assert!(p.forward < 700. && p.left.abs() > 430.);
        let behind = Point {
            forward: balls[7].0,
            left: balls[7].1,
        };
        let sees_center = |s: &Spatial, t| {
            s.world.objects().any(|o| {
                o.kind == Kind::Ball && o.eligible(t, &cfg) && o.position.distance(behind) < 160.
            })
        };
        assert!(!sees_center(&s, t));
        let position = Point {
            forward: 380.,
            left: -640.,
        };
        let pose = Pose {
            position,
            heading: position.bearing(behind),
        };
        expose(
            &mut s, &mut m, &mut seq, &mut t, pose, &balls, &buckets, &cfg,
        );
        assert!(
            sees_center(&s, t),
            "field={field} hidden center should become visible"
        );
    }
}

#[test]
fn stale_rear_row_is_reobserved_before_unlocking_a_pivot() {
    for field in [1, 2] {
        let cfg = config();
        let mut t = Instant::now();
        let (mut s, mut m) = fixture(field, 135., t);
        let (balls, buckets) = diagram(field);
        for id in 1..=5 {
            s.world.change(id).unwrap().state = State::Deposited;
        }
        let goal = s.world.get(11).unwrap().position;
        let pose = Pose {
            position: Point {
                forward: 390.,
                left: -655.,
            },
            heading: std::f32::consts::FRAC_PI_2,
        };
        s.local.odom.x_mm = pose.position.forward;
        s.local.odom.y_mm = pose.position.left;
        s.local.odom.theta_rad = pose.heading;
        m.memory.contact = Some((11, goal, t));
        let mut group = plan::Group::default();
        let scene = Scene::build(&s, &m.memory, t, 80, &cfg);
        assert!(scene.turn_clear(&cfg));
        if group.choose(&s, &m.memory, &scene, t, &cfg, 0).is_some() {
            panic!("unsafe initial pivot");
        }
        let mut seq = 0;
        let look = Pose {
            heading: pose.position.bearing(s.world.get(7).unwrap().position),
            ..pose
        };
        expose(
            &mut s,
            &mut m,
            &mut seq,
            &mut t,
            look,
            &balls[5..],
            &buckets,
            &cfg,
        );
        let scene = Scene::build(&s, &m.memory, t, 80, &cfg);
        let selected = group
            .choose(&s, &m.memory, &scene, t, &cfg, seq)
            .expect("recent views clear an outer ball");
        assert!([6, 10].contains(&selected.ball));
        assert!(s.world.get(selected.ball).unwrap().uncertainty(t) < 100.);
    }
}

#[test]
fn ten_plans_from_occluded_views_with_elapsed_time() {
    for field in [1, 2] {
        let cfg = config();
        let (mut s, mut m) = (Spatial::default(), Mission::default());
        m.configure_court(&cfg, Some(10));
        let (balls, buckets) = diagram(field);
        let mut ground = balls.to_vec();
        let mut t = Instant::now();
        let mut seq = 0;
        for angle in [0f32, 45., 90., 45., 0., -45., -90.] {
            expose(
                &mut s,
                &mut m,
                &mut seq,
                &mut t,
                Pose {
                    heading: angle.to_radians(),
                    ..Default::default()
                },
                &ground,
                &buckets,
                &cfg,
            );
        }
        let mut order = Vec::new();
        let mut group = plan::Group::default();
        let mut reviews = 0;
        for trip in 1..=10 {
            let pose = s.local.odom.pose();
            let mut pair = None;
            for review in 0..=2 {
                let scene = Scene::build(&s, &m.memory, t, 80, &cfg);
                assert!(
                    scene.turn_clear(&cfg),
                    "field={field} trip={trip} pivot {order:?}"
                );
                pair = group.choose(&s, &m.memory, &scene, t, &cfg, seq);
                if pair.is_some() || review == 2 {
                    break;
                }
                let Some(heading) = m.review_heading(&s, &scene, t, &cfg, false) else {
                    break;
                };
                assert!(m.reserve_review_heading(heading));
                reviews += 1;
                let look = Pose { heading, ..pose };
                expose(
                    &mut s, &mut m, &mut seq, &mut t, look, &ground, &buckets, &cfg,
                );
            }
            let p = pair.unwrap_or_else(|| {
                panic!(
                    "field={field} trip={trip} no pair {order:?}, {} left, objects={:?}",
                    ground.len(),
                    s.world
                        .objects()
                        .map(|o| (o.id, o.state, o.position, o.uncertainty(t)))
                        .collect::<Vec<_>>()
                )
            });
            let target = s.world.get(p.ball).unwrap().position;
            let (index, dist) = ground
                .iter()
                .enumerate()
                .map(|(i, &(forward, left))| (i, target.distance(Point { forward, left })))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap();
            assert!(dist < 140., "phantom at {target:?}");
            let actual = ground.remove(index);
            let ball = balls.iter().position(|b| *b == actual).unwrap() + 1;
            let target = Point {
                forward: actual.0,
                left: actual.1,
            };
            let heading = pose.position.bearing(target);
            let axle = Pose {
                position: target,
                heading,
            }
            .project(Point::polar(-145., 0.));
            let preferred = p.bucket.unwrap();
            let goal = s.world.get(preferred).unwrap().position;
            let scene = Scene::build(&s, &m.memory, t, 80, &cfg);
            let mut loaded = scene.clone();
            loaded.discs.retain(|d| d.id != Some(p.ball));
            loaded.pose = Pose {
                position: axle,
                heading,
            };
            assert!(loaded.turn_clear(&cfg));
            let last = if p.class == 1 {
                let obj = s.world.get(preferred).unwrap();
                let route = loaded.bypass(obj, t, &cfg).unwrap();
                if loaded.delivery_blocker(route.via, obj, &cfg).is_none() {
                    route.via
                } else {
                    route.second
                }
            } else {
                axle
            };
            let heading = last.bearing(goal);
            let exit = Scene::exit_point(last, s.world.get(preferred).unwrap(), &cfg);
            s.world.change(p.ball).unwrap().state = State::Deposited;
            m.memory.hints.iter_mut().for_each(|h| {
                if h.is_some_and(|v| v.mapped == Some(p.ball)) {
                    *h = None
                }
            });
            t += Duration::from_secs(14);
            s.world.begin_frame(t, &cfg);
            m.memory.contact = Some((preferred, goal, t));
            s.local.odom.x_mm = exit.forward;
            s.local.odom.y_mm = exit.left;
            s.local.odom.theta_rad = heading;
            order.push((ball, preferred));
            m.next_trip();
            // Turn from the bucket to the remembered direction, observe the
            // changed silhouette after pickup. Perfect encoder feedback here.
            if !ground.is_empty() {
                let lookup = s
                    .world
                    .objects()
                    .filter(|o| o.kind == Kind::Ball && o.eligible(t, &cfg))
                    .min_by(|a, b| {
                        exit.distance(a.position)
                            .total_cmp(&exit.distance(b.position))
                    })
                    .map(|o| o.position)
                    .unwrap_or(Point {
                        forward: 1250.,
                        left: 0.,
                    });
                let view = Pose {
                    position: exit,
                    heading: exit.bearing(lookup),
                };
                expose(
                    &mut s, &mut m, &mut seq, &mut t, view, &ground, &buckets, &cfg,
                );
            }
        }
        eprintln!(
            "[p3-occlusion] field={field} count={} reviews={reviews} order={order:?}",
            order.len()
        );
        assert!(ground.is_empty());
    }
}
