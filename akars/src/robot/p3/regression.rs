use super::*;
#[path = "ten_ball.rs"]
mod ten_ball;
use crate::{
    bucket::{BucketResult, FrameView},
    camera::PlanarFormat,
    detector::{Box2d, Detection},
    frame_feed::Stamp,
    geometry::Measurement,
    world_map::Observation,
};

fn config() -> Config {
    toml::from_str(include_str!("../../../profiles/09-p3.toml")).unwrap()
}
fn ball(x: f32, y: f32, w: f32, h: f32, score: f32) -> Detection {
    Detection {
        bbox: Box2d { x, y, w, h },
        score,
        ..Default::default()
    }
}
fn red(x: i32) -> BucketResult {
    BucketResult {
        x: x - 45,
        y: 90,
        w: 90,
        h: 96,
        cx: x,
        cy: 138,
        area_ratio: 0.034,
    }
}
fn sight<'a>(
    seq: u64,
    now: Instant,
    balls: &'a [Detection],
    buckets: &'a [BucketResult],
) -> Sightings<'a> {
    Sightings {
        stamp: Stamp {
            sequence: seq,
            requested: now,
            delivered: now,
        },
        frame: FrameView {
            pixels: &[],
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        },
        balls: Some(balls),
        buckets: Some(buckets),
        ball_conf: 0.5,
        carrying: false,
    }
}
fn prepare(s: &mut Spatial, now: Instant, cfg: &Config) {
    for i in (1..=4).rev() {
        s.local
            .sample((0, 0), now - Duration::from_millis(i * 50), false, cfg);
    }
}
fn seed(s: &mut Spatial, kind: Kind, points: &[(f32, f32)], now: Instant, cfg: &Config) {
    let items = points
        .iter()
        .enumerate()
        .map(|(source, &(forward, left))| Observation {
            measurement: Measurement {
                local: Point { forward, left },
                confidence: 0.92,
                error_mm: 35.,
            },
            width: 40.,
            source,
        })
        .collect::<Vec<_>>();
    for i in (0..3).rev() {
        let t = now - Duration::from_millis(i * 50);
        s.world.begin_frame(t, cfg);
        s.world.observe(kind, &items, Pose::default(), t, cfg);
    }
}

#[test]
fn stopped_bearing_only_red_reaches_visual_without_a_map_coordinate() {
    let cfg = config();
    let (mut s, mut m, mut search) = (
        Spatial::default(),
        Mission::default(),
        search::Search::default(),
    );
    let start = Instant::now();
    prepare(&mut s, start, &cfg);
    let buckets = [red(339)];
    let mut visual = false;
    let mut review = false;
    for seq in 1..=10 {
        let now = start + Duration::from_millis(seq * 50);
        s.local.sample((0, 0), now, false, &cfg);
        let mut input = sight(seq, now, &[], &buckets);
        input.carrying = true;
        s.observe(input, now, &cfg);
        m.observe(&mut s, input, &[], now, &cfg);
        let cmd = search
            .command(&mut s, &m, input, None, false, now, &cfg)
            .unwrap();
        assert!(s.plan.locked.is_none() && s.world.objects().next().is_none());
        if cmd == Guidance::Hold {
            review = true;
        }
        if cmd == Guidance::Visual(0) {
            assert!(review && seq >= 5);
            visual = true;
        }
        if seq >= 2 {
            assert!(!matches!(cmd, Guidance::Rotate(_)));
        }
    }
    assert!(visual);
    let mut scene = Scene::build(&s, &m.memory, start + Duration::from_millis(500), 60, &cfg);
    scene.visual_goal = Some(Point::polar(1700., 0.));
    let mut g = Guard::default();
    assert_eq!(
        g.decide(&scene, &s, false, Guidance::Visual(0), start, &cfg),
        Action::Follow
    );
    scene.discs.push(Disc {
        id: None,
        ball: true,
        center: Point::polar(820., 0.),
        radius: 250.,
    });
    assert_ne!(
        g.decide(&scene, &s, false, Guidance::Visual(0), start, &cfg),
        Action::Follow
    );
}

#[test]
fn two_bearings_stay_distinct_and_repeat_views_merge() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let start = Instant::now();
    prepare(&mut s, start, &cfg);
    for seq in 1..=10 {
        let now = start + Duration::from_millis(seq * 50);
        s.local.sample((0, 0), now, false, &cfg);
        let boxes = if seq % 2 == 0 {
            [red(167), red(489)]
        } else {
            [red(489), red(167)]
        };
        let input = sight(seq, now, &[], &boxes);
        s.observe(input, now, &cfg);
        m.observe(&mut s, input, &[], now, &cfg);
    }
    assert_eq!(m.memory.reds().filter(|r| r.confirmed).count(), 2);
    assert!(m.memory.reds().all(|r| r.streak == 10));
}

#[test]
fn replay_gkgenb_sequence_53_preserves_three_neighbours_and_weak_obstacle() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let start = Instant::now();
    prepare(&mut s, start, &cfg);
    // Hold the actual three detections still to test confirmation, not motion.
    let raw = [
        ball(115.1, 186.7, 24.6, 26.7, 0.739),
        ball(319.4, 189.5, 22.7, 23.8, 0.739),
        ball(508.3, 191.5, 21.9, 25.8, 0.739),
        ball(380., 189., 22.7, 24., 0.32),
    ];
    for seq in 1..=5 {
        let now = start + Duration::from_millis(seq * 50);
        s.local.sample((0, 0), now, false, &cfg);
        let input = sight(seq, now, &raw[..3], &[]);
        s.observe(input, now, &cfg);
        m.observe(&mut s, input, &raw, now, &cfg);
    }
    let now = start + Duration::from_millis(250);
    assert_eq!(
        s.world.objects().filter(|o| o.eligible(now, &cfg)).count(),
        3
    );
    assert_eq!(m.memory.hints.iter().flatten().count(), 4);
    let scene = Scene::build(&s, &m.memory, now, 80, &cfg);
    assert_eq!(scene.discs.iter().filter(|d| d.id.is_none()).count(), 1);
    let middle = s.world.objects().find(|o| o.source == Some(1)).unwrap();
    assert!(scene
        .blocker(scene.pose.position, middle.position, Some(middle.id))
        .is_some());
    let available = plan::Group::default().choose(&s, &m.memory, &scene, now, &cfg, 53);
    assert_ne!(available.unwrap().ball, middle.id);
}

#[test]
fn ten_ball_two_row_layout_selects_a_reachable_edge_for_direct_deposit() {
    let cfg = config();
    let now = Instant::now();
    let mut s = Spatial::default();
    let balls = [-900., -450., 0., 450., 900.]
        .into_iter()
        .flat_map(|left| [(1200., left), (1600., left)])
        .collect::<Vec<_>>();
    seed(&mut s, Kind::Ball, &balls, now, &cfg);
    seed(&mut s, Kind::Bucket, &[(0., -2100.)], now, &cfg);
    assert_eq!(
        s.world
            .objects()
            .filter(|o| o.kind == Kind::Ball && o.eligible(now, &cfg))
            .count(),
        10
    );

    let mem = Memory::default();
    let scene = Scene::build(&s, &mem, now, 80, &cfg);
    assert!(!scene.unknown);
    assert_eq!(scene.discs.iter().filter(|d| d.ball).count(), 10);
    let visible = s
        .world
        .objects()
        .filter(|o| o.kind == Kind::Ball && o.eligible(now, &cfg))
        .collect::<Vec<_>>();
    let mut group = plan::Group::default();
    assert_eq!(
        group.classify(&visible).len(),
        6,
        "three interior balls in each row"
    );
    let pair = group
        .choose(&s, &mem, &scene, now, &cfg, 10)
        .expect("at least one edge ball has a clear pickup and direct deposit route");
    let target = s.world.get(pair.ball).unwrap();
    assert_eq!(pair.class, 0);
    assert!(!pair.inner);
    assert!(target.position.forward == 1200.);
    assert!(target.position.left.abs() >= 450.);
    assert!(scene
        .blocker(scene.pose.position, target.position, Some(target.id))
        .is_none());

    let bucket = s.world.get(pair.bucket.unwrap()).unwrap();
    let (range, bearing) = scene.pose.relative(target.position);
    let axle = scene.pose.project(Point::polar(
        (range - cfg.camera.forward_mm - 115.).max(0.),
        bearing,
    ));
    let loaded = Scene {
        pose: Pose {
            position: axle,
            heading: scene.pose.heading + bearing,
        },
        discs: scene
            .discs
            .iter()
            .copied()
            .filter(|d| d.id != Some(target.id))
            .collect(),
        ..scene
    };
    assert!(loaded.turn_clear(&cfg));
    assert!(loaded
        .blocker(axle, bucket.position, Some(bucket.id))
        .is_none());
}

#[test]
fn pickup_blocker_does_not_extend_past_the_target() {
    let cfg = config();
    let s = Spatial::default();
    let mut scene = Scene::build(&s, &Memory::default(), Instant::now(), 80, &cfg);
    let target = Point::polar(1000., 0.);
    scene.discs = vec![Disc {
        id: None,
        center: Point::polar(1250., 0.),
        radius: 180.,
        ball: true,
    }];
    assert!(scene.blocker(Point::default(), target, None).is_none());
    scene.discs[0].center = Point::polar(900., 0.);
    assert!(scene.blocker(Point::default(), target, None).is_some());
}

#[test]
fn diagonal_row_prefers_the_two_ends_and_switches_to_free_bucket() {
    let cfg = config();
    let mut s = Spatial::default();
    let now = Instant::now();
    seed(
        &mut s,
        Kind::Ball,
        &[(850., -650.), (1300., 0.), (1750., 650.)],
        now,
        &cfg,
    );
    seed(
        &mut s,
        Kind::Bucket,
        &[(1000., -2150.), (1900., 2200.)],
        now,
        &cfg,
    );
    let mut group = plan::Group::default();
    let mem = Memory::default();
    let scene = Scene::build(&s, &mem, now, 80, &cfg);
    let selected = group.choose(&s, &mem, &scene, now, &cfg, 0).unwrap();
    assert!(selected.class == 0 && !selected.inner && selected.ball != 2);
    assert_eq!(
        selected.bucket,
        Some(if selected.ball == 1 { 4 } else { 5 })
    );
    s.world.change(selected.ball).unwrap().state = State::Deposited;
    let next = group
        .choose(
            &s,
            &mem,
            &Scene::build(&s, &mem, now, 80, &cfg),
            now,
            &cfg,
            1,
        )
        .unwrap();
    assert_eq!(next.ball, if selected.ball == 1 { 3 } else { 1 });
}

#[test]
fn failed_encoder_and_drift_have_separate_bounded_recovery() {
    let cfg = config();
    let mut s = Spatial::default();
    let mut m = Mission::default();
    let start = Instant::now();
    prepare(&mut s, start, &cfg);
    s.local.error_deg = 10.8;
    for seq in 0..=15 {
        let now = start + Duration::from_millis(seq * 50);
        s.local.sample((0, 0), now, false, &cfg);
        let input = sight(seq, now, &[], &[]);
        s.observe(input, now, &cfg);
        m.observe(&mut s, input, &[], now, &cfg);
        let ok = m.ready(&mut s, true, now, &cfg).unwrap();
        if seq < 9 {
            assert!(!ok);
        }
        if seq > 13 {
            assert!(ok);
        }
    }
    assert_eq!(s.local.resets, 1);
    let later = start + Duration::from_secs(1);
    assert_eq!(m.ready(&mut s, false, later, &cfg), Ok(false));
    assert_eq!(
        m.ready(&mut s, false, later + Duration::from_secs(4), &cfg),
        Err("p3_encoder_link")
    );
}

const RUN: &str = include_str!("../../../tests/data/p3-omjonG.csv");

#[test]
fn replay_omjong_turn_is_capped_even_across_yaw_wrap() {
    let cfg = config();
    let mut s = Spatial::default();
    let m = Mission::default();
    let mut search = search::Search::default();
    let start = Instant::now();
    let mut stopped = false;
    // Original log only recorded red counts, not boxes. Worst case here:
    // no usable red proposal along the recorded encoder trajectory.
    for line in RUN.lines().skip(113) {
        let f: Vec<_> = line.split(',').collect();
        let now = start + Duration::from_micros(f[1].parse().unwrap());
        s.local.sample(
            (f[5].parse().unwrap(), f[6].parse().unwrap()),
            now,
            true,
            &cfg,
        );
        let input = sight(f[0].parse().unwrap(), now, &[], &[]);
        match search.command(&mut s, &m, input, None, false, now, &cfg) {
            Ok(Guidance::Hold) => {
                assert!(search.degrees() < 366.);
                stopped = true;
                break;
            }
            Ok(Guidance::Rotate(_)) => {}
            cmd => panic!("{cmd:?}"),
        }
    }
    assert!(stopped);
    let now = start + Duration::from_secs(14);
    assert_eq!(
        search.command(
            &mut s,
            &m,
            sight(400, now, &[], &[]),
            None,
            false,
            now,
            &cfg
        ),
        Err("p3_bucket_not_confirmed")
    );
}

#[test]
fn replay_omjong_pickup_does_not_block_its_own_ball() {
    let cfg = config();
    let mut s = Spatial::default();
    let mut m = Mission::default();
    let start = Instant::now();
    let mut locked = None;
    let mut failures = Vec::new();
    for line in RUN.lines().skip(1).take(112) {
        let f: Vec<_> = line.split(',').collect();
        let value = |i: usize| f[i].parse::<u64>().unwrap();
        let px = |i: usize| f[i].parse::<f32>().unwrap();
        let seq = value(0);
        let now = start + Duration::from_micros(value(1));
        let at = |i: usize| now - Duration::from_micros(value(i));
        s.local.sample_wheels(
            (f[5].parse().unwrap(), f[6].parse().unwrap()),
            at(4),
            [f[12] != "0", f[13] != "0"],
            &cfg,
        );
        let det = [ball(px(8), px(9), px(10), px(11), px(7))];
        let mut input = sight(seq, now, &det, &[]);
        input.stamp.delivered = at(3);
        input.stamp.requested = at(3) - Duration::from_micros(value(2));
        s.observe(input, now, &cfg);
        if det[0].bbox.w > 64. && locked.is_some() {
            s.guidance = Guidance::Visual(0);
            s.near_match(Kind::Ball, Some(0), now);
        }
        m.observe(&mut s, input, &det, now, &cfg);
        if locked.is_none() {
            locked = s
                .world
                .objects()
                .find(|o| o.eligible(now, &cfg))
                .map(|o| o.id);
            if let Some(id) = locked {
                s.plan.force_target(id);
                s.world.change(id).unwrap().state = State::Selected;
            }
        }
        if let Some(id) = locked {
            let target = s.world.get(id).unwrap();
            let scene = Scene::build(&s, &m.memory, now, 100, &cfg);
            if !target.visible()
                || scene
                    .blocker(scene.pose.position, target.position, Some(id))
                    .is_some()
            {
                failures.push(seq);
                if failures.len() <= 2 {
                    eprintln!("seq={seq} target={target:?} scene={:?}", scene.discs);
                }
            }
        }
    }
    assert!(
        locked.is_some() && failures.is_empty(),
        "self-obstruction at {failures:?}"
    );
}

#[test]
fn blocked_real_exit_requires_translation_to_b_and_new_epoch_cancels_it() {
    let cfg = config();
    let mut s = Spatial::default();
    let now = Instant::now();
    prepare(&mut s, now, &cfg);
    s.local.sample((0, 0), now, false, &cfg);
    s.local.resets = 2;
    seed(&mut s, Kind::Bucket, &[(1800., 0.)], now, &cfg);
    s.plan.force_target(1);
    let mut g = Guard {
        epoch: Some(2),
        stopped_since: Some(now - SETTLE),
        ..Default::default()
    };
    let mut scene = Scene::build(&s, &Memory::default(), now, 80, &cfg);
    let obstacle = Disc {
        id: None,
        ball: true,
        center: Point::polar(1020., 0.),
        radius: 420.,
    };
    scene.discs.push(obstacle);
    assert_eq!(
        g.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
        Action::Detour
    );
    let m = g.maneuver.unwrap();
    scene.pose.position = m.via;
    scene.pose.heading = m.via.bearing(m.second);
    assert_eq!(m.goal, s.world.get(1).unwrap().position);
    assert!(scene.blocker(m.via, m.goal, Some(1)).is_some());
    assert!(scene.blocker(m.second, m.goal, Some(1)).is_none());
    assert!(matches!(
        g.decide(&scene, &s, false, Guidance::Hold, now, &cfg),
        Action::Pulse(Guidance::Shift(_))
    ));
    let next = g.maneuver.unwrap();
    assert!(next.second_leg && !next.returning && next.via == m.second);
    s.local.resets += 1;
    assert_eq!(
        g.decide(&scene, &s, false, Guidance::Hold, now, &cfg),
        Action::Abort("p3_interrupted")
    );
}

#[test]
fn prefer_the_other_bucket_even_out_of_frame_before_detouring() {
    let cfg = config();
    let mut s = Spatial::default();
    let now = Instant::now();
    prepare(&mut s, now, &cfg);
    s.local.sample((0, 0), now, false, &cfg);
    seed(&mut s, Kind::Bucket, &[(2350., 0.), (0., 2000.)], now, &cfg);
    s.plan.force_target(1);
    s.world.change(2).unwrap().source = None;
    let mut g = Guard {
        epoch: Some(0),
        stopped_since: Some(now - SETTLE),
        ..Default::default()
    };
    let mut scene = Scene::build(&s, &Memory::default(), now, 80, &cfg);
    scene.discs.push(Disc {
        id: None,
        ball: true,
        center: Point::polar(1030., 0.),
        radius: 310.,
    });
    assert_eq!(
        g.decide(&scene, &s, false, Guidance::Visual(0), now, &cfg),
        Action::Switch(2)
    );
    let mut search = search::Search::default();
    s.local.odom.x_mm = 640.;
    search.begin(
        &mut s,
        &Memory::default(),
        Some(plan::Pair {
            bucket: Some(2),
            ..Default::default()
        }),
        now,
        &cfg,
    );
    let cmd = search
        .command(
            &mut s,
            &Mission::default(),
            sight(1, now, &[], &[]),
            None,
            false,
            now,
            &cfg,
        )
        .unwrap();
    assert_eq!(cmd, Guidance::Rotate(-42));
    assert!(s.target.unwrap().bearing_rad > std::f32::consts::FRAC_PI_2);
}

#[test]
fn contact_uses_local_clearance_only_for_the_confirmed_rim() {
    let cfg = config();
    let mut s = Spatial::default();
    let now = Instant::now();
    seed(&mut s, Kind::Bucket, &[(250., 0.)], now, &cfg);
    s.local.error_mm = 110.;
    s.world.change(1).unwrap().error_mm = 90.;
    let mut m = Mission::default();
    prepare(&mut s, now, &cfg);
    let red_rim = [BucketResult {
        x: 20,
        y: 0,
        w: 600,
        h: 360,
        cx: 320,
        cy: 180,
        area_ratio: 0.93,
    }];
    let mut t = now;
    for seq in 1..=4 {
        t = now + Duration::from_millis(seq * 50);
        s.local.sample((0, 0), t, false, &cfg);
        let input = sight(seq, t, &[], &red_rim);
        s.observe(input, t, &cfg);
        s.plan.force_target(1);
        s.guidance = Guidance::Visual(0);
        s.near_match(Kind::Bucket, Some(0), t);
        m.observe(&mut s, input, &[], t, &cfg);
    }
    m.release(&s, false, t, &cfg);
    assert!(m.memory.contact.is_none());
    m.release(&s, true, t, &cfg);
    assert!(m.memory.contact.is_some());
    assert!(!Scene::build(&s, &m.memory, t, 80, &cfg).turn_clear(&cfg));
    s.local.odom.x_mm = -220.;
    assert!(Scene::build(&s, &m.memory, t, 80, &cfg).turn_clear(&cfg));
    seed(&mut s, Kind::Ball, &[(-450., 0.)], t, &cfg);
    assert!(!Scene::build(&s, &m.memory, t, 80, &cfg).turn_clear(&cfg));
    assert!(!m.retreat_clear(&s, 100., t, &cfg));
}

#[test]
fn retreat_requires_a_fresh_pose_and_a_clear_reverse_corridor() {
    let cfg = config();
    let mut s = Spatial::default();
    let now = Instant::now();
    prepare(&mut s, now, &cfg);
    s.local.sample((0, 0), now, false, &cfg);
    let input = sight(1, now, &[], &[]);
    s.observe(input, now, &cfg);
    let mut mission = Mission::default();
    mission.observe(&mut s, input, &[], now, &cfg);

    assert_eq!(s.alignment, Alignment::Ok);
    assert_eq!(s.quality, Quality::Good);
    assert!(mission.retreat_clear(&s, 0., now, &cfg));
    assert!(!mission.retreat_clear(&s, 0., now + Duration::from_millis(121), &cfg));

    let obstacle = Observation {
        measurement: Measurement {
            local: Point::polar(150., std::f32::consts::PI),
            confidence: 0.92,
            error_mm: 25.,
        },
        width: 40.,
        source: 0,
    };
    for offset in [100, 50, 0] {
        let at = now + Duration::from_millis(offset);
        s.world.begin_frame(at, &cfg);
        s.world
            .observe(Kind::Ball, &[obstacle], Pose::default(), at, &cfg);
    }
    assert!(!mission.retreat_clear(&s, 0., now, &cfg));
}

#[test]
fn consecutive_frames_and_current_identity_required_after_a_gap() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let start = Instant::now();
    prepare(&mut s, start, &cfg);
    let boxes = [red(320)];
    for seq in 1..=5 {
        let now = start + Duration::from_millis(seq * 45);
        s.local.sample((0, 0), now, false, &cfg);
        let input = sight(seq, now, &[], if seq == 3 { &[] } else { &boxes });
        s.observe(input, now, &cfg);
        m.observe(&mut s, input, &[], now, &cfg);
    }
    let r = m.memory.visible(0).unwrap();
    assert!(!r.confirmed && r.streak == 2);
}

#[test]
fn tentative_obstacle_survives_loss_of_view_but_never_authorizes_a_pick() {
    let cfg = config();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let start = Instant::now();
    prepare(&mut s, start, &cfg);
    let balls = [ball(315., 190., 32., 31., 0.83)];
    for seq in 1..=2 {
        let now = start + Duration::from_millis(seq * 45);
        s.local.sample((0, 0), now, false, &cfg);
        let input = sight(seq, now, if seq == 1 { &balls } else { &[] }, &[]);
        s.observe(input, now, &cfg);
        m.observe(&mut s, input, input.balls.unwrap(), now, &cfg);
    }
    let now = start + Duration::from_millis(100);
    let scene = Scene::build(&s, &m.memory, now, 80, &cfg);
    assert!(s
        .world
        .objects()
        .any(|o| !o.visible() && o.state == State::Tentative));
    assert!(scene
        .blocker(Point::default(), Point::polar(1800., 0.), None)
        .is_some());
    assert!(plan::Group::default()
        .choose(&s, &m.memory, &scene, now, &cfg, 2)
        .is_none());
}

#[test]
fn race_escape_uses_live_scene_and_keeps_the_other_bucket_after_retry() {
    let mut cfg = config();
    cfg.race_recovery = true;
    let t = Instant::now();
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    m.configure_court(&cfg, Some(10));
    prepare(&mut s, t, &cfg);
    s.local.sample((0, 0), t, false, &cfg);
    let input = sight(1, t, &[], &[]);
    s.observe(input, t, &cfg);
    m.observe(&mut s, input, &[], t, &cfg);
    assert!(m.race_clear(&s, 125., t, &cfg));
    assert!(!m.race_clear(&s, -110., t, &cfg)); // behind the start rail
    assert!(!m.race_clear(&s, 125., t + Duration::from_millis(121), &cfg));
    seed(&mut s, Kind::Bucket, &[(0., 1035.), (0., -1035.)], t, &cfg);
    seed(&mut s, Kind::Ball, &[(195., 5.)], t, &cfg);
    assert!(!m.race_clear(&s, 125., t, &cfg));
    assert!(!m.race_clear(&s, 0., t, &cfg));
    s.plan.force_target(1);
    m.race_retry(&s, true, "p3_bucket_no_progress", t, &cfg);
    assert_eq!(m.pair.unwrap().bucket, Some(2));
    assert!(!m.race_clear(&s, 0., t, &cfg));
    assert_eq!(s.world.objects().count(), 3);
}

#[test]
fn race_exit_needs_a_fresh_clear_pivot_even_at_the_full_or_short_distance() {
    use super::super::{race::Race, BucketPhase};

    let mut cfg = config();
    cfg.race_recovery = true;
    let t = Instant::now();
    let mut robot = RobotState::default();
    robot.mission.configure_court(&cfg, Some(10));
    robot.spatial.local.odom.x_mm = 500.;
    prepare(&mut robot.spatial, t, &cfg);
    robot.spatial.local.sample((0, 0), t, false, &cfg);
    let frame = sight(1, t, &[], &[]);
    robot.spatial.observe(frame, t, &cfg);
    robot
        .mission
        .observe(&mut robot.spatial, frame, &[], t, &cfg);
    robot.bucket.force_phase(BucketPhase::Backoff {
        until: t + Duration::from_secs(1),
    });
    let mut race = Race::default();
    assert_eq!(
        race.guarded_exit(
            &mut robot,
            cfg.bucket.deposit_backoff_dist_mm,
            Duration::from_millis(450),
            t,
            &cfg,
        ),
        crate::navigation::ExitCommand::Straight
    );

    race.force_retreat_tries(2);
    assert_eq!(
        race.guarded_exit(
            &mut robot,
            cfg.planner.exit_straight_mm,
            Duration::from_millis(450),
            t,
            &cfg,
        ),
        crate::navigation::ExitCommand::Straight
    );
    assert_eq!(robot.bucket.phase(), BucketPhase::Backoff { until: t });

    seed(&mut robot.spatial, Kind::Ball, &[(500., 0.)], t, &cfg);
    assert_eq!(
        race.guarded_exit(
            &mut robot,
            cfg.bucket.deposit_backoff_dist_mm,
            Duration::from_millis(450),
            t,
            &cfg,
        ),
        crate::navigation::ExitCommand::Blocked
    );
    assert_eq!(
        race.guarded_exit(
            &mut robot,
            cfg.bucket.deposit_backoff_dist_mm,
            Duration::from_millis(450),
            t + Duration::from_millis(161),
            &cfg,
        ),
        crate::navigation::ExitCommand::FeedbackLost
    );
}

#[test]
fn race_discards_broken_court_frame_and_demands_fresh_observations() {
    let mut cfg = config();
    cfg.race_recovery = true;
    let (mut s, mut m) = (Spatial::default(), Mission::default());
    let t = Instant::now();
    m.configure_court(&cfg, Some(10));
    prepare(&mut s, t, &cfg);
    s.local.sample((0, 0), t, false, &cfg);
    let input = sight(1, t, &[], &[]);
    s.observe(input, t, &cfg);
    m.observe(&mut s, input, &[], t, &cfg);
    assert!(m.scanning());
    s.local.invalidate();
    s.forget();
    let at = t + Duration::from_secs(1);
    prepare(&mut s, at, &cfg);
    s.local.sample((0, 0), at, false, &cfg);
    let input = sight(2, at, &[], &[]);
    s.observe(input, at, &cfg);
    m.observe(&mut s, input, &[], at, &cfg);
    assert_eq!(m.memory.court, Court::Lost);
    assert!(!m.court_active());
    assert_eq!(m.ready(&mut s, true, at, &cfg), Err("p3_court_origin_lost"));
    assert!(!m.scanning() && !m.race_clear(&s, 0., at, &cfg));
    assert!(!m.race_clear(&s, 125., at, &cfg));
    assert!(!m.race_survey_clear(&s, at));
    m.memory.unknown = true;
    assert!(!m.race_survey_clear(&s, at) && !m.race_clear(&s, 0., at, &cfg));
}

#[test]
fn race_finishes_only_after_ten_deposits_and_a_clean_encoder_sweep() {
    use super::super::{race::Race, DepositCount};
    let mut cfg = config();
    cfg.race_recovery = true;
    for count in [9, 10] {
        let mut race = Race::default();
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut deposits = DepositCount::default();
        robot.mission.configure_court(&cfg, Some(10));
        robot.mission.race_retry(
            &robot.spatial,
            false,
            "p3_opening_timeout",
            Instant::now(),
            &cfg,
        );
        for _ in 0..count {
            race.after_deposit(deposits.finished(false, Some(10), Duration::ZERO), 0);
        }
        let start = Instant::now();
        prepare(&mut robot.spatial, start, &cfg);
        let mut ticks = 0;
        let mut turning = false;
        let mut finished = false;
        for seq in 0..=cfg.navigation.max_scan_ms / 50 {
            let now = start + Duration::from_millis(seq * 50);
            robot.spatial.encoder((ticks, ticks), now, turning, &cfg);
            let frame = sight(seq, now, &[], &[]);
            robot.spatial.observe(frame, now, &cfg);
            robot
                .mission
                .observe(&mut robot.spatial, frame, &[], now, &cfg);
            assert_eq!(
                ball_command(&mut robot, &mut motor, &[], false, now, &cfg),
                Guidance::Search
            );
            super::super::field::search(&mut robot, &mut motor, 640, now, &cfg);
            if robot.field_abort.is_some() {
                assert!(robot.scan.full_sweep());
                assert_eq!(race.complete(&robot, &motor, now, &cfg), count == 10);
                if count == 10 {
                    seed(&mut robot.spatial, Kind::Ball, &[(1000., 0.)], now, &cfg);
                    assert!(!race.complete(&robot, &motor, now, &cfg));
                    robot.spatial.world.change(1).unwrap().state = State::Deposited;
                    assert!(race.complete(&robot, &motor, now, &cfg));
                    robot.transport.guard = Guard::default();
                    race.vision_error(&mut robot);
                    assert!(!race.complete(&robot, &motor, now, &cfg));
                    robot.mission.memory.court = Court::Lost;
                    assert!(!race.complete(&robot, &motor, now, &cfg));
                }
                finished = true;
                break;
            }
            assert!(!race.complete(&robot, &motor, now, &cfg));
            let speed = motor.last_sent_pwm().unwrap_or_default().0;
            if turning && speed != 0 {
                ticks += if speed > 0 { -128 } else { 96 };
            }
            turning = speed != 0;
        }
        assert!(finished);
    }
}
