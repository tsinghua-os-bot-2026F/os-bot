// Appended only to a disposable copy of src/robot.rs by the diagnostic run.
#[cfg(test)]
mod exposure_geometry_diagnostic {
    use super::*;
    use crate::bucket::FrameView;
    use crate::camera::PlanarFormat;
    use crate::detector::Box2d;
    use crate::frame_feed::Stamp;

    #[test]
    fn replay_screenshot_and_vehicle_boxes() {
        for (profile, text) in [
            ("P0", include_str!("../profiles/06-p0.toml")),
            ("P1", include_str!("../profiles/07-p1.toml")),
            ("P2", include_str!("../profiles/08-p2.toml")),
        ] {
            let cfg: config::Config = toml::from_str(text).unwrap();
            config::with_test_config(cfg, || {
                for (name, x, y, w, h, score) in [
                    ("d180", 314., 181., 20., 20., 0.715),
                    ("d240", 308., 181., 14., 14., 0.715),
                    ("S1_162", 576.3, 195.3, 22.5, 21.5, 0.260747),
                    ("S1_196", 226.1, 192.6, 21.2, 20.3, 0.260747),
                    ("S1_234", 533.6, 196.6, 20.6, 21.7, 0.260747),
                    ("S3_1", 343.6, 192.8, 23.5, 21.6, 0.627392),
                    ("S3_2", 342.6, 193., 21.4, 19.9, 0.627392),
                    (
                        "ideal240",
                        329.,
                        189. + 488. * 10. / 2400.,
                        488. * 60. / 2400.,
                        488. * 60. / 2400.,
                        0.715,
                    ),
                    (
                        "ideal280",
                        329.,
                        189. + 488. * 10. / 2800.,
                        488. * 60. / 2800.,
                        488. * 60. / 2800.,
                        0.715,
                    ),
                ] {
                    let bbox = Box2d { x, y, w, h };
                    let input = vec![Detection {
                        bbox,
                        score,
                        ..Default::default()
                    }];
                    let proj = cfg
                        .camera
                        .map_measurement(Kind::Ball, bbox, 640, 360, score);
                    let mut robot = RobotState {
                        ball_conf: 0.5,
                        ..Default::default()
                    };
                    let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
                    let mut prev = None;
                    let origin = Instant::now() - Duration::from_millis(200);
                    let mut picked = 0;
                    let mut drove = 0;
                    let mut aligned = 0;
                    let mut filtered = 0;
                    for n in 0..=9u64 {
                        if n > 4 {
                            std::thread::sleep(Duration::from_millis(45));
                        }
                        let now = if n < 4 {
                            origin + Duration::from_millis(50 * n)
                        } else {
                            Instant::now()
                        };
                        let mut ds = input.clone();
                        robot.spatial.encoder((0, 0), now, false, &cfg);
                        if n < 4 {
                            continue;
                        }
                        motor.encoder_sample_time = Some(now);
                        robot.candidates = field::filter(&mut ds, &[], 0.50, n);
                        if !ds.is_empty() {
                            filtered += 1;
                        }
                        let delivered = now - Duration::from_millis(25);
                        let stamp = Stamp {
                            delivered,
                            requested: delivered - Duration::from_millis(10),
                            sequence: n,
                        };
                        robot.spatial.observe(
                            Sightings {
                                stamp,
                                frame: FrameView {
                                    pixels: &[],
                                    width: 640,
                                    height: 360,
                                    planar: PlanarFormat::I422,
                                },
                                balls: Some(&ds),
                                buckets: Some(&[]),
                                ball_conf: 0.50,
                                carrying: false,
                            },
                            now,
                            &cfg,
                        );
                        if robot.spatial.alignment == crate::odometry::Alignment::Ok {
                            aligned += 1;
                        }
                        let (chosen, guided) = guide_ball(
                            &mut robot, &mut motor, &mut arm, &ds, 640, 360, false, now, &mut prev,
                            &cfg,
                        );
                        if !chosen.is_empty() {
                            picked += 1;
                        }
                        if !guided {
                            robot.visual_age_ms = 89;
                            prev = handle_at(
                                chosen,
                                (640, 360),
                                prev,
                                &mut robot,
                                &mut motor,
                                &mut arm,
                                now,
                            );
                        }
                        if robot.action == "drive" && motor.is_commanding_motion() {
                            drove += 1;
                        }
                    }
                    let mapped = robot
                        .spatial
                        .world
                        .objects()
                        .filter(|o| o.kind == Kind::Ball)
                        .count();
                    println!("ROW,{profile},{name},{:.3},{:.5},{},{:.1},{filtered},{aligned},{picked},{mapped},{drove},{}",y+h/2.,(y+h/2.-cfg.camera.cy)/cfg.camera.fy,proj.is_some(),proj.map(|m|m.local.forward).unwrap_or_default(),robot.spatial.reason);
                    if profile == "P0" && name.starts_with('d') {
                        assert!(proj.is_none());
                        assert_eq!((filtered, aligned, picked, mapped, drove), (6, 6, 6, 0, 6));
                    }
                    if name == "ideal240" {
                        assert!(proj.is_some());
                    }
                    if name == "ideal280" {
                        assert!(proj.is_none());
                    }
                    if name.starts_with("S1_") {
                        assert_eq!(filtered, 0);
                    }
                }
            });
        }
    }
}
