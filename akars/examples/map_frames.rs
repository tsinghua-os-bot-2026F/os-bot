use akars::{
    bucket::{BucketVision, FrameView},
    camera::{CameraFrame, PlanarFormat},
    config,
    geometry::{Kind, Pose},
    tpu::{open_model, InferTiming, InferenceConfig},
};
use std::{env, error::Error, path::Path};

fn byte(value: f32) -> u8 {
    value.round().clamp(0., 255.) as u8
}

fn convert(image: &image::RgbImage) -> Vec<u8> {
    let size = image.len() / 3;
    let mut pixels = vec![0; size * 2];
    for (index, pair) in image.as_raw().as_chunks::<6>().0.iter().enumerate() {
        let mut chroma = [0.; 2];
        for (offset, pixel) in pair.as_chunks::<3>().0.iter().enumerate() {
            let [red, green, blue] = [pixel[0], pixel[1], pixel[2]].map(f32::from);
            pixels[2 * index + offset] = byte(0.299 * red + 0.587 * green + 0.114 * blue);
            chroma[0] += -0.168736 * red - 0.331264 * green + 0.5 * blue;
            chroma[1] += 0.5 * red - 0.418688 * green - 0.081312 * blue;
        }
        pixels[size + index] = byte(128. + chroma[0] * 0.5);
        pixels[size + size / 2 + index] = byte(128. + chroma[1] * 0.5);
    }
    pixels
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args().skip(1).peekable();
    let profile = args.next().ok_or("provide profile.toml and images")?;
    let cfg = config::checked(Path::new(&profile))?;
    let mut model = if args.next_if(|arg| arg == "--model").is_some() {
        let model = open_model(args.next().ok_or("missing model path")?)?;
        if model.model_classes() != Some(1) {
            return Err("expected the single-class tennis model".into());
        }
        println!("[tpu] {}", model.summary());
        Some(model)
    } else {
        None
    };
    let mut detections = Vec::new();
    let mut vision = BucketVision::default();
    let mut buckets = Vec::new();
    let mut count = 0;
    for path in args {
        count += 1;
        let image = image::open(&path)?.into_rgb8();
        let (width, height) = (image.width() as i32, image.height() as i32);
        if width % 2 != 0 || height % 2 != 0 {
            return Err("expected an even image resolution".into());
        }
        let pixels = convert(&image);
        let frame = FrameView {
            pixels: &pixels,
            width,
            height,
            planar: PlanarFormat::I422,
        };
        vision.detect_all(frame, &cfg.bucket, &mut buckets);
        if let Some(model) = model.as_mut() {
            let mut timing = InferTiming::default();
            model.infer_timed_into(
                &CameraFrame {
                    width: width.try_into()?,
                    height: height.try_into()?,
                    pixels: &pixels,
                },
                InferenceConfig::default(),
                Some(&mut timing),
                &mut detections,
            )?;
            println!(
                "{path} buckets={} balls={} forward_us={}",
                buckets.len(),
                detections.len(),
                timing.forward_us
            );
            for detection in &detections {
                let bounds = detection.bbox;
                println!(
                    "  ball score={:.3} center=({:.1},{:.1}) size={:.1}x{:.1}",
                    detection.score, bounds.x, bounds.y, bounds.w, bounds.h
                );
            }
        } else {
            println!("{path} buckets={}", buckets.len());
        }
        for bucket in &buckets {
            let projection =
                cfg.camera
                    .map_measurement(Kind::Bucket, bucket.bounds(), width, height, 0.95);
            let estimate = projection
                .map(|measurement| {
                    let (distance, bearing) = Pose::default().relative(measurement.local);
                    format!(
                        "distance_mm={distance:.1} bearing_deg={:.1}",
                        bearing.to_degrees()
                    )
                })
                .unwrap_or_else(|| "map_rejected".to_string());
            println!(
                "  center=({},{}) size={}x{} area={:.3} {estimate}",
                bucket.cx, bucket.cy, bucket.w, bucket.h, bucket.area_ratio
            );
        }
    }
    if count == 0 {
        return Err("provide at least one image".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use akars::{
        bucket::BucketResult,
        frame_feed::Stamp,
        geometry::{Measurement, Point},
        navigation::{Guidance, Sightings, Spatial},
        odometry::{Alignment, Quality},
        world_map::Observation,
    };
    use std::time::{Duration, Instant};

    fn photo(name: &str, cfg: &config::Config) -> BucketResult {
        let image = image::open(format!("../docs/image-1/{name}.jpg"))
            .unwrap()
            .into_rgb8();
        assert_eq!(image.dimensions(), (640, 360));
        let mut buckets = Vec::new();
        BucketVision::default().detect_all(
            FrameView {
                pixels: &convert(&image),
                width: 640,
                height: 360,
                planar: PlanarFormat::I422,
            },
            &cfg.bucket,
            &mut buckets,
        );
        assert_eq!(buckets.len(), 1);
        buckets[0]
    }

    fn between(first: BucketResult, last: BucketResult, fraction: f32) -> BucketResult {
        let mix =
            |start: i32, end: i32| (start as f32 + (end - start) as f32 * fraction).round() as i32;
        BucketResult {
            area_ratio: first.area_ratio + (last.area_ratio - first.area_ratio) * fraction,
            cx: mix(first.cx, last.cx),
            cy: mix(first.cy, last.cy),
            x: mix(first.x, last.x),
            y: mix(first.y, last.y),
            w: mix(first.w, last.w),
            h: mix(first.h, last.h),
        }
    }

    #[test]
    fn p1_follow_bucket_photos_through_projection_loss_and_revisit() {
        replay_approaches([0.; 10], false);
    }

    #[test]
    fn p1_revisit_same_bucket_from_different_directions_over_ten_deliveries() {
        let distance = replay_approaches([0., 60., 0., -60., 0., 60., 0., -60., 0., 60.], false);
        assert!((23_000.0..=26_000.).contains(&distance), "{distance}");
    }

    #[test]
    fn p1_alternating_buckets_keep_independent_contacts_and_visual_locks() {
        let distance = replay_approaches([0.; 10], true);
        assert!((21_900.0..=22_100.).contains(&distance), "{distance}");
    }

    fn replay_approaches(headings: [f32; 10], alternate: bool) -> f32 {
        let cfg = config::checked(Path::new("profiles/07-p1.toml")).unwrap();
        let [far, middle, close, full] =
            ["K90", "K60", "K30", "Kmin"].map(|name| photo(name, &cfg));
        for (item, measurable) in [(far, true), (middle, true), (close, false), (full, false)] {
            assert_eq!(
                cfg.camera
                    .map_measurement(Kind::Bucket, item.bounds(), 640, 360, 0.95)
                    .is_some(),
                measurable
            );
        }
        let tick_mm = std::f32::consts::PI * cfg.chassis.wheel_diameter_mm / cfg.motor.ppr as f32;
        let mut spatial = Spatial::default();
        let frame = FrameView {
            pixels: &[],
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        };
        let mut now = Instant::now();
        let mut sequence = 0;
        let mut identities = [None; 2];
        let mut wheel_mm = [0_f32; 2];
        let mut drive = |spatial: &mut Spatial, now: &mut Instant, distance: f32, turn: f32| {
            let turn = turn.sin().atan2(turn.cos());
            let steps = (distance.abs() / 15.).max(turn.abs() / 0.12).ceil().max(1.) as usize;
            let arc = turn * cfg.chassis.wheel_base_mm / 2.;
            for _ in 0..steps {
                *now += Duration::from_millis(60);
                wheel_mm[0] += (distance - arc) / steps as f32;
                wheel_mm[1] += (distance + arc) / steps as f32;
                let [left, right] = wheel_mm.map(|value| (value / tick_mm).round() as i32);
                spatial.encoder((-left, right), *now, distance != 0. || turn != 0., &cfg);
            }
        };
        let mut previous_heading = 0.;
        let mut departure = Point::default();
        for (round, degrees) in headings.into_iter().enumerate() {
            let index = if alternate { round % 2 } else { 0 };
            let heading = degrees.to_radians();
            let stance = |range: f32| {
                let offset = Point::polar(-range, heading);
                Point {
                    forward: offset.forward,
                    left: offset.left + 1400. * index as f32,
                }
            };
            let extra = if round > 0 && heading != previous_heading {
                420.
            } else {
                0.
            };
            if round > 0 {
                let pickup = stance(930. + extra);
                let direction = departure.bearing(pickup);
                drive(&mut spatial, &mut now, 0., direction - previous_heading);
                drive(&mut spatial, &mut now, departure.distance(pickup), 0.);
                drive(&mut spatial, &mut now, 0., heading - direction);
            }
            previous_heading = heading;
            departure = stance(490.);
            for _ in 0..6 {
                drive(&mut spatial, &mut now, 0., 0.);
                spatial.world.begin_frame(now, &cfg);
                spatial.world.observe(
                    Kind::Ball,
                    &[Observation {
                        measurement: Measurement {
                            local: Point::polar(145., 0.),
                            error_mm: 22.,
                            confidence: 0.95,
                        },
                        width: 160.,
                        source: 0,
                    }],
                    spatial.local.odom.pose(),
                    now,
                    &cfg,
                );
            }
            spatial.start_grab();
            spatial.verify(true, now, &cfg);
            assert!(spatial.world.carried.is_some());
            if extra > 0. {
                drive(&mut spatial, &mut now, extra, 0.);
            }
            let mut previous = None;
            for step in -8_i32..=56 {
                let advance = if (1..=44).contains(&step) { 15. } else { 0. };
                drive(&mut spatial, &mut now, advance, 0.);
                let item = match step {
                    ..=0 => far,
                    1..=20 => between(far, middle, step as f32 / 20.),
                    21..=40 => between(middle, close, (step - 20) as f32 / 20.),
                    41..=44 => between(close, full, (step - 40) as f32 / 4.),
                    _ => full,
                };
                sequence += 1;
                spatial.observe(
                    Sightings {
                        stamp: Stamp {
                            sequence,
                            requested: now,
                            delivered: now,
                        },
                        frame,
                        balls: None,
                        buckets: Some(&[item]),
                        ball_conf: 0.5,
                        carrying: true,
                    },
                    now,
                    &cfg,
                );
                let near = spatial.continue_bucket(previous, &[item], frame, step > 44, now, &cfg);
                let command = spatial.decide(Kind::Bucket, near, now, &cfg);
                if step >= 0 {
                    assert_eq!(command, Guidance::Visual(0), "round={round} step={step}");
                    let locked = spatial.plan.locked.unwrap_or_else(|| {
                        panic!("round={round} step={step} reason={}", spatial.reason)
                    });
                    assert_eq!(
                        *identities[index].get_or_insert(locked),
                        locked,
                        "round={round} step={step}"
                    );
                    assert!(spatial.world.get(locked).unwrap().visible());
                }
                previous = Some(item);
            }
            assert_eq!(spatial.alignment, Alignment::Ok);
            assert_ne!(spatial.quality, Quality::Lost);
            assert!(spatial
                .local
                .odom
                .is_physically_stopped(cfg.chassis.stop_v_mm_s, now));
            spatial.release_at(now, true, &cfg);
            let bucket_id = identities[index].unwrap();
            if alternate && round > 0 {
                assert_ne!(identities[0], identities[1]);
            }
            assert_eq!(
                spatial.contact_loops,
                (round + 1 - identities.iter().flatten().count()) as u32,
                "round={round} heading={degrees} pose={:?} item={:?}",
                spatial.local.odom.pose(),
                spatial.world.get(bucket_id)
            );
            drive(&mut spatial, &mut now, -220., 0.);
            let last_seen = spatial.world.get(bucket_id).unwrap().last_seen;
            for step in 0..if round == 9 { 16 } else { 10 } {
                drive(&mut spatial, &mut now, 0., 0.);
                sequence += 1;
                spatial.observe(
                    Sightings {
                        stamp: Stamp {
                            sequence,
                            requested: now,
                            delivered: now,
                        },
                        frame,
                        balls: None,
                        buckets: Some(if step < 10 {
                            std::slice::from_ref(&close)
                        } else {
                            &[]
                        }),
                        ball_conf: 0.5,
                        carrying: false,
                    },
                    now,
                    &cfg,
                );
                let bucket = spatial.world.get(bucket_id).unwrap();
                assert_eq!(bucket.last_seen, last_seen);
                assert!(!bucket.visible());
                assert_eq!(
                    bucket.eligible(now, &cfg),
                    step < 15,
                    "round={round} retreat={step}"
                );
            }
        }
        assert_eq!(spatial.local.resets, 0);
        assert_eq!(spatial.world.releases, 10);
        spatial.local.path_mm
    }
}
