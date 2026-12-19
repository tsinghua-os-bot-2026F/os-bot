//! Real-hardware data validation against recorded AKA-00 camera frames (`docs/image-1/`)
//! and 2026-12-16 full hardware calibration (`akars/calibration/field-data/fullcal-eHCjBd/`).
#![cfg(feature = "imaging")]

use akars::bucket::{detect_bucket, BucketVision};
use akars::config::Config;
use akars::geometry::Kind;
use akars::camera::PlanarFormat;
use std::path::{Path, PathBuf};

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .to_path_buf()
}

/// Convert a real 640×360 RGB image into the exact full-range BT.601 I422 YUV layout
/// produced by the AKA-00 USB camera and decoded by `bucket.rs::yuv_to_rgb`.
fn rgb_to_i422(img: &image::RgbImage) -> Vec<u8> {
    let w = img.width() as usize;
    let h = img.height() as usize;
    let mut y_plane = vec![0u8; w * h];
    let mut u_plane = vec![0u8; w * h];
    let mut v_plane = vec![0u8; w * h];

    for (idx, px) in img.pixels().enumerate() {
        let r = px[0] as f32;
        let g = px[1] as f32;
        let b = px[2] as f32;
        let y = (0.299 * r + 0.587 * g + 0.114 * b).round().clamp(0.0, 255.0) as u8;
        let u = (128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b)
            .round()
            .clamp(0.0, 255.0) as u8;
        let v = (128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b)
            .round()
            .clamp(0.0, 255.0) as u8;
        y_plane[idx] = y;
        u_plane[idx] = u;
        v_plane[idx] = v;
    }

    let mut out = vec![0u8; w * h * 2];
    let y_len = w * h;
    let uv_len = (w / 2) * h;
    out[..y_len].copy_from_slice(&y_plane);
    let mut uv_idx = 0;
    for row in 0..h {
        for col in (0..w).step_by(2) {
            let i0 = row * w + col;
            let i1 = i0 + 1;
            out[y_len + uv_idx] = (u_plane[i0] as u16 + u_plane[i1] as u16).div_ceil(2) as u8;
            out[y_len + uv_len + uv_idx] =
                (v_plane[i0] as u16 + v_plane[i1] as u16).div_ceil(2) as u8;
            uv_idx += 1;
        }
    }
    out
}

#[test]
fn real_aka00_photos_geometry_and_bucket_hsv_validation() {
    let root = repo_root();
    let img_dir = root.join("docs/image-1");
    if !img_dir.join("K90.jpg").exists() {
        return;
    }

    let cfg08: Config = toml::from_str(include_str!("../profiles/08-finals-10ball.toml")).unwrap();
    let cfg07: Config = toml::from_str(include_str!("../profiles/07-p1.toml")).unwrap();
    assert!(cfg08.camera.valid());
    assert!(cfg07.camera.valid());
    akars::config::init(cfg08);

    // 1. Validate 08-finals-10ball.toml 2026-12-16 16-view intrinsics vs 07-p1.toml
    // on the 7 ground-truth ball photos from akars/calibration/aka00-20261213.json.
    let ball_samples: &[(&str, f32, f32, [f32; 4])] = &[
        ("B60--30-box.jpg", 600., 300., [81., 216., 50., 50.]),
        ("B60-0-box.jpg", 600., 0., [334., 222., 60., 55.]),
        ("B60-30-box.jpg", 600., -300., [568., 221., 52., 51.]),
        ("B120--30-box.jpg", 1200., 300., [209.5, 205., 29., 29.]),
        ("B120-0-box.jpg", 1200., 0., [330., 207., 32., 29.]),
        ("B120-30-box.jpg", 1200., -300., [456., 208., 30., 28.]),
    ];

    let mut err08_sum = 0.0_f32;
    let mut err07_sum = 0.0_f32;
    let mut max_err08 = 0.0_f32;
    let mut n08 = 0usize;
    let mut n07 = 0usize;
    for &(file, gt_fwd, gt_left, [cx, bottom_v, w, h]) in ball_samples {
        let bounds = akars::detector::Box2d {
            x: cx,
            y: bottom_v - h * 0.5,
            w,
            h,
        };
        let m08 = cfg08
            .camera
            .map_measurement(Kind::Ball, bounds, 640, 360, 0.90);
        let m07 = cfg07
            .camera
            .map_measurement(Kind::Ball, bounds, 640, 360, 0.90);
        // Note: aka00-20261213.json coordinates are camera-origin (forward_mm=30 offset in robot frame)
        let gt_robot_fwd = gt_fwd + cfg08.camera.forward_mm;
        match (m08, m07) {
            (Some(a), Some(b)) => {
                let e08 = (a.local.forward - gt_robot_fwd).hypot(a.local.left - gt_left);
                let e07 = (b.local.forward - gt_robot_fwd).hypot(b.local.left - gt_left);
                err08_sum += e08;
                err07_sum += e07;
                max_err08 = max_err08.max(e08);
                n08 += 1;
                n07 += 1;
            }
            (a, b) => {
                panic!("ball {file} rejected: 08={} 07={}", a.is_some(), b.is_some());
            }
        }
    }
    let mean08 = err08_sum / n08.max(1) as f32;
    let mean07 = err07_sum / n07.max(1) as f32;
    assert_eq!(n08, ball_samples.len(), "08 camera must measure every real ground-truth ball");
    assert!(
        mean08 < mean07 && mean08 < 140.0,
        "08 pitch-corrected intrinsics ({mean08:.1}mm) should beat unpitched 07 ({mean07:.1}mm)"
    );

    // 2. Validate B30-00 & Bgood photo dimensions (640x360)
    for &file in &["B30-00.jpg", "Bgood.jpg"] {
        let img = image::open(img_dir.join(file)).unwrap().to_rgb8();
        assert_eq!((img.width(), img.height()), (640, 360));
        let _i422 = rgb_to_i422(&img);
    }

    // 3. Run REAL BucketVision::detect (HSV + min_aspect_ratio=0.55 + specular_hole_fill=true)
    // on ALL 10 real AKA-00 red bucket photos in docs/image-1/!
    let bucket_photos = [
        "K30.jpg",
        "K30--30.jpg",
        "K30-30.jpg",
        "K60.jpg",
        "K60--30.jpg",
        "K60-30.jpg",
        "K90.jpg",
        "K90--30.jpg",
        "K90-30.jpg",
        "Kmin.jpg",
    ];
    let mut vision = BucketVision::default();
    let mut vision_no_aspect = BucketVision::default();
    let mut cfg_no_aspect = cfg08.bucket;
    cfg_no_aspect.min_aspect_ratio = 0.0;
    let mut detected_all_count = 0usize;
    let mut confirmed3_count = 0usize;
    let mut k90_errs = Vec::new();
    let mut k90_p0_errs = Vec::new();
    for &file in &bucket_photos {
        let img = image::open(img_dir.join(file)).unwrap().to_rgb8();
        assert_eq!((img.width(), img.height()), (640, 360));
        let i422 = rgb_to_i422(&img);
        let frame = akars::bucket::FrameView {
            pixels: &i422,
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        };
        let mut on_all = Vec::new();
        vision.detect_all(frame, &cfg08.bucket, &mut on_all);
        let mut ref_all = Vec::new();
        vision_no_aspect.detect_all(frame, &cfg_no_aspect, &mut ref_all);
        let mut vision3 = BucketVision::default();
        let mut confirmed = None;
        for _ in 0..cfg08.bucket.confirm_frames {
            confirmed = vision3.detect(
                &i422,
                640,
                360,
                PlanarFormat::I422,
                cfg08.bucket.min_area_fullres,
                None,
            );
        }
        if let Some(b) = on_all.first().copied() {
            detected_all_count += 1;
            if confirmed.is_some() {
                confirmed3_count += 1;
            }
            let meas = {
                let mut cam_p0 = cfg08.camera;
                cam_p0.pitch_deg = 0.0;
                cam_p0.measure(Kind::Bucket, b.bounds(), 640, 360, 0.90)
            };
            let meas_pitch = cfg08
                .camera
                .measure(Kind::Bucket, b.bounds(), 640, 360, 0.90);
            if file.starts_with("K90") {
                let gt_left = if file.contains("--30") {
                    300.0
                } else if file.ends_with("-30.jpg") {
                    -300.0
                } else {
                    0.0
                };
                if let Some(m) = meas {
                    k90_p0_errs.push((m.local.forward - 930.0).hypot(m.local.left - gt_left));
                }
                if let Some(m) = meas_pitch {
                    k90_errs.push((m.local.forward - 930.0).hypot(m.local.left - gt_left));
                }
            }
        }
    }
    let _ = detect_bucket;
    let k90_mean = k90_errs.iter().sum::<f32>() / k90_errs.len().max(1) as f32;
    let k90_p0_mean = k90_p0_errs.iter().sum::<f32>() / k90_p0_errs.len().max(1) as f32;
    assert!(
        detected_all_count >= 8 && confirmed3_count >= 8,
        "expected real red buckets to be detected & confirmed reliably, got det={detected_all_count} conf={confirmed3_count}"
    );
    assert!(
        k90_mean < 45.0 && k90_mean < k90_p0_mean * 0.5,
        "pitch-corrected K90 error ({k90_mean:.1}mm) should be <45mm and cut unpitched error ({k90_p0_mean:.1}mm) by >50%"
    );
}

#[test]
fn finals_profile_uses_the_board_verified_capture_path() {
    // 2026-12-19: on the race kernel the background reader starved control
    // even with synchronous TPU inference (30 consecutive stale frames).
    let cfg: Config = toml::from_str(include_str!("../profiles/08-finals-10ball.toml")).unwrap();
    assert!(!cfg.chassis.latest_frame);
    assert!(!cfg.chassis.camera_mmap);
    assert!(!cfg.chassis.async_tpu);
}

#[test]
fn real_fullcal_dynamics_match_08_profile() {
    let cfg08: Config = toml::from_str(include_str!("../profiles/08-finals-10ball.toml")).unwrap();
    let pwm_of = |speed: i32| -> i32 {
        let min_s = cfg08.motor.min_speed;
        let mapped = min_s + (speed.abs().min(100) - 1) * (100 - min_s) / 99;
        mapped * cfg08.motor.speed_scale / 100
    };

    // Verify every 08-finals-10ball.toml operating speed against 2026-12-16 fullcal-eHCjBd measurements:
    // - Cold stiction threshold = PWM 24 (stiction.csv)
    // - Cruise saturation knee = PWM 69..76, yaw_drift jumps sharply above PWM 76 (cruise.csv)
    // - Turn saturation knee = PWM 52..56, imbalance jumps above PWM 60 (turn.csv)
    let pwm_near = pwm_of(cfg08.chassis.chase_speed_near);
    let pwm_far = pwm_of(cfg08.chassis.chase_speed_far);
    let pwm_scan = pwm_of(cfg08.navigation.scan_speed);
    let pwm_bucket_approach = pwm_of(cfg08.bucket.approach_speed);
    let pwm_bucket_search = pwm_of(cfg08.bucket.search_speed);
    let pwm_back = pwm_of(cfg08.chassis.backward_speed);
    let pwm_miss_retreat = pwm_of(-(cfg08.chassis.backward_speed.clamp(24, 48)));
    assert!(
        pwm_near > 24,
        "near speed PWM {pwm_near} must exceed cold stiction 24"
    );
    assert!(pwm_scan > 24, "scan speed PWM {pwm_scan} must exceed cold stiction 24");
    assert!(pwm_far <= 74, "far chase PWM {pwm_far} enters saturation yaw-drift cliff (>74)");
    assert!(pwm_bucket_approach <= 74, "bucket approach PWM {pwm_bucket_approach} enters saturation (>74)");
    assert!(pwm_bucket_search <= 56, "bucket search turn PWM {pwm_bucket_search} enters turn imbalance cliff (>56)");
    assert!(pwm_back > 24, "backward PWM {pwm_back} must exceed reverse stiction 24");
    assert!(pwm_miss_retreat > 24 && pwm_miss_retreat <= 48);

    // Verify 08-finals-10ball.toml settled arm timings cover 2026-12-16 arm_timing.csv actuals:
    // lower_sweep(500ms)=622ms, close_empty_sweep(450ms)=597ms, lift_sweep(700ms)=838ms (lift_clear=349ms)
    assert!(
        cfg08.arm.grab_settle_pre_close_ms >= 620,
        "grab_settle_pre_close_ms={} < measured 622ms lower_sweep",
        cfg08.arm.grab_settle_pre_close_ms
    );
    assert!(
        cfg08.arm.grab_settle_close_ms >= 600,
        "grab_settle_close_ms={} < measured 597ms close_sweep",
        cfg08.arm.grab_settle_close_ms
    );
    assert!(
        cfg08.arm.grab_settle_lift_ms >= 550,
        "grab_settle_lift_ms={} too short for measured lift",
        cfg08.arm.grab_settle_lift_ms
    );
    assert!(
        cfg08.arm.pre_lower_min_ms >= 500,
        "pre_lower_min_ms={} < measured 499-545ms pre_lower_70",
        cfg08.arm.pre_lower_min_ms
    );
}
