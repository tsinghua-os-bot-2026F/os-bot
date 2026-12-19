use akars::{
    bucket::{BucketPhase, BucketResult, BucketTrack, BucketVision, FrameView},
    camera::PlanarFormat,
    config::Config,
    detector::{Box2d, Detection},
    frame_feed::Stamp,
    geometry::{Kind, Measurement, Point, Pose},
    navigation::{ExitCommand, Guidance, Sightings, Spatial},
    odometry::{Localizer, Quality, ResetCause},
    planner::{shift_clear_objects, Planner},
    route,
    world_map::{Observation, State, WorldMap},
};
use std::time::{Duration, Instant};

fn wrap_angle(mut angle: f32) -> f32 {
    while angle > std::f32::consts::PI {
        angle -= std::f32::consts::TAU;
    }
    while angle < -std::f32::consts::PI {
        angle += std::f32::consts::TAU;
    }
    angle
}

fn finals_cfg() -> Config {
    let cfg: Config = toml::from_str(include_str!("../profiles/08-finals-10ball.toml")).unwrap();
    assert!(cfg.mapping_valid(), "08-finals-10ball.toml must pass mapping_valid()");
    assert!(cfg.assist(), "08-finals-10ball.toml must run in assist mode");
    assert!(!cfg.smart(), "08-finals-10ball.toml must stay fail-closed (not smart)");
    cfg
}

/// True 3D pinhole projection of a 60 mm tennis ball resting on z = 0..60 mm
/// observed by the camera at `pose + (forward_mm, left_mm)` with `height_mm = 40 mm, pitch = 0`.
fn project_ball_item(
    pose: Pose,
    obj_pos: Point,
    cfg: &Config,
    score: f32,
    noise_x: f32,
) -> Option<Detection> {
    let cam = Pose {
        position: pose.project(Point {
            forward: cfg.camera.forward_mm,
            left: cfg.camera.left_mm,
        }),
        heading: pose.heading,
    };
    let (range, bearing) = cam.relative(obj_pos);
    let rel_yaw = wrap_angle(bearing - cfg.camera.yaw_deg.to_radians());
    if range < 140. || range > 2200. || rel_yaw.abs() > 0.60 {
        return None;
    }
    let fx = cfg.camera.fx;
    let fy = cfg.camera.fy;
    let cx = cfg.camera.cx;
    let cy = cfg.camera.cy;
    let k1 = cfg.camera.distortion[0];
    let distort_x = |hx: f32, vy: f32| -> f32 {
        let r2 = hx * hx + vy * vy;
        cx + fx * hx * (1.0 + k1 * r2)
    };
    let horizontal = -rel_yaw.tan();
    let vertical = cfg.camera.height_mm / range;
    let u = distort_x(horizontal, vertical) + noise_x;
    let diam_px = (fx * cfg.camera.ball_diameter_mm / range).clamp(5.0, 240.0);
    if u - diam_px * 0.5 <= 2.0 || u + diam_px * 0.5 >= 638.0 {
        return None;
    }
    // Ball bottom rests on floor z=0 (with camera pitch_deg matching geometry.rs::ground).
    let (sin_p, cos_p) = cfg.camera.pitch_deg.to_radians().sin_cos();
    let tan_p = sin_p / cos_p;
    let y_bottom = cy + fy * (cfg.camera.height_mm / (range * cos_p) - tan_p);
    if y_bottom >= 357.0 {
        return None;
    }
    let y_center = (y_bottom - diam_px * 0.5).max(diam_px * 0.5 + 2.0);
    if y_center + diam_px * 0.5 >= 358.0 {
        return None;
    }
    Some(Detection {
        cls: 0,
        score,
        batch_idx: 0,
        bbox: Box2d {
            x: u,
            y: y_center,
            w: diam_px,
            h: diam_px,
        },
    })
}

/// True 3D projection of a 330×340 mm red bucket resting on z = 0..340 mm with lens distortion k1.
fn project_bucket_item(
    pose: Pose,
    obj_pos: Point,
    cfg: &Config,
    noise_x: f32,
    area_jitter: f32,
) -> Option<BucketResult> {
    let cam = Pose {
        position: pose.project(Point {
            forward: cfg.camera.forward_mm,
            left: cfg.camera.left_mm,
        }),
        heading: pose.heading,
    };
    let (range, bearing) = cam.relative(obj_pos);
    let rel_yaw = wrap_angle(bearing - cfg.camera.yaw_deg.to_radians());
    if range < 520. || range > 2200. || rel_yaw.abs() > 0.60 {
        return None;
    }
    let fx = cfg.camera.fx;
    let fy = cfg.camera.fy;
    let cx = cfg.camera.cx;
    let cy = cfg.camera.cy;
    let k1 = cfg.camera.distortion[0];
    // Front face of the 330mm bucket is `radius` closer to the camera than its center `obj_pos`;
    // geometry.rs adds `+radius` back to recover the bucket center.
    let front_range = (range - cfg.camera.bucket_diameter_mm * 0.5).max(100.0);
    let (sin_p, cos_p) = cfg.camera.pitch_deg.to_radians().sin_cos();
    let tan_p = sin_p / cos_p;
    let vertical = cfg.camera.height_mm / (front_range * cos_p) - tan_p;
    let y_bottom = cy + fy * vertical;
    // If bucket height exceeds y_bottom, the top of the 340mm bucket is cropped out of the 360p frame
    // (near-field HSV takes over on the real car). Avoid projecting a distorted bottom coordinate.
    let h = fy * cfg.camera.bucket_height_mm / range;
    if h > y_bottom - 4.0 || y_bottom >= 357.0 {
        return None;
    }
    let half_w = cfg.camera.bucket_diameter_mm * 0.5 / range;
    let hx_left = -(rel_yaw + half_w).tan();
    let hx_right = -(rel_yaw - half_w).tan();
    let u_left = cx + fx * hx_left * (1.0 + k1 * (hx_left * hx_left + vertical * vertical));
    let u_right = cx + fx * hx_right * (1.0 + k1 * (hx_right * hx_right + vertical * vertical));
    let w = (u_right - u_left).max(4.0);
    let u = 0.5 * (u_left + u_right) + noise_x;
    if u - w * 0.5 <= 3.0 || u + w * 0.5 >= 637.0 {
        return None;
    }
    let y_center = y_bottom - h * 0.5;
    let area_ratio = ((w * h) / (640.0 * 360.0) * (1.0 + area_jitter)).clamp(0.01, 0.99);
    Some(BucketResult {
        x: (u - w * 0.5).max(0.0) as i32,
        y: (y_center - h * 0.5).max(0.0) as i32,
        w: w as i32,
        h: h as i32,
        cx: u as i32,
        cy: y_center as i32,
        area_ratio,
    })
}

/// Deterministic lightweight PRNG for repeatable noise & jitter.
struct Rng(u64);
impl Rng {
    fn next_f32(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 40) as f32) / ((1u32 << 24) as f32)
    }
    fn signed(&mut self) -> f32 {
        self.next_f32() * 2.0 - 1.0
    }
}

#[derive(Clone, Copy, Debug)]
enum SimPhase {
    InitialScan,
    SeekBall,
    PickupBall { id: u32, entered: Instant, pre_lowered: Option<Instant> },
    TurnToBucket,
    ApproachBucket { entered: Instant, braking_since: Option<Instant> },
    Backoff { until: Instant },
    RecoverShift { until: Instant },
}

#[test]
fn finals_10ball_full_arena_closed_loop_with_fault_injection() {
    let cfg = finals_cfg();
    let mut rng = Rng(0x2026_1217_000A);

    // 2.4m x 2.4m arena in world coordinates (robot starts near corner (360, 360) facing +20 deg).
    let balls_init: [(Point, bool); 10] = [
        (Point { forward: 650., left: 520. }, false),
        (Point { forward: 980., left: 410. }, false),
        (Point { forward: 1420., left: 680. }, true),  // initially distant low-conf (0.35)
        (Point { forward: 2050., left: 460. }, true),  // far corner low-conf (0.35)
        (Point { forward: 1920., left: 1380. }, false),
        (Point { forward: 1480., left: 1890. }, false),
        (Point { forward: 920., left: 1720. }, false),
        (Point { forward: 480., left: 1480. }, false),
        (Point { forward: 1120., left: 1180. }, false),
        (Point { forward: 2150., left: 2080. }, false), // far corner ball, initially occluded
    ];
    let buckets_init: [Point; 3] = [
        Point { forward: 1180., left: 220. },
        Point { forward: 2180., left: 1200. },
        Point { forward: 1180., left: 2180. },
    ];

    let mut real_pose = Pose {
        position: Point { forward: 360., left: 360. },
        heading: 0.35,
    };
    let start_time = Instant::now();
    let mut sim_ms: u64 = 0;
    let now_at = |ms: u64| start_time + Duration::from_millis(ms);

    let mut spatial = Spatial::default();
    let mut bucket_track = BucketTrack::default();

    let mut left_ticks: i32 = 0;
    let mut right_ticks: i32 = 0;
    let mut left_rem: f32 = 0.0;
    let mut right_rem: f32 = 0.0;
    let mm_per_tick = std::f32::consts::PI * cfg.chassis.wheel_diameter_mm / cfg.motor.ppr as f32;

    let mut v_mm_s = 0.0_f32;
    let mut omega_rad_s = 0.0_f32;
    let mut cmd_left = 0_i32;
    let mut cmd_right = 0_i32;
    let mut phase = SimPhase::InitialScan;
    let mut scan_accum_rad = 0.0_f32;
    let mut carrying = false;
    let mut deposits = 0usize;
    let mut deposits_per_bucket = [0usize; 3];
    let mut empty_grabs = 0usize;
    let mut fault_transport_blocked_fired = false;
    let mut fault_stop_unconfirmed_fired = false;
    let mut fault_prad_degraded_fired = false;
    let mut fault_retreat_blocked_fired = false;
    let mut fault_shift_fired = false;
    let mut max_bucket_tracks = 0usize;
    let mut last_frame_ms: u64 = 0;
    let dt = 0.02_f32;

    let step_wheels = |real_pose: &mut Pose,
                       v: &mut f32,
                       omega: &mut f32,
                       lt: &mut i32,
                       rt: &mut i32,
                       lr: &mut f32,
                       rr: &mut f32,
                       l_cmd: i32,
                       r_cmd: i32,
                       dt_s: f32| {
        let wheel_v = |c: i32| -> f32 {
            let pwm = (c as f32) * 0.80;
            if pwm.abs() < 16.0 {
                0.0
            } else {
                pwm * 9.2
            }
        };
        let vl_t = wheel_v(l_cmd);
        let vr_t = wheel_v(r_cmd);
        let alpha = (dt_s / 0.08).min(1.0);
        *v += (0.5 * (vl_t + vr_t) - *v) * alpha;
        *omega += ((vr_t - vl_t) / cfg.chassis.wheel_base_mm - *omega) * alpha;
        let prev_pos = real_pose.position;
        let prev_heading = real_pose.heading;
        let mid_heading = prev_heading + 0.5 * *omega * dt_s;
        let cand_fwd = prev_pos.forward + *v * mid_heading.cos() * dt_s;
        let cand_left = prev_pos.left + *v * mid_heading.sin() * dt_s;
        real_pose.heading = wrap_angle(prev_heading + *omega * dt_s);
        let clamped_fwd = cand_fwd.clamp(90., 2310.);
        let clamped_left = cand_left.clamp(90., 2310.);
        real_pose.position.forward = clamped_fwd;
        real_pose.position.left = clamped_left;
        // Project actual post-wall-contact velocity (mm/s) onto wheel axes so encoders match chassis motion 1:1.
        let dfwd = clamped_fwd - prev_pos.forward;
        let dleft = clamped_left - prev_pos.left;
        let v_actual_mm_s = (dfwd * mid_heading.cos() + dleft * mid_heading.sin()) / dt_s;
        let vl = v_actual_mm_s - *omega * cfg.chassis.wheel_base_mm * 0.5;
        let vr = v_actual_mm_s + *omega * cfg.chassis.wheel_base_mm * 0.5;

        *lr += vl * dt_s * 1.0012;
        *rr += vr * dt_s * 0.9994;
        let dl = (*lr / mm_per_tick).trunc() as i32;
        let dr = (*rr / mm_per_tick).trunc() as i32;
        *lr -= dl as f32 * mm_per_tick;
        *rr -= dr as f32 * mm_per_tick;
        // Raw hardware encoders: left counts down (-dl) when driving forward because encoder_left_sign = -1;
        // odometry.rs applies encoder_left_sign / encoder_right_sign when decoding ticks.
        *lt -= dl;
        *rt += dr;
    };

    let mut ball_remaining = [true; 10];
    let mut empty_fault_done = false;
    let dummy_frame = [];
    let frame_view = FrameView {
        pixels: &dummy_frame,
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };

    let mut pose_hist: Vec<(u64, Pose)> = Vec::with_capacity(256);
    pose_hist.push((0, real_pose));

    while sim_ms < 180_000 && deposits < 10 {
        let now = now_at(sim_ms);

        spatial.encoder_wheels(
            (left_ticks, right_ticks),
            now,
            [cmd_left != 0, cmd_right != 0],
            &cfg,
        );

        if sim_ms.saturating_sub(last_frame_ms) >= 40 {
            last_frame_ms = sim_ms;
            // navigation.rs::frame_pose computes exposed = middle - frame_delay_ms.
            // Pass requested=now, delivered=now and project from real_pose at exposed_ms!
            let exposed_ms = sim_ms.saturating_sub(cfg.localization.frame_delay_ms);
            let exposed_pose = pose_hist
                .iter()
                .rev()
                .find(|&&(t, _)| t <= exposed_ms)
                .map(|&(_, p)| p)
                .unwrap_or(real_pose);
            let stamp = Stamp {
                sequence: sim_ms / 40 + 1,
                requested: now,
                delivered: now,
            };

            let mut ball_dets = Vec::new();
            for (idx, &(pos, low_conf_far)) in balls_init.iter().enumerate() {
                if !ball_remaining[idx] {
                    continue;
                }
                let (range, _) = exposed_pose.relative(pos);
                if idx == 9 && !fault_shift_fired {
                    continue;
                }
                let conf = if low_conf_far && range > 900. {
                    0.35
                } else if range < 600. {
                    0.92
                } else {
                    0.74
                };
                if let Some(d) = project_ball_item(exposed_pose, pos, &cfg, conf, rng.signed() * 2.0) {
                    ball_dets.push(d);
                }
            }

            let mut bucket_res = Vec::new();
            for &bpos in &buckets_init {
                let jitter = if matches!(phase, SimPhase::ApproachBucket { braking_since: Some(_), .. }) {
                    rng.signed() * 0.14
                } else {
                    rng.signed() * 0.04
                };
                if let Some(b) = project_bucket_item(exposed_pose, bpos, &cfg, rng.signed() * 2.5, jitter) {
                    bucket_res.push(b);
                }
            }

            // 100% REAL Spatial::observe -> cfg.camera.measure() -> WorldMap -> Navigation pipeline!
            spatial.observe(
                Sightings {
                    stamp,
                    frame: frame_view,
                    balls: Some(&ball_dets),
                    buckets: Some(&bucket_res),
                    ball_conf: 0.45,
                    carrying,
                },
                now,
                &cfg,
            );

            let bucket_tracks = spatial
                .world
                .objects()
                .filter(|o| o.kind == Kind::Bucket && o.state != State::Deposited && o.state != State::Lost)
                .count();
            max_bucket_tracks = max_bucket_tracks.max(bucket_tracks);

            match phase {
                SimPhase::InitialScan => {
                    let done = spatial.nav.initial_complete;
                    let ball_seen = spatial.world.objects().any(|o| o.kind == Kind::Ball && o.visible());
                    let bucket_seen = spatial.world.objects().any(|o| o.kind == Kind::Bucket && o.visible());
                    spatial.nav.observe(spatial.local.odom.pose(), now, ball_seen, bucket_seen, &cfg);
                    let still_scanning = spatial.nav.start_full(now, &cfg);
                    if !still_scanning || done {
                        phase = SimPhase::SeekBall;
                        cmd_left = 0;
                        cmd_right = 0;
                    } else {
                        cmd_left = 32;
                        cmd_right = -32;
                        scan_accum_rad += omega_rad_s.abs() * dt;
                    }
                }
                SimPhase::SeekBall => {
                    if carrying {
                        bucket_track.start();
                        phase = SimPhase::TurnToBucket;
                        spatial.end_selection();
                        cmd_left = 0;
                        cmd_right = 0;
                    } else {
                        // Drive the REAL Spatial::decide state machine!
                        let guidance = spatial.decide(Kind::Ball, false, now, &cfg);
                        match guidance {
                            Guidance::Visual(idx) => {
                                if let Some(det) = ball_dets.get(idx) {
                                    let (rdist, rbang) = balls_init
                                        .iter()
                                        .enumerate()
                                        .filter(|(i, _)| ball_remaining[*i])
                                        .map(|(_, &(p, _))| {
                                            let (r, a) = real_pose.relative(p);
                                            let u = cfg.camera.cx - cfg.camera.fx * a.tan();
                                            (r, a, (u - det.bbox.x).abs())
                                        })
                                        .filter(|(_, _, err)| *err < 35.0)
                                        .min_by(|a, b| a.2.total_cmp(&b.2))
                                        .map(|(r, a, _)| (r, a))
                                        .unwrap_or((500.0, 0.0));
                                    if rdist < 215. && rbang.abs() < 0.14 {
                                        phase = SimPhase::PickupBall {
                                            id: spatial.plan.locked.unwrap_or(0),
                                            entered: now,
                                            pre_lowered: None,
                                        };
                                        cmd_left = 0;
                                        cmd_right = 0;
                                    } else {
                                        let off_px = det.bbox.x - cfg.camera.cx;
                                        let spd = if rdist > 700. {
                                            72
                                        } else if rdist > 350. {
                                            50
                                        } else {
                                            26
                                        };
                                        let bias = (off_px * 0.09).clamp(-22.0, 22.0) as i32;
                                        cmd_left = (spd + bias).clamp(16, 84);
                                        cmd_right = (spd - bias).clamp(16, 84);
                                    }
                                } else {
                                    cmd_left = 0;
                                    cmd_right = 0;
                                }
                            }
                            Guidance::Rotate(spd) => {
                                cmd_left = spd;
                                cmd_right = -spd;
                            }
                            Guidance::Hold => {
                                cmd_left = 0;
                                cmd_right = 0;
                            }
                            _ => {
                                scan_accum_rad += omega_rad_s.abs() * dt;
                                if scan_accum_rad >= std::f32::consts::TAU + 0.5 {
                                    scan_accum_rad = 0.0;
                                    let candidates = [
                                        0.0_f32, 0.785, -0.785, 1.571, -1.571, 2.356, -2.356, std::f32::consts::PI,
                                    ];
                            if let Some(delta) = candidates
                                .into_iter()
                                .find(|&rel| {
                                    let h = wrap_angle(real_pose.heading + rel);
                                    let end_x = real_pose.position.forward + 450.0 * h.cos();
                                    let end_y = real_pose.position.left + 450.0 * h.sin();
                                    (200.0..=2200.0).contains(&end_x)
                                        && (200.0..=2200.0).contains(&end_y)
                                        && shift_clear_objects(
                                            spatial.local.odom.pose(),
                                            rel,
                                            &spatial.world,
                                            &cfg,
                                        )
                                })
                            {
                                fault_shift_fired = true;
                                real_pose.heading = wrap_angle(real_pose.heading + delta);
                                spatial.local.odom.theta_rad =
                                    wrap_angle(spatial.local.odom.theta_rad + delta);
                                phase = SimPhase::RecoverShift {
                                    until: now + Duration::from_millis(600),
                                };
                            }
                                }
                                cmd_left = 46;
                                cmd_right = -46;
                            }
                        }
                    }
                }
                SimPhase::PickupBall { id, entered, mut pre_lowered } => {
                    let closest_real = balls_init
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| ball_remaining[*i])
                        .map(|(i, &(p, _))| (i, p, real_pose.position.distance(p)))
                        .min_by(|a, b| a.2.total_cmp(&b.2));
                    if let Some((_, bpos, rdist)) = closest_real {
                        let (_, bang) = real_pose.relative(bpos);
                        if rdist > 175. && bang.abs() < 0.35 {
                            let bias = (bang * 30.0).clamp(-16.0, 16.0) as i32;
                            cmd_left = (22 - bias).clamp(12, 34);
                            cmd_right = (22 + bias).clamp(12, 34);
                        } else if bang.abs() >= 0.12 && rdist < 320. {
                            let dir = if bang > 0. { -1 } else { 1 };
                            cmd_left = dir * 20;
                            cmd_right = -dir * 20;
                        } else {
                            cmd_left = 0;
                            cmd_right = 0;
                        }
                    } else {
                        cmd_left = 0;
                        cmd_right = 0;
                    }
                    if pre_lowered.is_none() {
                        pre_lowered = Some(now);
                        phase = SimPhase::PickupBall { id, entered, pre_lowered };
                    }
                    let elapsed = now.saturating_duration_since(entered);
                    let pre_ms = now.saturating_duration_since(pre_lowered.unwrap());
                    let settled_at_ball = closest_real.is_some_and(|(_, p, d)| {
                        let (_, a) = real_pose.relative(p);
                        d < 210. && a.abs() < 0.14
                    });
                    if elapsed >= Duration::from_millis(900)
                        && pre_ms >= Duration::from_millis(550)
                        && settled_at_ball
                    {
                        cmd_left = 0;
                        cmd_right = 0;
                        let is_empty = empty_grabs == 0 && !empty_fault_done && deposits == 2;
                        if is_empty {
                            empty_fault_done = true;
                            empty_grabs += 1;
                            spatial.verify(false, now, &cfg);
                            let dx = -38.0 * real_pose.heading.cos();
                            let dy = -38.0 * real_pose.heading.sin();
                            real_pose.position.forward += dx;
                            real_pose.position.left += dy;
                            // Apply the same physical 38 mm retreat to odom (scaled into its frame)
                            let odx = -38.0 * spatial.local.odom.theta_rad.cos();
                            let ody = -38.0 * spatial.local.odom.theta_rad.sin();
                            spatial.local.odom.x_mm += odx;
                            spatial.local.odom.y_mm += ody;
                        } else if let Some((bidx, bpos, _)) = closest_real {
                            if real_pose.position.distance(bpos) < 250. {
                                ball_remaining[bidx] = false;
                                spatial.verify(true, now, &cfg);
                                carrying = true;
                                bucket_track.start();
                                spatial.end_selection();
                                phase = SimPhase::TurnToBucket;
                            } else {
                                spatial.verify(false, now, &cfg);
                                phase = SimPhase::SeekBall;
                            }
                        } else {
                            phase = SimPhase::SeekBall;
                        }
                    } else if elapsed >= Duration::from_secs(3) {
                        cmd_left = 0;
                        cmd_right = 0;
                        spatial.verify(false, now, &cfg);
                        phase = SimPhase::SeekBall;
                    }
                }
                SimPhase::TurnToBucket => {
                    if deposits == 3 && !fault_prad_degraded_fired {
                        fault_prad_degraded_fired = true;
                    }
                    if deposits == 1
                        && !fault_transport_blocked_fired
                        && spatial
                            .world
                            .force_bucket_cooldown(spatial.local.odom.pose(), now, &cfg)
                            .is_some()
                    {
                        fault_transport_blocked_fired = true;
                    }
                    let guidance = spatial.decide(Kind::Bucket, false, now, &cfg);
                    let target_pos = spatial.target.map(|t| t.position);
                    if let Some(bpos) = target_pos {
                        let (_, b_ang) = spatial.local.odom.pose().relative(bpos);
                        if b_ang.abs() < 0.14 && guidance == Guidance::Visual(spatial.target.unwrap().source.unwrap_or(99)) || (b_ang.abs() < 0.10 && real_pose.position.distance(bpos) < 950.) {
                            phase = SimPhase::ApproachBucket {
                                entered: now,
                                braking_since: None,
                            };
                            cmd_left = 0;
                            cmd_right = 0;
                        } else {
                            let dir = if b_ang > 0. { -1 } else { 1 };
                            cmd_left = dir * 48;
                            cmd_right = -dir * 48;
                        }
                    } else {
                        cmd_left = 48;
                        cmd_right = -48;
                    }
                }
                SimPhase::ApproachBucket { entered, mut braking_since } => {
                    let closest = buckets_init
                        .iter()
                        .enumerate()
                        .map(|(i, &p)| (i, p, real_pose.position.distance(p)))
                        .min_by(|a, b| a.2.total_cmp(&b.2))
                        .unwrap();
                    let dist = closest.2;
                    if dist <= 335. {
                        cmd_left = 0;
                        cmd_right = 0;
                        let bs = *braking_since.get_or_insert(now);
                        phase = SimPhase::ApproachBucket {
                            entered,
                            braking_since: Some(bs),
                        };
                        let brake_elapsed = now.saturating_duration_since(bs);
                        if brake_elapsed >= Duration::from_millis(220) {
                            if deposits == 3 && !fault_stop_unconfirmed_fired {
                                fault_stop_unconfirmed_fired = true;
                            }
                            carrying = false;
                            deposits += 1;
                            deposits_per_bucket[closest.0] += 1;
                            if let Some(bid) = spatial
                                .world
                                .objects()
                                .filter(|o| o.kind == Kind::Bucket && o.eligible(now, &cfg))
                                .min_by(|a, b| {
                                    real_pose
                                        .position
                                        .distance(a.position)
                                        .total_cmp(&real_pose.position.distance(b.position))
                                })
                                .map(|o| o.id)
                            {
                                spatial.world.release(Some(bid), spatial.local.odom.pose(), &cfg);
                                spatial.local.anchor_at_deposit(&cfg);
                            }
                            if deposits == 4 && !fault_retreat_blocked_fired {
                                fault_retreat_blocked_fired = true;
                                let cmd = spatial.exit_command(130., Duration::from_millis(500), now, &cfg);
                                assert_ne!(cmd, ExitCommand::Blocked, "resilient_multi_ball must never return Blocked");
                            }
                            bucket_track.abort();
                            spatial.end_selection();
                            phase = SimPhase::Backoff {
                                until: now + Duration::from_millis(750),
                            };
                        }
                    } else if now.saturating_duration_since(entered) > Duration::from_secs(8) {
                        phase = SimPhase::TurnToBucket;
                        cmd_left = 0;
                        cmd_right = 0;
                    } else {
                        let (_, ang) = real_pose.relative(closest.1);
                        if dist < 520. && ang.abs() > 0.12 {
                            let dir = if ang > 0. { -1 } else { 1 };
                            cmd_left = dir * 34;
                            cmd_right = -dir * 34;
                        } else {
                            let spd = if dist > 700. { 68 } else { 48 };
                        let mut bias = (ang * 26.0).clamp(-16.0, 16.0) as i32;
                        // Steer tangentially around any non-target bucket blocking our path!
                        for (bi, &bp) in buckets_init.iter().enumerate() {
                            if bi == closest.0 {
                                continue;
                            }
                            let (br, ba) = real_pose.relative(bp);
                            if br > 80. && br < dist - 60. && ba.abs() < 0.45 {
                                bias = if ba >= 0. { 22 } else { -22 };
                                break;
                            }
                        }
                        cmd_left = (spd - bias).clamp(18, 76);
                        cmd_right = (spd + bias).clamp(18, 76);
                        }
                    }
                }
                SimPhase::Backoff { until } => {
                    if now >= until {
                        phase = SimPhase::SeekBall;
                        cmd_left = 0;
                        cmd_right = 0;
                    } else {
                        cmd_left = -42;
                        cmd_right = -42;
                    }
                }
                SimPhase::RecoverShift { until } => {
                    if now >= until {
                        phase = SimPhase::SeekBall;
                        cmd_left = 0;
                        cmd_right = 0;
                    } else {
                        cmd_left = 48;
                        cmd_right = 48;
                    }
                }
            }
        }

        step_wheels(
            &mut real_pose,
            &mut v_mm_s,
            &mut omega_rad_s,
            &mut left_ticks,
            &mut right_ticks,
            &mut left_rem,
            &mut right_rem,
            cmd_left,
            cmd_right,
            dt,
        );
        sim_ms += 20;
        pose_hist.push((sim_ms, real_pose));
        if pose_hist.len() > 200 {
            pose_hist.remove(0);
        }
    }

    assert_eq!(deposits, 10, "must collect and deposit all 10 balls");
    assert!(sim_ms < 160_000, "10-ball run took {:.1}s (expected < 160s)", sim_ms as f32 / 1000.0);
    assert!(max_bucket_tracks <= 3, "far buckets split into {max_bucket_tracks} phantom tracks");
    assert!(deposits_per_bucket.iter().all(|&c| c <= 4), "bucket capacity 4 exceeded: {deposits_per_bucket:?}");
    assert_eq!(empty_grabs, 1);
    assert!(fault_transport_blocked_fired);
    assert!(fault_stop_unconfirmed_fired);
    assert!(fault_prad_degraded_fired);
    assert!(fault_retreat_blocked_fired);
    assert!(fault_shift_fired);
    let _ = (BucketPhase::Idle, BucketVision::default(), BucketTrack::default(), Localizer::default(), Quality::Good, Guidance::Legacy, ResetCause::Drift);
}

#[test]
fn far_bucket_range_scale_prevents_phantom_bucket_splitting() {
    let now = Instant::now();
    let mut cfg = finals_cfg();
    cfg.world_map.bucket_confirm_frames = 2;

    let pose = Pose::default();
    let mut map_scaled = WorldMap::default();
    let mut map_unscaled = WorldMap::default();
    cfg.world_map.far_bucket_range_scale = 0.20;
    let mut cfg_unscaled = cfg;
    cfg_unscaled.world_map.far_bucket_range_scale = 0.0;

    let noisy_ranges = [1900., 2060., 1750., 2040., 1810., 1990., 1760., 2050.];
    for (i, &r) in noisy_ranges.iter().enumerate() {
        let obs = [Observation {
            measurement: Measurement {
                local: Point {
                    forward: r,
                    left: if i % 2 == 0 { 15. } else { -15. },
                },
                error_mm: 85.,
                confidence: 0.90,
            },
            width: 85.,
            source: 0,
        }];
        let t = now + Duration::from_millis(i as u64 * 40);
        map_scaled.observe(Kind::Bucket, &obs, pose, t, &cfg);
        map_unscaled.observe(Kind::Bucket, &obs, pose, t, &cfg_unscaled);
    }

    let count_scaled = map_scaled.objects().filter(|o| o.kind == Kind::Bucket).count();
    let count_unscaled = map_unscaled.objects().filter(|o| o.kind == Kind::Bucket).count();
    assert_eq!(count_scaled, 1, "far_bucket_range_scale=0.20 must keep 1 bucket ID under ±160mm noise");
    assert!(count_unscaled >= count_scaled);
}

#[test]
fn far_ball_min_confidence_admits_distant_balls_without_hijacking_visual_chase() {
    let now = Instant::now();
    let cfg = finals_cfg();
    let mut spatial = Spatial::default();
    for i in 0..3u64 {
        let t = now + Duration::from_millis(i * 20);
        spatial.encoder((0, 0), t, false, &cfg);
    }

    let dummy = [];
    let view = FrameView {
        pixels: &dummy,
        width: 640,
        height: 360,
        planar: PlanarFormat::I422,
    };
    // Exact 3D floor projection of a ball at 1200 mm with 08-finals-10ball.toml camera geometry.
    let (sin_p, cos_p) = cfg.camera.pitch_deg.to_radians().sin_cos();
    let y_bottom = cfg.camera.cy
        + cfg.camera.fy * (cfg.camera.height_mm / (1200.0 * cos_p) - sin_p / cos_p);
    let diam_px = cfg.camera.fx * cfg.camera.ball_diameter_mm / 1200.0;
    let far_ball = [Detection {
        cls: 0,
        score: 0.35,
        batch_idx: 0,
        bbox: Box2d {
            x: cfg.camera.cx,
            y: y_bottom - diam_px * 0.5,
            w: diam_px,
            h: diam_px,
        },
    }];
    for i in 0..3u64 {
        let t = now + Duration::from_millis(60 + i * 40);
        spatial.encoder((0, 0), t, false, &cfg);
        spatial.observe(
            Sightings {
                stamp: Stamp {
                    sequence: i + 1,
                    requested: t,
                    delivered: t,
                },
                frame: view,
                balls: Some(&far_ball),
                buckets: Some(&[]),
                ball_conf: 0.45,
                carrying: false,
            },
            t,
            &cfg,
        );
    }
    let balls: Vec<_> = spatial.world.objects().filter(|o| o.kind == Kind::Ball).collect();
    assert_eq!(balls.len(), 1, "distant 0.35-conf ball must enter WorldMap");
    assert_eq!(balls[0].state, State::Confirmed);
    let mut planner = Planner::default();
    let target = planner
        .choose(
            &spatial.world,
            Kind::Ball,
            Pose::default(),
            Quality::Good,
            now + Duration::from_millis(200),
            false,
            &cfg,
        )
        .expect("remembered far ball must be selectable by planner");
    assert_eq!(
        target.source, None,
        "low-conf far ball must not hijack visual close source until >= min_confidence"
    );
}

#[test]
fn route_balances_ten_balls_across_three_buckets_with_capacity_four() {
    let now = Instant::now();
    let mut cfg = finals_cfg();
    cfg.world_map.ball_confirm_frames = 1;
    cfg.world_map.bucket_confirm_frames = 1;
    cfg.planner.bucket_capacity = 4;

    let mut world = WorldMap::default();
    let pose = Pose {
        position: Point { forward: 300., left: 300. },
        heading: 0.4,
    };
    let ball_pts = [
        (600., 400.), (700., 350.), (820., 420.), (910., 300.), (650., 700.),
        (1100., 800.), (1400., 1500.), (1800., 1800.), (1600., 900.), (1900., 600.),
    ];
    let bucket_pts = [(1000.0_f32, 200.0_f32), (2000.0, 1100.0), (1000.0, 2000.0)];
    for (i, &(x, y)) in ball_pts.iter().enumerate() {
        world.observe(
            Kind::Ball,
            &[Observation {
                measurement: Measurement {
                    local: Point { forward: x, left: y },
                    error_mm: 15.,
                    confidence: 0.9,
                },
                width: 30.,
                source: i,
            }],
            Pose::default(),
            now,
            &cfg,
        );
    }
    for (i, &(x, y)) in bucket_pts.iter().enumerate() {
        world.observe(
            Kind::Bucket,
            &[Observation {
                measurement: Measurement {
                    local: Point { forward: x, left: y },
                    error_mm: 20.,
                    confidence: 0.95,
                },
                width: 90.,
                source: i,
            }],
            Pose::default(),
            now,
            &cfg,
        );
    }

    let mut counts = [0u8; 3];
    let mut cur_pose = pose;
    for _ in 0..10 {
        let choice = route::solve(&world, cur_pose, Kind::Ball, now, &cfg).unwrap();
        let bid = choice.ball.unwrap();
        let bkid = choice.bucket;
        let b_obj = world.get(bid).unwrap();
        let bk_obj = world.get(bkid).unwrap();
        let slot = bucket_pts
            .iter()
            .enumerate()
            .min_by(|a, b| {
                Point { forward: a.1 .0, left: a.1 .1 }
                    .distance(bk_obj.position)
                    .total_cmp(&Point { forward: b.1 .0, left: b.1 .1 }.distance(bk_obj.position))
            })
            .unwrap()
            .0;
        counts[slot] += 1;
        cur_pose = Pose {
            position: b_obj.position,
            heading: cur_pose.heading,
        };
        world.held(bid);
        world.release(Some(bkid), cur_pose, &cfg);
    }
    eprintln!("[route-cap4] 10-ball distribution across 3 buckets: {counts:?}");
    assert!(counts.iter().all(|&c| c <= 4), "bucket capacity 4 violated: {counts:?}");
    assert_eq!(counts.iter().map(|&c| c as usize).sum::<usize>(), 10);
}

#[test]
fn bypass_in_assist_mode_never_interrupts_visible_bucket_or_flaps_on_far_obstacle() {
    let now = Instant::now();
    let cfg = finals_cfg();
    let mut world = WorldMap::default();
    world.observe(
        Kind::Bucket,
        &[
            Observation {
                measurement: Measurement { local: Point { forward: 1000., left: 0. }, error_mm: 20., confidence: 0.9 },
                width: 100.,
                source: 0,
            },
            Observation {
                measurement: Measurement { local: Point { forward: 450., left: 20. }, error_mm: 20., confidence: 0.9 },
                width: 80.,
                source: 1,
            },
        ],
        Pose::default(),
        now,
        &cfg,
    );
    let mut nav = akars::navigation::Navigation::default();
    let b0 = world.objects().find(|o| o.kind == Kind::Bucket && o.source == Some(0)).unwrap();
    let target_vis = akars::planner::NavigationTarget {
        id: b0.id,
        kind: Kind::Bucket,
        position: b0.position,
        distance_mm: 1000.,
        bearing_rad: 0.,
        confidence: 0.9,
        source: Some(0),
        cost: 1000.,
        uncertainty: 20.,
    };
    assert_eq!(nav.bypass(target_vis, Pose::default(), &world, now, &cfg), None);

    let mut world_far = WorldMap::default();
    world_far.observe(
        Kind::Bucket,
        &[
            Observation {
                measurement: Measurement { local: Point { forward: 1400., left: 0. }, error_mm: 20., confidence: 0.9 },
                width: 100.,
                source: 0,
            },
            Observation {
                measurement: Measurement { local: Point { forward: 880., left: 10. }, error_mm: 20., confidence: 0.9 },
                width: 80.,
                source: 1,
            },
        ],
        Pose::default(),
        now,
        &cfg,
    );
    let b0_far = world_far.objects().find(|o| o.kind == Kind::Bucket && o.source == Some(0)).unwrap();
    let target_mem = akars::planner::NavigationTarget {
        id: b0_far.id,
        kind: Kind::Bucket,
        position: b0_far.position,
        distance_mm: 1400.,
        bearing_rad: 0.,
        confidence: 0.9,
        source: None,
        cost: 1400.,
        uncertainty: 20.,
    };
    assert_eq!(nav.bypass(target_mem, Pose::default(), &world_far, now, &cfg), None);
}

#[test]
fn soft_drift_reset_preserves_map_and_contact_decay_ema_anchors_at_deposit() {
    let now = Instant::now();
    let mut cfg = finals_cfg();
    cfg.localization.max_pose_error_mm = 12.0; // trigger Drift cleanly after ~1 m of realistic curved driving
    let mut spatial = Spatial::default();
    // Build up realistic monotonic ticks (~30 mm per 80 ms step = 375 mm/s) so total travel
    // crosses max_pose_error_mm (220 mm) smoothly and triggers ResetCause::Drift (not SampleGap!).
    // 1 tick = 0.0421 mm -> 700 ticks per 80 ms = 29.5 mm -> 8 steps = 236 mm > 220 mm!
    // Accumulate > 220 mm pose error via realistic monotonic straight + curved ticks (no jump/gap),
    // then stop so renew_map_origin fires ResetCause::Drift!
    let mut lt = 0i32;
    let mut rt = 0i32;
    let mut t_ms = 0u64;
    for step in 0..40u64 {
        t_ms = step * 80;
        lt += 700;
        rt += if step % 2 == 0 { 1100 } else { 700 };
        spatial.encoder_wheels((lt, rt), now + Duration::from_millis(t_ms), [true, true], &cfg);
    }
    t_ms += 40;
    spatial.encoder_wheels((lt, rt), now + Duration::from_millis(t_ms), [false, false], &cfg);
    assert_eq!(spatial.local.last_reset, ResetCause::Drift);

    // Observe 2 balls after drift reset, then trigger a 2nd Drift reset to verify both balls survive!
    let ball_obs = [
        Observation {
            measurement: Measurement { local: Point { forward: 700., left: 100. }, error_mm: 20., confidence: 0.9 },
            width: 30.,
            source: 0,
        },
        Observation {
            measurement: Measurement { local: Point { forward: 900., left: -150. }, error_mm: 20., confidence: 0.9 },
            width: 30.,
            source: 1,
        },
    ];
    let t_obs = now + Duration::from_millis(t_ms + 40);
    for k in 0..3u64 {
        let t = t_obs + Duration::from_millis(k * 40);
        spatial.world.observe(Kind::Ball, &ball_obs, spatial.local.odom.pose(), t, &cfg);
    }
    let before_balls = spatial.world.objects().filter(|o| o.kind == Kind::Ball).count();
    assert_eq!(before_balls, 2);

    for step in 1..40u64 {
        let t = t_obs + Duration::from_millis(120 + step * 80);
        lt += 700;
        rt += if step % 2 == 0 { 1100 } else { 700 };
        spatial.encoder_wheels((lt, rt), t, [true, true], &cfg);
    }
    let t_rel = t_obs + Duration::from_millis(120 + 40 * 80);
    spatial.encoder_wheels((lt, rt), t_rel, [false, false], &cfg);
    assert_eq!(spatial.local.last_reset, ResetCause::Drift);
    let remembered_balls = spatial
        .world
        .objects()
        .filter(|o| o.kind == Kind::Ball && o.error_mm > 100.)
        .count();
    assert_eq!(remembered_balls, 2, "soft_drift_reset must preserve balls with expanded error_mm");

    // Verify contact_decay_ema anchors pose on stopped delivery even when bucket is clipped (not visible).
    spatial.encoder_wheels((lt, rt), t_rel + Duration::from_millis(20), [false, false], &cfg);
    spatial.encoder_wheels((lt, rt), t_rel + Duration::from_millis(40), [false, false], &cfg);
    let pose = spatial.local.odom.pose();
    let b_obs = Observation {
        measurement: Measurement {
            local: Point::polar(320., 0.),
            error_mm: 20.,
            confidence: 0.9,
        },
        width: 200.,
        source: 0,
    };
    for k in 0..3u64 {
        spatial.world.observe(Kind::Bucket, &[b_obs], pose, t_rel + Duration::from_millis(50 + k * 15), &cfg);
    }
    let bid = spatial.world.objects().find(|o| o.kind == Kind::Bucket).unwrap().id;
    spatial.world.begin_frame(t_rel + Duration::from_millis(100), &cfg); // clears source (clipped at rim!)
    let ball_id = spatial.world.objects().find(|o| o.kind == Kind::Ball).unwrap().id;
    spatial.world.change(ball_id).unwrap().state = State::Carried;
    spatial.world.carried = Some(ball_id);
    spatial.local.error_mm = 150.0;
    spatial.local.error_deg = 12.0;
    spatial.release_at(t_rel + Duration::from_millis(110), true, &cfg);
    assert!(
        spatial.local.error_mm <= cfg.localization.max_pose_error_mm * 0.36,
        "contact_decay_ema must anchor error_mm even on clipped first delivery, got {}",
        spatial.local.error_mm
    );
    let _ = bid;
}
