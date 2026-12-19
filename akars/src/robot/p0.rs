//! P0 has a single live target. The map can suggest a search direction,
//! never a motor command or a substitute frame during visual approach.
use super::{BucketPhase, Guidance, Motor, RobotState, Spatial};
use crate::{
    bucket::ApproachFeedback,
    config::{BucketConfig, Config},
    frame_feed::Stamp,
    odometry::Alignment,
};
use std::{
    fs::File,
    io::{self, BufWriter, Write},
    time::{Duration, Instant},
};

pub(super) fn visual_control(spatial: &mut Spatial, proposed: Guidance) -> bool {
    if matches!(
        spatial.alignment,
        Alignment::StaleImage | Alignment::FutureImage
    ) {
        // reject_frame has already invalidated this image.
        return false;
    }
    spatial.reason = match proposed {
        Guidance::Hold => "p0_ignore_hold",
        Guidance::Rotate(_) => "p0_direction_hint",
        Guidance::Search => "p0_visual_search",
        _ => "p0_visual",
    };
    spatial.guidance = Guidance::Legacy;
    true
}

// Right wheel travelling farther means that the left wheel is lagging.
// Raise only the lagging side by at most two command units. Keep the stock
// distance predictor, timeout, travel limit and both final stop checks.
pub(super) fn wheel_trim(right_minus_left: f32, remaining: f32, v: f32) -> i32 {
    if !right_minus_left.is_finite()
        || !remaining.is_finite()
        || remaining <= 2.
        || !(5.0..=85.0).contains(&v)
        || right_minus_left.abs() < 0.55
    {
        return 0;
    }
    if right_minus_left > 0. {
        2
    } else {
        -2
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Mode {
    Base,
    Pickup,
    Bucket,
}

#[derive(Clone, Copy, Default)]
struct Request {
    kind: &'static str,
    event: &'static str,
    goal: f32,
    measured: f32,
    predicted: f32,
    base: Option<(i32, i32)>,
    drive: Option<(i32, i32)>,
    area: Option<f32>,
    off: Option<i32>,
}
struct Sample {
    us: u64,
    sequence: u64,
    sampled: Option<u64>,
    delivered: Option<u64>,
    ticks: Option<(i32, i32)>,
    pwm: Option<(i16, i16)>,
    v: f32,
    omega: f32,
    healthy: bool,
    epoch: u32,
    req: Request,
}
pub(crate) struct Trial {
    mode: Mode,
    pub(super) start: Instant,
    pub(crate) frame: Option<Stamp>,
    file: File,
    rows: Vec<Sample>,
    lost: u32,
    bucket: Option<Request>,
    high_water: f32,
}

// (cruise, ball area, red area, lookahead ms). Retain the 85 trial's
// near-field timing and increase the distance available to slow down.
pub(crate) const SPEED_TRIALS: [(i32, f32, f32, u64); 5] = [
    (80, 0.018, 0.16, 80),
    (85, 0.015, 0.13, 100),
    (90, 0.013, 0.115, 100),
    (95, 0.0118, 0.10, 100),
    (100, 0.0108, 0.085, 100),
];

impl Trial {
    pub(super) fn open(cfg: &Config, limit: Option<u8>) -> io::Result<Option<Box<Self>>> {
        let Some(tag) = std::env::var_os("AKARS_P0_TRIAL") else {
            return Ok(None);
        };
        let invalid = || {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "P0 single-deposit trial with a new trace path required",
            )
        };
        let mode = match tag.to_str() {
            Some("base") => Mode::Base,
            Some("pickup") => Mode::Pickup,
            Some("bucket") => Mode::Bucket,
            _ => return Err(invalid()),
        };
        if !cfg.p0_visual()
            || limit != Some(1)
            || cfg.navigation.scan_speed <= 0
            || !cfg.bucket.instant_stop_release
            || cfg.bucket.instant_brake_confirm
            || cfg.bucket.confirm_frames < 3
            || cfg.bucket.stop_confirm_timeout_ms == 0
            || !cfg.arm.verify_after_close
            || !(0.48..=0.52).contains(&cfg.bucket.area_brake)
            || cfg.bucket.area_deposit < 0.90
            || cfg.bucket.brake_speed != 20
            || cfg.chassis.chase_speed_near != 20
            || !(600.0..=900.0).contains(&cfg.chassis.brake_decel_mm_s2)
        {
            return Err(invalid());
        }
        if cfg.chassis.chase_speed_far >= 80 || cfg.bucket.approach_speed >= 80 {
            let c = cfg.chassis;
            let b = cfg.bucket;
            if mode != Mode::Base
                || c.chase_speed_far != b.approach_speed
                || !c.smooth_approach
                || !b.predictive_approach
                || cfg.motor.speed_scale != 80
                || cfg.motor.min_speed != 18
                || c.brake_decel_mm_s2 > 799.
                || std::env::var("AKARS_P0_REVIEW").as_deref() != Ok("1")
            {
                return Err(invalid());
            }
            let (_, ball, bucket, lead) = SPEED_TRIALS
                .into_iter()
                .find(|t| t.0 == c.chase_speed_far)
                .ok_or_else(invalid)?;
            if c.chase_far_area != ball
                || b.cruise_end_area != bucket
                || c.brake_lookahead_ms != lead
            {
                return Err(invalid());
            }
            eprintln!(
                "[p0-speed] speed={} ball_area={ball} bucket_area={bucket} lookahead_ms={lead}",
                c.chase_speed_far
            );
        }
        let path = std::env::var_os("AKARS_P0_MOTION").ok_or_else(invalid)?;
        let file = File::create_new(path)?;
        eprintln!(
            "[p0] trial={mode:?} pickup={} bucket={}",
            mode == Mode::Pickup,
            mode == Mode::Bucket
        );
        Ok(Some(Box::new(Self {
            mode,
            start: Instant::now(),
            frame: None,
            file,
            rows: Vec::with_capacity(4096),
            lost: 0,
            bucket: None,
            high_water: 0.,
        })))
    }
    pub(super) fn pickup(&self) -> bool {
        self.mode == Mode::Pickup
    }
    pub(crate) fn predictive_brake(&mut self, area: f32, off: i32, stop_mm: f32) {
        self.high_water = self.high_water.max(area);
        self.bucket = Some(Request {
            kind: "bucket",
            event: "predictive_brake",
            area: Some(area),
            off: Some(off),
            predicted: stop_mm,
            ..Default::default()
        });
    }
    fn export(&self) -> io::Result<()> {
        let mut out = BufWriter::new(&self.file);
        writeln!(out,"us,seq,encoder_us,delivered_us,kind,event,goal,measured,predicted,base_left,base_right,cmd_left,cmd_right,pwm_left,pwm_right,left_ticks,right_ticks,v_mm_s,omega_rad_s,healthy,epoch,bucket_area,offset_px")?;
        fn cell<T: ToString>(v: Option<T>) -> String {
            v.map(|x| x.to_string()).unwrap_or_default()
        }
        for r in &self.rows {
            let q = r.req;
            writeln!(out,"{},{},{},{},{},{},{:.6},{:.6},{:.6},{},{},{},{},{},{},{},{},{:.3},{:.5},{},{},{},{}",
                r.us,r.sequence,cell(r.sampled),cell(r.delivered),q.kind,q.event,q.goal,q.measured,q.predicted,
                cell(q.base.map(|v|v.0)),cell(q.base.map(|v|v.1)),cell(q.drive.map(|v|v.0)),cell(q.drive.map(|v|v.1)),
                cell(r.pwm.map(|v|v.0)),cell(r.pwm.map(|v|v.1)),cell(r.ticks.map(|v|v.0)),cell(r.ticks.map(|v|v.1)),
                r.v,r.omega,r.healthy as u8,r.epoch,cell(q.area),cell(q.off))?;
        }
        out.flush()
    }
    pub(super) fn finish(&self) {
        match self.export() {
            Ok(()) => eprintln!("[p0] motion_rows={} lost={}", self.rows.len(), self.lost),
            Err(e) => eprintln!("[p0] motion write failed {e}"),
        }
    }
}
fn record(motor: &mut Motor, robot: &RobotState, req: Request) {
    let pwm = motor.last_sent_pwm();
    let healthy = motor.encoder_healthy();
    let Some(t) = &mut motor.p0_trial else { return };
    if t.rows.len() >= t.rows.capacity() {
        t.lost += 1;
        return;
    }
    let Some(frame) = t.frame else {
        t.lost += 1;
        return;
    };
    let us = |i: Instant| i.saturating_duration_since(t.start).as_micros() as u64;
    let odom = robot.spatial.local.odom;
    t.rows.push(Sample {
        us: us(Instant::now()),
        sequence: frame.sequence,
        sampled: motor.encoder_sample_time.map(us),
        delivered: Some(us(frame.delivered)),
        ticks: motor.last_encoder_ticks,
        pwm,
        v: odom.v_mm_s,
        omega: odom.omega_rad_s,
        healthy,
        epoch: robot.spatial.local.resets,
        req,
    });
}

pub(super) struct Correction {
    kind: &'static str,
    goal: f32,
    speed: i32,
}
impl Correction {
    pub(super) fn new(speed: i32, turn: bool, goal: f32, arc: bool) -> Self {
        Self {
            kind: if arc {
                "arc"
            } else if turn {
                "align"
            } else if speed > 0 {
                "creep"
            } else {
                "retreat"
            },
            speed,
            goal,
        }
    }
    pub(super) fn record(
        &self,
        motor: &mut Motor,
        robot: &RobotState,
        event: &'static str,
        measured: f32,
        predicted: f32,
        drive: Option<(i32, i32)>,
    ) {
        if motor.p0_trial.is_none() {
            return;
        }
        record(
            motor,
            robot,
            Request {
                kind: self.kind,
                event,
                goal: self.goal,
                measured,
                predicted,
                drive,
                base: drive.map(|v| {
                    if self.kind == "align" {
                        v
                    } else {
                        (self.speed, self.speed)
                    }
                }),
                ..Default::default()
            },
        );
    }
}

// Only the initial part of the slow zone can receive additional torque.
// The 0.50 -> 0.70 interval covered 53/56 mm on the two recorded runs.
// At the endpoints we observed ~112 and ~56 mm to release. Require the
// predicted stopping distance (including latency) to stay below 90 / 41 mm.
// This empirical bound is not a metric range measurement from the image.
fn bucket_boost(area: f32, peak: f32, off: i32, half: i32, feedback: Option<(f32, f32)>) -> i32 {
    let Some((v, stop)) = feedback else { return 0 };
    if !(0.50..0.70).contains(&area)
        || !(0.50..0.70).contains(&peak)
        || off.unsigned_abs() > (half.max(1) / 6) as u32
        || !(0.0..280.).contains(&v)
        || !(0.0..(90. - 245. * (peak - 0.50))).contains(&stop)
    {
        return 0;
    }
    let u = ((0.70 - peak) / 0.20).clamp(0., 1.);
    let target = 145. + 130. * u;
    let delta = (3. + (target - v) / 14.).clamp(0., 6.);
    (delta * u.sqrt()).round() as i32
}

pub(crate) fn bucket_command(
    motor: &mut Motor,
    base: (i32, i32),
    area: f32,
    off: i32,
    half: i32,
    cfg: &BucketConfig,
    feedback: Option<ApproachFeedback>,
) -> (i32, i32) {
    let healthy = motor.encoder_healthy();
    let Some(t) = &mut motor.p0_trial else {
        return base;
    };
    t.high_water = t.high_water.max(area);
    let valid = healthy
        && motor
            .encoder_sample_time
            .is_some_and(|time| time.elapsed() <= Duration::from_millis(85))
        && t.frame
            .is_some_and(|s| s.delivered.elapsed() <= Duration::from_millis(80));
    let boost = if t.mode == Mode::Bucket && valid && area >= cfg.area_brake {
        // Only test extra torque if the shared controller has headroom.
        // Never counteract a predictive slowdown or exceed the trial ceiling.
        let (nominal, budget) = crate::bucket::return_curve(t.high_water, cfg);
        let speed = (base.0 + base.1) / 2;
        let allowed = feedback
            .filter(|fb| speed >= nominal.round() as i32 && fb.stop_mm < 0.8 * budget)
            .map(|fb| (fb.speed, fb.stop_mm));
        bucket_boost(area, t.high_water, off, half, allowed)
            .min((cfg.brake_speed + 6 - speed).max(0))
    } else {
        0
    };
    let cmd = (base.0 + boost, base.1 + boost);
    t.bucket = Some(Request {
        kind: "bucket",
        event: if boost > 0 { "boost" } else { "approach" },
        base: Some(base),
        drive: Some(cmd),
        area: Some(area),
        off: Some(off),
        predicted: feedback.map_or(0., |v| v.stop_mm),
        ..Default::default()
    });
    cmd
}

pub(super) fn record_bucket(
    motor: &mut Motor,
    robot: &RobotState,
    phase: BucketPhase,
    guided: bool,
) {
    let Some(t) = &mut motor.p0_trial else { return };
    let req = t.bucket.take().unwrap_or_else(|| Request {
        kind: "bucket",
        event: if guided {
            "guard"
        } else if matches!(robot.bucket.phase(), BucketPhase::DepositRelease { .. }) {
            "release"
        } else if matches!(phase, BucketPhase::Braking { .. }) {
            "stop_check"
        } else if matches!(phase, BucketPhase::Find) {
            "find"
        } else {
            "hold_or_align"
        },
        area: robot.bucket.last_area(),
        ..Default::default()
    });
    if req.area.is_some_and(|x| x >= 0.70) || matches!(phase, BucketPhase::Braking { .. }) {
        t.high_water = 1.;
    }
    record(motor, robot, req);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        arm::Arm,
        detector::{Box2d, Detection},
        geometry::Kind,
        odometry::Quality,
    };
    fn cfg() -> Config {
        toml::from_str(include_str!("../../profiles/06-p0.toml")).unwrap()
    }

    #[test]
    fn speed_trials_reach_cruise_then_taper_before_the_original_pickup_zone() {
        let base = cfg();
        let command = |area, c: &Config| {
            super::super::approach_speed_with_cfg(area, c)
                .min(super::super::field::approach_limit(area, c))
        };
        let mut reference = base;
        reference.chassis.chase_speed_far = 85;
        reference.chassis.chase_far_area = 0.015;
        for (speed, end, _, _) in SPEED_TRIALS {
            let mut trial = base;
            trial.chassis.chase_speed_far = speed;
            trial.chassis.chase_far_area = end;
            assert_eq!(command(end, &trial), speed);
            assert!(command(0.03, &trial) <= 70);
            let mut previous = speed;
            for i in 1..=380 {
                let area = i as f32 / 1000.;
                let requested = command(area, &trial);
                assert!(requested <= previous);
                if speed >= 90 && area >= 0.03 {
                    assert!(requested <= command(area, &reference));
                }
                if area >= 0.12 {
                    assert!(requested <= command(area, &base));
                }
                previous = requested;
            }
            assert_eq!(previous, 0);
        }
    }

    #[test]
    fn p0_arbitration_never_forwards_map_brakes_or_swallows_live_frames() {
        let mut conf = cfg();
        assert!(conf.p0_visual());
        conf.bucket.stop_after_deposit = false;
        assert!(!conf.p0_visual());
        conf.bucket.stop_after_deposit = true;
        conf.world_map.dual_red_buckets = true;
        assert!(!conf.p0_visual());
        let mut s = Spatial::default();
        for cmd in [
            Guidance::Hold,
            Guidance::Rotate(-30),
            Guidance::Search,
            Guidance::Visual(4),
        ] {
            s.guidance = cmd;
            assert!(visual_control(&mut s, cmd));
            assert_eq!(s.guidance, Guidance::Legacy);
        }
        for why in [Alignment::StaleImage, Alignment::FutureImage] {
            s.reject_frame(why, Instant::now(), &cfg());
            assert!(!visual_control(&mut s, Guidance::Hold));
            assert_eq!(s.guidance, Guidance::Hold);
        }
    }
    #[test]
    fn p0_passes_five_rejected_ball_boxes_to_live_track_without_brake() {
        let conf = cfg();
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        let mut prev = Some(-25);
        for &(x, y, w, h) in &[
            (284.0, 190.3, 40.2, 35.4),
            (311.3, 191.7, 49.3, 38.2),
            (252.9, 190.6, 45.8, 37.2),
            (281.3, 191.6, 49.3, 39.5),
            (292.0, 190.5, 44.1, 38.2),
        ] {
            let bbox = Box2d { x, y, w, h };
            assert!(conf
                .camera
                .map_measurement(Kind::Ball, bbox, 640, 360, 0.8)
                .is_none());
            robot.spatial.alignment = Alignment::Ok;
            robot.spatial.quality = Quality::Good;
            let d = [Detection {
                bbox,
                score: 0.8,
                ..Default::default()
            }];
            crate::commands::take();
            let (chosen, handled) = super::super::guide_ball(
                &mut robot,
                &mut motor,
                &mut arm,
                &d,
                640,
                360,
                false,
                Instant::now(),
                &mut prev,
                &conf,
            );
            assert!(!handled);
            assert_eq!(chosen.len(), 1);
            assert_eq!(prev, Some(-25));
            assert!(crate::commands::take().is_empty());
        }
    }
    #[test]
    fn p0_brake_on_lost_ball_and_stale_bucket_is_retained() {
        let c = cfg();
        crate::config::with_test_config(c, || {
            let mut robot = RobotState::default();
            let mut motor = Motor::mock();
            let mut arm = Arm::mock();
            robot.track.last = Some(Box2d {
                x: 250.,
                y: 190.,
                w: 43.,
                h: 43.,
            });
            motor.drive(24, 24);
            super::super::handle_detections(&[], 640, 360, None, &mut robot, &mut motor, &mut arm);
            assert!(!motor.is_commanding_motion());
            motor.drive(24, 24);
            robot.spatial.alignment = Alignment::StaleImage;
            assert!(super::super::guide_bucket(
                &mut robot,
                &mut motor,
                &[],
                true,
                Instant::now(),
                &c
            ));
            assert!(!motor.is_commanding_motion());
        })
    }
    #[test]
    fn p0_trim_is_symmetric_and_inactive_near_stop() {
        assert_eq!(wheel_trim(1.8, 8., 37.), 2);
        assert_eq!(wheel_trim(-1.8, 8., 37.), -2);
        for (d, r, v) in [
            (0.4, 8., 44.),
            (1., 1.9, 44.),
            (1., 7., 96.),
            (f32::NAN, 4., 5.),
        ] {
            assert_eq!(wheel_trim(d, r, v), 0);
        }
    }
    #[test]
    fn p0_bucket_cap_replays_entry_and_disables_after_threshold() {
        for (area, v) in [(0.509, 260.1), (0.525, 241.2)] {
            let stop = v * 0.12 + v * v / (2. * 799.);
            assert!((1..=6).contains(&bucket_boost(area, area, 22, 320, Some((v, stop)))));
        }
        for (area, peak, off, fb) in [
            (0.50, 0.50, 0, None),
            (0.57, 0.57, 66, Some((20., 4.))),
            (0.55, 0.71, 0, Some((20., 4.))),
            (0.91, 0.91, 0, Some((24., 4.))),
            (0.50, 0.50, 0, Some((270., 95.))),
            (0.5, 0.5, 0, Some((f32::NAN, 4.))),
        ] {
            assert_eq!(bucket_boost(area, peak, off, 320, fb), 0);
        }
    }
}
