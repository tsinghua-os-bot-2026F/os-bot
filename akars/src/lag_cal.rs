//! Bounded, supervised rotation for frame/encoder clock calibration.
//! Only the worker owns UART1. It also brakes if capture or the SSH heartbeat stops.
use crate::{
    camera::UsbCamera,
    config::{self, BucketColor, BucketVisionMode},
    motor::{Motor, MotorConfig},
    navigation::{Sightings, Spatial},
    odometry::{Alignment, Quality},
    robot::{observe_with, stop_requested, ObservationLink},
    tpu::{open_model, InferenceConfig},
};
use std::{
    io::{self, Read},
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, RecvTimeoutError, Sender},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

type Counts = (i32, i32);
type Reading = (Counts, Instant);
const MAX_TIME: Duration = Duration::from_secs(24);
const FRAME_TIMEOUT: Duration = Duration::from_millis(155);
const HEARTBEAT_TIMEOUT: Duration = Duration::from_millis(400);
const SEGMENTS: usize = 11;
const START_TOLERANCE_PX: i32 = 46;
const RETURN_TOLERANCE_PX: i32 = 65;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sweep {
    Left,
    Right,
    Verify,
}

impl Sweep {
    // 42.64 raw ticks per wheel per degree. Both raw counts increase on a left turn.
    fn target(self, leg: usize) -> i64 {
        if leg == SEGMENTS - 1 {
            return 0;
        }
        let amplitude = match self {
            Self::Verify => [410, 500, 460, 430, 485][leg % 5],
            _ => 480,
        };
        if leg.is_multiple_of(2) ^ (self == Self::Right) {
            amplitude
        } else {
            -amplitude
        }
    }
}

fn check(ok: bool, message: &'static str) -> io::Result<()> {
    if ok {
        Ok(())
    } else {
        Err(io::Error::other(message))
    }
}

fn relative(a: Counts, b: Counts) -> [i64; 2] {
    [
        i64::from(b.0.wrapping_sub(a.0)),
        i64::from(b.1.wrapping_sub(a.1)),
    ]
}

#[derive(Debug, PartialEq)]
enum Action {
    Wait,
    Drive(i32),
    Brake,
    Done,
}

struct Turns {
    sweep: Sweep,
    origin: Counts,
    prev: Counts,
    last: Instant,
    leg: usize,
    drive_start: Option<Instant>,
    direction: i64,
    peak: [i64; 2],
    progress: [Instant; 2],
    anchor: Counts,
    stable: Instant,
    brake: Instant,
    coast: f64,
}

impl Turns {
    fn new(sweep: Sweep, ticks: Counts, now: Instant) -> Self {
        Self {
            sweep,
            origin: ticks,
            prev: ticks,
            last: now,
            leg: 0,
            drive_start: None,
            direction: 0,
            peak: [0; 2],
            progress: [now; 2],
            anchor: ticks,
            stable: now,
            brake: now,
            coast: 0.,
        }
    }

    fn update(&mut self, ticks: Counts, now: Instant) -> io::Result<Action> {
        let dt = now.saturating_duration_since(self.last);
        check(
            !dt.is_zero() && dt <= Duration::from_millis(100),
            "encoder clock gap",
        )?;
        let step = relative(self.prev, ticks);
        let [left, right] = relative(self.origin, ticks);
        let pos = (left + right) / 2;
        check(
            left.abs().max(right.abs()) <= 880 && pos.abs() <= 780,
            "turn exceeded travel bound",
        )?;
        check(
            (left - right).abs() <= 650,
            "excess translation or wheel slip",
        )?;
        check(
            step.iter()
                .all(|v| v.abs() <= 35 + (dt.as_millis() as i64) * 6),
            "encoder jump",
        )?;
        self.last = now;
        self.prev = ticks;
        if let Some(start) = self.drive_start {
            check(
                now.duration_since(start) < Duration::from_millis(1150),
                "turn timed out",
            )?;
            let travel = relative(self.anchor, ticks).map(|v| v * self.direction);
            check(
                (travel[0] - travel[1]).abs() <= 320,
                "single turn wheel imbalance",
            )?;
            for (i, v) in travel.into_iter().enumerate() {
                check(v >= self.peak[i] - 25, "wheel reversed")?;
                if v >= self.peak[i] + 5 {
                    self.peak[i] = v;
                    self.progress[i] = now;
                }
                check(
                    now.duration_since(self.progress[i]) < Duration::from_millis(230),
                    "wheel stalled",
                )?;
            }
            // 28 PWM measured ~65 deg/s and ~5.5 deg coast. Use the actual
            // approach speed to anticipate coast, without commanding reverse.
            let advance = (step[0] + step[1]) * self.direction;
            let rate = advance as f64 * 0.5 / dt.as_secs_f64();
            self.coast = (self.coast * 0.62 + rate * 0.38 * 0.082).clamp(0., 255.);
            let remaining = (self.sweep.target(self.leg) - pos) * self.direction;
            if remaining <= self.coast.round() as i64 {
                self.drive_start = None;
                self.leg += 1;
                self.anchor = ticks;
                self.stable = now;
                self.brake = now;
                return Ok(Action::Brake);
            }
        } else {
            check(
                now.duration_since(self.brake) < Duration::from_millis(1050),
                "wheel did not settle",
            )?;
            if relative(self.anchor, ticks).iter().any(|v| v.abs() > 3) {
                self.stable = now;
                self.anchor = ticks;
            }
            if now.duration_since(self.stable) < Duration::from_millis(170)
                || now.duration_since(self.brake) < Duration::from_millis(330)
            {
                return Ok(Action::Wait);
            }
            if self.leg == SEGMENTS {
                check(pos.abs() <= 200, "failed to return near center")?;
                return Ok(Action::Done);
            }
            if self.leg == 0 {
                check(
                    left.abs().max(right.abs()) <= 8,
                    "vehicle moved before calibration",
                )?;
            }
            let remaining = self.sweep.target(self.leg) - pos;
            check(remaining.abs() >= 180, "unexpected start position")?;
            self.direction = remaining.signum();
            self.drive_start = Some(now);
            self.progress = [now; 2];
            self.peak = [0; 2];
            self.coast = 0.;
            self.anchor = ticks;
        }
        // With speed_scale=50 and min_speed=1, ±56 commands ±28 PWM.
        Ok(Action::Drive(56 * self.direction as i32))
    }
}

#[derive(Default)]
struct Heartbeat {
    live: AtomicBool,
    closed: AtomicBool,
}

impl Heartbeat {
    fn listen() -> io::Result<Arc<Self>> {
        let link = Arc::new(Self::default());
        let state = link.clone();
        thread::Builder::new()
            .name("lag-link".into())
            .spawn(move || {
                let mut stdin = io::stdin().lock();
                let mut buf = [0u8; 256];
                while let Ok(n) = stdin.read(&mut buf) {
                    if n == 0 || buf[..n].iter().any(|b| *b != b'+') {
                        break;
                    }
                    state.live.store(true, Ordering::Release);
                }
                state.closed.store(true, Ordering::Release);
            })?;
        Ok(link)
    }

    fn verify(&self, now: Instant, last: &mut Option<Instant>) -> io::Result<()> {
        if self.live.swap(false, Ordering::AcqRel) {
            *last = Some(now);
        }
        check(
            !self.closed.load(Ordering::Acquire)
                && last.is_some_and(|t| now.duration_since(t) < HEARTBEAT_TIMEOUT),
            "missing wired heartbeat",
        )
    }
}

enum Request {
    Read,
    Visible,
    Stop,
}
struct Link {
    requests: Sender<Request>,
    responses: Receiver<Reading>,
    ready: bool,
    count: usize,
    done: Arc<AtomicBool>,
    complete: bool,
    initial: Option<Counts>,
    center: i32,
    cx: i32,
    manual_reset: bool,
}

fn needs_reposition(start: i32, end: i32, manual_reset: bool) -> io::Result<bool> {
    let drift = start.abs_diff(end);
    if drift <= RETURN_TOLERANCE_PX as u32 {
        return Ok(false);
    }
    if manual_reset && drift <= 2 * START_TOLERANCE_PX as u32 {
        return Ok(true);
    }
    Err(io::Error::other(format!(
        "bucket did not return near center: start_px={start} end_px={end} drift_px={drift}"
    )))
}

fn target(input: &Sightings<'_>) -> io::Result<i32> {
    let [bucket] = input.buckets.unwrap_or_default() else {
        return Err(io::Error::other("expected one red bucket"));
    };
    check(
        input.frame.width == 640
            && input.frame.height == 360
            && (98..=206).contains(&bucket.w)
            && (85..=270).contains(&bucket.h)
            && bucket.x >= 10
            && bucket.x + bucket.w <= 630
            && bucket.y > 2
            && bucket.y + bucket.h < 358,
        "unexpected target size, crop or camera mode",
    )?;
    Ok(bucket.cx)
}

impl ObservationLink for Link {
    fn read(&mut self) -> io::Result<Reading> {
        self.requests
            .send(Request::Read)
            .map_err(|_| io::Error::other("motor worker stopped"))?;
        self.responses
            .recv_timeout(Duration::from_millis(150))
            .map_err(|_| io::Error::other("motor worker unavailable"))
    }

    fn frame(
        &mut self,
        input: &Sightings<'_>,
        spatial: &Spatial,
        ticks: Counts,
    ) -> io::Result<bool> {
        check(
            !stop_requested()
                && spatial.local.resets == 0
                && spatial.quality == Quality::Good
                && spatial.alignment == Alignment::Ok
                && input.stamp.requested.elapsed() < FRAME_TIMEOUT,
            "invalid pose, stale frame or cancellation",
        )?;
        let x = target(input)?;
        if !self.ready {
            let first = *self.initial.get_or_insert(ticks);
            if self.count == 0 {
                self.center = x;
            }
            let delta = relative(first, ticks);
            if delta.iter().any(|value| value.abs() > 4)
                || (x - self.cx).abs() > START_TOLERANCE_PX
                || (x - self.center).abs() > 6
            {
                return Err(io::Error::other(format!(
                    "start with wheels still and bucket centered: cx={x} goal={} first_px={} tick_delta={delta:?}",
                    self.cx, self.center
                )));
            }
            self.count += 1;
            self.ready = self.count >= 14;
        }
        if self.ready {
            if self.done.load(Ordering::Acquire) {
                let reposition = needs_reposition(self.center, x, self.manual_reset)?;
                let label = if reposition {
                    "reposition_required"
                } else {
                    "return"
                };
                eprintln!(
                    "[lag] {label} start_px={} end_px={x} shift_px={} ticks={ticks:?}",
                    self.center,
                    x - self.center
                );
                self.complete = true;
            } else {
                self.requests
                    .send(Request::Visible)
                    .map_err(|_| io::Error::other("motor worker stopped"))?;
            }
        }
        Ok(self.complete)
    }
}

fn monitor(
    motor: &mut Motor,
    sweep: Sweep,
    heartbeat: &Heartbeat,
    requests: Receiver<Request>,
    responses: Sender<Reading>,
    done: &AtomicBool,
) -> io::Result<()> {
    let start = Instant::now();
    let mut pulse = None;
    let mut turns = None;
    let mut seen = None;
    let mut last = None;
    let mut last_sample = start;
    let mut complete = false;
    loop {
        let event = match requests.recv_timeout(Duration::from_millis(10)) {
            Ok(Request::Stop) => return check(complete, "calibration ended early"),
            Ok(event) => Some(event),
            Err(RecvTimeoutError::Disconnected) => return Err(io::Error::other("capture closed")),
            Err(RecvTimeoutError::Timeout) => None,
        };
        let now = Instant::now();
        heartbeat.verify(now, &mut pulse)?;
        check(
            !stop_requested() && now.duration_since(start) < MAX_TIME,
            "cancelled or timed out",
        )?;
        if let Some(t) = seen {
            check(now.duration_since(t) < FRAME_TIMEOUT, "vision timeout")?;
        }
        if matches!(event, Some(Request::Visible)) {
            seen = Some(now);
            if turns.is_none() {
                let (ticks, at) =
                    last.ok_or_else(|| io::Error::other("missing initial encoder"))?;
                turns = Some(Turns::new(sweep, ticks, at));
            }
        }
        let requested = matches!(event, Some(Request::Read));
        if !requested
            && (turns.is_none() || complete || last_sample.elapsed() < Duration::from_millis(8))
        {
            continue;
        }
        let ticks = motor.read_encoder()?;
        let at = motor
            .encoder_sample_time
            .ok_or_else(|| io::Error::other("no encoder timestamp"))?;
        last_sample = Instant::now();
        last = Some((ticks, at));
        if let Some(ctrl) = turns.as_mut().filter(|_| !complete) {
            let action = ctrl.update(ticks, at)?;
            match action {
                Action::Wait => {}
                Action::Drive(speed) => {
                    heartbeat.verify(Instant::now(), &mut pulse)?;
                    check(
                        seen.is_some_and(|t| t.elapsed() < FRAME_TIMEOUT),
                        "stale target",
                    )?;
                    motor.drive(-speed, speed);
                    check(motor.commanded_wheels() == [true, true], "drive failed")?;
                }
                Action::Brake => {
                    motor.try_brake()?;
                    eprintln!("[lag] brake leg={} ticks={},{}", ctrl.leg, ticks.0, ticks.1);
                }
                Action::Done => {
                    motor.try_brake()?;
                    complete = true;
                    done.store(true, Ordering::Release);
                }
            }
        }
        if requested {
            responses
                .send((ticks, at))
                .map_err(|_| io::Error::other("capture receiver closed"))?;
        }
    }
}

fn shutdown(motor: &mut Motor) -> io::Result<()> {
    let brake = motor.try_brake();
    let start = Instant::now();
    let mut still = start;
    let mut anchor = None;
    let settled = (|| {
        while start.elapsed() < Duration::from_millis(950) {
            thread::sleep(Duration::from_millis(20));
            let now = motor.read_encoder()?;
            if relative(*anchor.get_or_insert(now), now)
                .iter()
                .any(|v| v.abs() > 3)
            {
                anchor = Some(now);
                still = Instant::now();
            }
            if still.elapsed() >= Duration::from_millis(160) {
                return Ok(());
            }
        }
        Err(io::Error::other("final stop unconfirmed"))
    })();
    let stop = motor.try_standby();
    brake?;
    stop?;
    settled?;
    eprintln!("[lag] stationary, BRAKE and STOP sent");
    Ok(())
}

pub fn probe_link() -> io::Result<()> {
    let link = Heartbeat::listen()?;
    let start = Instant::now();
    let mut last = None;
    while start.elapsed() < Duration::from_millis(1200) {
        thread::sleep(Duration::from_millis(25));
        if start.elapsed() > Duration::from_millis(200) {
            link.verify(Instant::now(), &mut last)?;
        }
    }
    exclusive()?;
    println!("[lag] supervisor ready");
    Ok(())
}

pub(crate) fn exclusive() -> io::Result<()> {
    let owners = std::process::Command::new("pidof")
        .args([
            "akars",
            "turn-cal",
            "grab-cal",
            "speed-cal",
            "capture-bench",
            "map_frames",
        ])
        .output()?;
    check(
        owners.status.success()
            && String::from_utf8_lossy(&owners.stdout).trim() == std::process::id().to_string(),
        "cannot confirm exclusive access",
    )
}

pub fn run(model: &Path, profile: &Path, sweep: Sweep) -> Result<(), Box<dyn std::error::Error>> {
    let cfg = config::checked(profile)?;
    check(
        cfg.assist()
            && cfg.bucket.bucket_color == BucketColor::Red
            && cfg.bucket.vision_mode == BucketVisionMode::Hsv
            && cfg.motor.ppr == 4680
            && cfg.motor.pwm_freq == 20000
            && cfg.chassis.encoder_left_sign == -1
            && cfg.chassis.encoder_right_sign == 1
            && (cfg.chassis.wheel_base_mm - 205.6654).abs() < 0.01
            && (cfg.chassis.wheel_diameter_mm - 62.698674).abs() < 0.01
            && !cfg.chassis.latest_frame
            && !cfg.chassis.camera_mmap
            && !cfg.chassis.async_tpu
            && (cfg.camera.cx - 329.).abs() < 2.
            && std::env::var_os("AKARS_MAP_SAMPLES").is_some()
            && std::env::var("AKARS_MAP_TARGET").as_deref() == Ok("bucket"),
        "expected P0/P1 calibration settings",
    )?;
    config::init(cfg);
    let heartbeat = Heartbeat::listen()?;
    exclusive()?;
    let camera = UsbCamera::open("/dev/cvi-usb-camera0")?;
    let model = open_model(model)?;
    exclusive()?;
    check(
        !stop_requested()
            && heartbeat.live.load(Ordering::Acquire)
            && !heartbeat.closed.load(Ordering::Acquire),
        "no live supervisor",
    )?;
    let mut motor = Motor::open(&MotorConfig {
        speed_scale: 50,
        min_speed: 1,
        ..MotorConfig::default()
    })?;
    motor.try_brake()?;
    let (requests, incoming) = mpsc::channel();
    let (outgoing, responses) = mpsc::channel();
    let flag = Arc::new(AtomicBool::new(false));
    let done = flag.clone();
    let mut link = Link {
        requests,
        responses,
        ready: false,
        count: 0,
        done,
        complete: false,
        initial: None,
        center: 0,
        cx: cfg.camera.cx as i32,
        manual_reset: std::env::var("AKARS_LAG_MANUAL_RESET").as_deref() == Ok("1"),
    };
    eprintln!("[lag] sweep={sweep:?} pwm=28 segments={SEGMENTS}");
    let worker = thread::Builder::new()
        .name("lag-motor".into())
        .spawn(move || {
            let result = monitor(&mut motor, sweep, &heartbeat, incoming, outgoing, &flag);
            let stopped = shutdown(&mut motor);
            if let Err(err) = &result {
                eprintln!("[lag] motor abort: {err}");
            }
            stopped.and(result)
        })?;
    let result = observe_with(camera, model, &mut link, InferenceConfig::default(), 600);
    let _ = link.requests.send(Request::Stop);
    let motion = worker.join().map_err(|_| "motor worker failed")?;
    result?;
    motion?;
    check(
        link.complete && !stop_requested(),
        "aborted before final validation",
    )?;
    eprintln!("[lag] complete sweep={sweep:?} segments={SEGMENTS}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manual_reset_only_accepts_moderate_drift_at_end_of_sweep() {
        assert!(!needs_reposition(329, 264, false).unwrap());
        assert!(!needs_reposition(320, 271, true).unwrap());
        for (start, end) in [(329, 263), (337, 266), (330, 422)] {
            assert!(needs_reposition(start, end, false).is_err());
            assert!(needs_reposition(start, end, true).unwrap());
        }
        for end in [236, 422] {
            assert!(needs_reposition(329, end, true).is_err());
        }
    }

    #[test]
    fn bounded_sweeps_with_measured_speed_and_coast() {
        for sweep in [Sweep::Left, Sweep::Right, Sweep::Verify] {
            let now = Instant::now();
            let mut c = Turns::new(sweep, (0, 0), now);
            let mut x = 0f64;
            let mut velocity = 0f64;
            let mut drive = 0.;
            let mut brakes = 0;
            let mut completed = false;
            for n in 1..=2000 {
                velocity += (drive - velocity) * if drive == 0. { 0.11 } else { 0.09 };
                x += velocity;
                let ticks = x.round() as i32;
                let action = c
                    .update((ticks, ticks), now + Duration::from_millis(n * 10))
                    .unwrap();
                match action {
                    Action::Wait => assert_eq!(drive, 0.),
                    Action::Drive(speed) => {
                        assert_eq!(speed.abs(), 56);
                        assert_eq!(
                            speed.signum(),
                            (sweep.target(brakes) - ticks as i64).signum() as i32
                        );
                        drive = speed.signum() as f64 * 27.6;
                    }
                    Action::Brake => {
                        drive = 0.;
                        brakes += 1;
                    }
                    Action::Done => {
                        completed = true;
                        break;
                    }
                }
            }
            assert!(completed);
            assert_eq!(brakes, SEGMENTS);
            assert!(x.abs() < 120.);
        }
    }

    #[test]
    fn stalls_reverse_jumps_translation_and_stale_samples_abort() {
        let start = Instant::now();
        let drive = || {
            let mut c = Turns::new(Sweep::Left, (0, 0), start);
            for i in 1..=34 {
                c.update((0, 0), start + Duration::from_millis(10 * i))
                    .unwrap();
            }
            c
        };
        for (ticks, ms) in [
            ((0, 0), 460),
            ((-40, -40), 350),
            ((300, 300), 350),
            ((350, -350), 350),
            ((900, 900), 350),
        ] {
            assert!(drive()
                .update(ticks, start + Duration::from_millis(ms))
                .is_err());
        }
        for direction in [(0, 0), (1, 0), (0, 1)] {
            let mut c = drive();
            let result = (1..=26).try_for_each(|i| {
                c.update(
                    (i * 10 * direction.0, i * 10 * direction.1),
                    start + Duration::from_millis(340 + 10 * i as u64),
                )
                .map(|_| ())
            });
            assert!(result.is_err());
        }
    }

    #[test]
    fn supervisor_requires_fresh_pulses_and_open_channel() {
        let pulse = Heartbeat::default();
        let now = Instant::now();
        let mut last = None;
        assert!(pulse.verify(now, &mut last).is_err());
        pulse.live.store(true, Ordering::Release);
        pulse.verify(now, &mut last).unwrap();
        assert!(pulse.verify(now + HEARTBEAT_TIMEOUT, &mut last).is_err());
        pulse.live.store(true, Ordering::Release);
        pulse.closed.store(true, Ordering::Release);
        assert!(pulse.verify(now, &mut last).is_err());
    }

    #[test]
    fn require_one_valid_uncropped_target() {
        use crate::{
            bucket::{BucketResult, FrameView},
            camera::PlanarFormat,
            frame_feed::Stamp,
        };
        let now = Instant::now();
        let view = FrameView {
            pixels: &[],
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        };
        let sample = BucketResult {
            area_ratio: 0.1,
            cx: 325,
            cy: 150,
            x: 250,
            y: 65,
            w: 150,
            h: 170,
        };
        let see = |b: &[BucketResult]| {
            target(&Sightings {
                frame: view,
                stamp: Stamp {
                    sequence: 1,
                    requested: now,
                    delivered: now,
                },
                balls: None,
                buckets: Some(b),
                ball_conf: 0.5,
                carrying: false,
            })
        };
        assert_eq!(see(&[sample]).unwrap(), 325);
        assert!(see(&[]).is_err());
        assert!(see(&[sample, sample]).is_err());
        for b in [
            BucketResult { x: 4, ..sample },
            BucketResult { y: 0, ..sample },
            BucketResult { w: 300, ..sample },
        ] {
            assert!(see(&[b]).is_err());
        }
    }

    #[test]
    fn missing_link_and_capture_stop_the_motor_worker() {
        let mut motor = Motor::mock();
        let heartbeat = Heartbeat::default();
        let (send, requests) = mpsc::channel();
        let (responses, _rx) = mpsc::channel();
        let flag = AtomicBool::new(false);
        send.send(Request::Read).unwrap();
        let failure = monitor(
            &mut motor,
            Sweep::Left,
            &heartbeat,
            requests,
            responses,
            &flag,
        )
        .unwrap_err();
        assert!(failure.to_string().contains("heartbeat"));
        assert!(!motor.is_commanding_motion());
        let (send, requests) = mpsc::channel();
        let (responses, _rx) = mpsc::channel();
        drop(send);
        let failure = monitor(
            &mut motor,
            Sweep::Left,
            &heartbeat,
            requests,
            responses,
            &flag,
        )
        .unwrap_err();
        assert!(failure.to_string().contains("capture closed"));
        assert!(!flag.load(Ordering::Acquire));
    }

    #[test]
    fn brake_and_stop_both_wheels_on_shutdown() {
        let mut motor = Motor::mock();
        crate::commands::take();
        shutdown(&mut motor).unwrap();
        let events = crate::commands::take();
        use crate::commands::Event::Motor as Cmd;
        assert_eq!(
            events,
            vec![
                Cmd(0x12, vec![0]),
                Cmd(0x12, vec![1]),
                Cmd(0x11, vec![0]),
                Cmd(0x11, vec![1])
            ]
        );
    }
}
