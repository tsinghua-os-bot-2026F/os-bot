//! Supervised stationary grip survey. Only the explicitly confirmed home and
//! trial commands may address UART2. The desktop requests one preview at a time.
use super::{
    ball_area_ratio, ball_bottom_clipped, ball_horizontally_unclipped, effective_ball_area_ratio,
    eval_clamp_early_pulse, pre_lower_ready_ms, stop_requested, ClampPollDecision,
};
use crate::{
    arm::{claw_verdict_from_pulse, pulse_to_angle, Arm, GrabVerdict},
    camera::{CameraFrame, UsbCamera},
    config::{self, ArmConfig, Config},
    detector::Detection,
    image_bridge,
    tpu::{self, InferenceConfig, YoloModel},
};
use std::{
    fs::{self, File},
    io::{self, BufRead, Write},
    path::Path,
    sync::{mpsc, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const READ: Duration = Duration::from_millis(40);
const WINDOW: u64 = 850;

// The fixed-width points are only for the valid horizontal sweep. The distance
// scan keeps x=414, where every requested width has room on both sides.
// The original calibration range and the driving profiles stay independent.
fn right_sweep(x: i32, w: i32) -> bool {
    (w == 308 && matches!(x, 414 | 424 | 434 | 444 | 454 | 464 | 474))
        || (x == 414 && matches!(w, 258 | 268 | 278 | 288 | 298 | 318 | 328 | 338 | 348 | 358))
}

// Reject stale commands. Losing the controller prevents issuing the next
// servo command once the heartbeat expires, including during a trial.
struct Link {
    last: Arc<Mutex<Option<Instant>>>,
    input: mpsc::Receiver<(Instant, String)>,
}

impl Link {
    fn open() -> io::Result<Self> {
        let last = Arc::new(Mutex::new(None));
        let beat = last.clone();
        let (send, input) = mpsc::sync_channel(1);
        thread::Builder::new()
            .name("grip-input".into())
            .spawn(move || {
                for line in io::stdin().lock().lines() {
                    let Ok(line) = line else { break };
                    match line.as_str() {
                        "+" => *beat.lock().unwrap() = Some(Instant::now()),
                        "quit" => break,
                        _ => {
                            if send.try_send((Instant::now(), line)).is_err() {
                                break;
                            }
                        }
                    }
                }
                *beat.lock().unwrap() = None;
            })?;
        Ok(Self { last, input })
    }

    fn check(&self) -> Result<()> {
        if stop_requested()
            || !self
                .last
                .lock()
                .unwrap()
                .is_some_and(|t| t.elapsed() < Duration::from_millis(WINDOW))
        {
            return Err("标定中断或有线连接超时，停止发送新动作，请检查夹爪".into());
        }
        Ok(())
    }

    fn until(&self, start: Instant, ms: u64) -> Result<()> {
        let time = Duration::from_millis(ms);
        while start.elapsed() < time {
            self.check()?;
            thread::sleep(
                time.saturating_sub(start.elapsed())
                    .min(Duration::from_millis(20)),
            );
        }
        self.check()
    }
}

fn packet(header: &str, data: &[u8]) -> Result<()> {
    let mut out = io::stdout().lock();
    writeln!(out, "GRIP {header} {}", data.len())?;
    out.write_all(data)?;
    out.flush()?;
    Ok(())
}

struct Rig {
    cam: UsbCamera,
    model: YoloModel,
    cfg: Config,
}

#[derive(Default, Clone, Copy)]
struct View {
    count: usize,
    best: Detection,
    raw: f32,
    area: f32,
    usable: bool,
}

impl Rig {
    fn capture(&mut self) -> Result<CameraFrame> {
        let f = self.cam.get_frame()?;
        if (f.width, f.height) != (640, 360) || f.pixels.len() != 640 * 360 * 2 {
            return Err("标定需要 640×360 I422 图像".into());
        }
        Ok(f)
    }

    fn detect(&mut self, f: &CameraFrame) -> Result<View> {
        let mut ds = Vec::new();
        self.model
            .infer_timed_into(f, InferenceConfig::default(), None, &mut ds)?;
        ds.retain(|d| d.cls == 0);
        let Some(d) = ds
            .iter()
            .max_by(|a, b| a.score.total_cmp(&b.score))
            .copied()
        else {
            return Ok(View::default());
        };
        let (area, clipped) = effective_ball_area_ratio(&d, 640, 360, &self.cfg);
        Ok(View {
            count: ds.len(),
            best: d,
            area,
            raw: ball_area_ratio(&d, 640, 360),
            usable: ds.len() == 1
                && !clipped
                && ball_horizontally_unclipped(&d, 640)
                && (0.32..self.cfg.grab.grab_area_max).contains(&area)
                && d.score >= 0.5,
        })
    }

    fn preview(&mut self) -> Result<()> {
        let f = self.capture()?;
        let v = self.detect(&f)?;
        let b = v.best.bbox;
        let rgb = image_bridge::rgb_from_yuv422p(&f.pixels, 640, 360)?;
        let mut jpeg = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 68).encode_image(&rgb)?;
        packet(
            &format!(
                "frame {} {:.1} {:.1} {:.1} {:.1} {:.4} {} {:.3}",
                v.count, b.x, b.y, b.w, b.h, v.area, v.usable as u8, v.best.score
            ),
            &jpeg,
        )
    }
}

struct Shot {
    name: &'static str,
    request: u128,
    delivered: u128,
    frame: CameraFrame,
    view: Option<View>,
}

struct Trial {
    origin: Instant,
    events: File,
    frames: Vec<Shot>,
    target: (i32, i32),
    median: (f32, f32, f32),
    close: Option<i32>,
    lift: Option<i32>,
}

fn pulse(p: Option<i32>) -> String {
    p.map(|n| n.to_string()).unwrap_or_default()
}

impl Trial {
    fn new(dir: &Path, target: (i32, i32)) -> Result<Self> {
        fs::create_dir(dir)?;
        let mut events = File::create(dir.join("events.csv"))?;
        writeln!(events, "ms,event,servo0,servo1,servo2")?;
        Ok(Self {
            origin: Instant::now(),
            events,
            frames: Vec::with_capacity(18),
            target,
            median: (0., 0., 0.),
            close: None,
            lift: None,
        })
    }

    fn event(&mut self, name: &str, p: [Option<i32>; 3]) -> Result<()> {
        writeln!(
            self.events,
            "{},{},{},{},{}",
            self.origin.elapsed().as_millis(),
            name,
            pulse(p[0]),
            pulse(p[1]),
            pulse(p[2])
        )?;
        Ok(())
    }

    fn mark(&mut self, link: &Link, name: &str) -> Result<Instant> {
        link.check()?;
        self.event(name, [None; 3])?;
        Ok(Instant::now())
    }

    fn sample(&mut self, rig: &mut Rig, name: &'static str, infer: bool) -> Result<View> {
        let request = self.origin.elapsed().as_millis();
        let frame = rig.capture()?;
        let delivered = self.origin.elapsed().as_millis();
        let view = if infer {
            Some(rig.detect(&frame)?)
        } else {
            None
        };
        self.frames.push(Shot {
            name,
            request,
            delivered,
            frame,
            view,
        });
        Ok(view.unwrap_or_default())
    }

    // During the stroke, only copy camera buffers. Defer inference and JPEG
    // encoding so that they cannot delay the PRAD polling schedule.
    fn timed(
        &mut self,
        rig: &mut Rig,
        link: &Link,
        start: Instant,
        ms: u64,
        name: &'static str,
    ) -> Result<()> {
        link.until(start, ms)?;
        if let Err(error) = self.sample(rig, name, false) {
            eprintln!("[grip] capture {name} failed: {error}");
            self.event(&format!("missing_{name}"), [None; 3])?;
        }
        Ok(())
    }

    fn position(&mut self, arm: &mut Arm, a: &ArmConfig, down: bool) -> Result<bool> {
        let p = [
            arm.read_pulse_timeout(0, READ),
            arm.read_pulse_timeout(1, READ),
            arm.read_pulse_timeout(2, READ),
        ];
        self.event(
            if down {
                "lower_feedback"
            } else {
                "home_feedback"
            },
            p,
        )?;
        Ok(pose_ok(p, a, down))
    }

    fn stationary(&mut self, rig: &mut Rig, link: &Link) -> Result<bool> {
        let mut xs = [0.; 5];
        let mut ws = [0.; 5];
        let mut areas = [0.; 5];
        let mut ok = true;
        // Fresh frames after the countdown, never an old preview.
        for (i, label) in ["check1", "check2", "check3", "check4", "before"]
            .into_iter()
            .enumerate()
        {
            link.check()?;
            let v = self.sample(rig, label, true)?;
            ok &= v.usable;
            xs[i] = v.best.bbox.x;
            ws[i] = v.best.bbox.w;
            areas[i] = v.area;
        }
        for arr in [&mut xs, &mut ws, &mut areas] {
            arr.sort_by(f32::total_cmp);
        }
        self.median = (xs[2], ws[2], areas[2]);
        let x_limit = if right_sweep(self.target.0, self.target.1) {
            4.
        } else {
            7.
        };
        Ok(ok
            && xs[4] - xs[0] <= 9.
            && ws[4] - ws[0] <= 9.
            && (xs[2] - self.target.0 as f32).abs() <= x_limit
            && (ws[2] - self.target.1 as f32).abs() <= 5.)
    }

    fn clamp(&mut self, arm: &mut Arm, rig: &mut Rig, link: &Link) -> Result<GrabVerdict> {
        let a = rig.cfg.arm;
        let start = self.mark(link, "close")?;
        arm.close();
        self.timed(rig, link, start, 125, "closing1")?;
        self.timed(rig, link, start, 245, "closing2")?;
        let (mut prev, mut hits) = (None, 0u8);
        let mut poll = a.clamp_early_poll_ms;
        loop {
            link.until(start, poll.min(a.grab_settle_close_ms))?;
            self.close = arm.read_claw_pulse_fast(READ, &a);
            self.event("clamp_feedback", [None, None, self.close])?;
            if start.elapsed().as_millis() >= a.grab_settle_close_ms as u128
                || !matches!(
                    eval_clamp_early_pulse(self.close, &mut prev, &mut hits, &a),
                    ClampPollDecision::Continue
                )
            {
                return Ok(claw_verdict_from_pulse(self.close, &a));
            }
            poll = start.elapsed().as_millis() as u64 + a.clamp_early_interval_ms.max(15);
        }
    }

    fn action(&mut self, arm: &mut Arm, rig: &mut Rig, link: &Link) -> Result<&'static str> {
        let a = rig.cfg.arm;
        if !self.position(arm, &a, false)? {
            link.until(Instant::now(), 100)?;
            if !self.position(arm, &a, false)? {
                return Ok("not_ready");
            }
        }
        if !self.stationary(rig, link)? {
            return Ok("unstable");
        }
        let first = self.mark(link, "pre_lower")?;
        arm.pre_lower();
        self.timed(rig, link, first, 245, "descending")?;
        self.timed(
            rig,
            link,
            first,
            pre_lower_ready_ms(&a).saturating_sub(55),
            "staged",
        )?;
        link.until(first, pre_lower_ready_ms(&a))?;
        // A stuck pre-lower must not be followed by a full stroke from rest.
        let p = [
            arm.read_pulse_timeout(0, READ),
            arm.read_pulse_timeout(1, READ),
            arm.read_pulse_timeout(2, READ),
        ];
        self.event("stage_feedback", p)?;
        if !near_angles(p, &a, Arm::pre_lower_angles(&a)) {
            self.mark(link, "stage_blocked_home")?;
            arm.grab_pos();
            link.until(Instant::now(), 900)?;
            return Ok("blocked");
        }
        let down = self.mark(link, "lower_finish")?;
        arm.lower_finish();
        self.timed(rig, link, down, 115, "lower1")?;
        self.timed(rig, link, down, 215, "lower2")?;
        self.timed(
            rig,
            link,
            down,
            a.pre_lower_settle_ms.saturating_sub(55),
            "preclose",
        )?;
        link.until(down, a.pre_lower_settle_ms)?;
        link.until(first, a.grab_settle_pre_close_ms)?;
        let mut lowered = self.position(arm, &a, true)?;
        if !lowered {
            link.until(Instant::now(), 75)?;
            lowered = self.position(arm, &a, true)?;
        }
        let result = if !lowered {
            "blocked"
        } else {
            match self.clamp(arm, rig, link)? {
                GrabVerdict::Missed { .. } => "miss",
                GrabVerdict::Unknown => "unknown",
                GrabVerdict::Held { .. } => {
                    let lift = self.mark(link, "lift_holding")?;
                    arm.lift_holding(&a);
                    self.timed(rig, link, lift, 320, "lifting")?;
                    self.timed(rig, link, lift, a.grab_settle_lift_ms, "lifted")?;
                    self.lift = arm.read_claw_pulse_fast(READ, &a);
                    self.event("lift_feedback", [None, None, self.lift])?;
                    let verdict = claw_verdict_from_pulse(self.lift, &a);
                    self.timed(rig, link, lift, a.grab_settle_lift_ms + 650, "hold")?;
                    let last = arm.read_claw_pulse_fast(READ, &a);
                    self.event("hold_feedback", [None, None, last])?;
                    // Put the ball down before releasing it. Never drive or throw.
                    let back = self.mark(link, "put_down")?;
                    arm.set_angles(&[(0, a.servo0_grab, 550), (1, a.servo1_grab, 550)]);
                    link.until(back, 750)?;
                    match (verdict, claw_verdict_from_pulse(last, &a)) {
                        (GrabVerdict::Held { .. }, GrabVerdict::Held { .. }) => "held",
                        (GrabVerdict::Missed { .. }, _) | (_, GrabVerdict::Missed { .. }) => "drop",
                        _ => "unknown",
                    }
                }
            }
        };
        if lowered {
            let release = self.mark(link, "release")?;
            arm.release();
            link.until(release, 350)?;
        }
        let home = self.mark(link, "home")?;
        arm.grab_pos();
        link.until(home, 900)?;
        self.timed(rig, link, home, 900, "after")?;
        if !self.position(arm, &a, false)? {
            link.until(Instant::now(), 100)?;
            if !self.position(arm, &a, false)? {
                return Ok("return_fault");
            }
        }
        Ok(result)
    }

    fn save(mut self, dir: &Path, rig: &mut Rig, outcome: &str) -> Result<()> {
        self.event(outcome, [None; 3])?;
        let (x, w, area) = self.median;
        fs::write(dir.join("trial.csv"),format!(
            "target_x,target_w,median_x,median_w,median_area,close_pulse,lift_pulse,result\n{},{},{x:.2},{w:.2},{area:.5},{},{},{outcome}\n",
            self.target.0,self.target.1,pulse(self.close),pulse(self.lift)))?;
        let mut table = File::create(dir.join("frames.csv"))?;
        writeln!(table,"stage,request_ms,received_ms,estimate_ms,balls,x,y,w,h,confidence,raw_area,effective_area,bottom_clipped,usable,file")?;
        for shot in self.frames {
            let filename = format!("{}.jpg", shot.name);
            image_bridge::save_yuv422p(&shot.frame.pixels, 640, 360, &dir.join(&filename))?;
            let v = match shot.view {
                Some(v) => v,
                None => rig.detect(&shot.frame)?,
            };
            let b = v.best.bbox;
            let estimate = (shot.request + shot.delivered) as i64 / 2
                - rig.cfg.localization.frame_delay_ms as i64;
            writeln!(
                table,
                "{},{},{},{estimate},{},{:.2},{:.2},{:.2},{:.2},{:.4},{:.5},{:.5},{},{},{filename}",
                shot.name,
                shot.request,
                shot.delivered,
                v.count,
                b.x,
                b.y,
                b.w,
                b.h,
                v.best.score,
                v.raw,
                v.area,
                v.count != 0 && ball_bottom_clipped(&v.best, 360),
                v.usable
            )?;
        }
        Ok(())
    }
}

fn pose_ok(p: [Option<i32>; 3], a: &ArmConfig, down: bool) -> bool {
    let targets = if down {
        [a.servo0_grab, a.servo1_grab, a.id2_angle_open]
    } else {
        [a.servo0_ready, a.servo1_ready, a.id2_angle_open]
    };
    near_angles(p, a, targets)
}

fn near_angles(p: [Option<i32>; 3], a: &ArmConfig, targets: [f32; 3]) -> bool {
    p.into_iter()
        .zip(targets)
        .zip([10., 13., 15.])
        .all(|((v, t), tol)| {
            v.is_some_and(|n| {
                (a.pulse_min..=a.pulse_max).contains(&n) && (pulse_to_angle(n, a) - t).abs() <= tol
            })
        })
}

fn home(arm: &mut Arm, link: &Link, a: &ArmConfig) -> Result<bool> {
    link.check()?;
    arm.grab_pos();
    link.until(Instant::now(), 950)?;
    for _ in 0..2 {
        link.check()?;
        let p = [
            arm.read_pulse_timeout(0, READ),
            arm.read_pulse_timeout(1, READ),
            arm.read_pulse_timeout(2, READ),
        ];
        eprintln!("[grip] home {p:?}");
        if pose_ok(p, a, false) {
            return Ok(true);
        }
        link.until(Instant::now(), 100)?;
    }
    Ok(false)
}

fn send_file(folder: &Path, name: &str) -> Result<()> {
    packet(&format!("file {name}"), &fs::read(folder.join(name))?)
}

pub fn run(model: &Path, profile: &Path, folder: &Path) -> Result<()> {
    let cfg = config::checked(profile)?;
    if !(cfg.assist()
        && cfg.grab.settled_pickup
        && cfg.arm.grab_verify
        && cfg.arm.verify_after_close
        && cfg.arm.pre_lower_settle_ms >= 300
        && cfg.arm.clamp_early_poll_ms >= 340)
    {
        return Err("需要 P0/P1 抓球配置".into());
    }
    config::init(cfg);
    let link = Link::open()?;
    crate::lag_cal::exclusive()?;
    let mut cam = UsbCamera::open("/dev/cvi-usb-camera0")?;
    cam.prepare(&cfg.chassis)?;
    let mut rig = Rig {
        cam,
        model: tpu::open_model(model)?,
        cfg,
    };
    let mut arm = None;
    let mut ready = false;
    let mut number = 0;
    packet(&format!("start {}", folder.display()), &[])?;
    for name in ["profile.toml", "BUILD"] {
        send_file(folder, name)?;
    }
    packet("ready", &[])?;
    loop {
        let (sent, line) = match link.input.recv_timeout(Duration::from_millis(500)) {
            Ok(command) => command,
            Err(mpsc::RecvTimeoutError::Timeout) => {
                link.check()?;
                continue;
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        };
        link.check()?;
        let args = line.split_whitespace().collect::<Vec<_>>();
        if sent.elapsed() > Duration::from_millis(WINDOW) {
            return Err("过期指令，已退出".into());
        }
        match args.as_slice() {
            ["preview"] => rig.preview()?,
            ["home"] => {
                crate::lag_cal::exclusive()?;
                link.until(Instant::now(), 3000)?;
                if arm.is_none() {
                    arm = Some(Arm::open("/dev/ttyS2", 115200)?)
                }
                ready = home(arm.as_mut().unwrap(), &link, &cfg.arm)?;
                packet(if ready { "home ok" } else { "home fault" }, &[])?;
            }
            ["photo"] | ["trial", _, _] => {
                if number >= 36 {
                    return Err("本次已保存 36 组，请另开一轮".into());
                }
                let photo = args[0] == "photo";
                let target = if photo {
                    (0, 0)
                } else {
                    let x = args[1].parse::<i32>()?;
                    let w = args[2].parse::<i32>()?;
                    let original = (324..=404).contains(&x) && (288..=322).contains(&w);
                    if !ready || !(original || right_sweep(x, w)) {
                        return Err("尚未复位或目标不在标定范围".into());
                    }
                    crate::lag_cal::exclusive()?;
                    link.until(Instant::now(), 3000)?;
                    (x, w)
                };
                number += 1;
                let id = format!("t{number:03}");
                let dir = folder.join(&id);
                let mut trial = Trial::new(&dir, target)?;
                let result = if photo {
                    trial.sample(&mut rig, "photo", true)?;
                    Ok("photo")
                } else {
                    trial.action(arm.as_mut().ok_or("尚未复位")?, &mut rig, &link)
                };
                let outcome = result.as_ref().copied().unwrap_or("aborted");
                trial.save(&dir, &mut rig, outcome)?;
                if matches!(
                    outcome,
                    "not_ready" | "return_fault" | "aborted" | "unknown" | "blocked"
                ) {
                    ready = false;
                }
                packet(&format!("begin {id}"), &[])?;
                for file in fs::read_dir(&dir)? {
                    let file = file?;
                    if file.file_type()?.is_file() {
                        send_file(&dir, &file.file_name().to_string_lossy())?;
                    }
                }
                packet(&format!("done {id} {outcome}"), &[])?;
                result?;
            }
            _ => return Err("请通过电脑 16 号脚本操作".into()),
        }
    }
    Ok(())
}
