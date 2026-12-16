use akars::arm::{Arm, GrabVerdict};
use akars::camera::{CameraFrame, UsbCamera};
use akars::config::{self, ArmConfig, Config};
use akars::detector::Detection;
use akars::linux::{self, PollFd};
use akars::motor::{Motor, MotorConfig};
use akars::tpu::{open_model, InferTiming, InferenceConfig, YoloModel};
use std::fs::{self, File, OpenOptions};
use std::io::{self, IsTerminal, Write};
use std::path::Path;
use std::process::{self, Command, ExitCode};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

const BOTTOM_CLIP_PX: f32 = 4.0;
const BOTTOM_CLIP_ASPECT_PX: f32 = 20.0;
const DEFAULT_CAMERA: &str = "/dev/cvi-usb-camera0";
const DEFAULT_MODEL: &str = "/root/active.cvimodel";
const DEFAULT_MOTOR: &str = "/dev/ttyS1";
const DEFAULT_ARM: &str = "/dev/ttyS2";
const DEFAULT_CONFIG: &str = "/root/akars.toml";
const DEFAULT_CONF: f32 = 0.45;
const DEFAULT_IOU: f32 = 0.50;
const DEFAULT_DRIVE_WAIT_SEC: u64 = 15;
const DEFAULT_TRIGGER_DELAY_SEC: u64 = 5;
const ARM_POLL_PERIOD: Duration = Duration::from_millis(25);
const ARM_POLL_TIMEOUT: Duration = Duration::from_millis(30);

const SPOT_HEADER: &str = "trial,label,frames,cx,dx_px,w,h,raw_area,eff_area,clipped,fatal_clip,conf,would_trigger,lower_ms,close_ms,prad_pulse,prad_deg,verdict,manual_ok";
const PRAD_HEADER: &str = "trial,stage,elapsed_ms,p0,p1,p2,s2_deg";
const DRIVE_TRACE_HEADER: &str = "elapsed_ms,frame,state,cx,dx_px,off_px,margin_px,w,h,raw_area,eff_area,ema,clipped,fatal_clip,centered,gate,left_cmd,right_cmd,dist_mm,v_mm_s,conf";

static CANCEL: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: i32) {
    CANCEL.store(true, Ordering::SeqCst);
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum RunMode {
    Interactive,
    Detached,
}

fn install_handlers(mode: RunMode) {
    const SIGHUP: i32 = 1;
    const SIGQUIT: i32 = 3;
    const SIGTSTP: i32 = 20;
    if mode == RunMode::Interactive {
        unsafe { linux::signal(SIGHUP, on_signal) };
    }
    for sig in [linux::SIGINT, SIGQUIT, linux::SIGTERM, SIGTSTP] {
        unsafe { linux::signal(sig, on_signal) };
    }
}

fn terminal_ready(timeout_ms: i32) -> io::Result<bool> {
    let mut input = PollFd {
        fd: 0,
        events: linux::POLLIN,
        revents: 0,
    };
    let result = unsafe { linux::poll(&mut input, 1, timeout_ms) };
    if CANCEL.load(Ordering::SeqCst) || input.revents & !linux::POLLIN != 0 {
        return Err(io::Error::other("收到停止请求或终端断开"));
    }
    if result < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(result > 0)
}

fn guard(mode: RunMode) -> io::Result<()> {
    if CANCEL.load(Ordering::SeqCst) {
        return Err(io::Error::other("收到停止信号，已紧急停止"));
    }
    if mode == RunMode::Interactive && !io::stdin().is_terminal() {
        return Ok(());
    }
    Ok(())
}

fn prompt(message: &str) -> io::Result<String> {
    print!("{message}");
    io::stdout().flush()?;
    while !terminal_ready(100)? {}
    let mut line = String::new();
    if io::stdin().read_line(&mut line)? == 0 {
        return Err(io::Error::other("输入流结束，已退出"));
    }
    Ok(line.trim().to_string())
}

fn wait_countdown(label: &str, total_secs: u64, mode: RunMode) -> io::Result<()> {
    if total_secs == 0 {
        return Ok(());
    }
    println!("[倒计时] {label}：等待 {total_secs} 秒...");
    let _ = io::stdout().flush();
    let deadline = Instant::now() + Duration::from_secs(total_secs);
    let mut last_logged = total_secs;
    loop {
        guard(mode)?;
        let rem = deadline.saturating_duration_since(Instant::now());
        if rem.is_zero() {
            println!("[倒计时] {label}：开始执行！");
            let _ = io::stdout().flush();
            return Ok(());
        }
        let secs_left = rem.as_secs();
        if secs_left < last_logged && (secs_left <= 5 || secs_left.is_multiple_of(5)) {
            println!("  ...剩余 {secs_left} 秒");
            let _ = io::stdout().flush();
            last_logged = secs_left;
        }
        sleep(rem.min(Duration::from_millis(50)));
    }
}

fn await_start_handshake(folder: &Path) -> io::Result<()> {
    let pid = process::id().to_string();
    let mut ready = File::create(folder.join("ready"))?;
    writeln!(ready, "{pid}")?;
    ready.sync_all()?;
    drop(ready);
    let start_flag = folder.join("start");
    let deadline = Instant::now() + Duration::from_secs(10);
    while Instant::now() < deadline {
        guard(RunMode::Detached)?;
        if start_flag.exists() && fs::read_to_string(&start_flag)?.trim() == pid {
            return Ok(());
        }
        sleep(Duration::from_millis(50));
    }
    Err(io::Error::other("未收到启动确认信号，自动取消"))
}

fn exclusive() -> io::Result<()> {
    let me = process::id().to_string();
    let owners = Command::new("pidof")
        .args(["akars", "capture-bench", "speed-cal", "grab-cal"])
        .output()?;
    if owners.status.success() {
        let stdout = String::from_utf8_lossy(&owners.stdout);
        let found: Vec<&str> = stdout
            .split_whitespace()
            .filter(|pid| *pid != me)
            .collect();
        if !found.is_empty() {
            return Err(io::Error::other(format!(
                "检测到其他控制进程占用硬件 (pid={})，请先停止",
                found.join(",")
            )));
        }
    }
    Ok(())
}

fn open_csv(path: &Path, header: &str) -> io::Result<File> {
    let exists = path.exists() && fs::metadata(path)?.len() > 0;
    let mut file = OpenOptions::new().create(true).append(true).open(path)?;
    if !exists {
        writeln!(file, "{header}")?;
        file.sync_all()?;
    }
    Ok(file)
}

#[derive(Default)]
struct Overrides {
    grab_area: Option<f32>,
    grab_area_max: Option<f32>,
    grab_offset_px: Option<i32>,
    center_margin: Option<i32>,
    confirm_ms: Option<u64>,
    lower_ms: Option<i32>,
    close_ms: Option<i32>,
    lift_ms: Option<i32>,
}

fn load_board_config(config_path: &Path, ov: &Overrides) -> io::Result<Config> {
    let text = fs::read_to_string(config_path).map_err(|e| {
        io::Error::other(format!(
            "无法读取配置文件 {} ({e})，拒绝驱动机械臂以防角度不符损坏硬件",
            config_path.display()
        ))
    })?;
    let mut cfg: Config = toml::from_str(&text)
        .map_err(|e| io::Error::other(format!("解析 {} 失败: {e}", config_path.display())))?;
    if !text.contains("servo0_grab") || !text.contains("servo1_grab") {
        return Err(io::Error::other(format!(
            "{} 未显式配置 servo0_grab/servo1_grab，拒绝使用内置默认角度",
            config_path.display()
        )));
    }
    cfg.arm.grab_verify = true;
    if let Some(v) = ov.grab_area {
        cfg.grab.grab_area = v;
    }
    if let Some(v) = ov.grab_area_max {
        cfg.grab.grab_area_max = v;
    }
    if let Some(v) = ov.grab_offset_px {
        cfg.grab.grab_offset_px = v;
    }
    if let Some(v) = ov.center_margin {
        cfg.chassis.center_margin = v;
    }
    if let Some(v) = ov.confirm_ms {
        cfg.grab.grab_confirm_ms = v;
    }
    if let Some(v) = ov.lower_ms {
        cfg.arm.lower_time_ms = v;
    }
    if let Some(v) = ov.close_ms {
        cfg.arm.close_time_ms = v;
    }
    if let Some(v) = ov.lift_ms {
        cfg.arm.lift_time_ms = v;
    }
    config::init(cfg);
    Ok(cfg)
}

// ============================================================================
// EXACT MIRROR OF akars::robot VISION / AREA / CLIP / OFFSET / GATE LOGIC
// ============================================================================

#[derive(Clone, Copy, Debug)]
struct BallMeasure {
    cx: f32,
    dx_px: f32,
    aim_px: i32,
    off_px: i32,
    margin_px: i32,
    w: f32,
    h: f32,
    raw_area: f32,
    eff_area: f32,
    clipped: bool,
    fatal_clip: bool,
    centered: bool,
    conf: f32,
}

fn ball_bottom_clipped(det: &Detection, image_h: i32) -> bool {
    let y2 = det.bbox.y + det.bbox.h / 2.0;
    let touches_bottom = y2 >= image_h as f32 - BOTTOM_CLIP_PX;
    let aspect_squashed = det.bbox.w - det.bbox.h > BOTTOM_CLIP_ASPECT_PX;
    touches_bottom || aspect_squashed
}

fn ball_horizontally_unclipped(det: &Detection, image_w: i32) -> bool {
    let x1 = det.bbox.x - det.bbox.w / 2.0;
    let x2 = det.bbox.x + det.bbox.w / 2.0;
    x1 > BOTTOM_CLIP_PX && x2 < image_w as f32 - BOTTOM_CLIP_PX
}

fn effective_ball_area(det: &Detection, image_w: i32, image_h: i32, cfg: &Config) -> (f32, f32, bool, bool) {
    let image_area = (image_w.max(1) * image_h.max(1)) as f32;
    let raw = (det.bbox.w * det.bbox.h) / image_area;
    let clipped = ball_bottom_clipped(det, image_h);
    if !clipped {
        return (raw, raw, false, false);
    }
    if cfg.grab.clip_width_ranging
        && ball_horizontally_unclipped(det, image_w)
        && (0.55..=1.08).contains(&(det.bbox.h / det.bbox.w.max(1.0)))
    {
        let reconstructed = raw.max((det.bbox.w * det.bbox.w) / image_area);
        let fatal = reconstructed >= cfg.grab.grab_area_max;
        return (raw, reconstructed, true, fatal);
    }
    (raw, raw, true, true)
}

fn proximity_margin_px(image_w: i32, ema: f32, cfg: &Config) -> i32 {
    let ref_w = cfg.chassis.reference_frame_width.max(1.0);
    let base = (cfg.chassis.center_margin as f32 * image_w as f32 / ref_w)
        .round()
        .max(1.0);
    let gain = cfg.chassis.margin_proximity_gain;
    (base * (1.0 + gain * ema.max(0.0))).round().max(1.0) as i32
}

fn measure_ball(det: &Detection, image_w: i32, image_h: i32, ema: f32, cfg: &Config) -> BallMeasure {
    let (raw_area, eff_area, clipped, fatal_clip) = effective_ball_area(det, image_w, image_h, cfg);
    let use_ema = if ema > 0.0 { ema } else { eff_area };
    let center = image_w / 2;
    let aim_px = cfg.pickup_aim_px(image_w, use_ema);
    let margin_px = if cfg.grab.settled_pickup {
        cfg.chassis.center_margin
    } else {
        proximity_margin_px(image_w, use_ema, cfg)
    };
    let dx_px = det.bbox.x - center as f32;
    let off_px = det.bbox.x as i32 - center - aim_px;
    let centered = off_px.abs() <= margin_px;
    BallMeasure {
        cx: det.bbox.x,
        dx_px,
        aim_px,
        off_px,
        margin_px,
        w: det.bbox.w,
        h: det.bbox.h,
        raw_area,
        eff_area,
        clipped,
        fatal_clip,
        centered,
        conf: det.score,
    }
}

fn select_primary_ball(dets: &[Detection], min_conf: f32) -> Option<&Detection> {
    dets.iter()
        .filter(|d| {
            d.cls == 0
                && d.score.is_finite()
                && d.score >= min_conf
                && d.bbox.w > 2.0
                && d.bbox.h > 2.0
        })
        .max_by(|a, b| {
            let area_a = a.bbox.w * a.bbox.h;
            let area_b = b.bbox.w * b.bbox.h;
            area_a.total_cmp(&area_b)
        })
}

fn trigger_blocker(m: &BallMeasure, ema: f32, cfg: &Config) -> &'static str {
    if m.fatal_clip {
        "FATAL_CLIP(贴底太近)"
    } else if m.eff_area >= cfg.grab.grab_area_max {
        "TOO_CLOSE(超grab_area_max)"
    } else if !m.centered {
        "OFF_CENTER(未居中)"
    } else if ema < cfg.grab.grab_area {
        "TOO_FAR(小于grab_area)"
    } else {
        "IN_GATE(满足下爪)"
    }
}

#[derive(Default)]
struct SimpleGate {
    ema: f32,
    engaged: bool,
    since: Option<Instant>,
}

impl SimpleGate {
    fn reset(&mut self) {
        self.ema = 0.0;
        self.engaged = false;
        self.since = None;
    }

    fn update(&mut self, eff_area: f32, centered: bool, cfg: &Config, now: Instant) -> bool {
        let alpha = cfg.grab.area_filter_alpha.clamp(0.05, 1.0);
        self.ema = if self.ema <= 0.0 {
            eff_area
        } else {
            alpha * eff_area + (1.0 - alpha) * self.ema
        };
        let band = cfg.grab.grab_area * cfg.grab.grab_hysteresis_frac.clamp(0.0, 0.9);
        if self.engaged {
            if self.ema < cfg.grab.grab_area - band {
                self.engaged = false;
                self.since = None;
            }
        } else if self.ema >= cfg.grab.grab_area {
            self.engaged = true;
        }
        let in_reach = eff_area >= cfg.grab.grab_area - band;
        if self.engaged && centered && in_reach {
            let since = *self.since.get_or_insert(now);
            now.duration_since(since) >= Duration::from_millis(cfg.grab.grab_confirm_ms)
        } else {
            self.since = None;
            false
        }
    }
}

// ============================================================================
// ARM GRAB + PRAD RECORDING HELPERS (USING FIXED T{time:04}! PROTOCOL)
// ============================================================================

fn pulse_to_angle_cfg(pulse: i32, cfg: &ArmConfig) -> f32 {
    let span = (cfg.pulse_max - cfg.pulse_min).max(1) as f32;
    (pulse - cfg.pulse_min) as f32 / span * cfg.angle_max
}

fn arm_move_time(val: i32, fallback: i32, cap: i32) -> i32 {
    let t = if val > 0 { val } else { fallback };
    t.clamp(150, cap)
}

fn arm_signal_blink(arm: &mut Arm, cfg: &ArmConfig, times: u32, mode: RunMode) -> io::Result<()> {
    let close_cue = cfg.id2_angle_close + (cfg.id2_angle_open - cfg.id2_angle_close) * 0.25;
    arm.set_angles(&[(0, cfg.servo0_ready, 350), (1, cfg.servo1_ready, 350)]);
    sleep(Duration::from_millis(260));
    for _ in 0..times {
        guard(mode)?;
        arm.set_angle(2, close_cue, 180);
        sleep(Duration::from_millis(260));
        guard(mode)?;
        arm.set_angle(2, cfg.id2_angle_open, 180);
        sleep(Duration::from_millis(260));
    }
    Ok(())
}

struct GrabResult {
    lower_ms: i32,
    close_ms: i32,
    prad_pulse: i32,
    prad_deg: f32,
    verdict: GrabVerdict,
}

fn execute_verified_grab(
    arm: &mut Arm,
    cfg: &Config,
    trial_id: usize,
    hold_show_ms: u64,
    mut prad_csv: Option<&mut File>,
    mode: RunMode,
) -> io::Result<GrabResult> {
    let a = cfg.arm;
    let t_lower = arm_move_time(a.lower_time_ms, a.grab_move_time_ms.min(550), 1000);
    let t_close = arm_move_time(a.close_time_ms, a.grab_move_time_ms.min(420), 1000);
    let t_lift = arm_move_time(a.lift_time_ms, a.grab_move_time_ms.min(550), 1000);
    let t_release = arm_move_time(a.release_time_ms, 240, 600);

    // 1. Lower open claw to grab pose
    arm.set_angles(&[
        (0, a.servo0_grab, t_lower),
        (1, a.servo1_grab, t_lower),
        (2, a.id2_angle_open, t_lower),
    ]);
    let wait_lower = Duration::from_millis((t_lower as u64) + 140);
    let t0 = Instant::now();
    while t0.elapsed() < wait_lower {
        guard(mode)?;
        sleep(Duration::from_millis(25));
    }

    // 2. Close claw & sample PRAD curve
    arm.set_angle(2, a.id2_angle_close, t_close);
    sleep(Duration::from_millis(20));
    let t_cls = Instant::now();
    let wait_close = Duration::from_millis((t_close as u64) + 220);
    while t_cls.elapsed() < wait_close {
        guard(mode)?;
        if let Some(csv) = prad_csv.as_deref_mut() {
            let p2 = arm.read_pulse_timeout(2, ARM_POLL_TIMEOUT);
            let deg = p2.map_or(-1.0, |p| pulse_to_angle_cfg(p, &a));
            let _ = writeln!(
                csv,
                "{trial_id},close,{},-1,-1,{},{:.1}",
                t_cls.elapsed().as_millis(),
                p2.unwrap_or(-1),
                deg
            );
        }
        sleep(ARM_POLL_PERIOD);
    }

    // 3. Lift while recording PRAD
    arm.set_angles(&[(0, a.servo0_lift, t_lift), (1, a.servo1_lift, t_lift)]);
    sleep(Duration::from_millis(20));
    let t_lft = Instant::now();
    let wait_lift = Duration::from_millis((t_lift as u64) + 220);
    while t_lft.elapsed() < wait_lift {
        guard(mode)?;
        if let Some(csv) = prad_csv.as_deref_mut() {
            let p0 = arm.read_pulse_timeout(0, ARM_POLL_TIMEOUT);
            let p1 = arm.read_pulse_timeout(1, ARM_POLL_TIMEOUT);
            let p2 = arm.read_pulse_timeout(2, ARM_POLL_TIMEOUT);
            let deg = p2.map_or(-1.0, |p| pulse_to_angle_cfg(p, &a));
            let _ = writeln!(
                csv,
                "{trial_id},lift,{},{},{},{},{:.1}",
                t_lft.elapsed().as_millis(),
                p0.unwrap_or(-1),
                p1.unwrap_or(-1),
                p2.unwrap_or(-1),
                deg
            );
        }
        sleep(ARM_POLL_PERIOD);
    }
    if let Some(csv) = prad_csv {
        let _ = csv.sync_all();
    }

    // 4. Final PRAD verdict at lifted pose
    let read = arm.read_pulse(2);
    let prad_pulse = read.unwrap_or(-1);
    let prad_deg = if prad_pulse >= 0 {
        pulse_to_angle_cfg(prad_pulse, &a)
    } else {
        -1.0
    };
    let verdict = match read {
        None => GrabVerdict::Unknown,
        Some(p) => {
            let deg = pulse_to_angle_cfg(p, &a);
            let span = a.id2_angle_open - a.id2_angle_close;
            if !(a.pulse_min..=a.pulse_max).contains(&p)
                || span <= 1.0
                || deg > a.id2_angle_open - (span * 0.15).min(12.0)
            {
                GrabVerdict::Unknown
            } else if deg <= a.id2_angle_close + a.grab_close_tolerance_deg {
                GrabVerdict::Missed { pulse: p }
            } else {
                GrabVerdict::Held { pulse: p }
            }
        }
    };

    // 5. Hold ball in the air for operator inspection, then gently place back and home
    if hold_show_ms > 0 {
        let t_show = Instant::now();
        while t_show.elapsed() < Duration::from_millis(hold_show_ms) {
            guard(mode)?;
            sleep(Duration::from_millis(40));
        }
    }
    if matches!(verdict, GrabVerdict::Held { .. }) {
        // Set ball back down softly before opening
        arm.set_angles(&[(0, a.servo0_grab, 420), (1, a.servo1_grab, 420)]);
        sleep(Duration::from_millis(520));
        arm.set_angle(2, a.id2_angle_open, t_release);
        sleep(Duration::from_millis((t_release as u64) + 140));
    } else {
        arm.set_angle(2, a.id2_angle_open, t_release);
        sleep(Duration::from_millis((t_release as u64) + 120));
    }
    arm.set_angles(&[
        (0, a.servo0_ready, 420),
        (1, a.servo1_ready, 420),
        (2, a.id2_angle_open, 220),
    ]);
    sleep(Duration::from_millis(520));

    Ok(GrabResult {
        lower_ms: t_lower,
        close_ms: t_close,
        prad_pulse,
        prad_deg,
        verdict,
    })
}

fn verdict_tag(v: GrabVerdict) -> &'static str {
    match v {
        GrabVerdict::Held { .. } => "held",
        GrabVerdict::Missed { .. } => "missed",
        GrabVerdict::Unknown => "unknown",
    }
}

// ============================================================================
// VISION PIPELINE HELPER
// ============================================================================

struct VisionRig {
    cam: UsbCamera,
    model: YoloModel,
    scratch: CameraFrame,
    dets: Vec<Detection>,
    inf_cfg: InferenceConfig,
}

impl VisionRig {
    fn open(cam_dev: &str, model_path: &str, conf: f32, cfg: &Config) -> io::Result<Self> {
        let mut cam = UsbCamera::open(cam_dev)?;
        cam.prepare(&cfg.chassis)?;
        let model = open_model(model_path)
            .map_err(|e| io::Error::other(format!("打开 TPU 模型 {model_path} 失败: {e}")))?;
        let classes_num = model.model_classes().unwrap_or(1);
        println!(
            "[vision] 相机 {} ({}x{}) + 模型 {} (classes={classes_num}, conf={conf:.2})",
            cam_dev,
            cam.info().width,
            cam.info().height,
            model.summary()
        );
        let mut rig = Self {
            cam,
            model,
            scratch: CameraFrame::default(),
            dets: Vec::with_capacity(64),
            inf_cfg: InferenceConfig {
                classes_num,
                confidence_threshold: conf,
                iou_threshold: DEFAULT_IOU,
            },
        };
        // Warm up 2 frames
        for _ in 0..2 {
            let _ = rig.next_ball(0.0, cfg);
        }
        Ok(rig)
    }

    fn next_ball(&mut self, ema: f32, cfg: &Config) -> io::Result<(Option<BallMeasure>, f64)> {
        let t0 = Instant::now();
        let view = self.cam.frame_view(&mut self.scratch)?;
        let (w, h) = (i32::from(view.width), i32::from(view.height));
        let mut timing = InferTiming::default();
        self.model
            .infer_timed_into(&view, self.inf_cfg, Some(&mut timing), &mut self.dets)
            .map_err(|e| io::Error::other(format!("TPU 推理失败: {e}")))?;
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let m = select_primary_ball(&self.dets, self.inf_cfg.confidence_threshold)
            .map(|d| measure_ball(d, w, h, ema, cfg));
        Ok((m, ms))
    }
}

fn median_f32(vals: &[f32]) -> f32 {
    if vals.is_empty() {
        return 0.0;
    }
    let mut s = vals.to_vec();
    s.sort_by(f32::total_cmp);
    let mid = s.len() / 2;
    if s.len().is_multiple_of(2) {
        0.5 * (s[mid - 1] + s[mid])
    } else {
        s[mid]
    }
}

// ============================================================================
// MODE 1: WATCH (LIVE VISION RULER, NO CHASSIS / NO GRAB)
// ============================================================================

fn run_watch(cam_dev: &str, model_path: &str, arm_dev: &str, conf: f32, cfg: &Config) -> io::Result<()> {
    println!("================================================================");
    println!("  [视觉瞄准标尺 watch] 车轮静止，机械臂仅归位到 ready 不抓球");
    println!(
        "  当前门槛: grab_area={:.3}..{:.3} | grab_offset_px={} | center_margin={} | clip_width={}",
        cfg.grab.grab_area,
        cfg.grab.grab_area_max,
        cfg.grab.grab_offset_px,
        cfg.chassis.center_margin,
        cfg.grab.clip_width_ranging
    );
    println!("  把网球摆到爪子下方最佳点/远近左右边缘，直接读 dx 与 eff_area（Ctrl-C 退出）");
    println!("================================================================");

    if let Ok(mut arm) = Arm::open(arm_dev, 115200) {
        arm.grab_pos();
        sleep(Duration::from_millis(900));
    }
    let mut vision = VisionRig::open(cam_dev, model_path, conf, cfg)?;
    let mut gate = SimpleGate::default();
    let mut last_print = Instant::now() - Duration::from_secs(1);

    loop {
        guard(RunMode::Interactive)?;
        let (ball, ms) = vision.next_ball(gate.ema, cfg)?;
        let now = Instant::now();
        if let Some(m) = ball {
            let fired = !m.fatal_clip
                && m.eff_area < cfg.grab.grab_area_max
                && gate.update(m.eff_area, m.centered, cfg, now);
            if last_print.elapsed() >= Duration::from_millis(200) {
                let status = if fired {
                    "*** TRIGGER_READY(可立即下爪!) ***"
                } else {
                    trigger_blocker(&m, gate.ema, cfg)
                };
                println!(
                    "[watch] cx={:>5.1} (dx={:>+5.1} aim={:>+3} off={:>+4} / ±{:>2}) | w={:>3.0} h={:>3.0} | raw={:.3} eff={:.3} ema={:.3} clip={} | conf={:.2} {:>4.1}ms | {}",
                    m.cx,
                    m.dx_px,
                    m.aim_px,
                    m.off_px,
                    m.margin_px,
                    m.w,
                    m.h,
                    m.raw_area,
                    m.eff_area,
                    gate.ema,
                    u8::from(m.clipped),
                    m.conf,
                    ms,
                    status
                );
                let _ = io::stdout().flush();
                last_print = now;
            }
        } else {
            gate.reset();
            if last_print.elapsed() >= Duration::from_millis(500) {
                println!("[watch] 未检测到网球 ({ms:.1}ms)");
                let _ = io::stdout().flush();
                last_print = now;
            }
        }
    }
}

// ============================================================================
// MODE 2: SPOT (MULTI-POINT VISION + REAL GRAB ENVELOPE CALIBRATION)
// ============================================================================

#[allow(dead_code)]
#[derive(Clone, Debug)]
struct SpotRow {
    trial: usize,
    label: String,
    frames: usize,
    cx: f32,
    dx_px: f32,
    w: f32,
    h: f32,
    raw_area: f32,
    eff_area: f32,
    clipped: bool,
    fatal_clip: bool,
    conf: f32,
    would_trigger: bool,
    lower_ms: i32,
    close_ms: i32,
    prad_pulse: i32,
    prad_deg: f32,
    verdict: String,
    manual_ok: bool,
}

fn run_spot(
    cam_dev: &str,
    model_path: &str,
    arm_dev: &str,
    conf: f32,
    cfg: &Config,
    folder: &Path,
) -> io::Result<()> {
    println!("================================================================");
    println!("  [定点真值标定 spot] 采 8 帧视觉 -> 机械爪实抓 -> PRAD 验球");
    println!("  建议依次摆 5~8 个点：正中最佳点(×2)、偏远临界点、偏近临界点、偏左/偏右临界点");
    println!("  每次摆好球后按回车实抓（可先输备注如 11.5cm / far / left），测完输 q 生成精确 [grab] 配置");
    println!("================================================================");

    let mut arm = Arm::open(arm_dev, 115200)?;
    arm.grab_pos();
    sleep(Duration::from_millis(1100));
    let mut vision = VisionRig::open(cam_dev, model_path, conf, cfg)?;
    let mut csv = open_csv(&folder.join("spot_trials.csv"), SPOT_HEADER)?;
    let mut prad_csv = open_csv(&folder.join("arm_prad.csv"), PRAD_HEADER)?;
    let mut trial = load_spot_rows(&folder.join("spot_trials.csv")).len();

    loop {
        let label = prompt(&format!(
            "\n[第 {} 轮] 摆好网球后回车开始（可输位置备注如 11.5cm，输 q 结束并分析）: ",
            trial + 1
        ))?;
        if label.eq_ignore_ascii_case("q") {
            break;
        }
        let label = if label.is_empty() {
            format!("p{}", trial + 1)
        } else {
            label.replace(',', "_")
        };

        // Sample 8 vision frames before lowering arm
        let mut samples = Vec::with_capacity(8);
        let mut attempts = 0;
        while samples.len() < 8 && attempts < 24 {
            guard(RunMode::Interactive)?;
            attempts += 1;
            let (ball, _) = vision.next_ball(0.0, cfg)?;
            if let Some(m) = ball {
                samples.push(m);
            }
        }
        if samples.is_empty() {
            println!("  [跳过] 连续 24 帧未检测到网球，请调整球位再试。");
            continue;
        }
        let cx = median_f32(&samples.iter().map(|s| s.cx).collect::<Vec<_>>());
        let dx_px = median_f32(&samples.iter().map(|s| s.dx_px).collect::<Vec<_>>());
        let w = median_f32(&samples.iter().map(|s| s.w).collect::<Vec<_>>());
        let h = median_f32(&samples.iter().map(|s| s.h).collect::<Vec<_>>());
        let raw_area = median_f32(&samples.iter().map(|s| s.raw_area).collect::<Vec<_>>());
        let eff_area = median_f32(&samples.iter().map(|s| s.eff_area).collect::<Vec<_>>());
        let conf_med = median_f32(&samples.iter().map(|s| s.conf).collect::<Vec<_>>());
        let clipped = samples.iter().filter(|s| s.clipped).count() * 2 >= samples.len();
        let fatal_clip = samples.iter().filter(|s| s.fatal_clip).count() * 2 >= samples.len();
        let centered_now = samples.iter().filter(|s| s.centered).count() * 2 >= samples.len();
        let would_trigger =
            centered_now && !fatal_clip && eff_area >= cfg.grab.grab_area && eff_area < cfg.grab.grab_area_max;

        println!(
            "  [抓前视觉 {}帧] cx={:.1} dx={:+.1}px w={:.0} h={:.0} | raw={:.3} eff={:.3} clip={} fatal={} conf={:.2} | 当前配置触发={}",
            samples.len(),
            cx,
            dx_px,
            w,
            h,
            raw_area,
            eff_area,
            clipped,
            fatal_clip,
            conf_med,
            would_trigger
        );
        let _ = io::stdout().flush();

        trial += 1;
        let grab = execute_verified_grab(&mut arm, cfg, trial, 900, Some(&mut prad_csv), RunMode::Interactive)?;
        let auto_ok = matches!(grab.verdict, GrabVerdict::Held { .. });
        println!(
            "  [实抓结果] PRAD={} ({:.1}°) -> {} (自动判={})",
            grab.prad_pulse,
            grab.prad_deg,
            verdict_tag(grab.verdict),
            if auto_ok { "成功抓住" } else { "未抓住" }
        );

        let confirm = prompt(&format!(
            "  确认本次是否稳稳抓起？回车默认 [{}] (或输入 y=成功 / n=失败): ",
            if auto_ok { "y" } else { "n" }
        ))?;
        let manual_ok = if confirm.eq_ignore_ascii_case("y") {
            true
        } else if confirm.eq_ignore_ascii_case("n") {
            false
        } else {
            auto_ok
        };

        writeln!(
            csv,
            "{trial},{label},{},{cx:.1},{dx_px:.1},{w:.1},{h:.1},{raw_area:.4},{eff_area:.4},{},{},{conf_med:.3},{},{},{},{},{:.1},{},{}",
            samples.len(),
            u8::from(clipped),
            u8::from(fatal_clip),
            u8::from(would_trigger),
            grab.lower_ms,
            grab.close_ms,
            grab.prad_pulse,
            grab.prad_deg,
            verdict_tag(grab.verdict),
            u8::from(manual_ok)
        )?;
        csv.sync_all()?;
    }

    analyze_spot(folder)
}

// ============================================================================
// MODE 3: STATIC TRIGGER (VISION THRESHOLD -> AUTO CLAW GRAB, WHEELS STILL)
// ============================================================================

fn run_trigger_static(
    cam_dev: &str,
    model_path: &str,
    arm_dev: &str,
    conf: f32,
    cfg: &Config,
    folder: &Path,
    grab_delay_sec: u64,
) -> io::Result<()> {
    println!("================================================================");
    println!("  [静态视觉触发联调 trigger] 车轮不动，视觉满足阈值 -> 提示并倒计时 {grab_delay_sec}s -> 静止复采 5 帧 -> 下爪实抓！");
    println!(
        "  触发门槛: grab_area={:.3}..{:.3} | grab_offset_px={} | center_margin={} | confirm={}ms | clip_width={}",
        cfg.grab.grab_area,
        cfg.grab.grab_area_max,
        cfg.grab.grab_offset_px,
        cfg.chassis.center_margin,
        cfg.grab.grab_confirm_ms,
        cfg.grab.clip_width_ranging
    );
    println!("  操作：把网球摆到触发区，弹窗提示后请在 {grab_delay_sec} 秒内放稳并撤手；下爪抓起展示 1.5s 再放回；Ctrl-C 退出并自动出统计报告");
    println!("================================================================");

    let mut arm = Arm::open(arm_dev, 115200)?;
    arm.grab_pos();
    sleep(Duration::from_millis(1100));
    let mut vision = VisionRig::open(cam_dev, model_path, conf, cfg)?;
    let mut csv = open_csv(&folder.join("spot_trials.csv"), SPOT_HEADER)?;
    let mut prad_csv = open_csv(&folder.join("arm_prad.csv"), PRAD_HEADER)?;
    let mut gate = SimpleGate::default();
    let mut last_log = Instant::now() - Duration::from_secs(1);
    let mut need_clear = false;
    let mut clear_frames = 0u32;
    let mut total_tries = 0usize;
    let mut total_held = 0usize;

    let loop_res: io::Result<()> = (|| {
        loop {
            guard(RunMode::Interactive)?;
            let (ball, ms) = vision.next_ball(gate.ema, cfg)?;
            let now = Instant::now();

            if need_clear {
                let away = ball.is_none_or(|m| m.eff_area < cfg.grab.grab_area * 0.70 || !m.centered);
                if away {
                    clear_frames += 1;
                    if clear_frames >= 8 {
                        need_clear = false;
                        clear_frames = 0;
                        gate.reset();
                        println!("\n[就绪] 已解锁下一轮，请重新放入网球测试视觉触发...");
                        let _ = io::stdout().flush();
                    }
                } else {
                    clear_frames = 0;
                    if last_log.elapsed() >= Duration::from_millis(600) {
                        println!("  [等待移走网球] 移走或挪远网球后自动解锁下一轮...");
                        let _ = io::stdout().flush();
                        last_log = now;
                    }
                }
                continue;
            }

            let Some(m) = ball else {
                gate.reset();
                if last_log.elapsed() >= Duration::from_millis(700) {
                    println!("[等待球] 未检测到网球 ({ms:.1}ms)");
                    let _ = io::stdout().flush();
                    last_log = now;
                }
                continue;
            };

            let safe_range = !m.fatal_clip && m.eff_area < cfg.grab.grab_area_max;
            let fired = safe_range && gate.update(m.eff_area, m.centered, cfg, now);

            if fired {
                let next_idx = total_tries + 1;
                println!("\n================================================================");
                println!(
                    "  >>> [准备下爪！第 {next_idx} 次已触发阈值，{grab_delay_sec} 秒后自动下爪抓球！] <<<"
                );
                println!(
                    "  [触发瞬间] cx={:.1} dx={:+.1} off={:+} / ±{} | raw={:.3} eff={:.3} ema={:.3} clip={} conf={:.2}",
                    m.cx, m.dx_px, m.off_px, m.margin_px, m.raw_area, m.eff_area, gate.ema, m.clipped, m.conf
                );
                if grab_delay_sec > 0 {
                    println!("  >>> 请立刻将球放稳并撤手，倒计时结束将重采 5 帧静态位置后下爪 <<<");
                }
                println!("================================================================");
                let _ = io::stdout().flush();

                if grab_delay_sec > 0 {
                    for sec in (1..=grab_delay_sec).rev() {
                        println!("  [准备下爪] 倒计时 {sec} 秒...");
                        let _ = io::stdout().flush();
                        let tick = Instant::now();
                        while tick.elapsed() < Duration::from_secs(1) {
                            guard(RunMode::Interactive)?;
                            sleep(Duration::from_millis(40));
                        }
                    }
                }

                // Re-sample 5 clean static frames right before lowering (hand is out of the way!)
                let mut static_samples = Vec::with_capacity(5);
                let mut tries = 0;
                while static_samples.len() < 5 && tries < 14 {
                    guard(RunMode::Interactive)?;
                    tries += 1;
                    if let (Some(sm), _) = vision.next_ball(0.0, cfg)? {
                        static_samples.push(sm);
                    }
                }
                if static_samples.is_empty() {
                    println!("  [取消本次下爪] 倒计时结束时未检测到网球，重新等待下一轮。");
                    let _ = io::stdout().flush();
                    gate.reset();
                    continue;
                }

                let cx = median_f32(&static_samples.iter().map(|s| s.cx).collect::<Vec<_>>());
                let dx_px = median_f32(&static_samples.iter().map(|s| s.dx_px).collect::<Vec<_>>());
                let w = median_f32(&static_samples.iter().map(|s| s.w).collect::<Vec<_>>());
                let h = median_f32(&static_samples.iter().map(|s| s.h).collect::<Vec<_>>());
                let raw_area = median_f32(&static_samples.iter().map(|s| s.raw_area).collect::<Vec<_>>());
                let eff_area = median_f32(&static_samples.iter().map(|s| s.eff_area).collect::<Vec<_>>());
                let conf_med = median_f32(&static_samples.iter().map(|s| s.conf).collect::<Vec<_>>());
                let clipped = static_samples.iter().filter(|s| s.clipped).count() * 2 >= static_samples.len();
                let fatal_clip = static_samples.iter().filter(|s| s.fatal_clip).count() * 2 >= static_samples.len();

                println!(
                    "  [下爪前静止 {}帧] cx={:.1} dx={:+.1}px w={:.0} h={:.0} | raw={:.3} eff={:.3} clip={} conf={:.2} -> 立即下爪！",
                    static_samples.len(),
                    cx,
                    dx_px,
                    w,
                    h,
                    raw_area,
                    eff_area,
                    clipped,
                    conf_med
                );
                let _ = io::stdout().flush();

                total_tries += 1;
                let res = execute_verified_grab(
                    &mut arm,
                    cfg,
                    total_tries,
                    1500,
                    Some(&mut prad_csv),
                    RunMode::Interactive,
                )?;
                let held = matches!(res.verdict, GrabVerdict::Held { .. });
                if held {
                    total_held += 1;
                } else {
                    let _ = arm_signal_blink(&mut arm, &cfg.arm, 2, RunMode::Interactive);
                }
                println!(
                    "<<< [第 {total_tries} 次抓取判定] PRAD={} ({:.1}°) -> {} | 累计成功 {total_held}/{total_tries} ({:.0}%)",
                    res.prad_pulse,
                    res.prad_deg,
                    verdict_tag(res.verdict),
                    100.0 * total_held as f64 / total_tries as f64
                );
                writeln!(
                    csv,
                    "{total_tries},trigger_{total_tries},{},{cx:.1},{dx_px:.1},{w:.1},{h:.1},{raw_area:.4},{eff_area:.4},{},{},{conf_med:.3},1,{},{},{},{:.1},{},{}",
                    static_samples.len(),
                    u8::from(clipped),
                    u8::from(fatal_clip),
                    res.lower_ms,
                    res.close_ms,
                    res.prad_pulse,
                    res.prad_deg,
                    verdict_tag(res.verdict),
                    u8::from(held)
                )?;
                csv.sync_all()?;
                gate.reset();
                need_clear = true;
                clear_frames = 0;
                last_log = Instant::now();
            } else if last_log.elapsed() >= Duration::from_millis(300) {
                let reason = if !safe_range {
                    trigger_blocker(&m, gate.ema, cfg)
                } else if gate.engaged && m.centered {
                    "CONFIRMING(驻留确认中...)"
                } else {
                    trigger_blocker(&m, gate.ema, cfg)
                };
                println!(
                    "[追踪] dx={:>+5.1} off={:>+4}/±{:>2} | raw={:.3} eff={:.3} ema={:.3} (门槛 {:.3}..{:.3}) clip={} | {}",
                    m.dx_px,
                    m.off_px,
                    m.margin_px,
                    m.raw_area,
                    m.eff_area,
                    gate.ema,
                    cfg.grab.grab_area,
                    cfg.grab.grab_area_max,
                    u8::from(m.clipped),
                    reason
                );
                let _ = io::stdout().flush();
                last_log = now;
            }
        }
    })();

    println!(
        "\n=== trigger 联调结束：共 {total_tries} 次，成功 {total_held} 次，失败 {} 次 ===",
        total_tries.saturating_sub(total_held)
    );
    if total_tries > 0 {
        let _ = analyze_spot(folder);
    }
    let _ = Command::new("sync").status();
    if CANCEL.load(Ordering::SeqCst) {
        Ok(())
    } else {
        loop_res
    }
}

// ============================================================================
// MODE 4: AUTONOMOUS APPROACH -> TRIGGER -> GRAB -> SHOW -> RETURN (UNTETHERED)
// ============================================================================

fn wheel_dist_mm(start: (i32, i32), cur: (i32, i32), cfg: &Config) -> (f64, f64) {
    let mm_per_tick =
        std::f64::consts::PI * f64::from(cfg.chassis.wheel_diameter_mm) / f64::from(cfg.motor.ppr.max(1));
    let dl = i64::from(cur.0.wrapping_sub(start.0)) as f64 * f64::from(cfg.chassis.encoder_left_sign) * mm_per_tick;
    let dr = i64::from(cur.1.wrapping_sub(start.1)) as f64 * f64::from(cfg.chassis.encoder_right_sign) * mm_per_tick;
    (dl, dr)
}

struct DriveSpec<'a> {
    cam_dev: &'a str,
    model_path: &'a str,
    motor_dev: &'a str,
    arm_dev: &'a str,
    conf: f32,
    folder: &'a Path,
    wait_sec: u64,
    handshake: bool,
}

fn run_trigger_drive(spec: DriveSpec<'_>, cfg: &Config) -> io::Result<()> {
    let DriveSpec {
        cam_dev,
        model_path,
        motor_dev,
        arm_dev,
        conf,
        folder,
        wait_sec,
        handshake,
    } = spec;
    let mode = RunMode::Detached;
    install_handlers(mode);
    fs::create_dir_all(folder)?;
    if handshake {
        await_start_handshake(folder)?;
    }

    println!("================================================================");
    println!("  [视觉+底盘+机械爪端到端闭环联调 drive]");
    println!(
        "  门槛: grab_area={:.3}..{:.3} | offset={}px | margin={}px | confirm={}ms | motor=scale:{}/min:{}",
        cfg.grab.grab_area,
        cfg.grab.grab_area_max,
        cfg.grab.grab_offset_px,
        cfg.chassis.center_margin,
        cfg.grab.grab_confirm_ms,
        cfg.motor.speed_scale,
        cfg.motor.min_speed
    );
    println!("================================================================");

    let mut arm = Arm::open(arm_dev, 115200)?;
    arm.grab_pos();
    let mut vision = VisionRig::open(cam_dev, model_path, conf, cfg)?;
    let motor_cfg = MotorConfig {
        device: motor_dev.to_string(),
        speed_scale: cfg.motor.speed_scale,
        min_speed: cfg.motor.min_speed,
        ppr: cfg.motor.ppr,
        pwm_freq: cfg.motor.pwm_freq,
    };
    let mut motor = Motor::open(&motor_cfg)?;

    wait_countdown(
        "请拔掉网线，在车正前方 40~100 cm 放 1 颗网球并撤开",
        wait_sec,
        mode,
    )?;

    let mut trace = open_csv(&folder.join("drive_trace.csv"), DRIVE_TRACE_HEADER)?;
    let mut prad_csv = open_csv(&folder.join("arm_prad.csv"), PRAD_HEADER)?;
    let mut gate = SimpleGate::default();

    let enc_start = motor.read_encoder().unwrap_or((0, 0));
    let mut prev_enc = enc_start;
    let mut prev_t = Instant::now();
    let started = Instant::now();
    let mut frame_idx = 0u32;
    let mut backoffs = 0u32;
    let mut max_area_seen = 0.0_f32;
    let mut stop_area = 0.0_f32;
    let mut stop_off = 0i32;
    let mut trigger_ms: i64 = -1;
    let mut outcome = "timeout_no_trigger".to_string();
    let mut last_ball: Option<BallMeasure> = None;
    let mut stuck_since: Option<Instant> = None;
    let mut stuck_anchor_mm = 0.0_f64;

    // Approach & trigger loop (hard caps: 12s or 1350mm forward travel)
    let approach_res = (|| -> io::Result<bool> {
        let mut prev_off: Option<i32> = None;
        while started.elapsed() < Duration::from_secs(12) {
            guard(mode)?;
            frame_idx += 1;
            let (ball, _) = vision.next_ball(gate.ema, cfg)?;
            let now = Instant::now();
            let enc_cur = motor.read_encoder().unwrap_or(prev_enc);
            let (dl, dr) = wheel_dist_mm(enc_start, enc_cur, cfg);
            let dist_mm = 0.5 * (dl + dr);
            let (sdl, sdr) = wheel_dist_mm(prev_enc, enc_cur, cfg);
            let dt = now.saturating_duration_since(prev_t).as_secs_f64().max(0.005);
            let v_mm_s = 0.5 * (sdl + sdr) / dt;
            prev_enc = enc_cur;
            prev_t = now;

            if dist_mm > 1350.0 {
                motor.brake();
                outcome = "abort_max_dist_1350mm".into();
                return Ok(false);
            }

            let Some(m) = ball else {
                gate.reset();
                prev_off = None;
                motor.brake();
                let _ = writeln!(
                    trace,
                    "{},{frame_idx},no_ball,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,{dist_mm:.1},{v_mm_s:.1},0",
                    started.elapsed().as_millis()
                );
                continue;
            };
            last_ball = Some(m);
            max_area_seen = max_area_seen.max(m.eff_area);

            // Too close / fatal clip -> brief controlled reverse then re-approach (max 3 times)
            if m.fatal_clip || m.eff_area >= cfg.grab.grab_area_max {
                motor.brake();
                gate.reset();
                prev_off = None;
                backoffs += 1;
                let _ = writeln!(
                    trace,
                    "{},{frame_idx},backoff_{backoffs},{:.1},{:.1},{},{},{:.0},{:.0},{:.4},{:.4},{:.4},{},{},{},0,0,0,{dist_mm:.1},{v_mm_s:.1},{:.2}",
                    started.elapsed().as_millis(),
                    m.cx, m.dx_px, m.off_px, m.margin_px, m.w, m.h, m.raw_area, m.eff_area, gate.ema,
                    u8::from(m.clipped), u8::from(m.fatal_clip), u8::from(m.centered), m.conf
                );
                if backoffs > 3 {
                    outcome = "abort_too_many_backoffs".into();
                    return Ok(false);
                }
                let rev = -cfg.chassis.backward_speed.clamp(15, 45);
                motor.drive(rev, rev);
                sleep(Duration::from_millis(cfg.grab.grab_backoff_ms.clamp(100, 260)));
                motor.brake();
                sleep(Duration::from_millis(160));
                continue;
            }

            let fired = gate.update(m.eff_area, m.centered, cfg, now);

            if gate.engaged && m.centered {
                motor.brake();
                let state = if fired { "trigger_fire" } else { "gate_brake_confirm" };
                let _ = writeln!(
                    trace,
                    "{},{frame_idx},{state},{:.1},{:.1},{},{},{:.0},{:.0},{:.4},{:.4},{:.4},{},{},{},1,0,0,{dist_mm:.1},{v_mm_s:.1},{:.2}",
                    started.elapsed().as_millis(),
                    m.cx, m.dx_px, m.off_px, m.margin_px, m.w, m.h, m.raw_area, m.eff_area, gate.ema,
                    u8::from(m.clipped), u8::from(m.fatal_clip), u8::from(m.centered), m.conf
                );
                if fired {
                    stop_area = m.eff_area;
                    stop_off = m.off_px;
                    trigger_ms = started.elapsed().as_millis() as i64;
                    return Ok(true);
                }
                continue;
            }

            // Visual servo approach (mirrors akars chassis tiers + PD steering)
            let base = if gate.ema < cfg.chassis.chase_far_area {
                cfg.chassis.chase_speed_far
            } else if gate.ema < cfg.chassis.chase_mid_area {
                cfg.chassis.chase_speed_mid
            } else {
                cfg.chassis.chase_speed_near
            };

            // Detect stalled short of grab_area (exact diagnosis of "停在球前不下爪")
            let mut creep_boost = 0i32;
            if m.centered && gate.ema >= cfg.grab.grab_area * 0.50 && gate.ema < cfg.grab.grab_area {
                if (dist_mm - stuck_anchor_mm).abs() < 6.0 {
                    let s = *stuck_since.get_or_insert(now);
                    if now.duration_since(s) >= Duration::from_millis(450) {
                        creep_boost = 6;
                    }
                } else {
                    stuck_anchor_mm = dist_mm;
                    stuck_since = Some(now);
                }
            } else {
                stuck_since = None;
                stuck_anchor_mm = dist_mm;
            }

            let half_w = (f32::from(vision.cam.info().width).max(1.0)) * 0.5;
            let (lcmd, rcmd, state) = if !m.centered && gate.ema >= cfg.chassis.turn_inplace_area {
                let turn = cfg.chassis.turn_pulse_speed.clamp(15, 45);
                if m.off_px > 0 {
                    (turn, -turn, "align_inplace")
                } else {
                    (-turn, turn, "align_inplace")
                }
            } else {
                let err = m.off_px as f32 / half_w;
                let derr = prev_off.map_or(0.0, |p| (m.off_px - p) as f32 / half_w);
                let steer = (cfg.chassis.pd_kp * err + cfg.chassis.pd_kd * derr)
                    .round()
                    .clamp(-35.0, 35.0) as i32;
                let fwd = (base + creep_boost).clamp(1, 100);
                (
                    (fwd + steer).clamp(-100, 100),
                    (fwd - steer).clamp(-100, 100),
                    if creep_boost > 0 {
                        "creep_boost"
                    } else {
                        "approach"
                    },
                )
            };
            prev_off = Some(m.off_px);
            motor.drive(lcmd, rcmd);
            let _ = writeln!(
                trace,
                "{},{frame_idx},{state},{:.1},{:.1},{},{},{:.0},{:.0},{:.4},{:.4},{:.4},{},{},{},0,{lcmd},{rcmd},{dist_mm:.1},{v_mm_s:.1},{:.2}",
                started.elapsed().as_millis(),
                m.cx, m.dx_px, m.off_px, m.margin_px, m.w, m.h, m.raw_area, m.eff_area, gate.ema,
                u8::from(m.clipped), u8::from(m.fatal_clip), u8::from(m.centered), m.conf
            );
        }
        motor.brake();
        Ok(false)
    })();
    motor.brake();
    let _ = trace.sync_all();

    let triggered = approach_res?;
    let mut grab_summary = "未触发抓球".to_string();
    if triggered {
        sleep(Duration::from_millis(120));
        let grab = execute_verified_grab(&mut arm, cfg, 1, 2000, Some(&mut prad_csv), mode)?;
        let held = matches!(grab.verdict, GrabVerdict::Held { .. });
        outcome = if held {
            "PASS_TRIGGERED_AND_HELD".into()
        } else {
            "FAIL_TRIGGERED_BUT_MISSED".into()
        };
        grab_summary = format!(
            "verdict={} | PRAD={} ({:.1}°)",
            verdict_tag(grab.verdict),
            grab.prad_pulse,
            grab.prad_deg
        );
        if !held {
            let _ = arm_signal_blink(&mut arm, &cfg.arm, 3, mode);
        }
    } else {
        let _ = arm_signal_blink(&mut arm, &cfg.arm, 3, mode);
    }

    // Controlled reverse back ~450mm so car steps cleanly away from the ball
    sleep(Duration::from_millis(400));
    let rev_start = motor.read_encoder().unwrap_or((0, 0));
    let rev_t0 = Instant::now();
    let rev_cmd = -cfg.chassis.backward_speed.clamp(24, 55);
    while rev_t0.elapsed() < Duration::from_millis(2600) {
        if CANCEL.load(Ordering::SeqCst) {
            break;
        }
        let cur = motor.read_encoder().unwrap_or(rev_start);
        let (dl, dr) = wheel_dist_mm(rev_start, cur, cfg);
        if -0.5 * (dl + dr) >= 430.0 {
            break;
        }
        motor.drive(rev_cmd, rev_cmd);
        sleep(Duration::from_millis(20));
    }
    motor.brake();
    sleep(Duration::from_millis(180));
    motor.standby();

    let diag_note = if !triggered {
        if let Some(m) = last_ball {
            format!(
                "最后观测: dx={:+.1} off={:+} / ±{} | eff={:.3} (门槛 {:.3}..{:.3}) clip={} -> 阻塞原因: {}",
                m.dx_px,
                m.off_px,
                m.margin_px,
                m.eff_area,
                cfg.grab.grab_area,
                cfg.grab.grab_area_max,
                m.clipped,
                trigger_blocker(&m, gate.ema, cfg)
            )
        } else {
            "全程未检测到网球，请检查光线/模型/相机视角".into()
        }
    } else {
        format!(
            "触发时刻={}ms | 触发面积={:.3} | 触发偏差={:+}px | {}",
            trigger_ms, stop_area, stop_off, grab_summary
        )
    };

    let summary = format!(
        "\
================================================================
  视觉 + 机械爪端到端联调报告 (drive)
================================================================
结论: {outcome}
总帧数: {frame_idx} | 退让次数: {backoffs} | 最大观测面积: {max_area_seen:.3}
详情: {diag_note}
原始逐帧追踪: {}/drive_trace.csv
================================================================
",
        folder.display()
    );
    print!("{summary}");
    let mut f = File::create(folder.join("drive_summary.txt"))?;
    f.write_all(summary.as_bytes())?;
    f.sync_all()?;
    File::create(folder.join("complete"))?.sync_all()?;
    let _ = io::stdout().flush();
    let _ = io::stderr().flush();
    let _ = Command::new("sync").status();
    Ok(())
}

// ============================================================================
// SPOT ANALYSIS -> EXACT [grab] + [chassis] + [arm] RECOMMENDATION
// ============================================================================

#[derive(Debug, PartialEq)]
struct GrabRecommendation {
    held_count: usize,
    missed_count: usize,
    grab_offset_px: i32,
    grab_area: f32,
    grab_area_max: f32,
    center_margin: i32,
    clip_width_ranging: bool,
    pre_lower_area: f32,
    empty_deg: Option<f32>,
    held_deg: Option<f32>,
    grab_close_tolerance_deg: f32,
}

fn compute_grab_recommendation(rows: &[SpotRow]) -> GrabRecommendation {
    let held: Vec<&SpotRow> = rows.iter().filter(|r| r.manual_ok).collect();
    let missed: Vec<&SpotRow> = rows.iter().filter(|r| !r.manual_ok).collect();

    if held.is_empty() {
        return GrabRecommendation {
            held_count: 0,
            missed_count: missed.len(),
            grab_offset_px: 0,
            grab_area: 0.30,
            grab_area_max: 0.46,
            center_margin: 35,
            clip_width_ranging: true,
            pre_lower_area: 0.14,
            empty_deg: None,
            held_deg: None,
            grab_close_tolerance_deg: 15.0,
        };
    }

    let dx_vals: Vec<f32> = held.iter().map(|r| r.dx_px).collect();
    let grab_offset_px = median_f32(&dx_vals).round() as i32;

    // Centered held samples determine the clean distance (area) envelope
    let mut held_areas: Vec<f32> = held
        .iter()
        .filter(|r| (r.dx_px - grab_offset_px as f32).abs() <= 45.0)
        .map(|r| r.eff_area)
        .collect();
    if held_areas.is_empty() {
        held_areas = held.iter().map(|r| r.eff_area).collect();
    }
    held_areas.sort_by(f32::total_cmp);
    let held_min = held_areas[0];
    let held_med = median_f32(&held_areas);
    let held_max = *held_areas.last().unwrap();

    // Far misses (centered, smaller than held_med) give a strict lower bound for grab_area
    let far_miss_max = missed
        .iter()
        .filter(|r| (r.dx_px - grab_offset_px as f32).abs() <= 45.0 && r.eff_area < held_med)
        .map(|r| r.eff_area)
        .fold(0.0_f32, f32::max);

    // Near misses (centered, larger than held_med) give a strict upper bound for grab_area_max
    let near_miss_min = missed
        .iter()
        .filter(|r| (r.dx_px - grab_offset_px as f32).abs() <= 45.0 && r.eff_area > held_med)
        .map(|r| r.eff_area)
        .fold(f32::INFINITY, f32::min);

    // Place grab_area safely inside the proven capture zone:
    // above far_miss_max, below held_med so the robot never stalls short of the sweet spot.
    let grab_area = if far_miss_max > 0.0 && far_miss_max < held_min {
        0.5 * (far_miss_max + held_min) + 0.01
    } else if far_miss_max > 0.0 && far_miss_max < held_med {
        (far_miss_max + 0.025).min(held_med - 0.01)
    } else {
        (held_min + (held_med - held_min) * 0.25).max(held_min)
    }
    .clamp(0.12, 0.50);

    let grab_area_max = if near_miss_min.is_finite() && near_miss_min > held_max {
        0.5 * (held_max + near_miss_min)
    } else if near_miss_min.is_finite() && near_miss_min > grab_area + 0.06 {
        near_miss_min - 0.015
    } else {
        (held_max + 0.08).max(grab_area + 0.14)
    }
    .clamp(grab_area + 0.08, 0.72);

    // Lateral envelope from held samples (keep safe 80% of max proven lateral offset, clamped 22..50)
    let max_lat = held
        .iter()
        .map(|r| (r.dx_px - grab_offset_px as f32).abs())
        .fold(0.0_f32, f32::max);
    let center_margin = if max_lat >= 15.0 {
        (max_lat * 0.80).round() as i32
    } else {
        35
    }
    .clamp(22, 50);

    let clip_width_ranging = held.iter().any(|r| r.clipped);
    let pre_lower_area = (grab_area * 0.45).clamp(0.08, grab_area - 0.04);

    let held_degs: Vec<f32> = held
        .iter()
        .filter(|r| r.prad_deg > 0.0)
        .map(|r| r.prad_deg)
        .collect();
    let empty_degs: Vec<f32> = missed
        .iter()
        .filter(|r| r.prad_deg > 0.0)
        .map(|r| r.prad_deg)
        .collect();
    let held_deg = (!held_degs.is_empty()).then(|| median_f32(&held_degs));
    let empty_deg = (!empty_degs.is_empty()).then(|| median_f32(&empty_degs));
    let grab_close_tolerance_deg = match (empty_deg, held_deg) {
        (Some(e), Some(h)) if (h - e).abs() >= 18.0 => ((h - e).abs() * 0.35).clamp(10.0, 22.0),
        _ => 15.0,
    };

    GrabRecommendation {
        held_count: held.len(),
        missed_count: missed.len(),
        grab_offset_px,
        grab_area: (grab_area * 1000.0).round() / 1000.0,
        grab_area_max: (grab_area_max * 1000.0).round() / 1000.0,
        center_margin,
        clip_width_ranging,
        pre_lower_area: (pre_lower_area * 1000.0).round() / 1000.0,
        empty_deg,
        held_deg,
        grab_close_tolerance_deg: (grab_close_tolerance_deg * 10.0).round() / 10.0,
    }
}

fn load_spot_rows(path: &Path) -> Vec<SpotRow> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    text.lines()
        .skip(1)
        .filter_map(|line| {
            let c: Vec<&str> = line.split(',').collect();
            if c.len() < 19 {
                return None;
            }
            Some(SpotRow {
                trial: c[0].parse().ok()?,
                label: c[1].to_string(),
                frames: c[2].parse().ok()?,
                cx: c[3].parse().ok()?,
                dx_px: c[4].parse().ok()?,
                w: c[5].parse().ok()?,
                h: c[6].parse().ok()?,
                raw_area: c[7].parse().ok()?,
                eff_area: c[8].parse().ok()?,
                clipped: c[9].trim() == "1",
                fatal_clip: c[10].trim() == "1",
                conf: c[11].parse().ok()?,
                would_trigger: c[12].trim() == "1",
                lower_ms: c[13].parse().ok()?,
                close_ms: c[14].parse().ok()?,
                prad_pulse: c[15].parse().ok()?,
                prad_deg: c[16].parse().ok()?,
                verdict: c[17].to_string(),
                manual_ok: c[18].trim() == "1",
            })
        })
        .collect()
}

fn analyze_spot(folder: &Path) -> io::Result<()> {
    let rows = load_spot_rows(&folder.join("spot_trials.csv"));
    if rows.is_empty() {
        return Err(io::Error::other(format!(
            "目录 {} 中没有找到 spot_trials.csv 样本",
            folder.display()
        )));
    }
    let rec = compute_grab_recommendation(&rows);
    let warn = if rec.held_count == 0 {
        "  [警告] 本次无成功抓球样本，以下为默认值，请重新摆放并实抓！\n"
    } else {
        ""
    };
    let report = format!(
        "\
================================================================
  视觉 + 机械爪定点真值包络报告
  样本数: 总计={} | 成功抓住={} | 未抓住={}
================================================================
{warn}[1] 实测抓球包络摘要
  推荐相机水平偏置     grab_offset_px     = {:+} px
  推荐下爪面积门槛     grab_area          = {:.3}
  推荐过近退让上限     grab_area_max      = {:.3}
  推荐居中允许半宽     center_margin      = {} px
  贴底宽度反推开关     clip_width_ranging = {}
  推荐提前预降面积     pre_lower_area     = {:.3}
  空合 / 持球夹爪角    empty={:?}° / held={:?}° -> 容差 {:.1}°

[2] 可直接贴入 /root/akars.toml 的推荐块
[chassis]
center_margin = {}

[grab]
grab_area = {:.3}
grab_area_max = {:.3}
grab_offset_px = {}
clip_width_ranging = {}

[arm]
pre_lower_area = {:.3}
grab_close_tolerance_deg = {:.1}
================================================================
",
        rows.len(),
        rec.held_count,
        rec.missed_count,
        rec.grab_offset_px,
        rec.grab_area,
        rec.grab_area_max,
        rec.center_margin,
        rec.clip_width_ranging,
        rec.pre_lower_area,
        rec.empty_deg,
        rec.held_deg,
        rec.grab_close_tolerance_deg,
        rec.center_margin,
        rec.grab_area,
        rec.grab_area_max,
        rec.grab_offset_px,
        rec.clip_width_ranging,
        rec.pre_lower_area,
        rec.grab_close_tolerance_deg,
    );
    print!("{report}");
    let out = folder.join("grab_recommendation.txt");
    let mut f = File::create(&out)?;
    f.write_all(report.as_bytes())?;
    f.sync_all()?;
    println!("报告已保存至 {}", out.display());
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut cam_dev = DEFAULT_CAMERA.to_string();
    let mut model_path = DEFAULT_MODEL.to_string();
    let mut motor_dev = DEFAULT_MOTOR.to_string();
    let mut arm_dev = DEFAULT_ARM.to_string();
    let mut config_path = DEFAULT_CONFIG.to_string();
    let mut conf = DEFAULT_CONF;
    let mut wait_sec = DEFAULT_DRIVE_WAIT_SEC;
    let mut grab_delay_sec = DEFAULT_TRIGGER_DELAY_SEC;
    let mut handshake = false;
    let mut ov = Overrides::default();
    let mut positional = Vec::new();

    let mut i = 0;
    while i < args.len() {
        let next = |idx: usize| args.get(idx + 1).cloned();
        match args[i].as_str() {
            "--camera" => if let Some(v) = next(i) { cam_dev = v; i += 2; } else { break; },
            "--model" => if let Some(v) = next(i) { model_path = v; i += 2; } else { break; },
            "--motor" => if let Some(v) = next(i) { motor_dev = v; i += 2; } else { break; },
            "--arm" => if let Some(v) = next(i) { arm_dev = v; i += 2; } else { break; },
            "--config" => if let Some(v) = next(i) { config_path = v; i += 2; } else { break; },
            "--conf" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { conf = v; i += 2; } else { break; },
            "--wait-sec" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { wait_sec = v; i += 2; } else { break; },
            "--grab-delay-sec" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { grab_delay_sec = v; i += 2; } else { break; },
            "--grab-area" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.grab_area = Some(v); i += 2; } else { break; },
            "--grab-area-max" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.grab_area_max = Some(v); i += 2; } else { break; },
            "--grab-offset-px" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.grab_offset_px = Some(v); i += 2; } else { break; },
            "--center-margin" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.center_margin = Some(v); i += 2; } else { break; },
            "--confirm-ms" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.confirm_ms = Some(v); i += 2; } else { break; },
            "--lower-ms" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.lower_ms = Some(v); i += 2; } else { break; },
            "--close-ms" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.close_ms = Some(v); i += 2; } else { break; },
            "--lift-ms" => if let Some(v) = next(i).and_then(|s| s.parse().ok()) { ov.lift_ms = Some(v); i += 2; } else { break; },
            "--handshake" => { handshake = true; i += 1; }
            other => { positional.push(other.to_string()); i += 1; }
        }
    }

    let res = match positional.as_slice() {
        [cmd] if cmd == "--check" => exclusive().and_then(|()| {
            let cfg = load_board_config(Path::new(&config_path), &ov)?;
            println!(
                "视觉+机械爪联调程序就绪：grab_area={:.3}..{:.3} | grab_offset_px={} | center_margin={} | confirm={}ms | clip_width={}",
                cfg.grab.grab_area,
                cfg.grab.grab_area_max,
                cfg.grab.grab_offset_px,
                cfg.chassis.center_margin,
                cfg.grab.grab_confirm_ms,
                cfg.grab.clip_width_ranging
            );
            println!(
                "机械臂角度 {} -> ready=({:.0},{:.0}) grab=({:.0},{:.0}) lift=({:.0},{:.0}) claw=({:.0}->{:.0})。仅检查未开硬件。",
                config_path,
                cfg.arm.servo0_ready,
                cfg.arm.servo1_ready,
                cfg.arm.servo0_grab,
                cfg.arm.servo1_grab,
                cfg.arm.servo0_lift,
                cfg.arm.servo1_lift,
                cfg.arm.id2_angle_open,
                cfg.arm.id2_angle_close
            );
            Ok(())
        }),
        [cmd, folder] if cmd == "--analyze" => analyze_spot(Path::new(folder)),
        [cmd] if cmd == "--watch" => {
            install_handlers(RunMode::Interactive);
            exclusive().and_then(|()| {
                let cfg = load_board_config(Path::new(&config_path), &ov)?;
                run_watch(&cam_dev, &model_path, &arm_dev, conf, &cfg)
            })
        }
        [cmd, folder] if cmd == "--spot" => {
            install_handlers(RunMode::Interactive);
            exclusive().and_then(|()| {
                let cfg = load_board_config(Path::new(&config_path), &ov)?;
                let dir = Path::new(folder);
                fs::create_dir_all(dir)?;
                run_spot(&cam_dev, &model_path, &arm_dev, conf, &cfg, dir)
            })
        }
        [cmd, folder] if cmd == "--trigger" => {
            install_handlers(RunMode::Interactive);
            exclusive().and_then(|()| {
                let cfg = load_board_config(Path::new(&config_path), &ov)?;
                let dir = Path::new(folder);
                fs::create_dir_all(dir)?;
                run_trigger_static(
                    &cam_dev,
                    &model_path,
                    &arm_dev,
                    conf,
                    &cfg,
                    dir,
                    grab_delay_sec,
                )
            })
        }
        [cmd, folder] if cmd == "--drive" => exclusive().and_then(|()| {
            let cfg = load_board_config(Path::new(&config_path), &ov)?;
            run_trigger_drive(
                DriveSpec {
                    cam_dev: &cam_dev,
                    model_path: &model_path,
                    motor_dev: &motor_dev,
                    arm_dev: &arm_dev,
                    conf,
                    folder: Path::new(folder),
                    wait_sec,
                    handshake,
                },
                &cfg,
            )
        }),
        _ => Err(io::Error::other(
            "用法: grab-cal [--check | --watch | --spot DIR | --trigger DIR | --drive DIR | --analyze DIR] [--config /root/akars.toml] [--model /root/active.cvimodel] [--grab-area 0.30] [--grab-offset-px 35]",
        )),
    };

    if let Err(err) = res {
        eprintln!("[grab_cal] {err}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_row(
        trial: usize,
        dx_px: f32,
        eff_area: f32,
        clipped: bool,
        prad_deg: f32,
        manual_ok: bool,
    ) -> SpotRow {
        SpotRow {
            trial,
            label: format!("p{trial}"),
            frames: 8,
            cx: 320.0 + dx_px,
            dx_px,
            w: 220.0,
            h: if clipped { 170.0 } else { 220.0 },
            raw_area: eff_area * if clipped { 0.82 } else { 1.0 },
            eff_area,
            clipped,
            fatal_clip: false,
            conf: 0.92,
            would_trigger: true,
            lower_ms: 420,
            close_ms: 300,
            prad_pulse: 1100,
            prad_deg,
            verdict: if manual_ok { "held".into() } else { "missed".into() },
            manual_ok,
        }
    }

    #[test]
    fn spot_envelope_derives_offset_area_bounds_and_clip_flag() {
        let rows = vec![
            mk_row(1, 34.0, 0.21, false, 41.0, false), // too far miss
            mk_row(2, 36.0, 0.27, false, 84.0, true),  // far edge held
            mk_row(3, 35.0, 0.32, false, 86.0, true),  // sweet spot held
            mk_row(4, 37.0, 0.38, true, 85.0, true),   // close clipped held
            mk_row(5, 35.0, 0.45, true, 42.0, false),  // too close miss
            mk_row(6, 5.0, 0.31, false, 83.0, true),   // left edge held (-30px)
            mk_row(7, 66.0, 0.32, false, 82.0, true),  // right edge held (+31px)
        ];
        let rec = compute_grab_recommendation(&rows);
        assert_eq!(rec.held_count, 5);
        assert_eq!(rec.missed_count, 2);
        assert!((rec.grab_offset_px - 35).abs() <= 2);
        assert!(
            rec.grab_area > 0.21 && rec.grab_area <= 0.28,
            "grab_area={} should sit safely between far miss 0.21 and sweet spot 0.32",
            rec.grab_area
        );
        assert!(
            rec.grab_area_max > 0.38 && rec.grab_area_max < 0.45,
            "grab_area_max={} should sit between close held 0.38 and near miss 0.45",
            rec.grab_area_max
        );
        assert!(rec.clip_width_ranging);
        assert!((22..=32).contains(&rec.center_margin));
        assert!((rec.grab_close_tolerance_deg - 15.0).abs() <= 2.5);
    }

    #[test]
    fn empty_held_returns_safe_fallback() {
        let rows = vec![mk_row(1, 35.0, 0.20, false, 41.0, false)];
        let rec = compute_grab_recommendation(&rows);
        assert_eq!(rec.held_count, 0);
        assert_eq!(rec.missed_count, 1);
    }
}
