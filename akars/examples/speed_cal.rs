use akars::arm::Arm;
use akars::config::{self, ArmConfig};
use akars::linux::{self, PollFd};
use akars::motor::{Motor, MotorConfig};
use std::fs::{self, File, OpenOptions};
use std::io::{self, IsTerminal, Write};
use std::path::Path;
use std::process::{self, Command, ExitCode};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

// Calibrated AKA-00 wheel constants (wheels-20261214.json & turns-20261214.json).
const MM_PER_TICK: f64 = 0.042088396126;
const WHEEL_BASE_MM: f64 = 205.6654;
const LEFT_SIGN: f64 = -1.0;
const RIGHT_SIGN: f64 = 1.0;
const PPR: u16 = 4680;
const PWM_FREQ: u16 = 20000;

// Measured median vision-to-control pipeline latency (~55 ms from field-b0b4d4be).
const VISION_LATENCY_S: f64 = 0.055;
// Hard safety cap on raw hardware PWM sent by this calibration tool.
const HARD_MAX_PWM: i32 = 88;
const SAMPLE_PERIOD: Duration = Duration::from_millis(20);
const ARM_POLL_PERIOD: Duration = Duration::from_millis(25);
const ARM_POLL_TIMEOUT: Duration = Duration::from_millis(30);
const DEFAULT_INITIAL_WAIT_SEC: u64 = 30;
const BALL_WINDOW_SEC: u64 = 15;
const CRUISE_PRE_WAIT_SEC: u64 = 10;

const STICTION_HEADER: &str =
    "phase,pwm,kick_pwm,drive_ms,start_ms,dl_ticks,dr_ticks,dist_mm,v_steady_mm_s,imbalance_pct,moved";
const TURN_HEADER: &str =
    "pwm,direction,drive_ms,start_ms,dl_ticks,dr_ticks,drive_deg,coast_deg,total_deg,omega_deg_s,deg_per_frame,brake_ms,imbalance_pct,moved";
const CRUISE_HEADER: &str =
    "pwm,drive_ms,dl_ticks,dr_ticks,drive_mm,coast_mm,total_mm,v_steady_mm_s,latency_mm,stop_total_mm,brake_ms,decel_mm_s2,yaw_drift_deg,imbalance_pct,ok";
const ARM_TIMING_HEADER: &str =
    "stage,cmd_ms,actual_ms,s0_target,s0_final,s1_target,s1_final,s2_target,s2_final,s2_deg,lift_clear_ms,ball_held,reached";
const ARM_PRAD_HEADER: &str = "stage,cmd_ms,elapsed_ms,p0,p1,p2,s2_deg";

static CANCEL: AtomicBool = AtomicBool::new(false);
type Counts = (i32, i32);

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Manual,
    Auto,
}

extern "C" fn on_signal(_: i32) {
    CANCEL.store(true, Ordering::SeqCst);
}

fn install_handlers(mode: Mode) {
    const SIGHUP: i32 = 1;
    const SIGQUIT: i32 = 3;
    const SIGTSTP: i32 = 20;
    if mode == Mode::Manual {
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

fn guard(mode: Mode) -> io::Result<()> {
    if CANCEL.load(Ordering::SeqCst) {
        return Err(io::Error::other("收到停止信号，已紧急停止"));
    }
    if mode == Mode::Manual && terminal_ready(0)? {
        return Err(io::Error::other("运行期间检测到键盘输入，已紧急停止"));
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

fn wait_countdown(label: &str, total_secs: u64, mode: Mode) -> io::Result<()> {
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
        guard(Mode::Auto)?;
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
        .args(["akars", "capture-bench", "speed-cal"])
        .output()?;
    if owners.status.success() {
        let stdout = String::from_utf8_lossy(&owners.stdout);
        let found: Vec<&str> = stdout
            .split_whitespace()
            .filter(|pid| *pid != me)
            .collect();
        if !found.is_empty() {
            return Err(io::Error::other(format!(
                "检测到其他控制进程占用底盘 (pid={})，请先停止",
                found.join(",")
            )));
        }
    }
    Ok(())
}

fn load_board_arm_config(config_path: &Path) -> io::Result<ArmConfig> {
    let text = fs::read_to_string(config_path).map_err(|e| {
        io::Error::other(format!(
            "无法读取机械臂配置文件 {} ({e})，拒绝驱动舵机以防角度不符损坏机械臂",
            config_path.display()
        ))
    })?;
    let mut cfg: config::Config = toml::from_str(&text).map_err(|e| {
        io::Error::other(format!("解析 {} 失败: {e}", config_path.display()))
    })?;
    if !text.contains("servo0_grab") || !text.contains("servo1_grab") {
        return Err(io::Error::other(format!(
            "{} 未显式配置 servo0_grab/servo1_grab，拒绝使用内置默认角度",
            config_path.display()
        )));
    }
    // Always enable PRAD feedback reads during calibration.
    cfg.arm.grab_verify = true;
    config::init(cfg);
    Ok(cfg.arm)
}

fn raw_motor_config(device: &str) -> MotorConfig {
    // speed_scale=100, min_speed=1 -> map_deadzone(pwm, 1) == pwm, to_pwm(pwm, 100) == pwm.
    MotorConfig {
        device: device.to_string(),
        speed_scale: 100,
        min_speed: 1,
        ppr: PPR,
        pwm_freq: PWM_FREQ,
    }
}

fn angle_to_pulse_cfg(angle: f32, cfg: &ArmConfig) -> i32 {
    let frac = angle.clamp(0.0, cfg.angle_max) / cfg.angle_max.max(1.0);
    (cfg.pulse_min as f32 + frac * (cfg.pulse_max - cfg.pulse_min) as f32).round() as i32
}

fn pulse_to_angle_cfg(pulse: i32, cfg: &ArmConfig) -> f32 {
    let span = (cfg.pulse_max - cfg.pulse_min).max(1) as f32;
    (pulse - cfg.pulse_min) as f32 / span * cfg.angle_max
}

fn tick_delta(start: Counts, end: Counts) -> (i64, i64) {
    (
        i64::from(end.0.wrapping_sub(start.0)),
        i64::from(end.1.wrapping_sub(start.1)),
    )
}

fn signed_wheel_mm(start: Counts, end: Counts) -> (f64, f64) {
    let (dl, dr) = tick_delta(start, end);
    (
        dl as f64 * LEFT_SIGN * MM_PER_TICK,
        dr as f64 * RIGHT_SIGN * MM_PER_TICK,
    )
}

fn displacement_and_deg(start: Counts, end: Counts) -> (f64, f64) {
    let (wl, wr) = signed_wheel_mm(start, end);
    let dist_mm = 0.5 * (wl + wr);
    let rad = (wr - wl) / WHEEL_BASE_MM;
    (dist_mm, rad.to_degrees())
}

fn imbalance_pct(dl: i64, dr: i64) -> f64 {
    let al = dl.abs() as f64;
    let ar = dr.abs() as f64;
    let denom = al + ar;
    if denom < 1.0 {
        0.0
    } else {
        200.0 * (al - ar).abs() / denom
    }
}

fn brake_and_settle(motor: &mut Motor, mode: Mode) -> io::Result<(Counts, u128)> {
    let brake_start = Instant::now();
    motor.brake();
    let mut last = motor.read_encoder()?;
    let mut still_since: Option<Instant> = None;
    let mut last_brake_at = brake_start;
    while brake_start.elapsed() < Duration::from_millis(1200) {
        sleep(SAMPLE_PERIOD);
        if last_brake_at.elapsed() >= Duration::from_millis(80) {
            motor.brake();
            last_brake_at = Instant::now();
        }
        if CANCEL.load(Ordering::SeqCst) {
            motor.brake();
            motor.standby();
            return Err(io::Error::other("收到停止信号，已制动"));
        }
        if mode == Mode::Manual && terminal_ready(0)? {
            motor.brake();
            motor.standby();
            return Err(io::Error::other("收到输入，已制动"));
        }
        let cur = motor.read_encoder()?;
        let (dl, dr) = tick_delta(last, cur);
        last = cur;
        if dl.abs() <= 4 && dr.abs() <= 4 {
            let since = *still_since.get_or_insert_with(Instant::now);
            if since.elapsed() >= Duration::from_millis(120) {
                let stop_ms = since.saturating_duration_since(brake_start).as_millis();
                motor.standby();
                return Ok((cur, stop_ms));
            }
        } else {
            still_since = None;
        }
    }
    motor.standby();
    Ok((last, brake_start.elapsed().as_millis()))
}

fn wait_still(motor: &mut Motor, mode: Mode) -> io::Result<Counts> {
    let start = Instant::now();
    let mut anchor = motor.read_encoder()?;
    let mut since = Instant::now();
    while start.elapsed() < Duration::from_millis(900) {
        sleep(SAMPLE_PERIOD);
        guard(mode)?;
        let cur = motor.read_encoder()?;
        let (dl, dr) = tick_delta(anchor, cur);
        if dl.abs() > 2 || dr.abs() > 2 {
            anchor = cur;
            since = Instant::now();
        } else if since.elapsed() >= Duration::from_millis(120) {
            return Ok(cur);
        }
    }
    Ok(anchor)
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

fn median_tail(samples: &[f64]) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let start = samples.len() / 2;
    let mut slice: Vec<f64> = samples[start..]
        .iter()
        .copied()
        .filter(|v| v.is_finite())
        .collect();
    if slice.is_empty() {
        return 0.0;
    }
    slice.sort_by(f64::total_cmp);
    let mid = slice.len() / 2;
    if slice.len().is_multiple_of(2) {
        0.5 * (slice[mid - 1] + slice[mid])
    } else {
        slice[mid]
    }
}

// ============================================================================
// PART A: ARM TIMING & PRAD CALIBRATION
// ============================================================================

#[derive(Clone, Debug)]
struct ArmTimingRow {
    stage: String,
    cmd_ms: i32,
    actual_ms: i64,
    s0_target: i32,
    s0_final: i32,
    s1_target: i32,
    s1_final: i32,
    s2_target: i32,
    s2_final: i32,
    s2_deg: f32,
    lift_clear_ms: i64,
    ball_held: bool,
    reached: bool,
}

fn pre_lower_angles(cfg: &ArmConfig) -> (f32, f32) {
    let s0 = if cfg.servo0_pre_lower >= 0.0 {
        cfg.servo0_pre_lower
    } else {
        cfg.servo0_ready + (cfg.servo0_grab - cfg.servo0_ready) * 0.7
    };
    let s1 = if cfg.servo1_pre_lower >= 0.0 {
        cfg.servo1_pre_lower
    } else {
        cfg.servo1_ready + (cfg.servo1_grab - cfg.servo1_ready) * 0.7
    };
    (s0, s1)
}

fn arm_signal_blink(arm: &mut Arm, cfg: &ArmConfig, times: u32, mode: Mode) -> io::Result<()> {
    // Visual/audible cue for untethered operator: distinct claw close/open blink at safe ready height.
    let close_cue = cfg.id2_angle_close + (cfg.id2_angle_open - cfg.id2_angle_close) * 0.25;
    arm.set_angles(&[(0, cfg.servo0_ready, 350), (1, cfg.servo1_ready, 350)]);
    sleep(Duration::from_millis(260));
    for _ in 0..times {
        guard(mode)?;
        arm.set_angle(2, close_cue, 180);
        sleep(Duration::from_millis(280));
        guard(mode)?;
        arm.set_angle(2, cfg.id2_angle_open, 180);
        sleep(Duration::from_millis(280));
    }
    Ok(())
}

struct ArmMoveSpec<'a> {
    stage: &'a str,
    s0_deg: f32,
    s1_deg: f32,
    s2_deg: f32,
    cmd_ms: i32,
    observe_ms: u64,
    watch_mask: [bool; 3], // which servos are actively moving in this step
    track_lift_clear: bool,
}

fn exec_arm_step(
    arm: &mut Arm,
    cfg: &ArmConfig,
    spec: ArmMoveSpec<'_>,
    prad_csv: &mut File,
    timing_csv: &mut File,
    mode: Mode,
) -> io::Result<ArmTimingRow> {
    let p0_start = if spec.watch_mask[0] {
        arm.read_pulse_timeout(0, ARM_POLL_TIMEOUT)
    } else {
        None
    };
    let p1_start = if spec.watch_mask[1] {
        arm.read_pulse_timeout(1, ARM_POLL_TIMEOUT)
    } else {
        None
    };
    let p2_start = arm.read_pulse_timeout(2, ARM_POLL_TIMEOUT);
    let start_p = [p0_start, p1_start, p2_start];

    let s0_t = angle_to_pulse_cfg(spec.s0_deg, cfg);
    let s1_t = angle_to_pulse_cfg(spec.s1_deg, cfg);
    let s2_t = angle_to_pulse_cfg(spec.s2_deg, cfg);
    let targets = [s0_t, s1_t, s2_t];

    let mut batch: Vec<(i32, f32, i32)> = Vec::with_capacity(3);
    if spec.watch_mask[0] {
        batch.push((0, spec.s0_deg, spec.cmd_ms));
    }
    if spec.watch_mask[1] {
        batch.push((1, spec.s1_deg, spec.cmd_ms));
    }
    if spec.watch_mask[2] {
        batch.push((2, spec.s2_deg, spec.cmd_ms));
    }

    let began = Instant::now();
    if !batch.is_empty() {
        arm.set_angles(&batch);
    }
    // Brief guard window so half-duplex UART TX drains cleanly before first PRAD poll.
    sleep(Duration::from_millis(20));

    let mut last_p = [None, None, None];
    let mut prev_p = [None, None, None];
    let mut stable_streak = [0u8; 3];
    let mut settled_at: [Option<u128>; 3] = [None; 3];
    let mut lift_clear_ms: i64 = -1;
    let total_wait = Duration::from_millis(spec.observe_ms.max(spec.cmd_ms.max(100) as u64 + 180));

    while began.elapsed() < total_wait {
        guard(mode)?;
        let elapsed = began.elapsed().as_millis();
        let p0 = if spec.watch_mask[0] {
            arm.read_pulse_timeout(0, ARM_POLL_TIMEOUT)
        } else {
            None
        };
        let p1 = if spec.watch_mask[1] {
            arm.read_pulse_timeout(1, ARM_POLL_TIMEOUT)
        } else {
            None
        };
        let p2 = arm.read_pulse_timeout(2, ARM_POLL_TIMEOUT);
        let cur = [p0, p1, p2];
        let s2_deg = p2.map_or(-1.0, |p| pulse_to_angle_cfg(p, cfg));

        writeln!(
            prad_csv,
            "{},{},{},{},{},{},{:.1}",
            spec.stage,
            spec.cmd_ms,
            elapsed,
            p0.unwrap_or(-1),
            p1.unwrap_or(-1),
            p2.unwrap_or(-1),
            s2_deg
        )?;

        if spec.track_lift_clear && lift_clear_ms < 0 {
            // Detect 40% upward travel on servo 0 (grab->lift) as ball floor-clearance instant.
            if let (Some(start0), Some(cur0)) = (p0_start, p0) {
                let total0 = (s0_t - start0).abs();
                let done0 = (cur0 - start0).abs();
                if total0 >= 40 && done0 * 100 >= total0 * 40 {
                    lift_clear_ms = elapsed as i64;
                }
            } else if let (Some(start1), Some(cur1)) = (p1_start, p1) {
                let total1 = (s1_t - start1).abs();
                let done1 = (cur1 - start1).abs();
                if total1 >= 40 && done1 * 100 >= total1 * 40 {
                    lift_clear_ms = elapsed as i64;
                }
            }
        }

        for idx in 0..3 {
            if let Some(val) = cur[idx] {
                last_p[idx] = Some(val);
                let near_target = (val - targets[idx]).abs() <= 70;
                let moved_far = start_p[idx].is_some_and(|st| (val - st).abs() >= 80);
                let ball_stall = idx == 2 && !near_target && moved_far;
                let stable = prev_p[idx].is_some_and(|old: i32| val.abs_diff(old) <= 10);
                if stable && elapsed >= 80 && (near_target || ball_stall) {
                    stable_streak[idx] = stable_streak[idx].saturating_add(1);
                    let need = if ball_stall { 3 } else { 2 };
                    if stable_streak[idx] >= need && settled_at[idx].is_none() {
                        settled_at[idx] = Some(elapsed);
                    }
                } else {
                    stable_streak[idx] = 0;
                }
                prev_p[idx] = Some(val);
            }
        }
        sleep(ARM_POLL_PERIOD);
    }
    prad_csv.sync_all()?;

    let s0_final = last_p[0].unwrap_or(-1);
    let s1_final = last_p[1].unwrap_or(-1);
    let s2_final = last_p[2].unwrap_or(-1);
    let finals = [s0_final, s1_final, s2_final];
    let s2_deg = if s2_final >= 0 {
        pulse_to_angle_cfg(s2_final, cfg)
    } else {
        -1.0
    };

    let close_lo = cfg.id2_angle_close.min(cfg.id2_angle_open);
    let close_hi = cfg.id2_angle_close.max(cfg.id2_angle_open);
    let ball_held = s2_final >= 0 && {
        let diff_from_close = (s2_deg - cfg.id2_angle_close).abs();
        let diff_from_open = (s2_deg - cfg.id2_angle_open).abs();
        let moved_enough = p2_start.is_none_or(|st| (s2_final - st).abs() >= 80);
        moved_enough
            && diff_from_close > cfg.grab_close_tolerance_deg
            && diff_from_open > 15.0
            && (close_lo - 5.0..=close_hi + 5.0).contains(&s2_deg)
    };

    let mut reached = true;
    for idx in 0..3 {
        if !spec.watch_mask[idx] {
            continue;
        }
        let fin = finals[idx];
        if fin < 0 {
            reached = false;
            continue;
        }
        let tol = 70;
        let close_enough = (fin - targets[idx]).abs() <= tol || (idx == 2 && ball_held);
        if !close_enough {
            reached = false;
        }
        if let Some(st) = start_p[idx] {
            if (targets[idx] - st).abs() >= 120 && (fin - st).abs() < 35 {
                reached = false;
            }
        }
    }

    let mut actual_ms: i64 = -1;
    if reached {
        for (watched, settled) in spec.watch_mask.into_iter().zip(settled_at) {
            if watched {
                if let Some(t) = settled {
                    actual_ms = actual_ms.max(t as i64);
                }
            }
        }
    }

    let row = ArmTimingRow {
        stage: spec.stage.to_string(),
        cmd_ms: spec.cmd_ms,
        actual_ms,
        s0_target: s0_t,
        s0_final,
        s1_target: s1_t,
        s1_final,
        s2_target: s2_t,
        s2_final,
        s2_deg,
        lift_clear_ms,
        ball_held,
        reached,
    };
    writeln!(
        timing_csv,
        "{},{},{},{},{},{},{},{},{},{:.1},{},{},{}",
        row.stage,
        row.cmd_ms,
        row.actual_ms,
        row.s0_target,
        row.s0_final,
        row.s1_target,
        row.s1_final,
        row.s2_target,
        row.s2_final,
        row.s2_deg,
        row.lift_clear_ms,
        u8::from(row.ball_held),
        u8::from(row.reached)
    )?;
    timing_csv.sync_all()?;
    println!(
        "  [arm] {:<18} T={:>3}ms | settle={:>4}ms | P0={:>4}/{:>4} P1={:>4}/{:>4} P2={:>4}({:>5.1}°) | clear={:>4}ms | held={} ok={}",
        row.stage,
        row.cmd_ms,
        row.actual_ms,
        row.s0_final,
        row.s0_target,
        row.s1_final,
        row.s1_target,
        row.s2_final,
        row.s2_deg,
        row.lift_clear_ms,
        row.ball_held,
        row.reached
    );
    let _ = io::stdout().flush();
    Ok(row)
}

fn run_arm_suite(
    arm_dev: &str,
    cfg: &ArmConfig,
    folder: &Path,
    mode: Mode,
) -> io::Result<()> {
    println!("================================================================");
    println!("  [机械臂标定] 空载极限时序 + 70%预降补降 + PRAD堵转曲线 + 有球实抓");
    println!(
        "  已载入角度: ready=({:.0},{:.0}) grab=({:.0},{:.0}) lift=({:.0},{:.0}) claw=({:.0}->{:.0})",
        cfg.servo0_ready,
        cfg.servo1_ready,
        cfg.servo0_grab,
        cfg.servo1_grab,
        cfg.servo0_lift,
        cfg.servo1_lift,
        cfg.id2_angle_open,
        cfg.id2_angle_close
    );
    println!("================================================================");

    let mut arm = Arm::open(arm_dev, 115200)?;
    let mut prad_csv = open_csv(&folder.join("arm_prad.csv"), ARM_PRAD_HEADER)?;
    let mut timing_csv = open_csv(&folder.join("arm_timing.csv"), ARM_TIMING_HEADER)?;

    // Home arm safely first and wait past the full grab_pos move time (1000ms).
    arm.grab_pos();
    sleep(Duration::from_millis(1150));

    // --- 1A: Baseline empty claw close & open PRAD curve ---
    println!("\n--- 1A) 空合与开爪 PRAD 基准曲线 ---");
    exec_arm_step(
        &mut arm,
        cfg,
        ArmMoveSpec {
            stage: "empty_close",
            s0_deg: cfg.servo0_ready,
            s1_deg: cfg.servo1_ready,
            s2_deg: cfg.id2_angle_close,
            cmd_ms: 500,
            observe_ms: 750,
            watch_mask: [false, false, true],
            track_lift_clear: false,
        },
        &mut prad_csv,
        &mut timing_csv,
        mode,
    )?;
    exec_arm_step(
        &mut arm,
        cfg,
        ArmMoveSpec {
            stage: "empty_open",
            s0_deg: cfg.servo0_ready,
            s1_deg: cfg.servo1_ready,
            s2_deg: cfg.id2_angle_open,
            cmd_ms: 300,
            observe_ms: 520,
            watch_mask: [false, false, true],
            track_lift_clear: false,
        },
        &mut prad_csv,
        &mut timing_csv,
        mode,
    )?;

    // --- 1B: Unloaded speed sweep (lower -> close -> lift -> open) across 4 T tiers ---
    println!("\n--- 1B) 空载四段动作极限速度阶梯测试 (T=700/500/380/280 ms) ---");
    for &(t_arm, t_close, t_rel) in &[(700, 450, 260), (500, 340, 220), (380, 260, 180), (280, 220, 150)] {
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "lower_sweep",
                s0_deg: cfg.servo0_grab,
                s1_deg: cfg.servo1_grab,
                s2_deg: cfg.id2_angle_open,
                cmd_ms: t_arm,
                observe_ms: (t_arm as u64) + 220,
                watch_mask: [true, true, false],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "close_empty_sweep",
                s0_deg: cfg.servo0_grab,
                s1_deg: cfg.servo1_grab,
                s2_deg: cfg.id2_angle_close,
                cmd_ms: t_close,
                observe_ms: (t_close as u64) + 220,
                watch_mask: [false, false, true],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "lift_sweep",
                s0_deg: cfg.servo0_lift,
                s1_deg: cfg.servo1_lift,
                s2_deg: cfg.id2_angle_close,
                cmd_ms: t_arm,
                observe_ms: (t_arm as u64) + 220,
                watch_mask: [true, true, false],
                track_lift_clear: true,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "release_sweep",
                s0_deg: cfg.servo0_ready,
                s1_deg: cfg.servo1_ready,
                s2_deg: cfg.id2_angle_open,
                cmd_ms: t_rel,
                observe_ms: (t_rel as u64) + 200,
                watch_mask: [false, false, true],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        arm.set_angles(&[(0, cfg.servo0_ready, 350), (1, cfg.servo1_ready, 350)]);
        sleep(Duration::from_millis(450));
    }

    // --- 1C: 70% pre_lower clearance display + 30% lower_finish timing ---
    println!("\n--- 1C) 70% 预降位展示（悬停 2 秒供观察离地高度）+ 30% 补降测试 ---");
    let (pre0, pre1) = pre_lower_angles(cfg);
    for &t_fin in &[200, 150] {
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "pre_lower_70",
                s0_deg: pre0,
                s1_deg: pre1,
                s2_deg: cfg.id2_angle_open,
                cmd_ms: 400,
                observe_ms: 620,
                watch_mask: [true, true, false],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        if t_fin == 200 {
            println!("  [提示] 当前停在 70% 预降位 ({pre0:.1}°, {pre1:.1}°)，悬停 2 秒供肉眼检查间隙...");
            let _ = io::stdout().flush();
            for _ in 0..40 {
                guard(mode)?;
                sleep(Duration::from_millis(50));
            }
        }
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "lower_finish_30",
                s0_deg: cfg.servo0_grab,
                s1_deg: cfg.servo1_grab,
                s2_deg: cfg.id2_angle_open,
                cmd_ms: t_fin,
                observe_ms: (t_fin as u64) + 200,
                watch_mask: [true, true, false],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        arm.set_angles(&[(0, cfg.servo0_ready, 400), (1, cfg.servo1_ready, 400)]);
        sleep(Duration::from_millis(500));
    }

    // --- 1D: Optional Ball-In-Claw Real Grip & PRAD Stall Curve ---
    println!("\n--- 1D) 有球实抓 PRAD 堵转标定窗口 ---");
    arm_signal_blink(&mut arm, cfg, 2, mode)?;
    if mode == Mode::Manual {
        let ans = prompt(
            "请把一颗网球放到车正前约 11.5 cm（最佳抓球位）后按回车测试有球抓取；不测球输入 s 跳过: ",
        )?;
        if ans.eq_ignore_ascii_case("s") {
            arm.grab_pos();
            return Ok(());
        }
    } else {
        wait_countdown(
            "【放球窗口】如需测有球抓紧 PRAD 曲线，请立刻放一颗球在车正前 11.5 cm 并撤开（不放球也会安全跑过）",
            BALL_WINDOW_SEC,
            mode,
        )?;
    }

    for &(tag_c, tag_l, t_low, t_cls, t_lft) in &[
        ("ball_close_std", "ball_lift_std", 480, 420, 520),
        ("ball_close_fast", "ball_lift_fast", 380, 300, 420),
    ] {
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "ball_lower",
                s0_deg: cfg.servo0_grab,
                s1_deg: cfg.servo1_grab,
                s2_deg: cfg.id2_angle_open,
                cmd_ms: t_low,
                observe_ms: (t_low as u64) + 220,
                watch_mask: [true, true, false],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: tag_c,
                s0_deg: cfg.servo0_grab,
                s1_deg: cfg.servo1_grab,
                s2_deg: cfg.id2_angle_close,
                cmd_ms: t_cls,
                observe_ms: (t_cls as u64) + 320,
                watch_mask: [false, false, true],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: tag_l,
                s0_deg: cfg.servo0_lift,
                s1_deg: cfg.servo1_lift,
                s2_deg: cfg.id2_angle_close,
                cmd_ms: t_lft,
                observe_ms: (t_lft as u64) + 300,
                watch_mask: [true, true, true],
                track_lift_clear: true,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        // Hold lifted briefly, then lower gently back to ground and release in place.
        sleep(Duration::from_millis(500));
        arm.set_angles(&[(0, cfg.servo0_grab, 450), (1, cfg.servo1_grab, 450)]);
        sleep(Duration::from_millis(550));
        exec_arm_step(
            &mut arm,
            cfg,
            ArmMoveSpec {
                stage: "ball_release",
                s0_deg: cfg.servo0_grab,
                s1_deg: cfg.servo1_grab,
                s2_deg: cfg.id2_angle_open,
                cmd_ms: 220,
                observe_ms: 420,
                watch_mask: [false, false, true],
                track_lift_clear: false,
            },
            &mut prad_csv,
            &mut timing_csv,
            mode,
        )?;
        arm.set_angles(&[(0, cfg.servo0_ready, 420), (1, cfg.servo1_ready, 420)]);
        sleep(Duration::from_millis(550));
    }

    arm.grab_pos();
    sleep(Duration::from_millis(600));
    Ok(())
}

// ============================================================================
// PART B: CHASSIS STICTION, TURN, AND AUTO-RETURN CRUISE/BRAKE CALIBRATION
// ============================================================================

#[derive(Clone, Debug)]
struct StictionRow {
    phase: String,
    pwm: i32,
    kick_pwm: i32,
    drive_ms: u128,
    start_ms: i64,
    dl: i64,
    dr: i64,
    dist_mm: f64,
    v_steady: f64,
    imbalance_pct: f64,
    moved: bool,
}

#[derive(Clone, Debug)]
struct TurnRow {
    pwm: i32,
    direction: String,
    drive_ms: u128,
    start_ms: i64,
    dl: i64,
    dr: i64,
    drive_deg: f64,
    coast_deg: f64,
    total_deg: f64,
    omega_deg_s: f64,
    deg_per_frame: f64,
    brake_ms: u128,
    imbalance_pct: f64,
    moved: bool,
}

#[derive(Clone, Debug)]
struct CruiseRow {
    pwm: i32,
    drive_ms: u128,
    dl: i64,
    dr: i64,
    drive_mm: f64,
    coast_mm: f64,
    total_mm: f64,
    v_steady: f64,
    latency_mm: f64,
    stop_total_mm: f64,
    brake_ms: u128,
    decel_mm_s2: f64,
    yaw_drift_deg: f64,
    imbalance_pct: f64,
    ok: bool,
}

struct StraightPulse<'a> {
    pwm: i32,
    kick_pwm: i32,
    kick_ms: u64,
    max_ms: u64,
    max_dist_mm: f64,
    phase: &'a str,
}

fn run_straight_pulse(
    motor: &mut Motor,
    spec: StraightPulse<'_>,
    mode: Mode,
) -> io::Result<StictionRow> {
    let StraightPulse {
        pwm,
        kick_pwm,
        kick_ms,
        max_ms,
        max_dist_mm,
        phase,
    } = spec;
    let start = wait_still(motor, mode)?;
    let began = Instant::now();
    let mut prev = start;
    let mut prev_t = began;
    let mut start_ms: i64 = -1;
    let mut tail_velocities = Vec::new();
    let sign = pwm.signum();

    let drive_res = (|| -> io::Result<()> {
        loop {
            guard(mode)?;
            let elapsed = began.elapsed();
            if elapsed >= Duration::from_millis(max_ms) {
                break;
            }
            let cmd = if kick_ms > 0 && elapsed < Duration::from_millis(kick_ms) {
                kick_pwm
            } else {
                pwm
            };
            motor.drive(cmd, cmd);
            sleep(SAMPLE_PERIOD);
            let now = Instant::now();
            let cur = motor.read_encoder()?;
            let (dl, dr) = tick_delta(start, cur);
            if start_ms < 0 && dl.abs() >= 15 && dr.abs() >= 15 {
                start_ms = elapsed.as_millis() as i64;
            }
            let (step_mm, _) = displacement_and_deg(prev, cur);
            let dt = now.saturating_duration_since(prev_t).as_secs_f64();
            if dt > 0.005 && elapsed >= Duration::from_millis(kick_ms + 80) {
                tail_velocities.push((step_mm * sign as f64) / dt);
            }
            prev = cur;
            prev_t = now;
            let (dist_mm, _) = displacement_and_deg(start, cur);
            if (dist_mm * sign as f64) >= max_dist_mm {
                break;
            }
        }
        Ok(())
    })();

    let drive_ms = began.elapsed().as_millis();
    let (end, _) = brake_and_settle(motor, mode)?;
    drive_res?;

    let (dl, dr) = tick_delta(start, end);
    let (dist_mm, _) = displacement_and_deg(start, end);
    let signed_dist = dist_mm * sign as f64;
    let imb = imbalance_pct(dl, dr);
    let v_steady = median_tail(&tail_velocities);
    let moved = if kick_ms > 0 {
        dl.abs() >= 40 && dr.abs() >= 40 && v_steady >= 30.0 && imb <= 30.0
    } else {
        dl.abs() >= 40 && dr.abs() >= 40 && signed_dist >= 12.0 && imb <= 30.0
    };
    Ok(StictionRow {
        phase: phase.to_string(),
        pwm,
        kick_pwm,
        drive_ms,
        start_ms,
        dl,
        dr,
        dist_mm: signed_dist,
        v_steady,
        imbalance_pct: imb,
        moved,
    })
}

fn write_stiction_row(csv: &mut File, row: &StictionRow) -> io::Result<()> {
    writeln!(
        csv,
        "{},{},{},{},{},{},{},{:.2},{:.1},{:.2},{}",
        row.phase,
        row.pwm,
        row.kick_pwm,
        row.drive_ms,
        row.start_ms,
        row.dl,
        row.dr,
        row.dist_mm,
        row.v_steady,
        row.imbalance_pct,
        u8::from(row.moved)
    )?;
    csv.sync_all()
}

fn run_stiction(device: &str, folder: &Path, mode: Mode) -> io::Result<(i32, i32)> {
    println!("================================================================");
    println!("  [底盘 1/3] 直线静摩擦 / 倒退静摩擦 / 最低稳态爬行阈值扫描");
    println!("================================================================");
    if mode == Mode::Manual {
        let ans = prompt("请将小车放在平坦比赛地面，前后预留约 60 cm，按回车开始 (q 退出): ")?;
        if ans.eq_ignore_ascii_case("q") {
            return Ok((36, 36));
        }
    }

    let mut motor = Motor::open(&raw_motor_config(device))?;
    let mut csv = open_csv(&folder.join("stiction.csv"), STICTION_HEADER)?;

    println!("\n--- 前进冷启动静摩擦扫描 (PWM 20..56, 步进 +2) ---");
    let mut break_fwd: Option<i32> = None;
    let mut consecutive_moved = 0u32;
    let mut pwm = 20;
    while pwm <= 56 {
        let row = run_straight_pulse(
            &mut motor,
            StraightPulse {
                pwm,
                kick_pwm: 0,
                kick_ms: 0,
                max_ms: 280,
                max_dist_mm: 35.0,
                phase: "fwd_cold",
            },
            mode,
        )?;
        write_stiction_row(&mut csv, &row)?;
        println!(
            "  PWM={:>2} | moved={:<5} | start={:>3}ms | dist={:>5.1}mm | v={:>5.0}mm/s | imb={:>4.1}%",
            row.pwm, row.moved, row.start_ms, row.dist_mm, row.v_steady, row.imbalance_pct
        );
        let _ = io::stdout().flush();
        if row.moved {
            if break_fwd.is_none() {
                break_fwd = Some(pwm);
            }
            consecutive_moved += 1;
            let _ = run_straight_pulse(
                &mut motor,
                StraightPulse {
                    pwm: -pwm,
                    kick_pwm: 0,
                    kick_ms: 0,
                    max_ms: 260,
                    max_dist_mm: row.dist_mm.max(20.0),
                    phase: "recenter",
                },
                mode,
            );
            if consecutive_moved >= 3 {
                break;
            }
        } else {
            consecutive_moved = 0;
        }
        sleep(Duration::from_millis(200));
        pwm += 2;
    }

    let bf = break_fwd.unwrap_or(36);
    println!("\n>>> 前进冷启动阈值 PWM_break_fwd = {bf}");

    println!("\n--- 后退冷启动静摩擦扫描 ---");
    let rev_lo = (bf - 6).max(20);
    let rev_hi = (bf + 12).min(60);
    let mut break_rev: Option<i32> = None;
    let mut rev_ok = 0u32;
    let mut rpwm = rev_lo;
    while rpwm <= rev_hi {
        let row = run_straight_pulse(
            &mut motor,
            StraightPulse {
                pwm: -rpwm,
                kick_pwm: 0,
                kick_ms: 0,
                max_ms: 280,
                max_dist_mm: 35.0,
                phase: "rev_cold",
            },
            mode,
        )?;
        write_stiction_row(&mut csv, &row)?;
        println!(
            "  PWM=-{:<2} | moved={:<5} | start={:>3}ms | dist={:>5.1}mm | v={:>5.0}mm/s | imb={:>4.1}%",
            rpwm, row.moved, row.start_ms, row.dist_mm, row.v_steady, row.imbalance_pct
        );
        let _ = io::stdout().flush();
        if row.moved {
            if break_rev.is_none() {
                break_rev = Some(rpwm);
            }
            rev_ok += 1;
            let _ = run_straight_pulse(
                &mut motor,
                StraightPulse {
                    pwm: bf.max(rpwm),
                    kick_pwm: 0,
                    kick_ms: 0,
                    max_ms: 260,
                    max_dist_mm: row.dist_mm.max(20.0),
                    phase: "recenter",
                },
                mode,
            );
            if rev_ok >= 2 {
                break;
            }
        } else {
            rev_ok = 0;
        }
        sleep(Duration::from_millis(200));
        rpwm += 2;
    }
    let br = break_rev.unwrap_or(bf);
    println!("\n>>> 后退冷启动阈值 PWM_break_rev = {br}");

    println!("\n--- 动摩擦最低稳态爬行扫描 (120ms 踢脚 -> 降档维持 380ms) ---");
    let kick = (bf + 6).min(62);
    let creep_lo = (bf - 14).max(16);
    let creep_hi = (bf + 2).min(56);
    let mut creep_min: Option<i32> = None;
    let mut cpwm = creep_lo;
    while cpwm <= creep_hi {
        let row = run_straight_pulse(
            &mut motor,
            StraightPulse {
                pwm: cpwm,
                kick_pwm: kick,
                kick_ms: 120,
                max_ms: 500,
                max_dist_mm: 130.0,
                phase: "fwd_creep",
            },
            mode,
        )?;
        write_stiction_row(&mut csv, &row)?;
        println!(
            "  kick={:>2} -> PWM={:>2} | steady_ok={:<5} | dist={:>5.1}mm | v_tail={:>5.0}mm/s | imb={:>4.1}%",
            kick, row.pwm, row.moved, row.dist_mm, row.v_steady, row.imbalance_pct
        );
        let _ = io::stdout().flush();
        if row.moved && creep_min.is_none() {
            creep_min = Some(cpwm);
        }
        if row.dist_mm > 20.0 {
            let _ = run_straight_pulse(
                &mut motor,
                StraightPulse {
                    pwm: -(br + 10).clamp(32, 58),
                    kick_pwm: 0,
                    kick_ms: 0,
                    max_ms: 900,
                    max_dist_mm: row.dist_mm,
                    phase: "recenter",
                },
                mode,
            );
        }
        sleep(Duration::from_millis(220));
        cpwm += 2;
    }
    println!(
        "\n>>> 最低稳态爬行阈值 PWM_creep_min = {}",
        creep_min.unwrap_or(bf)
    );
    Ok((bf, br))
}

fn run_turn_pulse(motor: &mut Motor, pwm: i32, dir: i32, mode: Mode) -> io::Result<TurnRow> {
    let start = wait_still(motor, mode)?;
    let began = Instant::now();
    let mut prev = start;
    let mut prev_t = began;
    let mut start_ms: i64 = -1;
    let mut omegas = Vec::new();
    let (lcmd, rcmd) = if dir > 0 { (-pwm, pwm) } else { (pwm, -pwm) };

    let drive_res = (|| -> io::Result<()> {
        loop {
            guard(mode)?;
            let elapsed = began.elapsed();
            if elapsed >= Duration::from_millis(550) {
                break;
            }
            motor.drive(lcmd, rcmd);
            sleep(SAMPLE_PERIOD);
            let now = Instant::now();
            let cur = motor.read_encoder()?;
            let (dl, dr) = tick_delta(start, cur);
            if start_ms < 0 && dl.abs() >= 15 && dr.abs() >= 15 {
                start_ms = elapsed.as_millis() as i64;
            }
            let (_, step_deg) = displacement_and_deg(prev, cur);
            let dt = now.saturating_duration_since(prev_t).as_secs_f64();
            if dt > 0.005 && elapsed >= Duration::from_millis(120) {
                omegas.push((step_deg * dir as f64) / dt);
            }
            prev = cur;
            prev_t = now;
            let (_, deg) = displacement_and_deg(start, cur);
            if (deg * dir as f64) >= 55.0 {
                break;
            }
        }
        Ok(())
    })();

    let drive_ms = began.elapsed().as_millis();
    let brake_counts = prev;
    let (end, brake_ms) = brake_and_settle(motor, mode)?;
    drive_res?;

    let (dl, dr) = tick_delta(start, end);
    let (_, drive_deg_signed) = displacement_and_deg(start, brake_counts);
    let (_, total_deg_signed) = displacement_and_deg(start, end);
    let drive_deg = drive_deg_signed * dir as f64;
    let total_deg = total_deg_signed * dir as f64;
    let coast_deg = (total_deg - drive_deg).max(0.0);
    let omega = median_tail(&omegas).max(0.0);
    let deg_per_frame = omega * VISION_LATENCY_S;
    let imb = imbalance_pct(dl, dr);
    let moved = dl.abs() >= 45 && dr.abs() >= 45 && total_deg >= 6.0 && imb <= 30.0;

    Ok(TurnRow {
        pwm,
        direction: if dir > 0 { "L".into() } else { "R".into() },
        drive_ms,
        start_ms,
        dl,
        dr,
        drive_deg,
        coast_deg,
        total_deg,
        omega_deg_s: omega,
        deg_per_frame,
        brake_ms,
        imbalance_pct: imb,
        moved,
    })
}

fn run_turn_sweep(device: &str, folder: &Path, mode: Mode) -> io::Result<()> {
    println!("================================================================");
    println!("  [底盘 2/3] 原地转向静摩擦 / 角速度 / 刹车滑行角 / 打滑扫描");
    println!("================================================================");
    if mode == Mode::Manual {
        let ans = prompt("请确认车身四周空旷，按回车开始转向扫描 (q 退出): ")?;
        if ans.eq_ignore_ascii_case("q") {
            return Ok(());
        }
    }

    let mut motor = Motor::open(&raw_motor_config(device))?;
    let mut csv = open_csv(&folder.join("turn.csv"), TURN_HEADER)?;

    for pwm in (24..=68).step_by(4) {
        for dir in [1, -1] {
            let row = run_turn_pulse(&mut motor, pwm, dir, mode)?;
            writeln!(
                csv,
                "{},{},{},{},{},{},{:.2},{:.2},{:.2},{:.1},{:.2},{},{:.2},{}",
                row.pwm,
                row.direction,
                row.drive_ms,
                row.start_ms,
                row.dl,
                row.dr,
                row.drive_deg,
                row.coast_deg,
                row.total_deg,
                row.omega_deg_s,
                row.deg_per_frame,
                row.brake_ms,
                row.imbalance_pct,
                u8::from(row.moved)
            )?;
            csv.sync_all()?;
            println!(
                "  PWM={:>2} {} | moved={:<5} | omega={:>5.1}°/s ({:>4.1}°/帧) | coast={:>4.1}° | total={:>5.1}° | imb={:>4.1}%",
                row.pwm,
                row.direction,
                row.moved,
                row.omega_deg_s,
                row.deg_per_frame,
                row.coast_deg,
                row.total_deg,
                row.imbalance_pct
            );
            let _ = io::stdout().flush();
            sleep(Duration::from_millis(220));
        }
    }
    Ok(())
}

fn run_cruise_step(
    motor: &mut Motor,
    pwm: i32,
    target_mm: f64,
    mode: Mode,
) -> io::Result<CruiseRow> {
    let start = wait_still(motor, mode)?;
    let began = Instant::now();
    let mut prev = start;
    let mut prev_t = began;
    let mut velocities = Vec::new();

    let drive_res = (|| -> io::Result<()> {
        loop {
            guard(mode)?;
            let elapsed = began.elapsed();
            if elapsed >= Duration::from_millis(1400) {
                break;
            }
            motor.drive(pwm, pwm);
            sleep(SAMPLE_PERIOD);
            let now = Instant::now();
            let cur = motor.read_encoder()?;
            let (step_mm, _) = displacement_and_deg(prev, cur);
            let dt = now.saturating_duration_since(prev_t).as_secs_f64();
            if dt > 0.005 && elapsed >= Duration::from_millis(180) {
                velocities.push(step_mm / dt);
            }
            prev = cur;
            prev_t = now;
            let (dist_mm, _) = displacement_and_deg(start, cur);
            if dist_mm >= target_mm {
                break;
            }
        }
        Ok(())
    })();

    let drive_ms = began.elapsed().as_millis();
    let brake_counts = prev;
    let (end, brake_ms) = brake_and_settle(motor, mode)?;
    drive_res?;

    let (dl, dr) = tick_delta(start, end);
    let (drive_mm, _) = displacement_and_deg(start, brake_counts);
    let (total_mm, yaw_drift_deg) = displacement_and_deg(start, end);
    let coast_mm = (total_mm - drive_mm).max(0.0);
    let v_steady = median_tail(&velocities).max(0.0);
    let latency_mm = v_steady * VISION_LATENCY_S;
    let stop_total_mm = latency_mm + coast_mm;
    let decel_mm_s2 = if coast_mm >= 3.0 && v_steady >= 40.0 {
        (v_steady * v_steady) / (2.0 * coast_mm)
    } else {
        0.0
    };
    let imb = imbalance_pct(dl, dr);
    let ok = drive_mm >= 150.0 && v_steady >= 50.0 && imb <= 15.0 && yaw_drift_deg.abs() <= 12.0;

    Ok(CruiseRow {
        pwm,
        drive_ms,
        dl,
        dr,
        drive_mm,
        coast_mm,
        total_mm,
        v_steady,
        latency_mm,
        stop_total_mm,
        brake_ms,
        decel_mm_s2,
        yaw_drift_deg,
        imbalance_pct: imb,
        ok,
    })
}

fn auto_return_reverse(
    motor: &mut Motor,
    dist_mm: f64,
    break_rev_pwm: i32,
    mode: Mode,
) -> io::Result<(f64, f64)> {
    let target = dist_mm.min(950.0);
    if target < 25.0 {
        return Ok((0.0, 0.0));
    }
    let br = break_rev_pwm.clamp(20, 48);
    // Two-stage closed-loop reverse: fast straight return (~300mm/s) then gentle brake approach,
    // with encoder heading-hold P trim so every cruise step lands right back at the starting line.
    let fast_pwm = (br + 24).clamp(46, 56);
    let slow_pwm = (br + 10).clamp(32, 42);
    let max_ms = ((target / 80.0) * 1000.0).clamp(4000.0, 9000.0) as u64;
    let stop_before_mm = 18.0;

    let start = wait_still(motor, mode)?;
    let began = Instant::now();
    let drive_res = (|| -> io::Result<()> {
        loop {
            guard(mode)?;
            let elapsed = began.elapsed();
            if elapsed >= Duration::from_millis(max_ms) {
                break;
            }
            let cur = motor.read_encoder()?;
            let (wl, wr) = signed_wheel_mm(start, cur);
            let left_rev = -wl;
            let right_rev = -wr;
            let rev_mm = 0.5 * (left_rev + right_rev);
            let rem_mm = target - rev_mm;
            if rem_mm <= stop_before_mm {
                break;
            }
            let base = if rem_mm > 95.0 { fast_pwm } else { slow_pwm };
            // Heading-hold P correction: if left wheel backed up farther, reduce left & boost right.
            let err_mm = left_rev - right_rev;
            let trim = (err_mm * 0.45).round().clamp(-7.0, 7.0) as i32;
            let l_mag = (base - trim).clamp(br + 2, 62);
            let r_mag = (base + trim).clamp(br + 2, 62);
            motor.drive(-l_mag, -r_mag);
            sleep(SAMPLE_PERIOD);
        }
        Ok(())
    })();

    let (end, _) = brake_and_settle(motor, mode)?;
    drive_res?;
    let (end_dist_mm, end_yaw_deg) = displacement_and_deg(start, end);
    Ok((-end_dist_mm, end_yaw_deg))
}

fn run_cruise_sweep(
    device: &str,
    folder: &Path,
    pwms: &[i32],
    target_mm: f64,
    break_rev_pwm: i32,
    mode: Mode,
) -> io::Result<()> {
    println!("================================================================");
    println!("  [底盘 3/3] 中高速直线速度曲线 + 急刹滑行距离 + 闭环高速倒回起点");
    println!(
        "  挡位 PWM={pwms:?}，每档加速上限 {:.0} mm（每跑完一档两段闭环直线倒回起点，全程约需 1.2 m 空道）",
        target_mm
    );
    println!("================================================================");

    let mut motor = Motor::open(&raw_motor_config(device))?;
    let mut csv = open_csv(&folder.join("cruise.csv"), CRUISE_HEADER)?;
    let mut net_forward_mm = 0.0_f64;

    for &pwm in pwms {
        let pwm = pwm.clamp(20, HARD_MAX_PWM);
        if mode == Mode::Manual {
            let ans = prompt(&format!(
                "\n>>> 即将测试直线 PWM={pwm}（跑 {:.0} mm 后急刹）。按回车启动 (s 跳过 / q 退出): ",
                target_mm
            ))?;
            if ans.eq_ignore_ascii_case("q") {
                break;
            }
            if ans.eq_ignore_ascii_case("s") {
                continue;
            }
        } else {
            sleep(Duration::from_millis(1200));
            println!("\n>>> 自动测试直线 PWM={pwm}...");
            let _ = io::stdout().flush();
        }

        let row = run_cruise_step(&mut motor, pwm, target_mm, mode)?;
        writeln!(
            csv,
            "{},{},{},{},{:.2},{:.2},{:.2},{:.1},{:.1},{:.1},{},{:.1},{:.2},{:.2},{}",
            row.pwm,
            row.drive_ms,
            row.dl,
            row.dr,
            row.drive_mm,
            row.coast_mm,
            row.total_mm,
            row.v_steady,
            row.latency_mm,
            row.stop_total_mm,
            row.brake_ms,
            row.decel_mm_s2,
            row.yaw_drift_deg,
            row.imbalance_pct,
            u8::from(row.ok)
        )?;
        csv.sync_all()?;
        println!(
            "  PWM={:>2} | v={:>5.0}mm/s | 滑行={:>5.1}mm | 1帧延迟={:>4.1}mm | 总停距={:>5.1}mm | 减速度={:>6.0}mm/s² | 偏航={:>+5.1}° | imb={:>4.1}% | ok={}",
            row.pwm,
            row.v_steady,
            row.coast_mm,
            row.latency_mm,
            row.stop_total_mm,
            row.decel_mm_s2,
            row.yaw_drift_deg,
            row.imbalance_pct,
            row.ok
        );
        let _ = io::stdout().flush();

        if mode == Mode::Auto {
            net_forward_mm += row.total_mm;
            sleep(Duration::from_millis(450));
            let back_target = net_forward_mm.max(0.0);
            let (returned_mm, ret_yaw) =
                auto_return_reverse(&mut motor, back_target, break_rev_pwm, mode)?;
            net_forward_mm -= returned_mm;
            println!(
                "  [闭环回位] 目标倒回 {:.0} mm -> 实际倒回 {:.0} mm | 距起点偏差 {:+.0} mm | 倒车偏航 {:+.1}°",
                back_target, returned_mm, net_forward_mm, ret_yaw
            );
            let _ = io::stdout().flush();
            // Stop ramping higher PWM if severe slip or yaw drift occurred.
            if row.yaw_drift_deg.abs() > 16.0 || row.imbalance_pct > 22.0 {
                println!(
                    "  [安全中止] PWM={pwm} 出现明显跑偏({:+.1}°)或打滑({:.1}%)，停止继续加档",
                    row.yaw_drift_deg, row.imbalance_pct
                );
                break;
            }
        }
    }
    Ok(())
}

// ============================================================================
// PART C: UNIFIED ANALYSIS & EXACT TOML RECOMMENDATION
// ============================================================================

fn logical_to_pwm(value: i32, min_speed: i32, speed_scale: i32) -> i32 {
    if value == 0 {
        return 0;
    }
    let sign = value.signum();
    let mag = value.abs().min(100);
    let mapped = (min_speed + (mag - 1) * (100 - min_speed) / 99).min(100);
    sign * (mapped * speed_scale / 100)
}

fn pwm_to_logical(target_pwm: i32, min_speed: i32, speed_scale: i32) -> i32 {
    let target = target_pwm.clamp(1, speed_scale.max(1));
    let mut best_v = 1;
    let mut best_err = i32::MAX;
    for v in 1..=100 {
        let got = logical_to_pwm(v, min_speed, speed_scale);
        let err = (got - target).abs();
        if err < best_err || (err == best_err && got >= target) {
            best_err = err;
            best_v = v;
        }
    }
    best_v
}

#[derive(Debug, PartialEq)]
struct SpeedRecommendation {
    pwm_break_fwd: i32,
    pwm_creep_min: i32,
    pwm_break_rev: i32,
    pwm_turn_break: i32,
    pwm_turn_search: i32,
    pwm_chase_near: i32,
    pwm_chase_mid: i32,
    pwm_chase_far: i32,
    pwm_bucket_approach: i32,
    pwm_bucket_brake: i32,
    brake_decel_mm_s2: f64,
    speed_scale: i32,
    min_speed: i32,
}

#[derive(Debug, PartialEq)]
struct ArmRecommendation {
    arm_active_ok: usize,
    empty_pulse: Option<i32>,
    empty_deg: Option<f32>,
    held_pulse: Option<i32>,
    held_deg: Option<f32>,
    lower_time_ms: i32,
    grab_settle_pre_close_ms: u64,
    close_time_ms: i32,
    grab_settle_close_ms: u64,
    lift_time_ms: i32,
    grab_settle_lift_ms: u64,
    release_time_ms: i32,
    deposit_ms: u64,
    pre_lower_finish_ms: i32,
    pre_lower_settle_ms: u64,
    lift_turn_delay_ms: u64,
    clamp_early_poll_ms: u64,
    grab_close_tolerance_deg: f32,
}

fn compute_speed_recommendation(
    stiction: &[StictionRow],
    turns: &[TurnRow],
    cruises: &[CruiseRow],
) -> SpeedRecommendation {
    let pwm_break_fwd = stiction
        .iter()
        .filter(|r| r.phase == "fwd_cold" && r.moved)
        .map(|r| r.pwm)
        .min()
        .unwrap_or(36);
    let pwm_break_rev = stiction
        .iter()
        .filter(|r| r.phase == "rev_cold" && r.moved)
        .map(|r| r.pwm.abs())
        .min()
        .unwrap_or(pwm_break_fwd);
    let pwm_creep_min = stiction
        .iter()
        .filter(|r| r.phase == "fwd_creep" && r.moved)
        .map(|r| r.pwm)
        .min()
        .unwrap_or((pwm_break_fwd - 4).max(20));

    let mut unique_turn_pwms: Vec<i32> = turns.iter().map(|r| r.pwm).collect();
    unique_turn_pwms.sort_unstable();
    unique_turn_pwms.dedup();
    let mut turn_break = None;
    for p in &unique_turn_pwms {
        let both_ok = ["L", "R"].iter().all(|d| {
            turns
                .iter()
                .any(|r| r.pwm == *p && r.direction == *d && r.moved)
        });
        if both_ok {
            turn_break = Some(*p);
            break;
        }
    }
    let pwm_turn_break = turn_break.unwrap_or((pwm_break_fwd + 2).min(50));

    let mut pwm_turn_search = (pwm_turn_break + 4).min(50);
    for p in &unique_turn_pwms {
        let pair: Vec<&TurnRow> = turns.iter().filter(|r| r.pwm == *p).collect();
        if pair.len() >= 2
            && pair.iter().all(|r| {
                r.moved && r.imbalance_pct <= 10.0 && r.deg_per_frame <= 9.5 && r.coast_deg <= 18.0
            })
        {
            pwm_turn_search = *p;
        }
    }

    let pwm_chase_near = (pwm_creep_min + 4).max(pwm_break_fwd).min(52);
    let mut valid_cruises: Vec<&CruiseRow> = cruises
        .iter()
        .filter(|r| r.ok && r.stop_total_mm <= 240.0 && r.yaw_drift_deg.abs() <= 8.0)
        .collect();
    valid_cruises.sort_by_key(|r| r.pwm);

    // Detect velocity-saturation knee: pick the lowest clean PWM delivering >=95% of max speed,
    // avoiding wasted current and longer braking coast in the flat saturation plateau.
    let v_max_ok = valid_cruises
        .iter()
        .map(|r| r.v_steady)
        .fold(0.0_f64, f64::max);
    let pwm_chase_far = valid_cruises
        .iter()
        .find(|r| v_max_ok > 0.0 && r.v_steady >= v_max_ok * 0.95)
        .or_else(|| valid_cruises.last())
        .map(|r| r.pwm.min(75))
        .unwrap_or((pwm_chase_near + 20).min(68));
    let pwm_chase_mid =
        ((pwm_chase_near + pwm_chase_far) / 2).clamp(pwm_chase_near + 4, pwm_chase_far);

    let pwm_bucket_approach = (pwm_chase_far - 6).clamp(pwm_chase_mid, 65);
    let pwm_bucket_brake = pwm_chase_near;

    let mut decels: Vec<f64> = cruises
        .iter()
        .filter(|r| r.ok && r.decel_mm_s2 >= 150.0)
        .map(|r| r.decel_mm_s2)
        .collect();
    decels.sort_by(f64::total_cmp);
    let brake_decel_mm_s2 = if decels.is_empty() {
        0.0
    } else {
        (decels[decels.len() / 2] * 0.85).round()
    };

    let max_needed_pwm = pwm_chase_far
        .max(pwm_turn_search + 10)
        .max(pwm_break_rev + 6);
    let speed_scale = ((max_needed_pwm + 12 + 4) / 5 * 5).clamp(50, 90);
    let floor_pwm = (pwm_creep_min - 2).clamp(12, speed_scale - 5);
    let min_speed = ((floor_pwm * 100 + speed_scale - 1) / speed_scale).clamp(15, 65);

    SpeedRecommendation {
        pwm_break_fwd,
        pwm_creep_min,
        pwm_break_rev,
        pwm_turn_break,
        pwm_turn_search,
        pwm_chase_near,
        pwm_chase_mid,
        pwm_chase_far,
        pwm_bucket_approach,
        pwm_bucket_brake,
        brake_decel_mm_s2,
        speed_scale,
        min_speed,
    }
}

fn compute_arm_recommendation(rows: &[ArmTimingRow]) -> ArmRecommendation {
    let fastest_ok = |stages: &[&str], fallback: i32| -> (i32, u64) {
        let best = rows
            .iter()
            .filter(|r| stages.contains(&r.stage.as_str()) && r.reached)
            .min_by_key(|r| {
                if r.actual_ms > 0 {
                    r.actual_ms
                } else {
                    i64::from(r.cmd_ms)
                }
            });
        if let Some(r) = best {
            let physical = if r.actual_ms > 0 {
                r.actual_ms.max(i64::from(r.cmd_ms))
            } else {
                i64::from(r.cmd_ms)
            };
            (r.cmd_ms.max(150), (physical as u64) + 60)
        } else {
            (fallback, (fallback as u64) + 80)
        }
    };

    let arm_active_ok = rows
        .iter()
        .filter(|r| {
            !matches!(
                r.stage.as_str(),
                "empty_open" | "release_sweep" | "ball_release"
            ) && r.reached
        })
        .count();

    let empty = rows
        .iter()
        .find(|r| r.stage == "empty_close" && r.reached && r.s2_final >= 0)
        .or_else(|| {
            rows.iter()
                .find(|r| r.stage == "close_empty_sweep" && r.reached && r.s2_final >= 0)
        });
    let held = rows
        .iter()
        .filter(|r| r.stage.starts_with("ball_close") && r.ball_held && r.s2_final >= 0)
        .min_by_key(|r| r.cmd_ms);

    let (lower_time_ms, grab_settle_pre_close_ms) = fastest_ok(&["lower_sweep"], 420);
    let (close_time_ms, grab_settle_close_ms) = if let Some(h) = held {
        let physical = if h.actual_ms > 0 {
            h.actual_ms.max(i64::from(h.cmd_ms))
        } else {
            i64::from(h.cmd_ms)
        };
        (h.cmd_ms.max(220), (physical as u64) + 60)
    } else {
        fastest_ok(&["close_empty_sweep", "empty_close"], 300)
    };
    let (lift_time_ms, grab_settle_lift_ms) = if rows
        .iter()
        .any(|r| r.stage.starts_with("ball_lift") && r.ball_held && r.reached)
    {
        let best = rows
            .iter()
            .filter(|r| r.stage.starts_with("ball_lift") && r.ball_held && r.reached)
            .min_by_key(|r| r.cmd_ms)
            .unwrap();
        let physical = if best.actual_ms > 0 {
            best.actual_ms.max(i64::from(best.cmd_ms))
        } else {
            i64::from(best.cmd_ms)
        };
        (best.cmd_ms.max(320), (physical as u64) + 80)
    } else {
        fastest_ok(&["lift_sweep"], 450)
    };
    let (release_time_ms, deposit_ms) =
        fastest_ok(&["ball_release", "release_sweep", "empty_open"], 200);
    let (pre_lower_finish_ms, pre_lower_settle_ms) = fastest_ok(&["lower_finish_30"], 160);

    let lift_clear_ms = rows
        .iter()
        .filter(|r| {
            (r.stage.starts_with("ball_lift") || r.stage == "lift_sweep") && r.lift_clear_ms > 0
        })
        .map(|r| r.lift_clear_ms as u64)
        .min()
        .map(|ms| (ms + 50).clamp(180, 420))
        .unwrap_or(240);

    let clamp_early_poll_ms = held
        .and_then(|h| (h.actual_ms > 0).then_some(h.actual_ms as u64))
        .map(|stall| (stall * 70 / 100).clamp(100, 280))
        .unwrap_or(0);

    let grab_close_tolerance_deg = match (empty, held) {
        (Some(e), Some(h)) => ((h.s2_deg - e.s2_deg).abs() * 0.35).clamp(10.0, 22.0),
        _ => 15.0,
    };

    ArmRecommendation {
        arm_active_ok,
        empty_pulse: empty.map(|r| r.s2_final),
        empty_deg: empty.map(|r| r.s2_deg),
        held_pulse: held.map(|r| r.s2_final),
        held_deg: held.map(|r| r.s2_deg),
        lower_time_ms,
        grab_settle_pre_close_ms,
        close_time_ms,
        grab_settle_close_ms,
        lift_time_ms,
        grab_settle_lift_ms,
        release_time_ms,
        deposit_ms: deposit_ms.max(240),
        pre_lower_finish_ms,
        pre_lower_settle_ms,
        lift_turn_delay_ms: lift_clear_ms,
        clamp_early_poll_ms,
        grab_close_tolerance_deg,
    }
}

fn load_stiction(path: &Path) -> Vec<StictionRow> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    text.lines()
        .skip(1)
        .filter_map(|line| {
            let c: Vec<&str> = line.split(',').collect();
            if c.len() < 11 {
                return None;
            }
            Some(StictionRow {
                phase: c[0].to_string(),
                pwm: c[1].parse().ok()?,
                kick_pwm: c[2].parse().ok()?,
                drive_ms: c[3].parse().ok()?,
                start_ms: c[4].parse().ok()?,
                dl: c[5].parse().ok()?,
                dr: c[6].parse().ok()?,
                dist_mm: c[7].parse().ok()?,
                v_steady: c[8].parse().ok()?,
                imbalance_pct: c[9].parse().ok()?,
                moved: c[10].trim() == "1",
            })
        })
        .collect()
}

fn load_turns(path: &Path) -> Vec<TurnRow> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    text.lines()
        .skip(1)
        .filter_map(|line| {
            let c: Vec<&str> = line.split(',').collect();
            if c.len() < 14 {
                return None;
            }
            Some(TurnRow {
                pwm: c[0].parse().ok()?,
                direction: c[1].to_string(),
                drive_ms: c[2].parse().ok()?,
                start_ms: c[3].parse().ok()?,
                dl: c[4].parse().ok()?,
                dr: c[5].parse().ok()?,
                drive_deg: c[6].parse().ok()?,
                coast_deg: c[7].parse().ok()?,
                total_deg: c[8].parse().ok()?,
                omega_deg_s: c[9].parse().ok()?,
                deg_per_frame: c[10].parse().ok()?,
                brake_ms: c[11].parse().ok()?,
                imbalance_pct: c[12].parse().ok()?,
                moved: c[13].trim() == "1",
            })
        })
        .collect()
}

fn load_cruises(path: &Path) -> Vec<CruiseRow> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    text.lines()
        .skip(1)
        .filter_map(|line| {
            let c: Vec<&str> = line.split(',').collect();
            if c.len() < 15 {
                return None;
            }
            Some(CruiseRow {
                pwm: c[0].parse().ok()?,
                drive_ms: c[1].parse().ok()?,
                dl: c[2].parse().ok()?,
                dr: c[3].parse().ok()?,
                drive_mm: c[4].parse().ok()?,
                coast_mm: c[5].parse().ok()?,
                total_mm: c[6].parse().ok()?,
                v_steady: c[7].parse().ok()?,
                latency_mm: c[8].parse().ok()?,
                stop_total_mm: c[9].parse().ok()?,
                brake_ms: c[10].parse().ok()?,
                decel_mm_s2: c[11].parse().ok()?,
                yaw_drift_deg: c[12].parse().ok()?,
                imbalance_pct: c[13].parse().ok()?,
                ok: c[14].trim() == "1",
            })
        })
        .collect()
}

fn load_arm_timing(path: &Path) -> Vec<ArmTimingRow> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    text.lines()
        .skip(1)
        .filter_map(|line| {
            let c: Vec<&str> = line.split(',').collect();
            if c.len() < 13 {
                return None;
            }
            Some(ArmTimingRow {
                stage: c[0].to_string(),
                cmd_ms: c[1].parse().ok()?,
                actual_ms: c[2].parse().ok()?,
                s0_target: c[3].parse().ok()?,
                s0_final: c[4].parse().ok()?,
                s1_target: c[5].parse().ok()?,
                s1_final: c[6].parse().ok()?,
                s2_target: c[7].parse().ok()?,
                s2_final: c[8].parse().ok()?,
                s2_deg: c[9].parse().ok()?,
                lift_clear_ms: c[10].parse().ok()?,
                ball_held: c[11].trim() == "1",
                reached: c[12].trim() == "1",
            })
        })
        .collect()
}

fn analyze(folder: &Path) -> io::Result<()> {
    let stiction = load_stiction(&folder.join("stiction.csv"));
    let turns = load_turns(&folder.join("turn.csv"));
    let cruises = load_cruises(&folder.join("cruise.csv"));
    let arm_rows = load_arm_timing(&folder.join("arm_timing.csv"));
    if stiction.is_empty() && turns.is_empty() && cruises.is_empty() && arm_rows.is_empty() {
        return Err(io::Error::other(format!(
            "目录 {} 中没有找到任何标定 CSV",
            folder.display()
        )));
    }
    let rec = compute_speed_recommendation(&stiction, &turns, &cruises);
    let arm_rec = compute_arm_recommendation(&arm_rows);
    let to_log = |p: i32| pwm_to_logical(p, rec.min_speed, rec.speed_scale);
    let check = |v: i32| logical_to_pwm(v, rec.min_speed, rec.speed_scale);

    let near_v = to_log(rec.pwm_chase_near);
    let mid_v = to_log(rec.pwm_chase_mid);
    let far_v = to_log(rec.pwm_chase_far);
    let idle_v = to_log(rec.pwm_turn_search);
    let pulse_v = to_log((rec.pwm_turn_break + 2).min(rec.pwm_turn_search));
    let back_v = to_log((rec.pwm_break_rev + 4).min(rec.pwm_chase_mid));
    let buck_app_v = to_log(rec.pwm_bucket_approach);
    let buck_brk_v = to_log(rec.pwm_bucket_brake);

    let arm_status_note = if !arm_rows.is_empty() && arm_rec.arm_active_ok == 0 {
        "  [警告] 机械臂所有主动动作均未到位(reached=0)，以下 [arm] 仅为兜底值，请检查舵机串口/供电！\n"
    } else if arm_rec.held_pulse.is_none() {
        "  [警告] 无有效持球样本。容差与离地时间未做负载验证，早检已关闭。请复测持球再启用。\n"
    } else {
        ""
    };

    let report = format!(
        "\
================================================================
  AKA-00 全套实测阈值与推荐参数报告（底盘 + 机械臂）
  样本数: arm={} (有效动作={}) | stiction={} | turn={} | cruise={}
================================================================
[1] 底盘原始硬件 PWM 阈值（1:1 直发 ESP32）
  前进冷启动静摩擦阈值   PWM_break_fwd   = {}
  前进最低稳态爬行阈值   PWM_creep_min   = {}
  后退冷启动静摩擦阈值   PWM_break_rev   = {}
  原地转向冷启动阈值     PWM_turn_break  = {}
  原地搜索/地图推荐转向  PWM_turn_search = {}
  近距 / 中距 / 远距追球 PWM             = {} / {} / {}
  追桶接近 / 刹车推荐    PWM_bucket      = {} / {}
  实测保守刹车减速度     decel_mm_s2     = {:.0} mm/s²

[2] 机械臂 PRAD 实测摘要
{}  空合夹爪终值   pulse={:?}  angle={:?}°
  有球堵转终值   pulse={:?}  angle={:?}°
  推算夹爪容差   grab_close_tolerance_deg = {:.1}°
  推算抬离地面   lift_turn_delay_ms       = {} ms
  推算早检时刻   clamp_early_poll_ms      = {} ms

[3] 可直接参考的 akars.toml 推荐块（已精确反算 map_deadzone + speed_scale）
[motor]
speed_scale = {}
min_speed = {}

[chassis]
chase_speed_far = {}    # -> 实际 PWM {}
chase_speed_mid = {}    # -> 实际 PWM {}
chase_speed_near = {}   # -> 实际 PWM {}
idle_speed = {}         # -> 实际 PWM {}
turn_pulse_speed = {}   # -> 实际 PWM {}
backward_speed = {}     # -> 实际 PWM {}
brake_decel_mm_s2 = {:.1}

[bucket]
search_speed = {}       # -> 实际 PWM {}
approach_speed = {}     # -> 实际 PWM {}
brake_speed = {}        # -> 实际 PWM {}
deposit_ms = {}

[arm]
grab_close_tolerance_deg = {:.1}
lower_time_ms = {}
close_time_ms = {}
lift_time_ms = {}
release_time_ms = {}
grab_settle_pre_close_ms = {}
grab_settle_close_ms = {}
grab_settle_lift_ms = {}
pre_lower_finish_ms = {}
pre_lower_settle_ms = {}
lift_turn_delay_ms = {}
clamp_early_poll_ms = {}
clamp_early_interval_ms = 25
clamp_stall_delta_pulse = 12
verify_after_close = true
================================================================
",
        arm_rows.len(),
        arm_rec.arm_active_ok,
        stiction.len(),
        turns.len(),
        cruises.len(),
        rec.pwm_break_fwd,
        rec.pwm_creep_min,
        rec.pwm_break_rev,
        rec.pwm_turn_break,
        rec.pwm_turn_search,
        rec.pwm_chase_near,
        rec.pwm_chase_mid,
        rec.pwm_chase_far,
        rec.pwm_bucket_approach,
        rec.pwm_bucket_brake,
        rec.brake_decel_mm_s2,
        arm_status_note,
        arm_rec.empty_pulse,
        arm_rec.empty_deg,
        arm_rec.held_pulse,
        arm_rec.held_deg,
        arm_rec.grab_close_tolerance_deg,
        arm_rec.lift_turn_delay_ms,
        arm_rec.clamp_early_poll_ms,
        rec.speed_scale,
        rec.min_speed,
        far_v,
        check(far_v),
        mid_v,
        check(mid_v),
        near_v,
        check(near_v),
        idle_v,
        check(idle_v),
        pulse_v,
        check(pulse_v),
        back_v,
        check(back_v),
        rec.brake_decel_mm_s2,
        idle_v,
        check(idle_v),
        buck_app_v,
        check(buck_app_v),
        buck_brk_v,
        check(buck_brk_v),
        arm_rec.deposit_ms,
        arm_rec.grab_close_tolerance_deg,
        arm_rec.lower_time_ms,
        arm_rec.close_time_ms,
        arm_rec.lift_time_ms,
        arm_rec.release_time_ms,
        arm_rec.grab_settle_pre_close_ms,
        arm_rec.grab_settle_close_ms,
        arm_rec.grab_settle_lift_ms,
        arm_rec.pre_lower_finish_ms,
        arm_rec.pre_lower_settle_ms,
        arm_rec.lift_turn_delay_ms,
        arm_rec.clamp_early_poll_ms,
    );
    print!("{report}");
    let out = folder.join("recommendation.txt");
    let mut file = File::create(&out)?;
    file.write_all(report.as_bytes())?;
    file.sync_all()?;
    println!("报告已保存至 {}", out.display());
    Ok(())
}

fn parse_pwms(text: &str) -> io::Result<Vec<i32>> {
    let mut vals = Vec::new();
    for tok in text.split(',') {
        let v: i32 = tok
            .trim()
            .parse()
            .map_err(|_| io::Error::other(format!("无效 PWM 数值: {tok}")))?;
        if !(20..=HARD_MAX_PWM).contains(&v) {
            return Err(io::Error::other(format!(
                "PWM {v} 超出安全范围 20..={HARD_MAX_PWM}"
            )));
        }
        vals.push(v);
    }
    if vals.is_empty() {
        return Err(io::Error::other("PWM 列表不能为空"));
    }
    Ok(vals)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut motor_dev = "/dev/ttyS1".to_string();
    let mut arm_dev = "/dev/ttyS2".to_string();
    let mut config_path = "/root/akars.toml".to_string();
    let mut pwms = vec![36, 44, 52, 60, 68, 76, 82];
    let mut target_mm = 460.0_f64;
    let mut wait_sec = DEFAULT_INITIAL_WAIT_SEC;
    let mut handshake = false;
    let mut positional = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dev" if i + 1 < args.len() => {
                motor_dev = args[i + 1].clone();
                i += 2;
            }
            "--arm-dev" if i + 1 < args.len() => {
                arm_dev = args[i + 1].clone();
                i += 2;
            }
            "--config" if i + 1 < args.len() => {
                config_path = args[i + 1].clone();
                i += 2;
            }
            "--pwms" if i + 1 < args.len() => {
                match parse_pwms(&args[i + 1]) {
                    Ok(list) => pwms = list,
                    Err(e) => {
                        eprintln!("{e}");
                        return ExitCode::FAILURE;
                    }
                }
                i += 2;
            }
            "--dist-mm" if i + 1 < args.len() => {
                match args[i + 1].parse::<f64>() {
                    Ok(v) if (150.0..=900.0).contains(&v) => target_mm = v,
                    _ => {
                        eprintln!("--dist-mm 需在 150..=900 mm 之间");
                        return ExitCode::FAILURE;
                    }
                }
                i += 2;
            }
            "--wait-sec" if i + 1 < args.len() => {
                match args[i + 1].parse::<u64>() {
                    Ok(v) if v <= 180 => wait_sec = v,
                    _ => {
                        eprintln!("--wait-sec 需在 0..=180 之间");
                        return ExitCode::FAILURE;
                    }
                }
                i += 2;
            }
            "--handshake" => {
                handshake = true;
                i += 1;
            }
            other => {
                positional.push(other.to_string());
                i += 1;
            }
        }
    }

    let res = match positional.as_slice() {
        [cmd] if cmd == "--check" => exclusive().and_then(|()| {
            let arm_cfg = load_board_arm_config(Path::new(&config_path))?;
            println!(
                "全自动标定程序就绪（PWM 1:1 直发上限 {HARD_MAX_PWM}，轮径 62.70 mm / 轮距 205.67 mm，启动前等待 {wait_sec}s）。"
            );
            println!(
                "机械臂配置 {} -> ready=({:.0},{:.0}) grab=({:.0},{:.0}) lift=({:.0},{:.0}) claw=({:.0}->{:.0})。仅检查未开串口。",
                config_path,
                arm_cfg.servo0_ready,
                arm_cfg.servo1_ready,
                arm_cfg.servo0_grab,
                arm_cfg.servo1_grab,
                arm_cfg.servo0_lift,
                arm_cfg.servo1_lift,
                arm_cfg.id2_angle_open,
                arm_cfg.id2_angle_close
            );
            Ok(())
        }),
        [cmd, folder] if cmd == "--analyze" => analyze(Path::new(folder)),
        [cmd, folder] if cmd == "--full-auto" => {
            install_handlers(Mode::Auto);
            exclusive().and_then(|()| {
                let arm_cfg = load_board_arm_config(Path::new(&config_path))?;
                let dir = Path::new(folder);
                fs::create_dir_all(dir)?;
                if handshake {
                    await_start_handshake(dir)?;
                }
                wait_countdown("请立刻拔掉网线并退到安全区（车前先不放球，预留 >=1.5m 空道）", wait_sec, Mode::Auto)?;

                // Stage 1 + 2: Full arm timing + 70% pre-lower + optional ball grip PRAD
                run_arm_suite(&arm_dev, &arm_cfg, dir, Mode::Auto)?;

                // Window for user to remove ball before chassis starts moving!
                if let Ok(mut arm) = Arm::open(&arm_dev, 115200) {
                    let _ = arm_signal_blink(&mut arm, &arm_cfg, 2, Mode::Auto);
                }
                wait_countdown(
                    "【撤球窗口】机械臂测试完成！如刚才放了球请立刻拿走，清空车前 >=1.5m 赛道，即将开始底盘运动测试",
                    BALL_WINDOW_SEC,
                    Mode::Auto,
                )?;

                // Stage 3: Straight stiction + reverse stiction + kinetic creep
                let (_bf, br) = run_stiction(&motor_dev, dir, Mode::Auto)?;

                // Stage 4: In-place turn stiction + angular velocity + slip
                sleep(Duration::from_secs(2));
                run_turn_sweep(&motor_dev, dir, Mode::Auto)?;

                // Stage 5: High-speed cruise + hard brake + auto reverse return
                wait_countdown(
                    "即将开始中高速直线与急刹滑行往返测试（每档自动倒回起点）",
                    CRUISE_PRE_WAIT_SEC,
                    Mode::Auto,
                )?;
                run_cruise_sweep(&motor_dev, dir, &pwms, target_mm, br, Mode::Auto)?;

                // Stage 6: Analyze, mark complete, blink claw 3x, and flush filesystem metadata (incl. run.log)
                analyze(dir)?;
                File::create(dir.join("complete"))?.sync_all()?;
                if let Ok(mut arm) = Arm::open(&arm_dev, 115200) {
                    let _ = arm_signal_blink(&mut arm, &arm_cfg, 3, Mode::Auto);
                }
                println!("=== 全自动标定全部完成！现在可接回网线查看结果 ===");
                let _ = io::stdout().flush();
                let _ = io::stderr().flush();
                let _ = Command::new("sync").status();
                Ok(())
            })
        }
        [cmd, folder]
            if matches!(cmd.as_str(), "--arm" | "--stiction" | "--turn" | "--cruise" | "--all") =>
        {
            if !io::stdin().is_terminal() || !io::stdout().is_terminal() {
                Err(io::Error::other("交互模式需要终端，拔线全自动请用 --full-auto"))
            } else {
                install_handlers(Mode::Manual);
                exclusive().and_then(|()| {
                    let dir = Path::new(folder);
                    fs::create_dir_all(dir)?;
                    if matches!(cmd.as_str(), "--arm" | "--all") {
                        let arm_cfg = load_board_arm_config(Path::new(&config_path))?;
                        run_arm_suite(&arm_dev, &arm_cfg, dir, Mode::Manual)?;
                    }
                    let mut br = 30;
                    if matches!(cmd.as_str(), "--stiction" | "--all") {
                        let (_bf, rev) = run_stiction(&motor_dev, dir, Mode::Manual)?;
                        br = rev;
                    }
                    if matches!(cmd.as_str(), "--turn" | "--all") {
                        run_turn_sweep(&motor_dev, dir, Mode::Manual)?;
                    }
                    if matches!(cmd.as_str(), "--cruise" | "--all") {
                        run_cruise_sweep(
                            &motor_dev,
                            dir,
                            &pwms,
                            target_mm,
                            br,
                            Mode::Manual,
                        )?;
                    }
                    analyze(dir)
                })
            }
        }
        _ => Err(io::Error::other(
            "用法: speed-cal [--check | --full-auto DIR | --arm DIR | --stiction DIR | --turn DIR | --cruise DIR | --all DIR | --analyze DIR] [--wait-sec 30] [--config /root/akars.toml] [--pwms 36,44,52,60,68,76,82] [--dist-mm 460]",
        )),
    };

    if let Err(err) = res {
        eprintln!("[speed_cal] {err}");
        if !positional.first().is_some_and(|s| s == "--analyze" || s == "--check") {
            println!("标定已结束，请确认车轮和机械臂已静止。");
        }
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pwm_inverse_hits_exact_hardware_pwm() {
        for scale in [50, 75, 80, 90] {
            for min_speed in [22, 30, 38] {
                let floor = logical_to_pwm(1, min_speed, scale);
                for target in floor..=scale {
                    let logical = pwm_to_logical(target, min_speed, scale);
                    let got = logical_to_pwm(logical, min_speed, scale);
                    assert!(
                        (got - target).abs() <= 1,
                        "scale={scale} min={min_speed} target={target} logical={logical} got={got}"
                    );
                }
            }
        }
    }

    #[test]
    fn arm_recommendation_extracts_prad_stall_and_lift_clearance() {
        let rows = vec![
            ArmTimingRow {
                stage: "empty_close".into(),
                cmd_ms: 500,
                actual_ms: 420,
                s0_target: 1611,
                s0_final: -1,
                s1_target: 648,
                s1_final: -1,
                s2_target: 796,
                s2_final: 805,
                s2_deg: 41.2,
                lift_clear_ms: -1,
                ball_held: false,
                reached: true,
            },
            ArmTimingRow {
                stage: "lower_sweep".into(),
                cmd_ms: 380,
                actual_ms: 400,
                s0_target: 2203,
                s0_final: 2200,
                s1_target: 1129,
                s1_final: 1125,
                s2_target: 1537,
                s2_final: 1535,
                s2_deg: 139.7,
                lift_clear_ms: -1,
                ball_held: false,
                reached: true,
            },
            ArmTimingRow {
                stage: "lower_finish_30".into(),
                cmd_ms: 150,
                actual_ms: 175,
                s0_target: 2203,
                s0_final: 2201,
                s1_target: 1129,
                s1_final: 1128,
                s2_target: 1537,
                s2_final: 1535,
                s2_deg: 139.7,
                lift_clear_ms: -1,
                ball_held: false,
                reached: true,
            },
            ArmTimingRow {
                stage: "ball_close_fast".into(),
                cmd_ms: 300,
                actual_ms: 225,
                s0_target: 2203,
                s0_final: -1,
                s1_target: 1129,
                s1_final: -1,
                s2_target: 796,
                s2_final: 1140,
                s2_deg: 86.4,
                lift_clear_ms: -1,
                ball_held: true,
                reached: true,
            },
            ArmTimingRow {
                stage: "ball_lift_fast".into(),
                cmd_ms: 420,
                actual_ms: 450,
                s0_target: 1611,
                s0_final: 1615,
                s1_target: 1204,
                s1_final: 1200,
                s2_target: 796,
                s2_final: 1138,
                s2_deg: 86.1,
                lift_clear_ms: 200,
                ball_held: true,
                reached: true,
            },
        ];
        let rec = compute_arm_recommendation(&rows);
        assert_eq!(rec.empty_pulse, Some(805));
        assert_eq!(rec.held_pulse, Some(1140));
        assert_eq!(rec.lower_time_ms, 380);
        assert_eq!(rec.grab_settle_pre_close_ms, 460);
        assert_eq!(rec.close_time_ms, 300);
        assert_eq!(rec.pre_lower_finish_ms, 150);
        assert_eq!(rec.lift_turn_delay_ms, 250);
        assert_eq!(rec.clamp_early_poll_ms, 157);
        assert!((rec.grab_close_tolerance_deg - 15.8).abs() < 0.3);
    }

    #[test]
    fn high_friction_floor_recommendation_stays_above_stiction_and_leaves_pd_headroom() {
        let stiction = vec![
            StictionRow {
                phase: "fwd_cold".into(),
                pwm: 28,
                kick_pwm: 0,
                drive_ms: 280,
                start_ms: -1,
                dl: -3,
                dr: 4,
                dist_mm: 0.1,
                v_steady: 0.0,
                imbalance_pct: 28.0,
                moved: false,
            },
            StictionRow {
                phase: "fwd_cold".into(),
                pwm: 34,
                kick_pwm: 0,
                drive_ms: 240,
                start_ms: 60,
                dl: -850,
                dr: 860,
                dist_mm: 36.0,
                v_steady: 185.0,
                imbalance_pct: 1.2,
                moved: true,
            },
            StictionRow {
                phase: "rev_cold".into(),
                pwm: -36,
                kick_pwm: 0,
                drive_ms: 250,
                start_ms: 70,
                dl: 840,
                dr: -855,
                dist_mm: 35.6,
                v_steady: 175.0,
                imbalance_pct: 1.8,
                moved: true,
            },
            StictionRow {
                phase: "fwd_creep".into(),
                pwm: 28,
                kick_pwm: 40,
                drive_ms: 500,
                start_ms: 40,
                dl: -1400,
                dr: 1410,
                dist_mm: 59.0,
                v_steady: 95.0,
                imbalance_pct: 0.7,
                moved: true,
            },
        ];
        let turns = vec![
            TurnRow {
                pwm: 36,
                direction: "L".into(),
                drive_ms: 500,
                start_ms: 50,
                dl: 1800,
                dr: 1780,
                drive_deg: 42.0,
                coast_deg: 4.0,
                total_deg: 46.0,
                omega_deg_s: 115.0,
                deg_per_frame: 6.3,
                brake_ms: 90,
                imbalance_pct: 1.1,
                moved: true,
            },
            TurnRow {
                pwm: 36,
                direction: "R".into(),
                drive_ms: 500,
                start_ms: 50,
                dl: -1810,
                dr: -1790,
                drive_deg: 42.5,
                coast_deg: 4.1,
                total_deg: 46.6,
                omega_deg_s: 116.0,
                deg_per_frame: 6.4,
                brake_ms: 90,
                imbalance_pct: 1.1,
                moved: true,
            },
            TurnRow {
                pwm: 56,
                direction: "L".into(),
                drive_ms: 300,
                start_ms: 30,
                dl: 2100,
                dr: 1700,
                drive_deg: 55.0,
                coast_deg: 19.0,
                total_deg: 74.0,
                omega_deg_s: 230.0,
                deg_per_frame: 12.6,
                brake_ms: 140,
                imbalance_pct: 21.0,
                moved: true,
            },
            TurnRow {
                pwm: 56,
                direction: "R".into(),
                drive_ms: 300,
                start_ms: 30,
                dl: -2100,
                dr: -1700,
                drive_deg: 55.0,
                coast_deg: 19.0,
                total_deg: 74.0,
                omega_deg_s: 230.0,
                deg_per_frame: 12.6,
                brake_ms: 140,
                imbalance_pct: 21.0,
                moved: true,
            },
        ];
        let cruises = vec![
            CruiseRow {
                pwm: 45,
                drive_ms: 1100,
                dl: -11500,
                dr: 11600,
                drive_mm: 486.0,
                coast_mm: 42.0,
                total_mm: 528.0,
                v_steady: 430.0,
                latency_mm: 23.6,
                stop_total_mm: 65.6,
                brake_ms: 120,
                decel_mm_s2: 2201.0,
                yaw_drift_deg: 1.1,
                imbalance_pct: 0.9,
                ok: true,
            },
            CruiseRow {
                pwm: 65,
                drive_ms: 720,
                dl: -11800,
                dr: 11900,
                drive_mm: 499.0,
                coast_mm: 110.0,
                total_mm: 609.0,
                v_steady: 710.0,
                latency_mm: 39.0,
                stop_total_mm: 149.0,
                brake_ms: 170,
                decel_mm_s2: 2291.0,
                yaw_drift_deg: 2.3,
                imbalance_pct: 0.8,
                ok: true,
            },
            CruiseRow {
                pwm: 82,
                drive_ms: 520,
                dl: -12000,
                dr: 13200,
                drive_mm: 530.0,
                coast_mm: 240.0,
                total_mm: 770.0,
                v_steady: 980.0,
                latency_mm: 53.9,
                stop_total_mm: 293.9,
                brake_ms: 250,
                decel_mm_s2: 2000.0,
                yaw_drift_deg: 14.0,
                imbalance_pct: 9.5,
                ok: false,
            },
        ];

        let rec = compute_speed_recommendation(&stiction, &turns, &cruises);
        assert_eq!(rec.pwm_break_fwd, 34);
        assert_eq!(rec.pwm_creep_min, 28);
        assert_eq!(rec.pwm_break_rev, 36);
        assert_eq!(rec.pwm_turn_break, 36);
        assert_eq!(rec.pwm_turn_search, 36);
        assert_eq!(rec.pwm_chase_near, 34);
        assert_eq!(rec.pwm_chase_far, 65);
        assert!(rec.speed_scale >= rec.pwm_chase_far + 10);
        assert!(rec.brake_decel_mm_s2 > 1800.0);
    }

    #[test]
    fn speed_recommendation_stops_at_velocity_saturation_knee_and_flags_unreached_arm() {
        let cruises = vec![
            CruiseRow {
                pwm: 52,
                drive_ms: 1290,
                dl: -12200,
                dr: 12500,
                drive_mm: 463.0,
                coast_mm: 57.0,
                total_mm: 520.0,
                v_steady: 362.0,
                latency_mm: 20.0,
                stop_total_mm: 77.0,
                brake_ms: 427,
                decel_mm_s2: 1157.0,
                yaw_drift_deg: 3.6,
                imbalance_pct: 2.5,
                ok: true,
            },
            CruiseRow {
                pwm: 68,
                drive_ms: 923,
                dl: -13700,
                dr: 14030,
                drive_mm: 462.0,
                coast_mm: 121.0,
                total_mm: 583.0,
                v_steady: 585.0,
                latency_mm: 32.0,
                stop_total_mm: 153.0,
                brake_ms: 615,
                decel_mm_s2: 1411.0,
                yaw_drift_deg: 3.9,
                imbalance_pct: 2.4,
                ok: true,
            },
            CruiseRow {
                pwm: 76,
                drive_ms: 949,
                dl: -14528,
                dr: 14963,
                drive_mm: 473.0,
                coast_mm: 147.0,
                total_mm: 620.0,
                v_steady: 592.0,
                latency_mm: 32.6,
                stop_total_mm: 180.0,
                brake_ms: 663,
                decel_mm_s2: 1190.0,
                yaw_drift_deg: 5.1,
                imbalance_pct: 3.0,
                ok: true,
            },
        ];
        let rec = compute_speed_recommendation(&[], &[], &cruises);
        assert_eq!(
            rec.pwm_chase_far, 68,
            "should pick saturation knee 68 (585mm/s) instead of plateau 76 (592mm/s)"
        );

        let frozen_arm = vec![ArmTimingRow {
            stage: "empty_close".into(),
            cmd_ms: 500,
            actual_ms: -1,
            s0_target: 1611,
            s0_final: -1,
            s1_target: 648,
            s1_final: -1,
            s2_target: 796,
            s2_final: 1496,
            s2_deg: 134.5,
            lift_clear_ms: -1,
            ball_held: false,
            reached: false,
        }];
        let arm_rec = compute_arm_recommendation(&frozen_arm);
        assert_eq!(arm_rec.arm_active_ok, 0);
        assert_eq!(arm_rec.empty_pulse, None);
    }
}
