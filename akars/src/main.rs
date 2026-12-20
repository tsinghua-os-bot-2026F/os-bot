use akars::arm::Arm;
use akars::camera::UsbCamera;
use akars::config::{self, DEFAULT_CONFIG_PATH};
use akars::motor::{Motor, MotorConfig};
use akars::robot::{install_signal_handlers, run_tennis_hunter, stop_requested, RobotConfig};
use akars::tpu::{open_model, InferenceConfig};
#[cfg(feature = "web")]
use akars::web::{serve, WebConfig};
use std::env;
#[cfg(feature = "web")]
use std::net::SocketAddr;
use std::path::PathBuf;
use std::time::Instant;

#[derive(Debug)]
struct Cli {
    model: PathBuf,
    camera: String,
    motor: String,
    arm: String,
    frames: Option<u64>,
    stop_after_deposits: Option<u8>,
    classes: i32,
    conf: f32,
    iou: f32,
    config: PathBuf,
}

/// Arguments for the standalone TPU inference test: run a model on a single
/// image file and write an annotated result image.
#[cfg(feature = "imaging")]
#[derive(Debug)]
struct DetectCli {
    model: PathBuf,
    input: PathBuf,
    output: PathBuf,
    classes: i32,
    conf: f32,
    iou: f32,
}

/// Arguments for the camera capture test: grab a single frame and save it,
/// discarding the first few frames so the sensor's exposure/white-balance can
/// settle (warm up).
#[cfg(feature = "imaging")]
#[derive(Debug)]
struct CaptureCli {
    burst: u32,
    interval_ms: u64,
    camera: String,
    output: PathBuf,
    warmup: u32,
    /// `--bucket`:额外跑一遍桶色检测,用来对着真桶标定颜色/距离,不用开整车。
    bucket: bool,
    config: PathBuf,
}

/// Lightweight camera pre-initialization command (`akars camera-warm`) that triggers
/// the kernel's one-time USB VBUS bring-up + UVC session cache before a match starts.
#[derive(Debug)]
struct CameraWarmCli {
    camera: String,
    config: PathBuf,
    prepare: bool,
}

/// Arguments for full pre-match hardware & model self-check (`akars selfcheck`).
#[derive(Debug)]
struct SelfcheckCli {
    model: PathBuf,
    camera: String,
    motor: String,
    arm: String,
    config: PathBuf,
    frames: u32,
    soak_secs: u32,
    classes: i32,
    conf: f32,
    iou: f32,
    /// `--move-cal`: run a brief 250ms forward pulse (wheels MUST be lifted!) to auto-detect encoder sign.
    move_cal: bool,
}

/// Arguments for manual arm debugging: set all three servo angles directly.
#[derive(Debug)]
struct ArmTestCli {
    arm: String,
    servo0: f32,
    servo1: f32,
    servo2: f32,
    time_ms: i32,
    config: PathBuf,
}

/// Arguments for the direct chassis test: drive/brake/reverse phases through
/// the same `Motor::open` handshake the hunter uses, so wheel direction can
/// be observed without the camera/TPU pipeline.
#[derive(Debug)]
struct MotorTestCli {
    motor: String,
    speed: i32,
    config: PathBuf,
    check_only: bool,
}

#[derive(Debug)]
struct EncoderProbeCli {
    device: String,
    send_init: bool,
    watch: bool,
    samples: u32,
    interval_ms: u64,
}

#[derive(Debug)]
enum Command {
    Hunt(Cli),
    MapObserve(Cli),
    #[cfg(feature = "imaging")]
    GripCal(PathBuf, PathBuf, PathBuf),
    LagLink,
    CameraDeadline { raised_drive: bool },
    LagTurn(PathBuf, PathBuf, akars::lag_cal::Sweep),
    MapCheck(PathBuf),
    CameraWarm(CameraWarmCli),
    #[cfg(feature = "web")]
    Serve(WebConfig),
    #[cfg(feature = "imaging")]
    Detect(DetectCli),
    #[cfg(feature = "imaging")]
    Capture(CaptureCli),
    ArmTest(ArmTestCli),
    EncoderProbe(EncoderProbeCli),
    MotorTest(MotorTestCli),
    Selfcheck(SelfcheckCli),
}

impl Default for Cli {
    fn default() -> Self {
        Self {
            model: PathBuf::new(),
            camera: "/dev/cvi-usb-camera0".to_string(),
            motor: "/dev/ttyS1".to_string(),
            arm: "/dev/ttyS2".to_string(),
            frames: None,
            stop_after_deposits: None,
            classes: 1,
            conf: 0.5,
            iou: 0.5,
            config: PathBuf::from(DEFAULT_CONFIG_PATH),
        }
    }
}

#[cfg(feature = "imaging")]
impl Default for DetectCli {
    fn default() -> Self {
        Self {
            model: PathBuf::new(),
            input: PathBuf::new(),
            output: PathBuf::from("detect_out.jpg"),
            classes: 1,
            conf: 0.5,
            iou: 0.5,
        }
    }
}

#[cfg(feature = "imaging")]
impl Default for CaptureCli {
    fn default() -> Self {
        Self {
            camera: "/dev/cvi-usb-camera0".to_string(),
            output: PathBuf::from("capture.jpg"),
            burst: 1,
            interval_ms: 250,
            warmup: 30,
            bucket: false,
            config: PathBuf::from(DEFAULT_CONFIG_PATH),
        }
    }
}

impl Default for CameraWarmCli {
    fn default() -> Self {
        Self {
            camera: "/dev/cvi-usb-camera0".to_string(),
            config: PathBuf::from(DEFAULT_CONFIG_PATH),
            prepare: false,
        }
    }
}

impl Default for SelfcheckCli {
    fn default() -> Self {
        Self {
            model: PathBuf::new(),
            camera: "/dev/cvi-usb-camera0".to_string(),
            motor: "/dev/ttyS1".to_string(),
            arm: "/dev/ttyS2".to_string(),
            config: PathBuf::from(DEFAULT_CONFIG_PATH),
            frames: 20,
            soak_secs: 0,
            classes: 1,
            conf: 0.5,
            iou: 0.5,
            move_cal: false,
        }
    }
}

impl Default for ArmTestCli {
    fn default() -> Self {
        Self {
            arm: "/dev/ttyS2".to_string(),
            servo0: 0.0,
            servo1: 0.0,
            servo2: 0.0,
            time_ms: 1000,
            config: PathBuf::from(DEFAULT_CONFIG_PATH),
        }
    }
}

fn main() {
    let proc_start = Instant::now();
    let command = match parse_cli(env::args().skip(1)) {
        Ok(command) => command,
        Err(message) => {
            eprintln!("{message}");
            print_usage();
            std::process::exit(2);
        }
    };

    match command {
        Command::MapCheck(path) => match config::checked(&path) {
            Ok(cfg) if cfg.mapping() => eprintln!(
                "[map] observe_only={} calibrated={} smart_ready={} assist_ready={}",
                cfg.world_map.observe_only,
                cfg.localization.calibrated && cfg.camera.calibrated,
                cfg.smart(),
                cfg.assist()
            ),
            other => {
                eprintln!(
                    "[map] invalid or disabled map configuration: {:?}",
                    other.err()
                );
                std::process::exit(2);
            }
        },
        #[cfg(feature = "imaging")]
        Command::GripCal(model, profile, folder) => {
            install_signal_handlers();
            akars::robot::watch_lag_disconnect();
            if let Err(error) = akars::robot::grip_cal::run(&model, &profile, &folder) {
                eprintln!("[grip] {error}");
                std::process::exit(1);
            }
        }
        Command::CameraDeadline { raised_drive } => {
            akars::robot::install_signal_handlers();
            if let Err(err) = akars::robot::camera_deadline_probe(raised_drive) {
                eprintln!("[camera-check] failed {err}");
                std::process::exit(1);
            }
        }
        Command::LagLink => {
            if let Err(error) = akars::lag_cal::probe_link() {
                eprintln!("[lag] {error}");
                std::process::exit(1);
            }
        }
        Command::LagTurn(model, profile, sweep) => {
            install_signal_handlers();
            akars::robot::watch_lag_disconnect();
            if let Err(error) = akars::lag_cal::run(&model, &profile, sweep) {
                eprintln!("[lag] aborted: {error}");
                std::process::exit(1);
            }
        }
        Command::MapObserve(cli) => {
            install_signal_handlers();
            if let Err(error) = run_map_observe(cli) {
                eprintln!("[observe] {error}");
                std::process::exit(1);
            }
        }
        Command::CameraWarm(cli) => run_camera_warm(cli, proc_start),
        Command::Hunt(cli) => {
            install_signal_handlers();
            run_hunt(cli, proc_start);
        }
        #[cfg(feature = "web")]
        Command::Serve(web) => {
            config::init(config::load(&web.config_path));
            let runtime = tokio::runtime::Builder::new_multi_thread()
                .enable_all()
                .build()
                .expect("failed to build tokio runtime");
            if let Err(err) = runtime.block_on(serve(web)) {
                eprintln!("[web] server failed: {err}");
                std::process::exit(1);
            }
        }
        #[cfg(feature = "imaging")]
        Command::Detect(cli) => run_detect(cli),
        #[cfg(feature = "imaging")]
        Command::Capture(cli) => run_capture(cli),
        Command::ArmTest(cli) => run_armtest(cli),
        Command::EncoderProbe(cli) => {
            if cli.watch {
                if let Err(err) =
                    Motor::watch_encoder(&cli.device, cli.send_init, cli.samples, cli.interval_ms)
                {
                    eprintln!("[encoder] {err}");
                    std::process::exit(1);
                }
            } else {
                match Motor::inspect_encoder_with_init(&cli.device, cli.send_init) {
                    Ok((reply, left, right)) => {
                        println!("reply={reply:#04x} left={left} right={right}")
                    }
                    Err(err) => {
                        eprintln!("[encoder] {err}");
                        std::process::exit(1);
                    }
                }
            }
        }
        Command::MotorTest(cli) => run_motortest(cli),
        Command::Selfcheck(cli) => run_selfcheck(cli),
    }
}

fn run_selfcheck(cli: SelfcheckCli) {
    use akars::tpu::InferTiming;
    use std::time::{Duration, Instant};

    config::init(config::load(&cli.config));
    let cfg = config::get();
    eprintln!(
        "[selfcheck] config={} model={}",
        cli.config.display(),
        cli.model.display()
    );
    let lut_t0 = Instant::now();
    akars::bucket::warmup_lut();
    eprintln!(
        "[selfcheck] bucket LUT ({}) warmed in {:.2}ms",
        akars::bucket::target_color().name,
        lut_t0.elapsed().as_secs_f32() * 1000.0
    );

    let mut failures = 0u32;
    let mut last_frame: akars::camera::CameraFrame = Default::default();
    let mut have_frame = false;

    // 1. Camera check
    match UsbCamera::open(&cli.camera) {
        Ok(mut camera) => {
            let info = camera.info();
            eprintln!(
                "[selfcheck] [OK] camera {}: {}x{} format={} connected={}",
                cli.camera, info.width, info.height, info.format, info.connected
            );
            if let Ok(Some(prior)) = camera.try_get_diag() {
                eprintln!(
                    "[selfcheck] camera before tuning: flags=0x{:x} exp={} recov={} jpu_reset={}",
                    prior.ctrl_flags,
                    prior.cur_exposure_100us,
                    prior.uvc_recoveries,
                    prior.jpu_resets
                );
            }
            if let Err(err) = camera.prepare(&cfg.chassis) {
                eprintln!("[selfcheck] [FAIL] camera warmup: {err}");
                failures += 1;
            }
            let before = camera.try_get_diag();
            let n = cli.frames.max(3);
            let capacity = n.max(cli.soak_secs * 32) as usize;
            let mut times_us = Vec::with_capacity(capacity);
            let mut scratch = akars::camera::CameraFrame::default();
            let mut gaps = 0usize;
            let mut waits = Vec::with_capacity(capacity);
            let mut segments = [(); 3].map(|_| Vec::with_capacity(capacity));
            let t_all = Instant::now();
            let mut delivered = t_all;
            loop {
                let t0 = Instant::now();
                match camera.frame_view(&mut scratch) {
                    Ok(view) => {
                        times_us.push(t0.elapsed().as_micros() as u64);
                        let now = Instant::now();
                        if have_frame && now.duration_since(delivered).as_micros() > 66_666 {
                            gaps += 1;
                        }
                        delivered = now;
                        have_frame = true;
                        if times_us.len() >= n as usize
                            && now.duration_since(t_all).as_secs() >= u64::from(cli.soak_secs)
                        {
                            last_frame.width = view.width;
                            last_frame.height = view.height;
                            last_frame.pixels.clear();
                            last_frame.pixels.extend_from_slice(view.pixels);
                            break;
                        }
                    }
                    Err(err) => {
                        eprintln!("[selfcheck] [FAIL] camera frame error: {err}");
                        have_frame = false;
                        failures += 1;
                        break;
                    }
                }
                if !matches!(before, Ok(Some(_))) {
                    continue;
                }
                if let Ok(Some(diag)) = camera.try_get_diag() {
                    waits.push(diag.last_wait_uframes);
                    segments[0].push(diag.last_uvc_us);
                    segments[1].push(diag.last_jpu_us);
                    segments[2].push(diag.last_copy_us);
                }
            }
            let seconds = delivered.duration_since(t_all).as_secs_f64();
            match (before, camera.try_get_diag()) {
                (Ok(Some(start)), Ok(Some(end))) => {
                    let diag = end.since(start);
                    let divisor = diag.frames_ok.max(1) as f64 * 1000.0;
                    if have_frame {
                        waits.push(end.last_wait_uframes);
                        segments[0].push(end.last_uvc_us);
                        segments[1].push(end.last_jpu_us);
                        segments[2].push(end.last_copy_us);
                    }
                    let stage_p95 = segments.map(|mut samples| percentile(&mut samples, 95));
                    eprintln!("[selfcheck] camera kernel diag: uvc_avg={:.3}ms jpu_avg={:.3}ms copy_avg={:.3}ms invalid={} recov={} jpu_reset={} flags=0x{:x} exp={} frames={} wait_uf_p95={} uvc_p95_us={} jpu_p95_us={} copy_p95_us={} mmap={}",
                        diag.sum_uvc_us as f64 / divisor, diag.sum_jpu_us as f64 / divisor, diag.sum_copy_us as f64 / divisor,
                        diag.invalid_frames, diag.uvc_recoveries, diag.jpu_resets, diag.ctrl_flags, diag.cur_exposure_100us,
                        diag.frames_ok, percentile(&mut waits, 95), stage_p95[0], stage_p95[1], stage_p95[2], camera.mapped());
                    if diag.frames_ok != times_us.len() as u64
                        || waits.len() != times_us.len()
                        || (cli.soak_secs > 0 && (diag.uvc_recoveries != 0 || diag.jpu_resets != 0))
                    {
                        eprintln!("[selfcheck] [FAIL] camera counters or recovery during soak");
                        failures += 1;
                    }
                    if cfg.chassis.lock_exposure && diag.ctrl_flags & 3 != 3 {
                        eprintln!("[selfcheck] [WARN] exposure/WB lock not confirmed");
                    }
                }
                (Ok(None), Ok(None)) => eprintln!("[selfcheck] camera kernel diag unavailable"),
                (first, last) => {
                    failures += 1;
                    eprintln!("[selfcheck] [FAIL] inconsistent diagnostics: {first:?} {last:?}");
                }
            }
            if have_frame {
                let sum: u64 = times_us.iter().sum();
                let avg_ms = sum as f64 / times_us.len() as f64 / 1000.0;
                let p95_ms = percentile(&mut times_us, 95) as f64 / 1000.0;
                let p50_ms = times_us[times_us.len().div_ceil(2) - 1] as f64 / 1000.0;
                let fps = times_us.len() as f64 / seconds.max(1e-6);
                eprintln!(
                    "[selfcheck] [OK] camera {} frames: avg={avg_ms:.3}ms p95={p95_ms:.3}ms ({fps:.2} fps) p50={p50_ms:.3}ms seconds={seconds:.3} gaps_over_2_periods={gaps}",
                    times_us.len()
                );
                let mut vision = akars::bucket::BucketVision::default();
                let b_t0 = Instant::now();
                let b_res = vision.detect(
                    &last_frame.pixels,
                    last_frame.width as i32,
                    last_frame.height as i32,
                    akars::camera::PlanarFormat::I422,
                    cfg.bucket.min_area_fullres,
                    None,
                );
                let b_ms = b_t0.elapsed().as_secs_f64() * 1000.0;
                eprintln!("[selfcheck] [OK] bucket detect ({b_ms:.2}ms): {b_res:?}");
            }
        }
        Err(err) => {
            eprintln!("[selfcheck] [FAIL] camera {}: {err}", cli.camera);
            failures += 1;
        }
    }

    // 2. TPU model check
    match open_model(&cli.model) {
        Ok(mut model) => {
            eprintln!("[selfcheck] [OK] model: {}", model.summary());
            eprintln!(
                "[selfcheck] classes={:?} vision={}",
                model.model_classes(),
                cfg.bucket.vision_mode.description(model.model_classes())
            );
            if have_frame {
                let hybrid_bucket = cfg.bucket.vision_mode.active(model.model_classes());
                let bucket_conf = if hybrid_bucket {
                    cfg.bucket.yolo_conf
                } else {
                    cli.conf
                };
                let inf_cfg = InferenceConfig {
                    classes_num: cli.classes,
                    confidence_threshold: if hybrid_bucket {
                        cli.conf.min(cfg.bucket.yolo_conf)
                    } else {
                        cli.conf
                    },
                    iou_threshold: cli.iou,
                };
                let mut dets = Vec::with_capacity(64);
                let mut pre_sum = 0i64;
                let mut fwd_sum = 0i64;
                let mut post_sum = 0i64;
                let runs = cli.frames.max(1) as usize;
                let mut forward_samples = Vec::with_capacity(runs);
                let mut ok_runs = 0usize;
                let use_async = cfg.chassis.async_tpu;
                eprintln!("[selfcheck] TPU async_tpu={use_async} warmup=2");
                for attempt in 0..runs + 2 {
                    let mut timing = InferTiming::default();
                    let result = if use_async {
                        model.start_forward_async(&last_frame).and_then(|job| {
                            model.wait_forward_async_into(
                                job,
                                inf_cfg,
                                Some(&mut timing),
                                &mut dets,
                            )
                        })
                    } else {
                        model.infer_timed_into(&last_frame, inf_cfg, Some(&mut timing), &mut dets)
                    };
                    match result {
                        Ok(()) if attempt < 2 => continue,
                        Ok(()) => {
                            pre_sum += timing.preprocess_us;
                            forward_samples.push(timing.forward_us);
                            fwd_sum += timing.forward_us;
                            post_sum += timing.postprocess_us;
                            ok_runs += 1;
                        }
                        Err(err) => {
                            eprintln!("[selfcheck] [FAIL] TPU infer failed: {err}");
                            failures += 1;
                            break;
                        }
                    }
                }
                if ok_runs == runs {
                    forward_samples.sort_unstable();
                    eprintln!(
                        "[selfcheck] TPU p95={:.3}ms ball={} bucket={}",
                        forward_samples[(ok_runs * 95).div_ceil(100) - 1] as f64 / 1000.,
                        dets.iter()
                            .filter(|item| item.cls == 0 && item.score >= cli.conf)
                            .count(),
                        dets.iter()
                            .filter(|item| item.cls == 1 && item.score >= bucket_conf)
                            .count()
                    );
                    let pre_ms = pre_sum as f64 / ok_runs as f64 / 1000.0;
                    let fwd_ms = fwd_sum as f64 / ok_runs as f64 / 1000.0;
                    let post_ms = post_sum as f64 / ok_runs as f64 / 1000.0;
                    let tot_ms = pre_ms + fwd_ms + post_ms;
                    eprintln!(
                        "[selfcheck] [OK] TPU ({ok_runs} runs): pre={pre_ms:.2}ms fwd={fwd_ms:.2}ms post={post_ms:.2}ms total={tot_ms:.2}ms ({:.1} fps), dets={}",
                        1000.0 / tot_ms.max(0.01),
                        dets.len()
                    );
                    for (i, d) in dets.iter().take(5).enumerate() {
                        eprintln!(
                            "  det#{i}: cls={} score={:.3} cx={:.1} cy={:.1} w={:.1} h={:.1}",
                            d.cls, d.score, d.bbox.x, d.bbox.y, d.bbox.w, d.bbox.h
                        );
                    }
                }
            }
        }
        Err(err) => {
            eprintln!("[selfcheck] [FAIL] model {}: {err}", cli.model.display());
            failures += 1;
        }
    }

    // 3. Motor & encoder check
    let motor_cfg = MotorConfig {
        device: cli.motor.clone(),
        speed_scale: cfg.motor.speed_scale,
        min_speed: cfg.motor.min_speed,
        ppr: cfg.motor.ppr,
        pwm_freq: cfg.motor.pwm_freq,
    };
    match Motor::open(&motor_cfg) {
        Ok(mut motor) => {
            eprintln!("[selfcheck] [OK] motor {} CMD_INIT acknowledged", cli.motor);
            match motor.read_encoder() {
                Ok((l0, r0)) => {
                    eprintln!("[selfcheck] [OK] encoder 0x22 readable: L={l0} R={r0}");
                    if cli.move_cal {
                        eprintln!("[selfcheck] --move-cal: pulsing FORWARD speed=22 for 250ms (ensure wheels lifted!)");
                        let until = Instant::now() + Duration::from_millis(250);
                        while Instant::now() < until {
                            motor.drive(22, 22);
                            std::thread::sleep(Duration::from_millis(50));
                        }
                        motor.brake();
                        std::thread::sleep(Duration::from_millis(80));
                        match motor.read_encoder() {
                            Ok((l1, r1)) => {
                                let dl = l1.wrapping_sub(l0);
                                let dr = r1.wrapping_sub(r0);
                                if dl.abs() < 20 || dr.abs() < 20 {
                                    eprintln!(
                                        "[selfcheck] [WARN] encoder barely moved (dL={dl} dR={dr}) — check motor power/wiring; keep use_encoder_odom = false"
                                    );
                                } else {
                                    let sl = if dl < 0 { -1 } else { 1 };
                                    let sr = if dr < 0 { -1 } else { 1 };
                                    eprintln!(
                                        "[selfcheck] [CAL] delta L={dl} R={dr} -> verified akars.toml settings:\n  use_encoder_odom = true\n  encoder_left_sign = {sl}\n  encoder_right_sign = {sr}"
                                    );
                                }
                            }
                            Err(err) => eprintln!(
                                "[selfcheck] [WARN] post-pulse encoder read failed: {err}"
                            ),
                        }
                    }
                }
                Err(err) => {
                    eprintln!("[selfcheck] [WARN] encoder 0x22 unavailable ({err}); keep use_encoder_odom = false");
                }
            }
        }
        Err(err) => {
            eprintln!("[selfcheck] [FAIL] motor {}: {err}", cli.motor);
            failures += 1;
        }
    }

    // 4. Arm & PRAD check
    match Arm::open(&cli.arm, 115200) {
        Ok(mut arm) => match arm.read_pulse(2) {
            Some(pulse) => eprintln!("[selfcheck] [OK] arm {} PRAD servo2 pulse={pulse}", cli.arm),
            None if cfg.arm.grab_verify => {
                failures += 1;
                eprintln!(
                    "[selfcheck] [FAIL] arm {} PRAD servo2 unavailable; cannot confirm a grab",
                    cli.arm
                );
            }
            None => eprintln!("[selfcheck] PRAD skipped: grab_verify=false"),
        },
        Err(err) => {
            eprintln!("[selfcheck] [FAIL] arm {}: {err}", cli.arm);
            failures += 1;
        }
    }

    if failures == 0 {
        eprintln!("[selfcheck] RESULT: ALL CORE CHECKS PASSED");
    } else {
        eprintln!("[selfcheck] RESULT: {failures} FAILURE(S)");
        std::process::exit(1);
    }
}

fn percentile<Value: Copy + Ord + Default>(samples: &mut [Value], percent: usize) -> Value {
    samples.sort_unstable();
    samples
        .get((samples.len() * percent).div_ceil(100).saturating_sub(1))
        .copied()
        .unwrap_or_default()
}

fn run_armtest(cli: ArmTestCli) {
    config::init(config::load(&cli.config));
    let mut arm = match Arm::open(&cli.arm, 115200) {
        Ok(arm) => arm,
        Err(err) => {
            eprintln!("[armtest] failed to open {}: {err}", cli.arm);
            std::process::exit(1);
        }
    };

    let time_ms = cli.time_ms.clamp(0, 10_000);
    arm.set_angle(0, cli.servo0, time_ms);
    arm.set_angle(1, cli.servo1, time_ms);
    arm.set_angle(2, cli.servo2, time_ms);

    eprintln!(
        "[armtest] sent: servo0={:.1} servo1={:.1} servo2={:.1} time_ms={}",
        cli.servo0, cli.servo1, cli.servo2, time_ms
    );
}

fn run_motortest(cli: MotorTestCli) {
    use std::time::{Duration, Instant};

    install_signal_handlers();
    config::init(config::load(&cli.config));
    let motor_file = config::get().motor;
    let motor_config = MotorConfig {
        device: cli.motor.clone(),
        speed_scale: motor_file.speed_scale,
        min_speed: motor_file.min_speed,
        ppr: motor_file.ppr,
        pwm_freq: motor_file.pwm_freq,
    };
    let mut motor = match Motor::open(&motor_config) {
        Ok(motor) => motor,
        Err(err) => {
            eprintln!("[motortest] failed to open {}: {err}", cli.motor);
            std::process::exit(1);
        }
    };

    if cli.check_only {
        eprintln!("[motortest] INIT and CONFIG acknowledged, check only, no drive commands");
        return;
    }
    let speed = cli.speed.clamp(1, 100);
    // 每 100ms 重发目标转速(与主循环同模式):ESP32 锁存目标值,重发只是保险,
    // 同时避开“发一次就被看门狗/自动复位吐掉”的歧义。相位名先打出来,方便
    // 盯轮子的人对齐时间轴报现象。
    let phases: [(&str, Duration); 4] = [
        ("FORWARD", Duration::from_secs(2)),
        ("BRAKE", Duration::from_secs(1)),
        ("BACKWARD", Duration::from_secs(2)),
        ("STOP", Duration::from_millis(300)),
    ];
    for (label, dur) in phases {
        eprintln!(
            "[motortest] PHASE_{label} speed={speed} for {}ms",
            dur.as_millis()
        );
        let until = Instant::now() + dur;
        while Instant::now() < until {
            if akars::robot::stop_requested() {
                motor.brake();
                motor.standby();
                eprintln!("[motortest] interrupted, BRAKE and STOP requested");
                return;
            }
            match label {
                "FORWARD" => motor.drive(speed, speed),
                "BRAKE" => motor.brake(),
                "BACKWARD" => motor.drive(-speed, -speed),
                _ => motor.standby(),
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    }
    eprintln!("[motortest] done; sending CMD_RESET via drop");
}

fn parse_motortest_cli(args: impl Iterator<Item = String>) -> Result<MotorTestCli, String> {
    let mut cli = MotorTestCli {
        motor: "/dev/ttyS1".to_string(),
        speed: 20,
        config: PathBuf::from(DEFAULT_CONFIG_PATH),
        check_only: false,
    };
    let mut args = args.peekable();

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_motortest_usage();
                std::process::exit(0);
            }
            "--check-only" => cli.check_only = true,
            "--motor" => cli.motor = take_value(&mut args, "--motor")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--speed" => {
                cli.speed = take_value(&mut args, "--speed")?
                    .parse()
                    .map_err(|_| "--speed expects an integer (1..100)".to_string())?;
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown motortest option: {value}"));
            }
            value => return Err(format!("unexpected motortest argument: {value}")),
        }
    }
    Ok(cli)
}

fn print_motortest_usage() {
    eprintln!(
        "Usage: akars motortest [--check-only] [--motor DEV] [--speed N] [--config PATH]\n\nLift the wheels first. --check-only sends INIT, CONFIG and RESET without driving.\nWithout --check-only this runs timed drive/brake/reverse phases.\n\nDefaults:\n  --motor /dev/ttyS1\n  --speed 20\n  --config /root/akars.toml"
    );
}

fn log_run_settings(mode: &str, cli: &Cli, cfg: &config::Config) {
    eprintln!(
        "[run] mode={mode} pid={} config={} model={} camera={} motor={} conf={:.3} iou={:.3} mapping={} assist={} smart={} frame_delay_ms={}",
        std::process::id(),
        cli.config.display(),
        cli.model.display(),
        cli.camera,
        cli.motor,
        cli.conf,
        cli.iou,
        cfg.mapping(),
        cfg.assist(),
        cfg.smart(),
        cfg.localization.frame_delay_ms
    );
}

fn run_map_observe(cli: Cli) -> Result<(), Box<dyn std::error::Error>> {
    let cfg = config::checked(&cli.config)?;
    if !cfg.mapping() {
        return Err("map-observe needs an enabled mapping profile".into());
    }
    log_run_settings("map-observe", &cli, &cfg);
    config::init(cfg);
    let frame_count = cli.frames.unwrap_or(200);
    if !(1..=100000).contains(&frame_count) {
        return Err("expected 1..100000 frames".into());
    }
    let camera = UsbCamera::open(&cli.camera)
        .map_err(|error| format!("open camera {}: {error}", cli.camera))?;
    let model = open_model(&cli.model)
        .map_err(|error| format!("open model {}: {error}", cli.model.display()))?;
    let encoders = akars::motor::EncoderReader::open(&cli.motor)
        .map_err(|error| format!("open encoder {}: {error}", cli.motor))?;
    let inference = InferenceConfig {
        classes_num: cli.classes,
        confidence_threshold: cli.conf,
        iou_threshold: cli.iou,
    };
    akars::robot::observe_map(camera, model, encoders, inference, frame_count)
}

fn run_camera_warm(cli: CameraWarmCli, proc_start: Instant) {
    let open_start = Instant::now();
    let mut camera = match UsbCamera::open(&cli.camera) {
        Ok(camera) => camera,
        Err(err) => {
            eprintln!("[camera-warm] failed to open {}: {err}", cli.camera);
            std::process::exit(1);
        }
    };
    let open_ms = open_start.elapsed().as_secs_f64() * 1000.0;
    let info = camera.info();
    let prepare_ms = if cli.prepare {
        let cfg = config::load(&cli.config);
        let mut chassis = cfg.chassis;
        // Do not hold an mmap lease during warmup; only warm exposure/WB in the kernel session.
        chassis.camera_mmap = false;
        let prep_start = Instant::now();
        if let Err(err) = camera.prepare(&chassis) {
            eprintln!("[camera-warm] prepare warning: {err}");
        }
        prep_start.elapsed().as_secs_f64() * 1000.0
    } else {
        0.0
    };
    eprintln!(
        "[boot-timing] stage=camera-warm total={:.1}ms open={:.1}ms prepare={:.1}ms {}x{} connected={}",
        proc_start.elapsed().as_secs_f64() * 1000.0,
        open_ms,
        prepare_ms,
        info.width,
        info.height,
        info.connected,
    );
}

fn open_for_hunt<T, E: std::fmt::Display>(
    race: bool, device: &str, mut open: impl FnMut() -> Result<T, E>,
) -> Result<T, E> {
    for attempt in 1..=3 {
        match open() {
            Err(err) if race && !stop_requested() && attempt < 3 => {
                eprintln!("[race] {device} startup failed: {err}, retrying");
                std::thread::sleep(std::time::Duration::from_millis(200 * attempt));
            }
            result => return result,
        }
    }
    unreachable!()
}

fn run_hunt(cli: Cli, boot_start: Instant) {
    let cfg_start = Instant::now();
    let cfg = match config::checked(&cli.config) {
        Ok(value) => value,
        Err(error) => {
            eprintln!(
                "[config] {}: {error}; refusing motion",
                cli.config.display()
            );
            std::process::exit(2);
        }
    };
    if cfg.world_map.enabled && !cfg.world_map.observe_only && !cfg.map_control() {
        eprintln!(
            "[map] control requires grab verification, full navigation also requires wheel and camera calibration"
        );
        std::process::exit(2);
    }
    let mut cli = cli;
    if cfg.race_recovery && cfg.planner.carry_guard {
        cli.stop_after_deposits.get_or_insert(10);
    }
    if cli.stop_after_deposits.is_some()
        && (!cfg.bucket.chase_bucket || std::env::var_os("AKARS_NO_BUCKET").is_some())
    {
        eprintln!("[hunt] --stop-after-deposits requires bucket tracking");
        std::process::exit(2);
    }
    eprintln!("[config] loaded {}", cli.config.display());
    log_run_settings("hunt", &cli, &cfg);
    config::init(cfg);
    let cfg_ms = cfg_start.elapsed().as_secs_f64() * 1000.0;

    // 1) Open motor UART early so its 100ms post-open settle runs concurrently with camera/TPU init.
    let motor_open_start = Instant::now();
    let motor_file = config::get().motor;
    let motor_config = MotorConfig {
        device: cli.motor.clone(),
        speed_scale: motor_file.speed_scale,
        min_speed: motor_file.min_speed,
        ppr: motor_file.ppr,
        pwm_freq: motor_file.pwm_freq,
    };
    let pending_motor = match open_for_hunt(cfg.race_recovery, "motor", || Motor::open_port(&motor_config)) {
        Ok(pending) => pending,
        Err(err) => {
            eprintln!("[motor] failed to open {}: {err}", cli.motor);
            std::process::exit(1);
        }
    };
    let motor_open_ms = motor_open_start.elapsed().as_secs_f64() * 1000.0;

    // 2) Open arm early and command ready posture so servo travel overlaps with camera/model load.
    let arm_start = Instant::now();
    let mut arm = match open_for_hunt(cfg.race_recovery, "arm", || Arm::open(&cli.arm, 115200)) {
        Ok(arm) => arm,
        Err(err) => {
            eprintln!("[arm] failed to open {}: {err}", cli.arm);
            std::process::exit(1);
        }
    };
    let arm_pre_homed = if stop_requested() {
        false
    } else {
        arm.grab_pos();
        true
    };
    let arm_ms = arm_start.elapsed().as_secs_f64() * 1000.0;

    // 3) Open USB camera and load TPU model concurrently (overlaps any cold 2s USB VBUS wait with model I/O).
    let io_start = Instant::now();
    let ((cam_result, cam_open_ms), (model_result, tpu_open_ms)) = std::thread::scope(|scope| {
        let cam_dev = cli.camera.as_str();
        let cam_handle = scope.spawn(move || {
            let t = Instant::now();
            let res = open_for_hunt(cfg.race_recovery, "camera", || UsbCamera::open(cam_dev));
            (res, t.elapsed().as_secs_f64() * 1000.0)
        });
        let tpu_start = Instant::now();
        let model_res = (
            open_for_hunt(cfg.race_recovery, "TPU", || open_model(&cli.model)),
            tpu_start.elapsed().as_secs_f64() * 1000.0,
        );
        let cam_res = cam_handle.join().unwrap_or_else(|_| {
            (
                Err(std::io::Error::other("camera init thread panicked")),
                0.0,
            )
        });
        (cam_res, model_res)
    });
    let io_wall_ms = io_start.elapsed().as_secs_f64() * 1000.0;

    let camera = match cam_result {
        Ok(camera) => {
            let info = camera.info();
            eprintln!(
                "[camera] opened {}: {}x{} format={} connected={}",
                cli.camera, info.width, info.height, info.format, info.connected
            );
            camera
        }
        Err(err) => {
            eprintln!("[camera] failed to open {}: {err}", cli.camera);
            std::process::exit(1);
        }
    };

    let model = match model_result {
        Ok(model) => model,
        Err(err) => {
            eprintln!("[tpu] failed to open model {}: {err}", cli.model.display());
            std::process::exit(1);
        }
    };

    // 4) Finish motor handshake (most/all of 100ms settle already elapsed during step 3).
    let motor_init_start = Instant::now();
    let mut pending_motor = Some(pending_motor);
    let motor = match open_for_hunt(cfg.race_recovery, "motor handshake", || {
        match pending_motor.take() {
            Some(pending) => pending.finish(),
            None => Motor::open(&motor_config),
        }
    }) {
        Ok(motor) => motor,
        Err(err) => {
            eprintln!("[motor] failed to open {}: {err}", cli.motor);
            std::process::exit(1);
        }
    };
    let motor_init_ms = motor_init_start.elapsed().as_secs_f64() * 1000.0;
    eprintln!(
        "[boot-timing] stage=init total={:.1}ms cfg={:.1}ms motor_open={:.1}ms arm={:.1}ms cam_open={:.1}ms tpu={:.1}ms io_wall={:.1}ms motor_init={:.1}ms",
        boot_start.elapsed().as_secs_f64() * 1000.0,
        cfg_ms,
        motor_open_ms,
        arm_ms,
        cam_open_ms,
        tpu_open_ms,
        io_wall_ms,
        motor_init_ms,
    );
    eprintln!("[dbg] hardware ready, entering tennis hunter ...");

    // 抓取/放桶序列跨好几秒,帧数上限会在流程中途把它截断,所以这里不再生效。
    // --frames 仍然接受,让已有的调用方(rootfs test_runner.sh、benchmark)不改也能跑。
    if cli.frames.is_some() {
        eprintln!("[dbg] --frames is ignored; the hunter runs until stopped");
    }

    let robot_config = RobotConfig {
        camera_device: cli.camera,
        stop_after_deposits: cli.stop_after_deposits,
        inference: InferenceConfig {
            classes_num: cli.classes,
            confidence_threshold: cli.conf,
            iou_threshold: cli.iou,
        },
        boot_start: Some(boot_start),
        arm_pre_homed,
    };

    run_tennis_hunter(camera, model, motor, arm, robot_config);
    eprintln!("[hunt] controller cleanup complete");
}

#[cfg(feature = "imaging")]
fn run_detect(cli: DetectCli) {
    let image = match std::fs::read(&cli.input) {
        Ok(bytes) => bytes,
        Err(err) => {
            eprintln!("[detect] failed to read {}: {err}", cli.input.display());
            std::process::exit(1);
        }
    };

    let mut model = match open_model(&cli.model) {
        Ok(model) => model,
        Err(err) => {
            eprintln!("[tpu] failed to open model {}: {err}", cli.model.display());
            std::process::exit(1);
        }
    };
    eprintln!("[tpu] {}", model.summary());

    let config = InferenceConfig {
        classes_num: cli.classes,
        confidence_threshold: cli.conf,
        iou_threshold: cli.iou,
    };

    match model.detect_image_timed(&image, &cli.output, config) {
        Ok((detections, timing)) => {
            eprintln!(
                "[detect] {} detection(s) on {} (pre={:.2}ms fwd={:.2}ms post={:.2}ms)",
                detections.len(),
                cli.input.display(),
                timing.preprocess_us as f64 / 1000.0,
                timing.forward_us as f64 / 1000.0,
                timing.postprocess_us as f64 / 1000.0,
            );
            for (i, d) in detections.iter().enumerate() {
                eprintln!(
                    "  #{i} class={} score={:.3} box=(cx={:.1}, cy={:.1}, w={:.1}, h={:.1})",
                    d.cls, d.score, d.bbox.x, d.bbox.y, d.bbox.w, d.bbox.h
                );
            }
            eprintln!(
                "[detect] annotated image written to {}",
                cli.output.display()
            );
        }
        Err(err) => {
            eprintln!("[detect] inference failed: {err}");
            std::process::exit(1);
        }
    }
}

#[cfg(feature = "imaging")]
fn run_capture(cli: CaptureCli) {
    // 桶色/最小面积的标定同样要看到调好的配置:否则 `capture --bucket` 打出来的
    // 判据和整车实际用的对不上。板端默认路径与其它子命令一致。
    config::init(config::load(&cli.config));
    akars::robot::install_signal_handlers();
    let mut camera = match UsbCamera::open(&cli.camera) {
        Ok(camera) => {
            let info = camera.info();
            eprintln!(
                "[capture] opened {}: {}x{} format={} connected={}",
                cli.camera, info.width, info.height, info.format, info.connected
            );
            camera
        }
        Err(err) => {
            eprintln!("[capture] failed to open {}: {err}", cli.camera);
            std::process::exit(1);
        }
    };

    if let Err(err) = camera.prepare(&config::get().chassis) {
        eprintln!("[capture] camera warmup failed: {err}");
        std::process::exit(1);
    }
    let mut frame = akars::camera::CameraFrame::default();
    // Discard the first few frames so the sensor's auto exposure / white
    // balance can settle before we keep one.
    for i in 0..cli.warmup {
        if akars::robot::stop_requested() {
            return;
        }
        if let Err(err) = camera.frame_view(&mut frame) {
            eprintln!("[capture] warm-up frame {i} failed: {err}");
            std::process::exit(1);
        }
    }
    if cli.warmup > 0 {
        eprintln!("[capture] discarded {} warm-up frame(s)", cli.warmup);
    }

    let mut saved = 0u32;
    for index in 0..cli.burst {
        if akars::robot::stop_requested() {
            break;
        }
        let started = std::time::Instant::now();
        let output = burst_output_path(&cli.output, cli.burst, index);
        let frame = camera.frame_view(&mut frame).unwrap_or_else(|err| {
            eprintln!("[capture] failed to capture frame: {err}");
            std::process::exit(1);
        });

        // ── 桶色检测(--bucket):对着真桶标定颜色/距离,不用开整车 ──
        if cli.bucket {
            let (w, h) = (frame.width as i32, frame.height as i32);
            // 本分支取帧路径固定返回 YUV422 planar。
            let planar = akars::camera::PlanarFormat::I422;
            let bcfg = config::get().bucket;
            match akars::bucket::detect_bucket(frame.pixels, w, h, planar, bcfg.min_area_fullres) {
                Some(r) => eprintln!(
                    "[bucket] found area={:.3} ({:.0}% of frame) box=({},{},{},{}) center=({},{})",
                    r.area_ratio,
                    r.area_ratio * 100.0,
                    r.x,
                    r.y,
                    r.w,
                    r.h,
                    r.cx,
                    r.cy
                ),
                None => eprintln!(
                    "[bucket] not found (min_area={} full-res px)",
                    bcfg.min_area_fullres
                ),
            }
            // 判不出来时最有用的一条:桶的实际色相落在哪。
            let color = akars::bucket::target_color();
            match akars::bucket::bucket_color_stats(frame.pixels, w, h, planar) {
            Some((hue, sat, val, n)) => eprintln!(
                "[bucket] coloured pixels: mean H={hue} S={sat} V={val} (n={n}, 目标色 {} 判据 {} 且 S≥{} V≥{})",
                color.name,
                color.hue_window_label(),
                color.min_sat,
                color.min_val
            ),
            None => eprintln!("[bucket] no coloured pixels in view (S/V 下限全灭)"),
        }
        }

        if let Err(err) = akars::image_bridge::save_yuv422p(
            frame.pixels,
            frame.width as i32,
            frame.height as i32,
            &output,
        ) {
            eprintln!("[capture] failed to write {}: {err}", output.display());
            std::process::exit(1);
        }

        saved += 1;
        eprintln!(
            "[capture] wrote {}x{} frame to {}",
            frame.width,
            frame.height,
            output.display()
        );
        if index + 1 < cli.burst {
            let interval = std::time::Duration::from_millis(cli.interval_ms);
            while !akars::robot::stop_requested() {
                let remaining = interval.saturating_sub(started.elapsed());
                if remaining.is_zero() {
                    break;
                }
                std::thread::sleep(remaining.min(std::time::Duration::from_millis(20)));
            }
        }
    }
    if cli.burst > 1 {
        eprintln!(
            "[capture] burst complete: saved {saved}/{} frame(s)",
            cli.burst
        );
    }
}

#[cfg(feature = "imaging")]
fn burst_output_path(base: &std::path::Path, burst: u32, index: u32) -> PathBuf {
    if burst <= 1 {
        return base.to_path_buf();
    }
    let stripped = match base.extension().and_then(|ext| ext.to_str()) {
        Some(ext) if matches!(ext.to_ascii_lowercase().as_str(), "jpg" | "jpeg" | "png") => {
            base.with_extension("")
        }
        _ => base.to_path_buf(),
    };
    let mut name = stripped.into_os_string();
    name.push(format!("_{index:04}.jpg"));
    PathBuf::from(name)
}

fn parse_cli(args: impl Iterator<Item = String>) -> Result<Command, String> {
    let mut args = args.peekable();
    match args.peek().map(String::as_str) {
        Some("map-check") => {
            args.next();
            let path = args.next().ok_or("map-check needs a TOML path")?;
            if args.next().is_some() {
                return Err("map-check takes only a TOML path".into());
            }
            Ok(Command::MapCheck(path.into()))
        }
        #[cfg(feature = "imaging")]
        Some("grip-cal") => {
            args.next();
            let usage = "grip-cal needs model, profile, and output directory (use launcher 16)";
            let model = args.next().ok_or(usage)?;
            let profile = args.next().ok_or(usage)?;
            let folder = args.next().ok_or(usage)?;
            if args.next().is_some() {
                return Err(usage.into());
            }
            Ok(Command::GripCal(model.into(), profile.into(), folder.into()))
        }
        Some("camera-deadline") => {
            args.next();
            let raised_drive = match args.next().as_deref() {
                None => false,
                Some("--wheels-raised") if args.next().as_deref() == Some("--drive") => true,
                _ => return Err("use camera-deadline [--wheels-raised --drive]".into()),
            };
            if args.next().is_some() {
                return Err("extra camera-deadline argument".into());
            }
            Ok(Command::CameraDeadline { raised_drive })
        }
        Some("lag-link") => {
            args.next();
            if args.next().is_some() {
                return Err("lag-link takes no arguments".into());
            }
            Ok(Command::LagLink)
        }
        Some("lag-turn") => {
            args.next();
            let model = args.next().ok_or("lag-turn requires a model")?;
            let profile = args.next().ok_or("lag-turn requires a profile")?;
            let sweep = match args.next().as_deref() {
                Some("left") => akars::lag_cal::Sweep::Left,
                Some("right") => akars::lag_cal::Sweep::Right,
                Some("verify") => akars::lag_cal::Sweep::Verify,
                _ => return Err("lag-turn requires left, right or verify".into()),
            };
            if args.next().as_deref() != Some("--drive") || args.next().is_some() {
                return Err("lag-turn requires explicit --drive".into());
            }
            Ok(Command::LagTurn(model.into(), profile.into(), sweep))
        }
        Some("map-observe") => {
            args.next();
            let cli = parse_hunt_cli(args)?;
            if cli.stop_after_deposits.is_some() {
                return Err("--stop-after-deposits applies only to hunt".into());
            }
            Ok(Command::MapObserve(cli))
        }
        Some("camera-warm") => {
            args.next();
            parse_camera_warm_cli(args).map(Command::CameraWarm)
        }
        Some("serve") => {
            args.next();
            #[cfg(feature = "web")]
            {
                parse_serve_cli(args).map(Command::Serve)
            }
            #[cfg(not(feature = "web"))]
            {
                Err("serve subcommand is disabled in this lean race build (rebuild with --features web)".into())
            }
        }
        Some("detect") => {
            args.next();
            #[cfg(feature = "imaging")]
            {
                parse_detect_cli(args).map(Command::Detect)
            }
            #[cfg(not(feature = "imaging"))]
            {
                Err("detect subcommand is disabled in this lean race build (rebuild with --features imaging)".into())
            }
        }
        Some("capture") => {
            args.next();
            #[cfg(feature = "imaging")]
            {
                parse_capture_cli(args).map(Command::Capture)
            }
            #[cfg(not(feature = "imaging"))]
            {
                Err("capture subcommand is disabled in this lean race build (rebuild with --features imaging)".into())
            }
        }
        Some("armtest") => {
            args.next();
            parse_armtest_cli(args).map(Command::ArmTest)
        }
        Some("encoder-probe") => {
            args.next();
            let mut cli = EncoderProbeCli {
                device: "/dev/ttyS1".to_string(),
                send_init: true,
                watch: false,
                samples: 30,
                interval_ms: 200,
            };
            let mut positional = false;
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--no-init" => cli.send_init = false,
                    "--watch" => cli.watch = true,
                    "--samples" => {
                        cli.samples = take_value(&mut args, "--samples")?
                            .parse()
                            .map_err(|_| "--samples expects a positive integer".to_string())?;
                    }
                    "--interval" => {
                        cli.interval_ms = take_value(&mut args, "--interval")?
                            .parse()
                            .map_err(|_| "--interval expects milliseconds".to_string())?;
                    }
                    value if value.starts_with('-') => {
                        return Err(format!("unknown encoder-probe option: {value}"));
                    }
                    value => {
                        if positional {
                            return Err("usage: akars encoder-probe [/dev/ttyS1] [--no-init] [--watch] [--samples N] [--interval MS]".into());
                        }
                        cli.device = value.to_string();
                        positional = true;
                    }
                }
            }
            Ok(Command::EncoderProbe(cli))
        }
        Some("motortest") => {
            args.next();
            parse_motortest_cli(args).map(Command::MotorTest)
        }
        Some("selfcheck") => {
            args.next();
            parse_selfcheck_cli(args).map(Command::Selfcheck)
        }
        Some("hunt") => {
            args.next();
            parse_hunt_cli(args).map(Command::Hunt)
        }
        _ => parse_hunt_cli(args).map(Command::Hunt),
    }
}

fn parse_selfcheck_cli(args: impl Iterator<Item = String>) -> Result<SelfcheckCli, String> {
    let mut cli = SelfcheckCli::default();
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_selfcheck_usage();
                std::process::exit(0);
            }
            "--camera" => cli.camera = take_value(&mut args, "--camera")?,
            "--motor" => cli.motor = take_value(&mut args, "--motor")?,
            "--arm" => cli.arm = take_value(&mut args, "--arm")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--frames" => {
                cli.frames = take_value(&mut args, "--frames")?
                    .parse::<u32>()
                    .ok()
                    .filter(|value| (1..=200_000).contains(value))
                    .ok_or("--frames expects 1..200000")?;
            }
            "--classes" => {
                cli.classes = take_value(&mut args, "--classes")?
                    .parse()
                    .map_err(|_| "--classes expects an integer".to_string())?;
            }
            "--conf" => {
                cli.conf = take_value(&mut args, "--conf")?
                    .parse()
                    .map_err(|_| "--conf expects a float".to_string())?;
            }
            "--iou" => {
                cli.iou = take_value(&mut args, "--iou")?
                    .parse()
                    .map_err(|_| "--iou expects a float".to_string())?;
            }
            "--soak-secs" => {
                cli.soak_secs = take_value(&mut args, "--soak-secs")?
                    .parse::<u32>()
                    .ok()
                    .filter(|value| (1..=3600).contains(value))
                    .ok_or("--soak-secs expects 1..3600")?;
            }
            "--move-cal" => cli.move_cal = true,
            value if value.starts_with('-') => {
                return Err(format!("unknown selfcheck option: {value}"));
            }
            value => {
                if cli.model.as_os_str().is_empty() {
                    cli.model = PathBuf::from(value);
                } else {
                    return Err(format!("unexpected selfcheck argument: {value}"));
                }
            }
        }
    }
    if cli.model.as_os_str().is_empty() {
        return Err("missing cvimodel path for selfcheck".to_string());
    }
    Ok(cli)
}

fn parse_armtest_cli(args: impl Iterator<Item = String>) -> Result<ArmTestCli, String> {
    let mut cli = ArmTestCli::default();
    let mut args = args.peekable();
    let mut positional: Vec<f32> = Vec::with_capacity(3);

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_armtest_usage();
                std::process::exit(0);
            }
            "--arm" => cli.arm = take_value(&mut args, "--arm")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--time" => {
                cli.time_ms = take_value(&mut args, "--time")?
                    .parse()
                    .map_err(|_| "--time expects an integer (ms)".to_string())?;
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown armtest option: {value}"));
            }
            value => {
                if positional.len() >= 3 {
                    return Err(format!("unexpected armtest argument: {value}"));
                }
                let angle = value
                    .parse::<f32>()
                    .map_err(|_| format!("invalid angle value: {value}"))?;
                positional.push(angle);
            }
        }
    }

    if positional.len() != 3 {
        return Err(
            "armtest expects exactly 3 angle arguments: <servo0> <servo1> <servo2>".to_string(),
        );
    }

    cli.servo0 = positional[0];
    cli.servo1 = positional[1];
    cli.servo2 = positional[2];
    Ok(cli)
}

fn parse_hunt_cli(args: impl Iterator<Item = String>) -> Result<Cli, String> {
    let mut cli = Cli::default();
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            "--camera" => cli.camera = take_value(&mut args, "--camera")?,
            "--motor" => cli.motor = take_value(&mut args, "--motor")?,
            "--arm" => cli.arm = take_value(&mut args, "--arm")?,
            "--stop-after-deposits" => {
                if cli.stop_after_deposits.is_some() {
                    return Err("duplicate --stop-after-deposits".into());
                }
                let limit = take_value(&mut args, "--stop-after-deposits")?;
                cli.stop_after_deposits = Some(
                    limit
                        .parse::<u8>()
                        .ok()
                        .filter(|number| (1..=10).contains(number))
                        .ok_or("--stop-after-deposits expects 1..10")?,
                );
            }
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--frames" => {
                cli.frames = Some(
                    take_value(&mut args, "--frames")?
                        .parse()
                        .map_err(|_| "--frames expects an integer".to_string())?,
                );
            }
            "--classes" => {
                cli.classes = take_value(&mut args, "--classes")?
                    .parse()
                    .map_err(|_| "--classes expects an integer".to_string())?;
            }
            "--conf" => {
                cli.conf = take_value(&mut args, "--conf")?
                    .parse()
                    .map_err(|_| "--conf expects a float".to_string())?;
            }
            "--iou" => {
                cli.iou = take_value(&mut args, "--iou")?
                    .parse()
                    .map_err(|_| "--iou expects a float".to_string())?;
            }
            value if value.starts_with('-') => return Err(format!("unknown option: {value}")),
            value => {
                if cli.model.as_os_str().is_empty() {
                    cli.model = PathBuf::from(value);
                } else {
                    return Err(format!("unexpected positional argument: {value}"));
                }
            }
        }
    }

    if cli.model.as_os_str().is_empty() {
        return Err("missing cvimodel path".to_string());
    }
    Ok(cli)
}

fn parse_camera_warm_cli(args: impl Iterator<Item = String>) -> Result<CameraWarmCli, String> {
    let mut cli = CameraWarmCli::default();
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_camera_warm_usage();
                std::process::exit(0);
            }
            "--camera" => cli.camera = take_value(&mut args, "--camera")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--prepare" => cli.prepare = true,
            value => return Err(format!("unknown camera-warm argument: {value}")),
        }
    }
    Ok(cli)
}

#[cfg(feature = "web")]
fn parse_serve_cli(args: impl Iterator<Item = String>) -> Result<WebConfig, String> {
    let mut config = WebConfig::default();
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_web_usage();
                std::process::exit(0);
            }
            "--listen" => {
                config.listen = take_value(&mut args, "--listen")?
                    .parse::<SocketAddr>()
                    .map_err(|_| {
                        "--listen expects HOST:PORT, for example 0.0.0.0:8080".to_string()
                    })?;
            }
            "--motor" => config.motor_device = take_value(&mut args, "--motor")?,
            "--arm" => config.arm_device = take_value(&mut args, "--arm")?,
            "--config" => config.config_path = PathBuf::from(take_value(&mut args, "--config")?),
            "--mock" => config.mock = true,
            value if value.starts_with('-') => {
                return Err(format!("unknown serve option: {value}"));
            }
            value => return Err(format!("unexpected serve argument: {value}")),
        }
    }
    Ok(config)
}

#[cfg(feature = "imaging")]
fn parse_detect_cli(args: impl Iterator<Item = String>) -> Result<DetectCli, String> {
    let mut cli = DetectCli::default();
    let mut positional = 0;
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_detect_usage();
                std::process::exit(0);
            }
            "-o" | "--out" => cli.output = PathBuf::from(take_value(&mut args, "--out")?),
            "--classes" => {
                cli.classes = take_value(&mut args, "--classes")?
                    .parse()
                    .map_err(|_| "--classes expects an integer".to_string())?;
            }
            "--conf" => {
                cli.conf = take_value(&mut args, "--conf")?
                    .parse()
                    .map_err(|_| "--conf expects a float".to_string())?;
            }
            "--iou" => {
                cli.iou = take_value(&mut args, "--iou")?
                    .parse()
                    .map_err(|_| "--iou expects a float".to_string())?;
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown detect option: {value}"));
            }
            value => {
                match positional {
                    0 => cli.model = PathBuf::from(value),
                    1 => cli.input = PathBuf::from(value),
                    _ => return Err(format!("unexpected detect argument: {value}")),
                }
                positional += 1;
            }
        }
    }

    if cli.model.as_os_str().is_empty() {
        return Err("missing cvimodel path".to_string());
    }
    if cli.input.as_os_str().is_empty() {
        return Err("missing input image path".to_string());
    }
    Ok(cli)
}

#[cfg(feature = "imaging")]
fn parse_capture_cli(args: impl Iterator<Item = String>) -> Result<CaptureCli, String> {
    let mut cli = CaptureCli::default();
    let mut positional = 0;
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_capture_usage();
                std::process::exit(0);
            }
            "--camera" => cli.camera = take_value(&mut args, "--camera")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "-o" | "--out" => cli.output = PathBuf::from(take_value(&mut args, "--out")?),
            "--warmup" => {
                cli.warmup = take_value(&mut args, "--warmup")?
                    .parse()
                    .map_err(|_| "--warmup expects a non-negative integer".to_string())?;
            }
            "--burst" => {
                cli.burst = take_value(&mut args, "--burst")?
                    .parse()
                    .map_err(|_| "invalid --burst")?;
                if cli.burst == 0 {
                    return Err("--burst must be positive".into());
                }
            }
            "--interval-ms" => {
                cli.interval_ms = take_value(&mut args, "--interval-ms")?
                    .parse()
                    .map_err(|_| "invalid --interval-ms")?
            }
            "--bucket" => cli.bucket = true,
            value if value.starts_with('-') => {
                return Err(format!("unknown capture option: {value}"));
            }
            value => {
                match positional {
                    0 => cli.output = PathBuf::from(value),
                    _ => return Err(format!("unexpected capture argument: {value}")),
                }
                positional += 1;
            }
        }
    }
    Ok(cli)
}

fn take_value(
    args: &mut std::iter::Peekable<impl Iterator<Item = String>>,
    option: &str,
) -> Result<String, String> {
    args.next()
        .ok_or_else(|| format!("{option} expects a value"))
}

fn print_usage() {
    eprintln!("  akars hunt <model.cvimodel> [--stop-after-deposits 1..10]");
    eprintln!("  akars map-check <profile.toml>\n  AKARS_MAP_TRACE=output.csv akars map-observe <model.cvimodel> --config <profile.toml> [--frames N]");
    #[cfg(feature = "imaging")]
    eprintln!("  akars grip-cal <model> <profile> <folder>  (use PC launcher 16)");
    eprintln!(
        "  lag-turn drives the wheels. Use scripts/p01-auto-lag.ps1 with a supervised wired link."
    );
    eprintln!(
        "Usage:\n  akars [hunt] <model.cvimodel> [--camera DEV] [--motor DEV] [--arm DEV] [--config PATH] [--frames N] [--classes N] [--conf X] [--iou X]\n  akars camera-warm [--camera DEV] [--config PATH] [--prepare]\n  akars selfcheck <model.cvimodel> [--camera DEV] [--motor DEV] [--arm DEV] [--config PATH] [--frames N] [--soak-secs N] [--move-cal]\n  akars serve [--listen HOST:PORT] [--motor DEV] [--arm DEV] [--config PATH] [--mock]\n  akars detect <model.cvimodel> <image> [--out PATH] [--classes N] [--conf X] [--iou X]\n  akars capture [output.jpg] [--camera DEV] [--out PATH] [--warmup N] [--burst N] [--interval-ms MS] [--bucket] [--config PATH]\n  akars armtest <servo0> <servo1> <servo2> [--arm DEV] [--time MS] [--config PATH]\n  akars motortest [--motor DEV] [--speed N] [--config PATH]\n  akars encoder-probe [DEV] [--no-init] [--watch] [--samples N] [--interval MS]"
    );
}

fn print_camera_warm_usage() {
    eprintln!(
        "Usage: akars camera-warm [--camera DEV] [--config PATH] [--prepare]\n\nPre-initializes /dev/cvi-usb-camera0 so the kernel caches the USB UVC session before a match."
    );
}

fn print_selfcheck_usage() {
    eprintln!(
        "Usage: akars selfcheck <model.cvimodel> [--camera DEV] [--motor DEV] [--arm DEV] [--config PATH] [--frames N] [--soak-secs 1..3600] [--move-cal]\n\nVerifies camera FPS, bucket color LUT, TPU model summary/latency, motor/encoder link,\nand arm PRAD feedback before a match. --soak-secs extends camera sampling only.\nPass --move-cal ONLY with wheels lifted to auto-detect encoder_left_sign / encoder_right_sign.\n\nDefaults:\n  --camera /dev/cvi-usb-camera0\n  --motor /dev/ttyS1\n  --arm /dev/ttyS2\n  --config /root/akars.toml\n  --frames 20"
    );
}

#[cfg(feature = "imaging")]
fn print_capture_usage() {
    eprintln!(
        "Usage: akars capture [output.jpg] [--camera DEV] [--out PATH] [--warmup N] [--burst N] [--interval-ms MS] [--bucket] [--config PATH]\n\nOpens and warms up the camera once. With --burst N, writes prefix_0000.jpg etc.\nUse Ctrl-C to end a burst early.\n\nWith --bucket it also runs the bucket-colour detector on that frame and reports the\nblob it would chase, the area ratio (放球阈值 0.90 / 制动阈值 0.70), and the mean\nH/S/V of the coloured pixels — so the colour thresholds can be calibrated against\nthe real bucket without driving the car.\n\nDefaults:\n  --camera /dev/cvi-usb-camera0\n  --out capture.jpg\n  --warmup 30\n  --config /root/akars.toml"
    );
}

#[cfg(feature = "imaging")]
fn print_detect_usage() {
    eprintln!(
        "Usage: akars detect <model.cvimodel> <image> [--out PATH] [--classes N] [--conf X] [--iou X]\n\nRuns the TPU model on a single image and writes a copy with detection boxes drawn.\n\nDefaults:\n  --out detect_out.jpg\n  --classes 1\n  --conf 0.5\n  --iou 0.5"
    );
}

#[cfg(feature = "web")]
fn print_web_usage() {
    eprintln!(
        "Usage: akars serve [--listen HOST:PORT] [--motor DEV] [--arm DEV] [--config PATH] [--mock]\n\nDefaults:\n  --listen 0.0.0.0:8080\n  --motor /dev/ttyS1\n  --arm /dev/ttyS2\n  --config /root/akars.toml"
    );
}

fn print_armtest_usage() {
    eprintln!(
        "Usage: akars armtest <servo0> <servo1> <servo2> [--arm DEV] [--time MS] [--config PATH]\n\nSets three arm servo angles directly for debugging.\n\nDefaults:\n  --arm /dev/ttyS2\n  --time 1000"
    );
}

#[cfg(test)]
mod tests {
    #[test]
    fn camera_soak_and_nearest_rank_percentile() {
        let parse = |seconds: &str| {
            super::parse_selfcheck_cli(
                ["model", "--soak-secs", seconds]
                    .map(str::to_owned)
                    .into_iter(),
            )
        };
        assert_eq!(parse("600").unwrap().soak_secs, 600);
        assert!(parse("0").is_err());
        assert!(parse("3601").is_err());
        assert_eq!(
            super::percentile(&mut (1..=200).rev().collect::<Vec<_>>(), 95),
            190
        );
    }

    #[cfg(feature = "imaging")]
    #[test]
    fn capture_burst_validates_count_and_interval() {
        let parsed = super::parse_capture_cli(
            ["--burst", "80", "--interval-ms", "250", "/tmp/ds/run"]
                .map(str::to_owned)
                .into_iter(),
        )
        .unwrap();
        assert_eq!((parsed.burst, parsed.interval_ms), (80, 250));
        assert!(super::parse_capture_cli(["--burst", "0"].map(str::to_owned).into_iter()).is_err());
        assert_eq!(
            super::burst_output_path(std::path::Path::new("/tmp/ds/arena_run1"), 80, 7),
            PathBuf::from("/tmp/ds/arena_run1_0007.jpg")
        );
        assert_eq!(
            super::burst_output_path(std::path::Path::new("capture.jpg"), 80, 0),
            PathBuf::from("capture_0000.jpg")
        );
        assert_eq!(
            super::burst_output_path(std::path::Path::new("/tmp/ds/run.v2"), 80, 12),
            PathBuf::from("/tmp/ds/run.v2_0012.jpg")
        );
        assert_eq!(
            super::burst_output_path(std::path::Path::new("capture.jpg"), 1, 0),
            PathBuf::from("capture.jpg")
        );
    }

    use super::*;

    #[test]
    fn lag_turn_needs_fixed_mode_and_drive_flag() {
        let parse = |args: &[&str]| parse_cli(args.iter().map(|arg| arg.to_string()));
        assert!(matches!(parse(&["lag-link"]), Ok(Command::LagLink)));
        assert!(parse(&["lag-link", "--drive"]).is_err());
        assert!(matches!(parse(&["camera-deadline"]), Ok(Command::CameraDeadline { raised_drive: false })));
        assert!(parse(&["camera-deadline", "--drive"]).is_err());
        assert!(parse(&["camera-deadline", "--wheels-raised"]).is_err());
        assert!(matches!(parse(&["camera-deadline", "--wheels-raised", "--drive"]),
            Ok(Command::CameraDeadline { raised_drive: true })));
        for mode in ["left", "right", "verify"] {
            assert!(parse(&["lag-turn", "model", "cfg", mode]).is_err());
            assert!(matches!(
                parse(&["lag-turn", "model", "cfg", mode, "--drive"]),
                Ok(Command::LagTurn(..))
            ));
            assert!(
                parse(&["lag-turn", "model", "cfg", mode, "--drive", "--speed", "50"]).is_err()
            );
        }
        assert!(parse(&["lag-turn", "model", "cfg", "unknown", "--drive"]).is_err());
    }

    #[test]
    fn field_deposit_limit_is_optional_bounded_and_hunt_only() {
        let parse = |args: &[&str]| parse_cli(args.iter().map(|arg| arg.to_string()));
        let option = "--stop-after-deposits";
        let Command::Hunt(continuous) = parse(&["hunt", "model"]).unwrap() else {
            panic!()
        };
        assert_eq!(continuous.stop_after_deposits, None);
        for count in [1, 2, 3, 10] {
            let Command::Hunt(limited) =
                parse(&["hunt", "model", option, &count.to_string()]).unwrap()
            else {
                panic!()
            };
            assert_eq!(limited.stop_after_deposits, Some(count));
        }
        for value in ["", "0", "11", "-1", "1.5", "false"] {
            assert!(parse(&["hunt", "model", option, value]).is_err());
        }
        assert!(parse(&["hunt", "model", option, "2", option, "3"]).is_err());
        assert!(parse(&["map-observe", "model", option, "2"]).is_err());
    }

    #[test]
    fn parses_bare_hunt_explicit_hunt_and_selfcheck_with_tty_s1_default() {
        let bare = parse_cli(["/root/active.cvimodel".to_string()].into_iter()).unwrap();
        let Command::Hunt(cli) = bare else {
            panic!("expected Hunt")
        };
        assert_eq!(cli.motor, "/dev/ttyS1");
        assert_eq!(cli.model, PathBuf::from("/root/active.cvimodel"));

        let explicit = parse_cli(
            [
                "hunt".to_string(),
                "/root/tennis384-raw.cvimodel".to_string(),
                "--motor".to_string(),
                "/dev/ttyS3".to_string(),
            ]
            .into_iter(),
        )
        .unwrap();
        let Command::Hunt(cli2) = explicit else {
            panic!("expected Hunt")
        };
        assert_eq!(cli2.motor, "/dev/ttyS3");
        assert_eq!(cli2.model, PathBuf::from("/root/tennis384-raw.cvimodel"));

        let sc = parse_cli(
            [
                "selfcheck".to_string(),
                "/root/tennis320-raw.cvimodel".to_string(),
                "--move-cal".to_string(),
                "--frames".to_string(),
                "10".to_string(),
            ]
            .into_iter(),
        )
        .unwrap();
        let Command::Selfcheck(scli) = sc else {
            panic!("expected Selfcheck")
        };
        assert_eq!(scli.motor, "/dev/ttyS1");
        assert!(scli.move_cal);
        assert_eq!(scli.frames, 10);

        let warm = parse_cli(
            [
                "camera-warm".to_string(),
                "--camera".to_string(),
                "/dev/cvi-usb-camera0".to_string(),
                "--prepare".to_string(),
            ]
            .into_iter(),
        )
        .unwrap();
        let Command::CameraWarm(wcli) = warm else {
            panic!("expected CameraWarm")
        };
        assert_eq!(wcli.camera, "/dev/cvi-usb-camera0");
        assert!(wcli.prepare);
    }
}
