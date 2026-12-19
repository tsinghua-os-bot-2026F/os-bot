//! Standalone AKA-00 test. Link the race chassis driver, without the race application.
use std::io;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

#[allow(dead_code)]
#[path = "../../akars/src/linux.rs"]
mod linux;
#[allow(dead_code)]
#[path = "../../akars/src/motor.rs"]
mod motor;
#[path = "../../akars/src/pinmux.rs"]
mod pinmux;
#[allow(dead_code)]
#[path = "../../akars/src/serial.rs"]
mod serial;

use motor::{Motor, MotorConfig};

const START_DELAY: Duration = Duration::from_secs(2);
const DRIVE_TIME: Duration = Duration::from_secs(3);
const SAMPLE_PERIOD: Duration = Duration::from_millis(250);
const SPEED: i32 = 30; // min_speed=20, speed_scale=65 => PWM +27 on each side
const MM_PER_TICK: f64 = 0.042088396126; // 2026-12-14 hand-pushed calibration
static STOP: AtomicBool = AtomicBool::new(false);

// Motor::drive checks this even between the loop's stop check and a UART write.
mod robot {
    pub fn stop_requested() -> bool {
        super::STOP.load(super::Ordering::Relaxed)
    }
}

extern "C" fn cancel(_: i32) {
    STOP.store(true, Ordering::Relaxed);
}

type Counts = (i32, i32);

fn report(start: Counts, end: Counts) {
    let raw_left = end.0.wrapping_sub(start.0);
    let raw_right = end.1.wrapping_sub(start.1);
    // These signs apply ONLY to the counters. Both motor commands are positive.
    let left = -f64::from(raw_left) * MM_PER_TICK;
    let right = f64::from(raw_right) * MM_PER_TICK;
    println!("raw_delta_left={raw_left} raw_delta_right={raw_right}");
    println!(
        "left_mm={left:.1} right_mm={right:.1} right_minus_left_mm={:.1}",
        right - left
    );
}

fn run() -> io::Result<()> {
    println!(
        "AKA-00 straight, open loop, pwm_left=27 pwm_right=27 duration_ms={}",
        DRIVE_TIME.as_millis()
    );
    sleep(START_DELAY);
    if robot::stop_requested() {
        return Err(io::Error::other("cancelled before initialization"));
    }
    let mut motor = Motor::open(&MotorConfig {
        device: "/dev/ttyS1".into(),
        speed_scale: 65,
        min_speed: 20,
        ppr: 4680,
        pwm_freq: 20000,
    })?;

    // Feedback is optional and never changes the wheel commands. Keep all
    // samples in RAM until braking, so logging cannot delay the stop.
    let baseline = motor.read_encoder().ok();
    let mut samples = Vec::with_capacity(12);
    let start = Instant::now();
    let deadline = start + DRIVE_TIME;
    let mut next_sample = start + SAMPLE_PERIOD;
    let result = loop {
        let now = Instant::now();
        if robot::stop_requested() {
            break Err(io::Error::other("stop requested"));
        }
        if now >= deadline {
            break Ok(());
        }
        motor.forward(SPEED); // paired write, repeated by the driver every 80 ms
        if motor.commanded_wheels() != [true, true] {
            break Err(io::Error::other("paired motor write failed or cancelled"));
        }
        if now >= next_sample && deadline - now > Duration::from_millis(30) {
            if motor.encoder_poll_ready() {
                if let Ok(counts) = motor.read_encoder() {
                    samples.push((start.elapsed().as_millis(), counts));
                }
            }
            next_sample += SAMPLE_PERIOD;
        }
        sleep(
            deadline
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(10)),
        );
    };
    let elapsed = start.elapsed();
    // Idempotent brake on both channels, including interrupted and failed runs.
    for _ in 0..3 {
        motor.brake();
        sleep(Duration::from_millis(20));
    }
    sleep(Duration::from_millis(250));
    let end = motor.read_encoder().ok();
    drop(motor); // CMD_RESET, as in akars

    println!("drive_ms={} brake_requested=1", elapsed.as_millis());
    println!("start={baseline:?} end={end:?}");
    for (ms, (left, right)) in samples {
        println!("t_ms={ms} left_count={left} right_count={right}");
    }
    match (baseline, end) {
        (Some(first), Some(last)) => report(first, last),
        _ => println!("encoder=unavailable"),
    }
    result
}

fn main() -> ExitCode {
    unsafe {
        linux::signal(linux::SIGINT, cancel);
        linux::signal(linux::SIGTERM, cancel);
    }
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("straight test aborted: {e}");
            ExitCode::FAILURE
        }
    }
}
