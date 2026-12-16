use akars::motor::{Motor, MotorConfig};
use std::io::{self, Write};
use std::time::{Duration, Instant};

fn main() -> io::Result<()> {
    if std::env::args().nth(1).as_deref() != Some("--wheels-raised") {
        return Err(io::Error::other("usage: wheel_timeout --wheels-raised"));
    }
    let mut motor = Motor::open(&MotorConfig {
        speed_scale: 50,
        min_speed: 22,
        ..MotorConfig::default()
    })?;
    motor.try_brake()?;
    println!("START low-speed pulses");
    io::stdout().flush()?;
    let start = Instant::now();
    for _ in 0..4 {
        motor.drive(35, 35);
        std::thread::sleep(Duration::from_millis(90));
    }
    motor.drive(35, 35);
    let silence = Instant::now();
    std::thread::sleep(Duration::from_millis(750));
    motor.try_brake()?;
    let gap = silence.elapsed();
    motor.try_standby()?;
    println!("SILENCE began {} ms after START, BRAKE written {} ms later",
        (silence - start).as_millis(), gap.as_millis());
    Ok(())
}
