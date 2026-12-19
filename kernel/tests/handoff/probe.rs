//! Single-vCPU StarryOS handoff probe. No USB, TPU or actuators are accessed.
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

mod camera {
    use super::*;

    #[derive(Default)]
    pub struct CameraFrame;

    pub struct UsbCamera(pub bool);

    impl UsbCamera {
        pub fn mapped(&self) -> bool {
            false
        }

        pub fn get_frame_into(&mut self, _: &mut CameraFrame) -> std::io::Result<()> {
            let period = Duration::from_micros(60_330);
            if self.0 {
                let deadline = Instant::now() + period;
                while Instant::now() < deadline {
                    for _ in 0..64 {
                        std::hint::spin_loop();
                    }
                }
            } else {
                std::thread::sleep(period);
            }
            Ok(())
        }
    }
}

mod feed {
    include!(env!("FEED_RS"));
}

static HANDOFF: AtomicBool = AtomicBool::new(false);

fn percentile(samples: &mut [u128], pct: usize) -> u128 {
    samples.sort_unstable();
    samples[(samples.len() * pct).div_ceil(100) - 1]
}

fn measure(busy: bool, handoff: bool) {
    const N: usize = 48;
    let mut lag = [0; N];
    let mut elapsed = [0; N];
    let mut skipped = 0;
    let mut sequence = 0;
    let mut frame = camera::CameraFrame;
    HANDOFF.store(handoff, Ordering::Relaxed);
    let start = Instant::now();
    let latest = feed::Latest::open(camera::UsbCamera(busy)).unwrap();
    for i in 0..N + 3 {
        let stamp = latest
            .receive(&mut frame, start, Duration::from_millis(180))
            .unwrap();
        let now = Instant::now();
        if i >= 3 {
            lag[i - 3] = now.duration_since(stamp.delivered).as_micros();
            elapsed[i - 3] = now.duration_since(stamp.requested).as_micros();
            skipped += stamp.sequence - sequence - 1;
        }
        sequence = stamp.sequence;
        // A short blocking consumer, independent of actual TPU timings.
        std::thread::sleep(Duration::from_millis(4));
    }
    drop(latest);
    // Let the producer finish any in-flight read before the next trial.
    std::thread::sleep(Duration::from_millis(200));
    println!(
        "HANDOFF busy={busy} yield={handoff} n={N} skipped={skipped} lag50_us={} lag95_us={} request95_us={}",
        percentile(&mut lag, 50),
        percentile(&mut lag, 95),
        percentile(&mut elapsed, 95)
    );
}

// Mirror the timed grab loop while an independent reader stays active.
fn measure_sleep(busy: bool, handoff: bool) {
    const N: usize = 48;
    let mut sleeps = [0; N];
    HANDOFF.store(handoff, Ordering::Relaxed);
    let start = Instant::now();
    let latest = feed::Latest::open(camera::UsbCamera(busy)).unwrap();
    latest
        .receive(&mut camera::CameraFrame, start, Duration::from_millis(180))
        .unwrap();
    for sample in &mut sleeps {
        let then = Instant::now();
        std::thread::sleep(Duration::from_millis(8));
        *sample = then.elapsed().as_micros();
    }
    drop(latest);
    std::thread::sleep(Duration::from_millis(200));
    println!(
        "TIMER busy={busy} yield={handoff} n={N} sleep50_us={} sleep95_us={}",
        percentile(&mut sleeps, 50),
        percentile(&mut sleeps, 95)
    );
}

fn main() {
    measure(true, false);
    measure(true, true);
    measure(false, false);
    measure(true, true);
    measure(true, false);
    measure_sleep(true, false);
    measure_sleep(true, true);
    measure_sleep(false, false);
    println!("HANDOFF complete");
}
