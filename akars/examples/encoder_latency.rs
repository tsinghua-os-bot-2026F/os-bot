use akars::motor::EncoderReader;
use std::fs::OpenOptions;
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};

fn loopback() -> io::Result<EncoderReader> {
    let mut peer = OpenOptions::new()
        .read(true)
        .write(true)
        .open("/dev/ptmx")?;
    let mut index = 0u32;
    let unlock = 0u32;
    // Linux TIOCSPTLCK and TIOCGPTN on RISC-V and x86_64.
    if unsafe { akars::linux::ioctl(peer.as_raw_fd(), 0x40045431, &unlock) } < 0
        || unsafe { akars::linux::ioctl(peer.as_raw_fd(), 0x80045430, &mut index) } < 0
    {
        return Err(io::Error::last_os_error());
    }
    let reader = EncoderReader::open(&format!("/dev/pts/{index}"))?;
    std::thread::spawn(move || {
        let mut request = [0; 5];
        loop {
            let mut wait = akars::linux::PollFd {
                fd: peer.as_raw_fd(),
                events: akars::linux::POLLIN,
                revents: 0,
            };
            if unsafe { akars::linux::poll(&mut wait, 1, 1000) } != 1 {
                eprintln!("PTY request wait failed");
                return;
            }
            if let Err(err) = peer.read_exact(&mut request) {
                eprintln!("PTY request error {err:?}");
                return;
            }
            assert_eq!(request, [0xaa, 0x55, 0x22, 0, 0x22]);
            std::thread::sleep(Duration::from_millis(2));
            if peer
                .write_all(&[0xaa, 0x55, 0x22, 8, 0, 0, 0, 7, 0, 0, 0, 7, 0x2a])
                .is_err()
            {
                eprintln!("PTY response failed");
                break;
            }
        }
    });
    // Force the UART-like exchange to compete with one continuously runnable task.
    std::thread::spawn(|| loop {
        std::hint::spin_loop()
    });
    Ok(reader)
}

fn main() -> std::io::Result<()> {
    let mut args = std::env::args().skip(1);
    let count = args
        .next()
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(500);
    let gap = args
        .next()
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(16);
    let policy = args.next().unwrap_or_else(|| "idle".into());
    if !(1..=10000).contains(&count)
        || gap > 1000
        || !matches!(policy.as_str(), "idle" | "live" | "loopback")
        || args.next().is_some()
    {
        return Err(std::io::Error::other(
            "encoder_latency [samples=500] [gap_ms=16] [idle|live|loopback]",
        ));
    }
    let mut reader = if policy == "loopback" {
        loopback()?
    } else {
        EncoderReader::open("/dev/ttyS1")?
    };
    let mut times = Vec::with_capacity(count);
    let mut failures = 0;
    let mut changed = 0;
    let mut previous = None;
    for index in 0..count {
        if index != 0 {
            std::thread::sleep(Duration::from_millis(gap));
        }
        let started = Instant::now();
        let result = if policy != "idle" {
            reader.read_live()
        } else {
            reader.read()
        };
        let elapsed = started.elapsed().as_micros();
        match result {
            Ok((ticks, _)) => {
                if policy == "loopback" {
                    assert_eq!(ticks, (7, 7));
                }
                changed += usize::from(previous.replace(ticks).is_some_and(|p| p != ticks));
                times.push(elapsed);
            }
            Err(err) => {
                failures += 1;
                eprintln!("sample={index} elapsed_us={elapsed} error={err}");
                if failures >= 10 {
                    break;
                }
            }
        }
    }
    times.sort_unstable();
    let pct = |p: usize| {
        times
            .get((times.len() * p).div_ceil(100).saturating_sub(1))
            .copied()
            .unwrap_or(0)
    };
    let slow = times.iter().filter(|&&us| us >= 15000).count();
    println!("policy={policy} gap_ms={gap} ok={} errors={failures} changed={changed} p50_us={} p95_us={} p99_us={} max_us={} ge15ms={slow}",
        times.len(), pct(50), pct(95), pct(99), pct(100));
    if failures > 0 {
        return Err(std::io::Error::other("encoder read errors"));
    }
    Ok(())
}
