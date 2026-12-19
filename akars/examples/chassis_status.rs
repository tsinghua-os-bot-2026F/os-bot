//! Query only by default. --session checks INIT/CONFIG and restores RESET.
//! No wheel, brake, distance or arm command in either mode.
//! Protocol reference: chenlongos/AKA-00, cpp/csrc/src/tt_pid.cpp (ceb38153).
use akars::serial::SerialPort;
use std::io;
use std::process::{self, Command};
use std::time::{Duration, Instant};

const STATUS: u8 = 0x21;
const ENCODER: u8 = 0x22;
const INIT: u8 = 1;
const CONFIG: u8 = 2;

fn packet(cmd: u8) -> Vec<u8> {
    let mut frame = match cmd {
        STATUS | ENCODER | INIT => vec![0xaa, 0x55, cmd, 0],
        // 4680 ticks/rev, 20 kHz as in turn_cal.
        CONFIG => vec![0xaa, 0x55, CONFIG, 4, 0x12, 0x48, 0x4e, 0x20],
        _ => unreachable!(),
    };
    frame.push(frame[2..].iter().fold(0, |a, b| a ^ b));
    frame
}

fn request(port: &mut SerialPort, cmd: u8) -> io::Result<Vec<u8>> {
    port.drain_rx(256)?;
    port.write_all_drain(&packet(cmd))?;
    let deadline = Instant::now() + Duration::from_millis(500);
    let mut next = || {
        let remaining = deadline.saturating_duration_since(Instant::now());
        port.read_byte(remaining)?
            .ok_or_else(|| io::Error::new(io::ErrorKind::TimedOut, "UART timeout"))
    };
    if [next()?, next()?] != [0xaa, 0x55] {
        return Err(io::Error::other("bad header"));
    }
    let code = next()?;
    let len = next()?;
    let mut check = code ^ len;
    let mut payload = Vec::new();
    for _ in 0..len {
        let byte = next()?;
        check ^= byte;
        payload.push(byte);
    }
    if check != next()? {
        return Err(io::Error::other("checksum mismatch"));
    }
    print!("cmd={cmd:#04x} reply={code:#04x} data={payload:02x?} ");
    if matches!(cmd, INIT | CONFIG) && code == 0x80 && (payload.is_empty() || payload == [cmd]) {
        println!("ACK");
        return Ok(payload);
    }
    if !matches!(
        (cmd, code, len),
        (STATUS, 0x91, 5 | 7) | (ENCODER, ENCODER, 8)
    ) {
        return Err(io::Error::other("unexpected reply or length"));
    }
    Ok(payload)
}

fn status(port: &mut SerialPort) -> io::Result<u8> {
    let p = request(port, STATUS)?;
    println!(
        "state={} rpm_l={} rpm_r={}",
        p[0],
        i16::from_be_bytes([p[1], p[2]]),
        i16::from_be_bytes([p[3], p[4]])
    );
    Ok(p[0])
}

fn counts(port: &mut SerialPort) -> io::Result<()> {
    let p = request(port, ENCODER)?;
    println!(
        "left={} right={}",
        i32::from_be_bytes(p[..4].try_into().unwrap()),
        i32::from_be_bytes(p[4..].try_into().unwrap())
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagnostic_packets_match_the_wire_protocol() {
        for cmd in [STATUS, ENCODER, INIT] {
            assert_eq!(packet(cmd), [0xaa, 0x55, cmd, 0, cmd]);
        }
        let frame = packet(CONFIG);
        assert_eq!(&frame[..4], &[0xaa, 0x55, 2, 4]);
        assert_eq!(&frame[4..6], &4680u16.to_be_bytes());
        assert_eq!(&frame[6..8], &20000u16.to_be_bytes());
        assert_eq!(frame[2..].iter().fold(0, |a, b| a ^ b), 0);
    }

    #[test]
    #[should_panic]
    fn rejects_wheel_commands() {
        packet(0x10);
    }
}

fn session(port: &mut SerialPort) -> io::Result<()> {
    request(port, INIT)?;
    request(port, CONFIG)?;
    let start = Instant::now();
    status(port)?;
    for _ in 0..8 {
        std::thread::sleep(Duration::from_millis(20));
        counts(port)?;
    }
    for wait in [0, 300, 1500, 4000] {
        std::thread::sleep(Duration::from_millis(wait));
        print!("t_ms={} ", start.elapsed().as_millis());
        status(port)?;
        counts(port)?;
    }
    Ok(())
}

fn main() -> io::Result<()> {
    let active = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => false,
        [s] if s == "--session" => true,
        _ => return Err(io::Error::other("expected no arguments or --session")),
    };
    let owners = Command::new("pidof")
        .args(["akars", "capture-bench"])
        .output()?;
    if !owners.status.success()
        || String::from_utf8_lossy(&owners.stdout).trim() != process::id().to_string()
    {
        return Err(io::Error::other("chassis is busy or ownership unknown"));
    }
    akars::pinmux::configure_uart1()?;
    let mut port = SerialPort::open("/dev/ttyS1", 115200, true)?;
    if active {
        std::thread::sleep(Duration::from_millis(100));
        if status(&mut port)? != 0 {
            return Err(io::Error::other("expected reset state before handshake"));
        }
        let result = session(&mut port);
        port.write_all_drain(&[0xaa, 0x55, 0xff, 0, 0xff])?;
        result?;
    }
    for _ in 0..3 {
        std::thread::sleep(Duration::from_millis(200));
        status(&mut port)?;
        counts(&mut port)?;
    }
    Ok(())
}
