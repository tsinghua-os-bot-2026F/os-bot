use crate::serial::SerialPort;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

const FRAME_SOF0: u8 = 0xAA;
const FRAME_SOF1: u8 = 0x55;

const CMD_INIT: u8 = 0x01;
const CMD_CONFIG: u8 = 0x02;
const CMD_SET_SPEED: u8 = 0x10;
const CMD_STOP: u8 = 0x11;
const CMD_BRAKE: u8 = 0x12;
const CMD_GET_ENCODER: u8 = 0x22;
const CMD_RESET: u8 = 0xFF;

const RSP_ACK: u8 = 0x80;
const RSP_NACK: u8 = 0x81;

/// Resend identical drive speeds at least this often as a keepalive safeguard.
const DRIVE_KEEPALIVE: Duration = Duration::from_millis(80);
/// Tight reply timeout for live encoder polls (16B prior drive + 5B query + ACKs + 13B reply ~4ms at 115200 baud).
const LIVE_ENCODER_TIMEOUT: Duration = Duration::from_millis(15);
/// Consecutive encoder read failures before temporarily backing off polls.
const ENCODER_FAIL_LIMIT: u8 = 3;
/// Backoff window when encoder fails repeatedly, preventing FPS drops.
const ENCODER_BACKOFF: Duration = Duration::from_secs(2);

#[derive(Debug, Clone)]
pub struct MotorConfig {
    pub device: String,
    pub speed_scale: i32,
    pub ppr: u16,
    pub pwm_freq: u16,
    pub min_speed: i32,
}

impl Default for MotorConfig {
    fn default() -> Self {
        Self {
            device: "/dev/ttyS1".to_string(),
            speed_scale: 85,
            ppr: 4680,
            pwm_freq: 20000,
            min_speed: 15,
        }
    }
}

pub struct Motor {
    port: Option<SerialPort>,
    speed_scale: i32,
    min_speed: i32,
    last_drive: Option<(i16, i16, Instant)>,
    logged_drive: bool,
    commanding_motion: bool,
    enc_fail_streak: u8,
    enc_backoff_until: Option<Instant>,
}

impl Motor {
    pub fn open(config: &MotorConfig) -> io::Result<Self> {
        // The UART pads need muxing before the port will physically transmit;
        // the device tree enables UART1 but leaves its pins unrouted.
        crate::pinmux::configure_for_device(&config.device);
        let mut port = SerialPort::open(&config.device, 115200, true)?;
        eprintln!("[dbg][motor] port opened, sleeping 100ms");
        thread::sleep(Duration::from_millis(100));
        port.flush_io();
        eprintln!("[dbg][motor] flushed, sending CMD_INIT");

        let mut motor = Self {
            port: Some(port),
            speed_scale: config.speed_scale,
            min_speed: config.min_speed,
            last_drive: None,
            logged_drive: false,
            commanding_motion: false,
            enc_fail_streak: 0,
            enc_backoff_until: None,
        };
        motor.cmd_init()?;
        eprintln!("[dbg][motor] CMD_INIT done, sending CMD_CONFIG");
        motor.cmd_config(config.ppr, config.pwm_freq)?;
        Ok(motor)
    }

    /// 无硬件桩:port=None 时所有 send_frame 自然变 no-op(已有 Option 设计)。
    /// 仅供测试使用。
    #[cfg(test)]
    pub fn mock() -> Self {
        Self {
            port: None,
            speed_scale: MotorConfig::default().speed_scale,
            min_speed: 0,
            last_drive: None,
            logged_drive: false,
            commanding_motion: false,
            enc_fail_streak: 0,
            enc_backoff_until: None,
        }
    }

    /// Test-only: inject consecutive encoder read failures to trip the circuit breaker.
    #[cfg(test)]
    pub(crate) fn mock_encoder_failures(&mut self, count: u8) {
        for _ in 0..count {
            self.record_encoder_outcome(false, Instant::now());
        }
    }

    /// Single source of truth for whether the chassis was last commanded to move.
    pub fn is_commanding_motion(&self) -> bool {
        self.commanding_motion
    }

    /// True when the live encoder is currently healthy (not tripped by repeated failures).
    /// Use this when deciding whether to trust encoder distance for early-exit maneuvers.
    pub fn encoder_healthy(&self) -> bool {
        self.enc_fail_streak < ENCODER_FAIL_LIMIT
    }

    /// True when a live encoder poll is allowed (either healthy, or the 2s backoff expired
    /// and it is time to probe for recovery).
    pub fn encoder_poll_ready(&self) -> bool {
        self.encoder_poll_ready_at(Instant::now())
    }

    fn encoder_poll_ready_at(&self, now: Instant) -> bool {
        self.enc_backoff_until.is_none_or(|until| now >= until)
    }

    pub fn forward(&mut self, speed: i32) {
        self.drive(speed, speed);
    }

    pub fn backward(&mut self, speed: i32) {
        self.drive(-speed, -speed);
    }

    pub fn left(&mut self, speed: i32) {
        self.drive(-speed, speed);
    }

    pub fn right(&mut self, speed: i32) {
        self.drive(speed, -speed);
    }

    pub fn brake(&mut self) {
        self.last_drive = None;
        self.commanding_motion = false;
        self.send_paired_single_byte(CMD_BRAKE);
    }

    pub fn standby(&mut self) {
        self.last_drive = None;
        self.commanding_motion = false;
        self.send_paired_single_byte(CMD_STOP);
    }

    pub fn drive(&mut self, left_speed: i32, right_speed: i32) {
        let left = to_pwm(map_deadzone(left_speed, self.min_speed), self.speed_scale);
        let right = to_pwm(map_deadzone(right_speed, self.min_speed), self.speed_scale);
        self.commanding_motion = left != 0 || right != 0;
        self.cmd_set_speeds(left, right);
    }

    /// Poll live encoder counts `(left, right)` over the active motor link (`CMD 0x22`).
    /// Uses RX-only flush (never wipes pending motor TX commands!), skips any delayed
    /// `RSP_ACK` frames from preceding async drive/brake packets, and applies a recoverable
    /// circuit breaker so persistent disconnects never degrade FPS.
    pub fn read_encoder(&mut self) -> io::Result<(i32, i32)> {
        let now = Instant::now();
        if !self.encoder_poll_ready_at(now) {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "encoder poll backed off",
            ));
        }
        let Some(port) = &mut self.port else {
            return Ok((0, 0));
        };
        port.flush_rx();
        let res = port
            .write_all(&[FRAME_SOF0, FRAME_SOF1, CMD_GET_ENCODER, 0, CMD_GET_ENCODER])
            .and_then(|()| Self::read_encoder_reply_with_ack_skip(port, LIVE_ENCODER_TIMEOUT))
            .map(|(_, l, r)| (l, r));
        self.record_encoder_outcome(res.is_ok(), Instant::now());
        res
    }

    /// Read frames until `timeout` expires, skipping any delayed empty `RSP_ACK` frames
    /// left over from prior `CMD_SET_SPEED` / `CMD_BRAKE` / `CMD_STOP` commands.
    fn read_encoder_reply_with_ack_skip(
        port: &mut SerialPort,
        timeout: Duration,
    ) -> io::Result<(u8, i32, i32)> {
        let deadline = Instant::now() + timeout;
        Self::consume_encoder_frames(move || {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Ok(None);
            }
            Self::read_frame_stack(port, remaining)
        })
    }

    fn consume_encoder_frames(
        mut next_frame: impl FnMut() -> io::Result<Option<(u8, [u8; 64], usize)>>,
    ) -> io::Result<(u8, i32, i32)> {
        for _ in 0..8 {
            match next_frame()? {
                Some((RSP_ACK, _, 0)) => continue,
                Some((code, buf, 8)) if code != RSP_NACK => {
                    return Ok((
                        code,
                        i32::from_be_bytes(buf[..4].try_into().unwrap()),
                        i32::from_be_bytes(buf[4..8].try_into().unwrap()),
                    ));
                }
                Some((code, _, len)) => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        format!("encoder reply {code:#04x} len={len}"),
                    ));
                }
                None => {
                    return Err(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "encoder read timed out",
                    ));
                }
            }
        }
        Err(io::Error::new(
            io::ErrorKind::TimedOut,
            "too many non-encoder ACK frames before encoder reply",
        ))
    }

    fn record_encoder_outcome(&mut self, ok: bool, now: Instant) {
        if ok {
            self.enc_fail_streak = 0;
            self.enc_backoff_until = None;
        } else {
            self.enc_fail_streak = self.enc_fail_streak.saturating_add(1);
            if self.enc_fail_streak >= ENCODER_FAIL_LIMIT {
                self.enc_backoff_until = Some(now + ENCODER_BACKOFF);
            }
        }
    }

    fn cmd_init(&mut self) -> io::Result<()> {
        for attempt in 1..=3 {
            self.send_frame(CMD_INIT, &[])?;
            match self.recv_frame(Duration::from_millis(500))? {
                Some((RSP_ACK, _, _)) => {
                    eprintln!("[motor] CMD_INIT: got ACK, ESP32 is responding");
                    return Ok(());
                }
                Some((cmd, _, _)) => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        format!("CMD_INIT: expected ACK, got 0x{cmd:02X}"),
                    ));
                }
                None => eprintln!("[motor] CMD_INIT: timeout {attempt}/3"),
            }
        }
        Err(io::Error::new(
            io::ErrorKind::TimedOut,
            "CMD_INIT: no ACK from ESP32 after 3 attempts",
        ))
    }

    fn cmd_config(&mut self, ppr: u16, pwm_freq: u16) -> io::Result<()> {
        let mut payload = [0u8; 4];
        put_be16(&mut payload[0..2], ppr);
        put_be16(&mut payload[2..4], pwm_freq);
        self.send_frame(CMD_CONFIG, &payload)?;
        match self.recv_frame(Duration::from_millis(500))? {
            Some((RSP_ACK, _, _)) => eprintln!("[motor] CMD_CONFIG: got ACK"),
            Some((RSP_NACK, _, _)) => return Err(io::Error::other("CMD_CONFIG: NACK")),
            Some((cmd, _, _)) => eprintln!("[motor] CMD_CONFIG: unexpected reply 0x{cmd:02X}"),
            None => eprintln!("[motor] CMD_CONFIG: no reply, configuration unconfirmed"),
        }
        Ok(())
    }

    fn send_paired_single_byte(&mut self, cmd: u8) {
        let mut packet = [0u8; 12];
        for (id, frame) in packet.as_chunks_mut::<6>().0.iter_mut().enumerate() {
            let payload = [id as u8];
            frame.copy_from_slice(&[
                FRAME_SOF0,
                FRAME_SOF1,
                cmd,
                1,
                id as u8,
                checksum(cmd, 1, &payload),
            ]);
            #[cfg(test)]
            crate::commands::record(crate::commands::Event::Motor(cmd, payload.to_vec()));
        }
        if let Some(port) = &mut self.port {
            if let Err(err) = port.write_all(&packet) {
                eprintln!("[motor] paired cmd 0x{cmd:02X} write failed: {err}");
            }
        }
    }

    fn cmd_set_speeds(&mut self, left_pwm: i16, right_pwm: i16) {
        let mut packet = [0u8; 16];
        for (id, (frame, pwm)) in packet
            .as_chunks_mut::<8>()
            .0
            .iter_mut()
            .zip([left_pwm, right_pwm])
            .enumerate()
        {
            let [hi, lo] = pwm.to_be_bytes();
            let payload = [id as u8, hi, lo];
            frame.copy_from_slice(&[
                FRAME_SOF0,
                FRAME_SOF1,
                CMD_SET_SPEED,
                3,
                id as u8,
                hi,
                lo,
                checksum(CMD_SET_SPEED, 3, &payload),
            ]);
            #[cfg(test)]
            crate::commands::record(crate::commands::Event::Motor(
                CMD_SET_SPEED,
                payload.to_vec(),
            ));
        }
        let now = Instant::now();
        if let Some((last_l, last_r, sent_at)) = self.last_drive {
            if last_l == left_pwm
                && last_r == right_pwm
                && now.duration_since(sent_at) < DRIVE_KEEPALIVE
            {
                return;
            }
        }
        if let Some(port) = &mut self.port {
            if let Err(err) = port.write_all(&packet) {
                eprintln!("[motor] paired write failed: {err}");
                self.last_drive = None;
                return;
            }
            if !self.logged_drive && (left_pwm != 0 || right_pwm != 0) {
                self.logged_drive = true;
                eprintln!("[motor] first drive sent left_pwm={left_pwm} right_pwm={right_pwm}");
            }
        }
        self.last_drive = Some((left_pwm, right_pwm, now));
    }

    pub fn inspect_encoder(device: &str) -> io::Result<(u8, i32, i32)> {
        Self::inspect_encoder_with_init(device, true)
    }

    pub fn inspect_encoder_with_init(device: &str, send_init: bool) -> io::Result<(u8, i32, i32)> {
        crate::pinmux::configure_for_device(device);
        let mut port = SerialPort::open(device, 115200, true)?;
        if send_init {
            thread::sleep(Duration::from_millis(80));
            port.flush_io();
            port.write_all_drain(&[FRAME_SOF0, FRAME_SOF1, CMD_INIT, 0, CMD_INIT])?;
            match Self::read_frame_stack(&mut port, Duration::from_millis(300))? {
                Some((RSP_ACK, _, _)) => eprintln!("[encoder] CMD_INIT ACK"),
                Some((cmd, _, _)) => eprintln!("[encoder] CMD_INIT reply 0x{cmd:02X}"),
                None => eprintln!("[encoder] CMD_INIT no reply (continuing to probe 0x22)"),
            }
        }
        Self::query_encoder_port(&mut port)
    }

    pub fn watch_encoder(
        device: &str,
        send_init: bool,
        samples: u32,
        interval_ms: u64,
    ) -> io::Result<()> {
        crate::pinmux::configure_for_device(device);
        let mut port = SerialPort::open(device, 115200, true)?;
        if send_init {
            thread::sleep(Duration::from_millis(80));
            port.flush_io();
            port.write_all_drain(&[FRAME_SOF0, FRAME_SOF1, CMD_INIT, 0, CMD_INIT])?;
            let _ = Self::read_frame_stack(&mut port, Duration::from_millis(300));
        }
        let mut prev: Option<(i32, i32)> = None;
        for i in 0..samples {
            match Self::query_encoder_port(&mut port) {
                Ok((reply, left, right)) => {
                    let (dl, dr) = prev.map_or((0, 0), |(pl, pr)| (left - pl, right - pr));
                    prev = Some((left, right));
                    println!(
                        "#{i:03} reply={reply:#04x} left={left} right={right} dL={dl:+} dR={dr:+}"
                    );
                }
                Err(err) => eprintln!("#{i:03} error: {err}"),
            }
            if i + 1 < samples {
                thread::sleep(Duration::from_millis(interval_ms));
            }
        }
        Ok(())
    }

    fn query_encoder_port(port: &mut SerialPort) -> io::Result<(u8, i32, i32)> {
        port.flush_rx();
        port.write_all_drain(&[FRAME_SOF0, FRAME_SOF1, CMD_GET_ENCODER, 0, CMD_GET_ENCODER])?;
        Self::read_encoder_reply_with_ack_skip(port, Duration::from_millis(200))
    }

    fn send_frame(&mut self, cmd: u8, payload: &[u8]) -> io::Result<()> {
        #[cfg(test)]
        crate::commands::record(crate::commands::Event::Motor(cmd, payload.to_vec()));
        let len = u8::try_from(payload.len())
            .map_err(|err| io::Error::new(io::ErrorKind::InvalidInput, err))?;
        let mut frame = Vec::with_capacity(payload.len() + 5);
        frame.push(FRAME_SOF0);
        frame.push(FRAME_SOF1);
        frame.push(cmd);
        frame.push(len);
        frame.extend_from_slice(payload);
        frame.push(checksum(cmd, len, payload));

        if let Some(port) = &mut self.port {
            port.write_all_drain(&frame)?;
        }
        Ok(())
    }

    fn recv_frame(&mut self, timeout: Duration) -> io::Result<Option<(u8, [u8; 64], usize)>> {
        let Some(port) = &mut self.port else {
            return Ok(None);
        };

        Self::read_frame_stack(port, timeout)
    }

    /// Zero-allocation stack-backed UART frame reader (handles payloads up to 64 bytes).
    fn read_frame_stack(
        port: &mut SerialPort,
        timeout: Duration,
    ) -> io::Result<Option<(u8, [u8; 64], usize)>> {
        let deadline = Instant::now() + timeout;
        let mut payload = [0u8; 64];
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Ok(None);
            }
            if port.read_byte(remaining)? != Some(FRAME_SOF0) {
                continue;
            }
            if port.read_byte(
                deadline
                    .saturating_duration_since(Instant::now())
                    .min(Duration::from_millis(50)),
            )? != Some(FRAME_SOF1)
            {
                continue;
            }
            let Some(cmd) = port.read_byte(
                deadline
                    .saturating_duration_since(Instant::now())
                    .min(Duration::from_millis(50)),
            )?
            else {
                return Ok(None);
            };
            let Some(len) = port.read_byte(
                deadline
                    .saturating_duration_since(Instant::now())
                    .min(Duration::from_millis(50)),
            )?
            else {
                return Ok(None);
            };
            let n = len as usize;
            if n > payload.len() {
                continue;
            }
            let mut ok = true;
            for byte in &mut payload[..n] {
                let Some(value) = port.read_byte(
                    deadline
                        .saturating_duration_since(Instant::now())
                        .min(Duration::from_millis(50)),
                )?
                else {
                    ok = false;
                    break;
                };
                *byte = value;
            }
            if !ok {
                return Ok(None);
            }
            let Some(chk) = port.read_byte(
                deadline
                    .saturating_duration_since(Instant::now())
                    .min(Duration::from_millis(50)),
            )?
            else {
                return Ok(None);
            };
            if checksum(cmd, len, &payload[..n]) == chk {
                return Ok(Some((cmd, payload, n)));
            }
        }
    }
}

impl Drop for Motor {
    fn drop(&mut self) {
        if let Err(err) = self.send_frame(CMD_RESET, &[]) {
            eprintln!("[motor] CMD_RESET write failed: {err}");
        }
    }
}

fn checksum(cmd: u8, len: u8, payload: &[u8]) -> u8 {
    payload.iter().fold(cmd ^ len, |acc, b| acc ^ *b)
}

fn put_be16(dst: &mut [u8], value: u16) {
    dst[0] = (value >> 8) as u8;
    dst[1] = value as u8;
}

fn map_deadzone(value: i32, min_speed: i32) -> i32 {
    if value == 0 {
        return 0;
    }
    let sign = value.signum();
    let mag = value.abs().min(100);
    let mapped = min_speed + (mag - 1) * (100 - min_speed) / 99;
    sign * mapped.min(100)
}

fn to_pwm(speed: i32, scale: i32) -> i16 {
    let clamped = speed.clamp(-100, 100);
    (clamped * scale / 100) as i16
}

#[cfg(test)]
mod tests {
    use super::{checksum, map_deadzone, to_pwm};

    #[test]
    fn checksum_matches_protocol() {
        assert_eq!(checksum(0x02, 4, &[0x12, 0x48, 0x4E, 0x20]), 0x32);
    }

    #[test]
    fn maps_deadzone_like_cpp_driver() {
        assert_eq!(map_deadzone(0, 15), 0);
        assert_eq!(map_deadzone(1, 15), 15);
        assert_eq!(map_deadzone(-1, 15), -15);
        assert_eq!(map_deadzone(100, 15), 100);
    }

    #[test]
    fn maps_speed_to_pwm() {
        assert_eq!(to_pwm(100, 150), 150);
        assert_eq!(to_pwm(-100, 150), -150);
        assert_eq!(to_pwm(50, 150), 75);
    }

    #[test]
    fn tracks_commanding_motion_and_encoder_circuit_breaker() {
        let mut motor = super::Motor::mock();
        assert!(!motor.is_commanding_motion());
        motor.drive(30, 30);
        assert!(motor.is_commanding_motion());
        motor.brake();
        assert!(!motor.is_commanding_motion());
        motor.drive(-20, 20);
        assert!(motor.is_commanding_motion());
        motor.standby();
        assert!(!motor.is_commanding_motion());

        let t0 = std::time::Instant::now();
        assert!(motor.encoder_healthy());
        assert!(motor.encoder_poll_ready_at(t0));
        motor.record_encoder_outcome(false, t0);
        motor.record_encoder_outcome(false, t0);
        assert!(motor.encoder_healthy());
        assert!(motor.encoder_poll_ready_at(t0));
        motor.record_encoder_outcome(false, t0);
        assert!(!motor.encoder_healthy());
        assert!(motor.enc_backoff_until.is_some());
        // During 2s backoff, polling is suppressed.
        assert!(!motor.encoder_poll_ready_at(t0 + std::time::Duration::from_millis(500)));
        // Once 2s backoff expires, poll_ready turns true so the caller can probe and recover!
        assert!(motor.encoder_poll_ready_at(t0 + super::ENCODER_BACKOFF));
        motor.record_encoder_outcome(true, t0 + super::ENCODER_BACKOFF);
        assert!(motor.encoder_healthy());
        assert!(motor.enc_backoff_until.is_none());

        // Delayed RSP_ACK frames from prior motor commands must be skipped cleanly before 8B reply.
        let mut enc_payload = [0u8; 64];
        enc_payload[0..4].copy_from_slice(&1234i32.to_be_bytes());
        enc_payload[4..8].copy_from_slice(&(-567i32).to_be_bytes());
        let mut seq = vec![
            Some((super::RSP_ACK, [0u8; 64], 0usize)),
            Some((super::RSP_ACK, [0u8; 64], 0usize)),
            Some((0x22u8, enc_payload, 8usize)),
        ]
        .into_iter();
        let (code, l, r) =
            super::Motor::consume_encoder_frames(|| Ok(seq.next().flatten())).unwrap();
        assert_eq!((code, l, r), (0x22, 1234, -567));
    }
}
