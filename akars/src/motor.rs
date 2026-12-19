use crate::serial::SerialPort;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

mod frame;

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
/// 25 ms absorbs occasional 100 Hz / 50 ms scheduler slice jitter without false braking,
/// while `TIMELY_ENCODER_SAMPLE` keeps conservative midpoint timestamping for replies <= 15 ms.
const LIVE_ENCODER_TIMEOUT: Duration = Duration::from_millis(25);
const TIMELY_ENCODER_SAMPLE: Duration = Duration::from_millis(15);
/// Two 50 ms slices were observed on older single-core images. Only wait this long at rest.
const IDLE_ENCODER_TIMEOUT: Duration = Duration::from_millis(120);
/// CMD_GET_ENCODER has no request id. Let a late frame arrive before draining RX and re-querying.
const ENCODER_QUIET: Duration = Duration::from_millis(110);
pub(crate) const ENCODER_FAIL_LIMIT: u8 = 3;
const ENCODER_BACKOFF: Duration = Duration::from_millis(150);
/// Post-open UART settle delay before sending `CMD_INIT` to ESP32.
const MOTOR_OPEN_SETTLE: Duration = Duration::from_millis(100);

fn settle_remaining(elapsed: Duration) -> Duration {
    MOTOR_OPEN_SETTLE.saturating_sub(elapsed)
}

/// Motor UART port opened early so its settle delay can overlap with camera/TPU startup.
pub struct PendingMotor {
    port: SerialPort,
    opened_at: Instant,
    config: MotorConfig,
}

impl PendingMotor {
    pub fn finish(mut self) -> io::Result<Motor> {
        let remaining = settle_remaining(self.opened_at.elapsed());
        if !remaining.is_zero() {
            eprintln!(
                "[dbg][motor] settling remaining {}ms",
                remaining.as_millis()
            );
            thread::sleep(remaining);
        }
        Motor::clear_pending_input(&mut self.port)?;
        eprintln!("[dbg][motor] sending CMD_INIT");

        let mut motor = Motor {
            port: Some(self.port),
            trace: crate::command_trace::CommandTrace::from_env()?,
            speed_scale: self.config.speed_scale,
            min_speed: self.config.min_speed,
            last_drive: None,
            logged_drive: false,
            commanding_motion: false,
            enc_fail_streak: 0,
            enc_backoff_until: None,
            encoder_failures: 0,
            encoder_timeouts: 0,
            encoder_slow: 0,
            encoder_max_us: 0,
            encoder_sample_time: None,
            last_encoder_ticks: None,
        };
        motor.cmd_init()?;
        eprintln!("[dbg][motor] CMD_INIT done, sending CMD_CONFIG");
        motor.cmd_config(self.config.ppr, self.config.pwm_freq)?;
        Ok(motor)
    }
}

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

pub struct EncoderReader {
    port: SerialPort,
    retry_at: Option<Instant>,
}

impl EncoderReader {
    pub fn open(device: &str) -> io::Result<Self> {
        Self::open_probe(device, false)
    }

    fn open_probe(device: &str, send_init: bool) -> io::Result<Self> {
        Ok(Self {
            port: Motor::open_probe(device, send_init)?,
            retry_at: None,
        })
    }

    pub fn read(&mut self) -> io::Result<((i32, i32), Instant)> {
        self.read_with_timeout(IDLE_ENCODER_TIMEOUT)
    }

    /// Exercise the moving controller's deadline without sending any motor commands.
    pub fn read_live(&mut self) -> io::Result<((i32, i32), Instant)> {
        self.read_with_timeout(LIVE_ENCODER_TIMEOUT)
    }

    fn read_with_timeout(&mut self, timeout: Duration) -> io::Result<((i32, i32), Instant)> {
        if let Some(until) = self.retry_at.take() {
            thread::sleep(until.saturating_duration_since(Instant::now()));
        }
        let result = Motor::query_encoder_port(&mut self.port, timeout);
        if result.is_err() {
            self.retry_at = Some(Instant::now() + ENCODER_QUIET);
        }
        result
    }

    fn probe(&mut self) -> io::Result<(u8, i32, i32)> {
        let ((left, right), _) = self.read_with_timeout(Duration::from_millis(200))?;
        Ok((CMD_GET_ENCODER, left, right))
    }
}

pub struct Motor {
    port: Option<SerialPort>,
    trace: Option<crate::command_trace::CommandTrace>,
    speed_scale: i32,
    min_speed: i32,
    last_drive: Option<(i16, i16, Instant)>,
    logged_drive: bool,
    commanding_motion: bool,
    enc_fail_streak: u8,
    enc_backoff_until: Option<Instant>,
    pub encoder_failures: u64,
    pub encoder_timeouts: u64,
    encoder_slow: u64,
    encoder_max_us: u128,
    pub encoder_sample_time: Option<Instant>,
    pub(crate) last_encoder_ticks: Option<(i32, i32)>,
}

impl Motor {
    /// Open and pinmux the motor UART immediately, returning a handle whose settle delay
    /// can overlap with camera/model initialization before calling [`PendingMotor::finish`].
    pub fn open_port(config: &MotorConfig) -> io::Result<PendingMotor> {
        // The UART pads need muxing before the port will physically transmit;
        // the device tree enables UART1 but leaves its pins unrouted.
        crate::pinmux::configure_for_device(&config.device);
        let port = SerialPort::open(&config.device, 115200, true)?;
        eprintln!("[dbg][motor] port opened");
        Ok(PendingMotor {
            port,
            opened_at: Instant::now(),
            config: config.clone(),
        })
    }

    pub fn open(config: &MotorConfig) -> io::Result<Self> {
        Self::open_port(config)?.finish()
    }

    /// 无硬件桩:port=None 时所有 send_frame 自然变 no-op(已有 Option 设计)。
    /// 仅供测试使用。
    #[cfg(test)]
    pub fn mock() -> Self {
        Self {
            port: None,
            trace: None,
            speed_scale: MotorConfig::default().speed_scale,
            min_speed: 0,
            last_drive: None,
            logged_drive: false,
            commanding_motion: false,
            enc_fail_streak: 0,
            enc_backoff_until: None,
            encoder_failures: 0,
            encoder_timeouts: 0,
            encoder_slow: 0,
            encoder_max_us: 0,
            encoder_sample_time: None,
            last_encoder_ticks: None,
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

    pub(crate) fn trace_frame(&mut self, stamp: Option<crate::frame_feed::Stamp>) {
        if let Some(trace) = &mut self.trace {
            trace.frame(stamp);
        }
    }

    pub fn commanded_wheels(&self) -> [bool; 2] {
        self.last_drive
            .map_or([false; 2], |(left, right, _)| [left != 0, right != 0])
    }

    pub(crate) fn last_sent_pwm(&self) -> Option<(i16, i16)> {
        self.last_drive.map(|(left, right, _)| (left, right))
    }

    /// One failed transaction invalidates feedback until the next valid sample.
    pub fn encoder_healthy(&self) -> bool {
        self.enc_fail_streak == 0
    }

    pub(crate) fn encoder_disconnected(&self) -> bool {
        self.enc_fail_streak >= ENCODER_FAIL_LIMIT
    }

    /// True once the previous transaction's quiet period has elapsed.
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
        if let Err(err) = self.try_brake() {
            eprintln!("[motor] paired brake write failed: {err}");
        }
    }

    pub fn standby(&mut self) {
        if let Err(err) = self.try_standby() {
            eprintln!("[motor] paired stop write failed: {err}");
        }
    }

    pub fn try_brake(&mut self) -> io::Result<()> {
        self.last_drive = None;
        self.commanding_motion = false;
        self.send_paired_single_byte(CMD_BRAKE)
    }

    pub fn try_standby(&mut self) -> io::Result<()> {
        self.last_drive = None;
        self.commanding_motion = false;
        self.send_paired_single_byte(CMD_STOP)
    }

    pub fn drive(&mut self, left_speed: i32, right_speed: i32) {
        if crate::robot::stop_requested() || !self.encoder_healthy() {
            self.brake();
            return;
        }
        let left = to_pwm(map_deadzone(left_speed, self.min_speed), self.speed_scale);
        let right = to_pwm(map_deadzone(right_speed, self.min_speed), self.speed_scale);
        self.commanding_motion = left != 0 || right != 0;
        self.cmd_set_speeds(left, right);
    }

    /// Send one query. A missed deadline brakes both wheels and holds motion until
    /// an on-time sample from a subsequent query, including during the quiet period.
    pub fn read_encoder(&mut self) -> io::Result<(i32, i32)> {
        let now = Instant::now();
        if !self.encoder_poll_ready_at(now) {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "encoder poll backed off",
            ));
        }
        let moving = self.commanding_motion;
        let timeout = if moving || !self.encoder_healthy() {
            LIVE_ENCODER_TIMEOUT
        } else {
            IDLE_ENCODER_TIMEOUT
        };
        let Some(port) = &mut self.port else {
            return Ok((0, 0));
        };
        let res = Self::query_encoder_port(port, timeout);
        let completed = Instant::now();
        let elapsed = completed.duration_since(now);
        self.record_encoder_outcome(res.is_ok(), completed);
        self.encoder_max_us = self.encoder_max_us.max(elapsed.as_micros());
        match &res {
            Ok((ticks, sampled)) => {
                self.last_encoder_ticks = Some(*ticks);
                self.encoder_sample_time = Some(*sampled);
                if elapsed >= LIVE_ENCODER_TIMEOUT {
                    self.encoder_slow += 1;
                }
            }
            Err(error) => {
                self.encoder_failures += 1;
                self.encoder_timeouts += u64::from(error.kind() == io::ErrorKind::TimedOut);
                if self.encoder_failures == 1 || self.encoder_failures.is_multiple_of(16) {
                    eprintln!(
                        "[encoder] failures={} timeouts={} moving={moving} elapsed_us={} limit_ms={} last={error}",
                        self.encoder_failures, self.encoder_timeouts, elapsed.as_micros(), timeout.as_millis()
                    );
                }
            }
        }
        res.map(|(ticks, _)| ticks)
    }

    fn query_encoder_port(
        port: &mut SerialPort,
        timeout: Duration,
    ) -> io::Result<((i32, i32), Instant)> {
        let started = Instant::now();
        let deadline = started + timeout;
        if port.drain_rx(256)? >= 256 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "encoder RX backlog",
            ));
        }
        if Instant::now() >= deadline {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "encoder RX drain timed out",
            ));
        }
        port.write_all(&[FRAME_SOF0, FRAME_SOF1, CMD_GET_ENCODER, 0, CMD_GET_ENCODER])?;
        let (_, left, right) = Self::consume_encoder_frames(|| frame::read_until(port, deadline))?;
        let done = Instant::now();
        if done >= deadline {
            return Err(io::Error::new(io::ErrorKind::TimedOut, "late encoder frame"));
        }
        let elapsed = done.duration_since(started);
        let sampled = if elapsed >= TIMELY_ENCODER_SAMPLE {
            started
        } else {
            started + elapsed / 2
        };
        Ok(((left, right), sampled))
    }

    fn consume_encoder_frames(
        mut next_frame: impl FnMut() -> io::Result<Option<(u8, [u8; 64], usize)>>,
    ) -> io::Result<(u8, i32, i32)> {
        for _ in 0..16 {
            match next_frame()? {
                Some((RSP_ACK, _, 0 | 1)) => continue,
                Some((code @ CMD_GET_ENCODER, buf, 8)) => {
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
            let delay = if self.encoder_disconnected() {
                ENCODER_BACKOFF
            } else {
                ENCODER_QUIET
            };
            self.enc_backoff_until = Some(now + delay);
            if self.commanding_motion {
                self.brake();
            }
        }
    }

    fn clear_pending_input(port: &mut SerialPort) -> io::Result<()> {
        let count = port.drain_rx(512)?;
        if count >= 512 && port.read_byte(Duration::ZERO)?.is_some() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "CMD_INIT: continuous UART input before handshake",
            ));
        }
        if count > 0 {
            eprintln!("[motor] discarded {count} pending UART bytes before CMD_INIT");
        }
        Ok(())
    }

    fn wait_for_ack(
        expected: u8,
        timeout: Duration,
        mut read: impl FnMut(Duration) -> io::Result<Option<(u8, [u8; 64], usize)>>,
    ) -> io::Result<bool> {
        let command = match expected {
            CMD_INIT => "CMD_INIT",
            CMD_CONFIG => "CMD_CONFIG",
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "unknown handshake command",
                ))
            }
        };
        let deadline = Instant::now() + timeout;
        let mut skipped = 0;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Ok(false);
            }
            match read(remaining)? {
                Some((RSP_ACK, _, 0)) => return Ok(true),
                Some((RSP_ACK, payload, 1)) if payload[0] == expected => {
                    eprintln!("[motor] {command} ACK echo=0x{expected:02X}");
                    return Ok(true);
                }
                Some((RSP_ACK, payload, 1)) => {
                    skipped += 1;
                    if skipped == 1 {
                        eprintln!("[motor] {command}: ignoring ACK for 0x{:02X}", payload[0]);
                    }
                }
                Some((CMD_GET_ENCODER, _, 8)) => {
                    skipped += 1;
                    if skipped == 1 {
                        eprintln!(
                            "[motor] {command}: skipping encoder reply 0x22 len=8 before ACK"
                        );
                    }
                }
                Some((RSP_NACK, _, _)) => return Err(io::Error::other(format!("{command}: NACK"))),
                Some((code, _, length)) => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        format!("{command}: expected ACK, got 0x{code:02X} len={length}"),
                    ));
                }
                None => return Ok(false),
            }
        }
    }

    fn cmd_init(&mut self) -> io::Result<()> {
        for attempt in 1..=3 {
            self.send_frame(CMD_INIT, &[])?;
            if Self::wait_for_ack(CMD_INIT, Duration::from_millis(500), |remaining| {
                self.recv_frame(remaining)
            })? {
                eprintln!("[motor] CMD_INIT: got ACK, ESP32 is responding");
                return Ok(());
            }
            eprintln!("[motor] CMD_INIT: timeout {attempt}/3");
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
        if !Self::wait_for_ack(CMD_CONFIG, Duration::from_millis(500), |remaining| {
            self.recv_frame(remaining)
        })? {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "CMD_CONFIG: no ACK, refusing to drive",
            ));
        }
        eprintln!("[motor] CMD_CONFIG: got ACK");
        Ok(())
    }

    fn send_paired_single_byte(&mut self, cmd: u8) -> io::Result<()> {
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
            port.write_all(&packet)?;
            if let Some(trace) = &mut self.trace {
                trace.record(cmd);
            }
        }
        Ok(())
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
            if let Some(trace) = &mut self.trace {
                trace.record(CMD_SET_SPEED);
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

    fn open_probe(device: &str, send_init: bool) -> io::Result<SerialPort> {
        crate::pinmux::configure_for_device(device);
        let mut port = SerialPort::open(device, 115200, true)?;
        if send_init {
            thread::sleep(Duration::from_millis(80));
            Self::clear_pending_input(&mut port)?;
            port.write_all_drain(&[FRAME_SOF0, FRAME_SOF1, CMD_INIT, 0, CMD_INIT])?;
            if Self::wait_for_ack(CMD_INIT, Duration::from_millis(300), |remaining| {
                Self::read_frame_stack(&mut port, remaining)
            })? {
                eprintln!("[encoder] CMD_INIT ACK");
            } else {
                eprintln!("[encoder] CMD_INIT no ACK, reading counters only");
            }
        }
        Ok(port)
    }

    pub fn inspect_encoder_with_init(device: &str, send_init: bool) -> io::Result<(u8, i32, i32)> {
        EncoderReader::open_probe(device, send_init)?.probe()
    }

    pub fn watch_encoder(
        device: &str,
        send_init: bool,
        samples: u32,
        interval_ms: u64,
    ) -> io::Result<()> {
        let mut reader = EncoderReader::open_probe(device, send_init)?;
        let mut prev: Option<(i32, i32)> = None;
        for i in 0..samples {
            match reader.probe() {
                Ok((reply, left, right)) => {
                    let (dl, dr) = prev.map_or((0, 0), |(pl, pr)| {
                        (left.wrapping_sub(pl), right.wrapping_sub(pr))
                    });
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

    fn read_frame_stack(
        port: &mut SerialPort,
        timeout: Duration,
    ) -> io::Result<Option<(u8, [u8; 64], usize)>> {
        frame::read_until(port, Instant::now() + timeout)
    }
}

impl Drop for Motor {
    fn drop(&mut self) {
        if let Err(err) = self.send_frame(CMD_RESET, &[]) {
            eprintln!("[motor] CMD_RESET write failed: {err}");
        }
        if self.encoder_max_us != 0 {
            eprintln!(
                "[encoder-summary] max_us={} slow_ok={} failures={} timeouts={}",
                self.encoder_max_us, self.encoder_slow, self.encoder_failures, self.encoder_timeouts
            );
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
    fn assist_search_and_turn_use_field_pwm_levels() {
        let cfg: crate::config::Config =
            toml::from_str(include_str!("../profiles/05-map-smart.toml")).unwrap();
        for speed in [cfg.chassis.idle_speed, cfg.bucket.search_speed] {
            let pwm = |value| {
                to_pwm(
                    map_deadzone(value, cfg.motor.min_speed),
                    cfg.motor.speed_scale,
                )
            };
            assert_eq!(
                [pwm(speed + 22), pwm(speed), pwm(speed * 3 / 4)],
                [44, 35, 29]
            );
        }
    }

    #[test]
    fn handshake_skips_only_complete_encoder_frames_and_requires_ack() {
        use super::{Motor, CMD_GET_ENCODER, RSP_ACK, RSP_NACK};
        use std::time::Duration;

        let check = |frames: &[(u8, usize)]| {
            let mut replies = frames.iter();
            Motor::wait_for_ack(super::CMD_INIT, Duration::from_millis(500), |_| {
                Ok(replies
                    .next()
                    .map(|&(code, length)| (code, [0; 64], length)))
            })
        };
        let encoder = (CMD_GET_ENCODER, 8);
        let ack = (RSP_ACK, 0);
        assert!(check(&[ack]).unwrap());
        assert!(check(&[encoder, encoder, ack]).unwrap());
        assert!(!check(&[encoder]).unwrap());
        assert!(!check(&[]).unwrap());
        for invalid in [(RSP_NACK, 0), (CMD_GET_ENCODER, 7), (0x33, 8), (RSP_ACK, 8)] {
            assert!(check(&[encoder, invalid, ack]).is_err());
        }
    }

    #[test]
    fn handshake_accepts_only_matching_single_byte_echoes() {
        use super::{Duration, Motor, CMD_CONFIG, CMD_INIT, CMD_RESET, RSP_ACK};
        let check = |expected, echoes: &[u8]| {
            let mut frames = echoes.iter();
            Motor::wait_for_ack(expected, Duration::from_millis(500), |_| {
                Ok(frames.next().map(|&echo| {
                    let mut payload = [0; 64];
                    payload[0] = echo;
                    (RSP_ACK, payload, 1)
                }))
            })
            .unwrap()
        };
        assert!(check(CMD_INIT, &[CMD_INIT]));
        assert!(check(CMD_CONFIG, &[CMD_RESET, CMD_INIT, CMD_CONFIG]));
        assert!(!check(CMD_INIT, &[CMD_RESET, CMD_CONFIG]));
        assert!(!check(CMD_CONFIG, &[CMD_INIT, 0]));
    }

    #[test]
    fn encoder_traffic_does_not_extend_ack_deadline() {
        use super::{Duration, Motor, CMD_GET_ENCODER};

        let mut reads = 0;
        let received =
            Motor::wait_for_ack(super::CMD_CONFIG, Duration::from_millis(10), |remaining| {
                reads += 1;
                assert_eq!(reads, 1);
                std::thread::sleep(remaining);
                Ok(Some((CMD_GET_ENCODER, [0; 64], 8)))
            })
            .unwrap();
        assert!(!received);
    }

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
        assert!(!motor.encoder_healthy());
        assert!(!motor.encoder_disconnected());
        assert!(!motor.encoder_poll_ready_at(t0));
        assert!(motor.encoder_poll_ready_at(t0 + super::ENCODER_QUIET));
        motor.record_encoder_outcome(false, t0);
        assert!(!motor.encoder_healthy());
        assert!(motor.encoder_disconnected());
        assert!(motor.enc_backoff_until.is_some());
        assert!(!motor.encoder_poll_ready_at(t0 + super::ENCODER_QUIET));
        assert!(motor.encoder_poll_ready_at(t0 + std::time::Duration::from_millis(200)));
        assert!(motor.encoder_poll_ready_at(t0 + super::ENCODER_BACKOFF));
        motor.record_encoder_outcome(true, t0 + super::ENCODER_BACKOFF);
        assert!(motor.encoder_healthy());
        assert!(motor.enc_backoff_until.is_none());

        // Delayed RSP_ACK frames from prior motor commands must be skipped cleanly before 8B reply.
        let mut enc_payload = [0u8; 64];
        enc_payload[0..4].copy_from_slice(&1234i32.to_be_bytes());
        enc_payload[4..8].copy_from_slice(&(-567i32).to_be_bytes());
        let mut seq = vec![
            Some((super::RSP_ACK, [0u8; 64], 1usize)),
            Some((super::RSP_ACK, [0u8; 64], 0usize)),
            Some((0x22u8, enc_payload, 8usize)),
        ]
        .into_iter();
        let (code, l, r) =
            super::Motor::consume_encoder_frames(|| Ok(seq.next().flatten())).unwrap();
        assert_eq!((code, l, r), (0x22, 1234, -567));
    }

    #[test]
    fn late_reply_is_drained_after_braking_and_does_not_replace_fresh_counts() {
        use super::{Duration, Motor, SerialPort, CMD_BRAKE, CMD_GET_ENCODER, CMD_SET_SPEED};
        use std::io::{ErrorKind, Read, Write};
        use std::os::fd::OwnedFd;
        use std::os::unix::net::UnixStream;

        let (host, mut peer) = UnixStream::pair().unwrap();
        host.set_nonblocking(true).unwrap();
        peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let mut motor = Motor::mock();
        motor.port = Some(SerialPort::from_file(OwnedFd::from(host).into()));
        motor.drive(25, 25);
        let mut speed = [0; 16];
        peer.read_exact(&mut speed).unwrap();
        assert_eq!((speed[2], speed[10]), (CMD_SET_SPEED, CMD_SET_SPEED));
        let last = std::time::Instant::now();
        motor.encoder_sample_time = Some(last);
        motor.last_encoder_ticks = Some((8, 9));
        assert_eq!(motor.read_encoder().unwrap_err().kind(), ErrorKind::TimedOut);
        assert!(!motor.is_commanding_motion());
        assert_eq!(motor.last_encoder_ticks, Some((8, 9)));
        assert_eq!(motor.encoder_sample_time, Some(last));
        let query = [0xaa, 0x55, CMD_GET_ENCODER, 0, CMD_GET_ENCODER];
        let mut emitted = [0; 17];
        peer.read_exact(&mut emitted).unwrap();
        assert_eq!(emitted[..5], query);
        assert_eq!((emitted[7], emitted[13]), (CMD_BRAKE, CMD_BRAKE));
        assert_eq!(motor.read_encoder().unwrap_err().kind(), ErrorKind::WouldBlock);
        assert_eq!((motor.encoder_failures, motor.encoder_timeouts), (1, 1));
        peer.write_all(&[0xaa, 0x55, 0x22, 8, 0, 0, 0, 6, 0, 0, 0, 6, 0x2a]).unwrap();
        motor.enc_backoff_until = None;
        let worker = std::thread::spawn(move || {
            let mut bytes = [0; 5];
            peer.read_exact(&mut bytes).unwrap();
            assert_eq!(bytes, query);
            peer.write_all(&[0xaa, 0x55, 0x80, 0, 0x80, 0xaa, 0xaa, 0x55, 0x22]).unwrap();
            peer.write_all(&[8, 0, 0, 0, 10, 0, 0, 0, 11, 0x2b]).unwrap();
            peer
        });
        assert_eq!(motor.read_encoder().unwrap(), (10, 11));
        let _peer = worker.join().unwrap();
        assert!(motor.encoder_sample_time.unwrap() > last);
        assert_eq!(motor.enc_fail_streak, 0);
        assert!(!motor.is_commanding_motion());
        motor.port.take();
    }

    #[test]
    fn one_missed_reply_brakes_and_requires_a_new_sample_before_motion() {
        let mut motor = super::Motor::mock();
        let now = std::time::Instant::now();
        motor.drive(25, 25);
        assert!(motor.is_commanding_motion());
        motor.record_encoder_outcome(false, now);
        assert!(!motor.is_commanding_motion());
        motor.drive(25, -25);
        assert!(!motor.is_commanding_motion());
        assert!(motor.encoder_poll_ready_at(now + super::ENCODER_QUIET));
        motor.drive(25, -25);
        assert!(!motor.is_commanding_motion());
        motor.record_encoder_outcome(true, now + super::ENCODER_QUIET);
        motor.drive(25, -25);
        assert!(motor.is_commanding_motion());
    }

    #[test]
    fn ack_only_nack_and_malformed_encoder_frames_never_supply_ticks() {
        for (code, length) in [
            (super::RSP_ACK, 8),
            (super::RSP_NACK, 1),
            (super::CMD_GET_ENCODER, 7),
        ] {
            let result = super::Motor::consume_encoder_frames(|| Ok(Some((code, [0; 64], length))));
            assert_eq!(result.unwrap_err().kind(), std::io::ErrorKind::InvalidData);
        }
        let result =
            super::Motor::consume_encoder_frames(|| Ok(Some((super::RSP_ACK, [0; 64], 1))));
        assert_eq!(result.unwrap_err().kind(), std::io::ErrorKind::TimedOut);
    }

    #[test]
    fn motor_open_settle_remaining_saturates_to_zero() {
        use std::time::Duration;
        assert_eq!(
            super::settle_remaining(Duration::from_millis(0)),
            Duration::from_millis(100)
        );
        assert_eq!(
            super::settle_remaining(Duration::from_millis(35)),
            Duration::from_millis(65)
        );
        assert_eq!(
            super::settle_remaining(Duration::from_millis(100)),
            Duration::ZERO
        );
        assert_eq!(
            super::settle_remaining(Duration::from_millis(250)),
            Duration::ZERO
        );
    }
}
