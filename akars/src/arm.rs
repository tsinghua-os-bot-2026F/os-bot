use crate::config;
use crate::serial::SerialPort;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

// 舵机角度实测标定。整条抓取序列就四组姿势,对照着改:
//
//   姿势              舵机0   舵机1   舵机2(爪)
//   待抓/归位          READY   READY   OPEN       grab_pos()
//   伸到最低           GRAB    GRAB    OPEN       grab() 第 1 步
//   夹住(仍在最低位)   GRAB    GRAB    CLOSE      grab() 第 2 步
//   抬起/持球找桶      LIFT    LIFT    CLOSE      grab() 第 3 步,一直保持到桶口才 release()
//
// 注意"抬"几乎全是舵机1 干的(READY 185 → LIFT),舵机0 只是从 GRAB 回到 LIFT 位。
pub(crate) const ID2_ANGLE_OPEN: f32 = 140.0;
pub(crate) const ID2_ANGLE_CLOSE: f32 = 90.0;
pub(crate) const ANGLE_MAX: f32 = 270.0;
pub(crate) const PULSE_MIN: i32 = 500;
pub(crate) const PULSE_MAX: i32 = 2500;

pub(crate) const SERVO0_READY: f32 = 150.0;
pub(crate) const SERVO1_READY: f32 = 185.0;
pub(crate) const SERVO0_GRAB: f32 = 245.0;
pub(crate) const SERVO1_GRAB: f32 = 185.0;
// LIFT 当前与 READY 同值 —— 是有意的,不是复制粘贴漏改:持球姿势就是归位姿势。
pub(crate) const SERVO0_LIFT: f32 = 150.0;
pub(crate) const SERVO1_LIFT: f32 = 185.0;

// 夹爪(舵机2)闭合到位后是否读回角度、据此判断有没有夹到球。
// 夹到球时爪口被球顶住,舵机到不了闭合目标角,读回角度停在闭合角之上;
// 空合则一路走到闭合角。容差是"闭合线以上多少度仍算空合",逐车标定。
pub(crate) const GRAB_VERIFY: bool = true;
pub(crate) const GRAB_CLOSE_TOLERANCE_DEG: f32 = 15.0;

// 夹爪舵机编号(0/1 是手臂两轴,2 是爪)。
const CLAW_SERVO_ID: i32 = 2;
// 读回位置的应答超时(ms)。ZP10S 的 PRAD 是同步应答,正常 <50ms。
const READ_POSITION_TIMEOUT_MS: u64 = 200;

/// 抓取一格之后的判定。
///
/// 只看抬臂结束时夹爪的实测角度:夹着球时爪口被球顶住,舵机没法走到闭合目标角,
/// 读回角度明显大于闭合角;空合(含抬臂途中掉球,闭合指令会把爪彻底夹闭)则已是
/// 闭合角。机器人据此决定是继续"追桶→放球",还是当作没抓到、回追球重来。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrabVerdict {
    /// 夹住了:读回角度没走到闭合线,被球挡住。
    Held { pulse: i32 },
    /// 空合:读回角度已闭合到位,球不在爪上。
    Missed { pulse: i32 },
    /// 没读到回包(固件不响应 PRAD / 串口超时 / 关闭了校验):无法判定,
    Unknown,
}

#[cfg(test)]
std::thread_local! {static MOCK_PULSES:std::cell::RefCell<[Option<i32>;2]>=const {std::cell::RefCell::new([None;2])};}

pub struct Arm {
    port: Option<SerialPort>,
}

impl Arm {
    /// 无硬件桩:port=None,所有指令静默丢弃。仅供测试使用。
    #[cfg(test)]
    pub fn mock() -> Self {
        Self { port: None }
    }

    pub fn open(device: &str, baudrate: i32) -> io::Result<Self> {
        crate::pinmux::configure_for_device(device);
        Ok(Self {
            port: Some(SerialPort::open(device, baudrate, false)?),
        })
    }

    pub fn set_angle(&mut self, servo_id: i32, angle: f32, time_ms: i32) {
        self.send_angles_batch(&[(servo_id, angle, time_ms)]);
    }

    pub fn set_angles(&mut self, specs: &[(i32, f32, i32)]) {
        self.send_angles_batch(specs);
    }

    fn send_angles_batch(&mut self, specs: &[(i32, f32, i32)]) {
        use std::io::Write;
        let max_angle = config::get().arm.angle_max;
        let mut buf = [0u8; 128];
        let mut len = 0usize;
        for &(servo_id, angle, time_ms) in specs {
            let clamped = angle.clamp(0.0, max_angle);
            let pulse = angle_to_pulse(clamped);
            let time = time_ms.clamp(0, 9999);
            let start = len;
            let mut cursor = io::Cursor::new(&mut buf[start..]);
            if write!(cursor, "#{servo_id:03}P{pulse:04}T{time:04}!").is_ok() {
                let written = cursor.position() as usize;
                len += written;
                #[cfg(test)]
                if let Ok(cmd) = std::str::from_utf8(&buf[start..len]) {
                    crate::commands::record(crate::commands::Event::Servo(cmd.to_owned()));
                }
            }
        }
        if let Some(port) = &mut self.port {
            if let Err(err) = port.write_all(&buf[..len]) {
                eprintln!("[arm] batch write failed: {err}");
            }
        }
    }

    pub fn release_torque(&mut self, servo_id: i32) {
        self.send_command(&format!("#{servo_id:03}PULK!"));
    }

    pub fn restore_torque(&mut self, servo_id: i32) {
        self.send_command(&format!("#{servo_id:03}PULR!"));
    }

    /// 跑完整条抓取序列,并返回夹爪闭合后的判定(见 [`GrabVerdict`])。
    pub fn grab(&mut self) -> GrabVerdict {
        let cfg = config::get().arm;
        self.lower();
        sleep_ms(cfg.grab_settle_pre_close_ms);
        self.close();
        sleep_ms(cfg.grab_settle_close_ms);
        self.lift();
        sleep_ms(cfg.grab_settle_lift_ms);
        self.verify()
    }
    pub(crate) fn pre_lower(&mut self) {
        let cfg = config::get().arm;
        let time = move_time(cfg.lower_time_ms, cfg.grab_move_time_ms);
        let [s0, s1, open] = Self::pre_lower_angles(&cfg);
        self.send_angles_batch(&[(0, s0, time), (1, s1, time), (2, open, time)]);
    }
    pub(crate) fn pre_lower_angles(cfg: &config::ArmConfig) -> [f32; 3] {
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
        [s0, s1, cfg.id2_angle_open]
    }
    pub(crate) fn lower(&mut self) {
        let cfg = config::get().arm;
        let time = move_time(cfg.lower_time_ms, cfg.grab_move_time_ms);
        self.send_angles_batch(&[
            (0, cfg.servo0_grab, time),
            (1, cfg.servo1_grab, time),
            (2, cfg.id2_angle_open, time),
        ]);
    }
    /// Short completion stroke from `pre_lower` (70%) down to full `grab` pose.
    pub(crate) fn lower_finish(&mut self) {
        let cfg = config::get().arm;
        let fallback = move_time(cfg.lower_time_ms, cfg.grab_move_time_ms);
        let time = move_time(cfg.pre_lower_finish_ms, fallback);
        self.send_angles_batch(&[
            (0, cfg.servo0_grab, time),
            (1, cfg.servo1_grab, time),
            (2, cfg.id2_angle_open, time),
        ]);
    }
    pub(crate) fn close(&mut self) {
        let cfg = config::get().arm;
        self.set_angle(
            2,
            cfg.id2_angle_close,
            move_time(cfg.close_time_ms, cfg.grab_move_time_ms),
        );
    }
    pub(crate) fn lift(&mut self) {
        let cfg = config::get().arm;
        let time = move_time(cfg.lift_time_ms, cfg.grab_move_time_ms);
        self.send_angles_batch(&[(0, cfg.servo0_lift, time), (1, cfg.servo1_lift, time)]);
    }
    pub(crate) fn lift_holding(&mut self, cfg: &config::ArmConfig) {
        let time = move_time(cfg.lift_time_ms, cfg.grab_move_time_ms);
        let held = cfg.id2_angle_close - cfg.held_tighten_deg.clamp(0., 3.);
        eprintln!("[arm] verified hold target={held:.1} deg");
        self.send_angles_batch(&[
            (0, cfg.servo0_lift, time),
            (1, cfg.servo1_lift, time),
            (2, held, 200),
        ]);
    }

    pub(crate) fn lower_blocked(&mut self, cfg: &config::ArmConfig) -> bool {
        let timeout = Duration::from_millis(36);
        let base = self.read_pulse_timeout(0, timeout);
        let elbow = self.read_pulse_timeout(1, timeout);
        let blocked = base.is_some_and(|pulse| pulse_to_angle(pulse, cfg) < cfg.servo0_grab - 10.)
            || elbow.is_some_and(|pulse| pulse_to_angle(pulse, cfg) < cfg.servo1_grab - 13.);
        eprintln!("[arm] lower base={base:?} elbow={elbow:?} obstructed={blocked}");
        blocked
    }
    pub(crate) fn verify_once(&mut self) -> GrabVerdict {
        self.claw_verdict()
    }
    pub(crate) fn verify(&mut self) -> GrabVerdict {
        verify_grasp(config::get().arm.grab_verify, || self.claw_verdict())
    }

    /// 读回夹爪闭合角度并判定是否夹到球。读不到位置时退化到 `Unknown`。
    fn claw_verdict(&mut self) -> GrabVerdict {
        let a = config::get().arm;
        let read = self.read_pulse(CLAW_SERVO_ID);
        let verdict = claw_verdict_from_pulse(read, &a);
        match verdict {
            GrabVerdict::Held { pulse } => eprintln!(
                "[arm] claw blocked at {:.0}° (pulse {pulse}, close target {:.0}°) -> ball held",
                pulse_to_angle(pulse, &a),
                a.id2_angle_close
            ),
            GrabVerdict::Missed { pulse } => eprintln!(
                "[arm] claw closed to {:.0}° (pulse {pulse}, close target {:.0}°) -> empty",
                pulse_to_angle(pulse, &a),
                a.id2_angle_close
            ),
            GrabVerdict::Unknown => {
                eprintln!("[arm] claw position unavailable or still open: pulse={read:?}")
            }
        }
        verdict
    }

    /// 读回舵机当前脉宽。ZP10S 手册 p.26:`#002PRAD!` → `#002P1500!`。
    ///
    /// 无回包、回包不是位置、或 `[arm] grab_verify = false` 时返回 `None`。
    pub fn read_pulse(&mut self, servo_id: i32) -> Option<i32> {
        #[cfg(test)]
        if self.port.is_none() && servo_id == CLAW_SERVO_ID {
            return self.read_claw_pulse_fast(
                Duration::from_millis(READ_POSITION_TIMEOUT_MS),
                &config::get().arm,
            );
        }
        self.read_pulse_timeout(servo_id, Duration::from_millis(READ_POSITION_TIMEOUT_MS))
    }
    pub(crate) fn read_claw_pulse_fast(
        &mut self,
        timeout: Duration,
        cfg: &config::ArmConfig,
    ) -> Option<i32> {
        if !cfg.grab_verify {
            return None;
        }
        #[cfg(test)]
        if self.port.is_none() {
            return MOCK_PULSES.with_borrow_mut(|sample| {
                let first = sample[0];
                sample.rotate_left(1);
                sample[1] = None;
                first
            });
        }
        self.read_pulse_timeout(CLAW_SERVO_ID, timeout)
    }
    #[cfg(test)]
    pub(crate) fn mock_pulses(pulses: [Option<i32>; 2]) {
        MOCK_PULSES.set(pulses);
    }
    pub(crate) fn verify_once_fast(
        &mut self,
        timeout: Duration,
        cfg: &config::ArmConfig,
    ) -> GrabVerdict {
        let verdict = claw_verdict_from_pulse(self.read_claw_pulse_fast(timeout, cfg), cfg);
        if let GrabVerdict::Missed { pulse } = verdict {
            eprintln!("[arm] transport check found closed claw at pulse {pulse}");
        }
        verdict
    }
    pub fn read_pulse_timeout(&mut self, servo_id: i32, timeout: Duration) -> Option<i32> {
        if !config::get().arm.grab_verify {
            return None;
        }
        // mock:无硬件,没有位置可读
        let port = self.port.as_mut()?;
        // 先丢掉残留回包(只清 RX FIFO，绝不抹掉刚发送的舵机 TX 指令)。
        port.flush_rx();
        let mut command = [0u8; 16];
        let mut writer = std::io::Cursor::new(&mut command[..]);
        std::io::Write::write_fmt(&mut writer, format_args!("#{servo_id:03}PRAD!")).ok()?;
        let used = writer.position() as usize;
        if let Err(err) = port.write_all_drain(&command[..used]) {
            eprintln!("[arm] read position failed: {err}");
            return None;
        }

        let deadline = Instant::now() + timeout;
        let mut reply = [0u8; 31];
        let mut length = 0;
        while length < reply.len() {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            match port.read_byte(remaining) {
                Ok(Some(byte)) => {
                    reply[length] = byte;
                    length += 1;
                    if byte == b'!' {
                        break; // 帧尾
                    }
                }
                Ok(None) => break,
                Err(err) => {
                    eprintln!("[arm] read position failed: {err}");
                    break;
                }
            }
        }
        parse_position_reply(std::str::from_utf8(&reply[..length]).ok()?, servo_id)
    }

    pub fn release_pos(&mut self) {
        let a = config::get().arm;
        let time = move_time(a.lift_time_ms, a.grab_move_time_ms);
        self.send_angles_batch(&[
            (0, a.servo0_ready, time),
            (1, a.servo1_ready, time),
            (2, a.id2_angle_open, move_time(a.release_time_ms, time)),
        ]);
    }

    pub fn release(&mut self) {
        let a = config::get().arm;
        self.set_angle(
            2,
            a.id2_angle_open,
            move_time(a.release_time_ms, a.grab_move_time_ms),
        );
    }

    pub fn grab_pos(&mut self) {
        let a = config::get().arm;
        let time = move_time(a.lift_time_ms, a.grab_move_time_ms);
        self.send_angles_batch(&[
            (0, a.servo0_ready, time),
            (1, a.servo1_ready, time),
            (2, a.id2_angle_open, move_time(a.release_time_ms, time)),
        ]);
    }

    pub fn show(&mut self) {
        let a = config::get().arm;
        let time = move_time(a.lift_time_ms, a.grab_move_time_ms);
        self.send_angles_batch(&[
            (0, a.servo0_lift, time),
            (1, a.servo1_lift, time),
            (2, a.id2_angle_close, move_time(a.close_time_ms, time)),
        ]);
    }

    fn send_command(&mut self, command: &str) {
        #[cfg(test)]
        crate::commands::record(crate::commands::Event::Servo(command.to_owned()));
        let Some(port) = &mut self.port else {
            return; // mock/test:无硬件,静默丢弃舵机指令
        };
        if let Err(err) = port.write_all_drain(command.as_bytes()) {
            eprintln!("[arm] write failed: {err}");
        }
    }
}

/// 解析位置回包,形如 `#002P1500!` → 1500。
///
/// 只认本舵机 ID,并且 `P` 后面必须落在脉宽量程内 —— `#002P!`(ID 检测)、
/// `#002PMOD1!`(模式)这类回包同样是 `#`+`P`,直接 atoi 会读成 0。
fn parse_position_reply(reply: &str, servo_id: i32) -> Option<i32> {
    let rest = reply.trim().strip_prefix('#')?;
    if rest.get(0..3)?.parse::<i32>().ok()? != servo_id {
        return None;
    }
    let tail = rest.get(3..)?.strip_prefix('P')?.strip_suffix('!')?;
    if !tail.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    let pulse = tail.parse::<i32>().ok()?;
    let a = config::get().arm;
    (a.pulse_min..=a.pulse_max)
        .contains(&pulse)
        .then_some(pulse)
}

/// 脉宽 → 角度(`angle_to_pulse` 的逆映射)。
pub(crate) fn pulse_to_angle(pulse: i32, cfg: &config::ArmConfig) -> f32 {
    let span = (cfg.pulse_max - cfg.pulse_min).max(1) as f32;
    ((pulse - cfg.pulse_min) as f32 / span) * cfg.angle_max
}

/// 由读回脉宽判定夹爪是否夹到球。读不到(`None`)时无法判定 → `Unknown`。
fn verify_grasp(enabled: bool, mut read: impl FnMut() -> GrabVerdict) -> GrabVerdict {
    let first = read();
    if enabled && matches!(first, GrabVerdict::Unknown) {
        read()
    } else {
        first
    }
}

pub(crate) fn claw_verdict_from_pulse(read: Option<i32>, cfg: &config::ArmConfig) -> GrabVerdict {
    let Some(pulse) = read else {
        return GrabVerdict::Unknown;
    };
    let angle = pulse_to_angle(pulse, cfg);
    let span = cfg.id2_angle_open - cfg.id2_angle_close;
    if !(cfg.pulse_min..=cfg.pulse_max).contains(&pulse)
        || span <= 1.0
        || angle > cfg.id2_angle_open - (span * 0.15).min(12.0)
    {
        GrabVerdict::Unknown
    } else if angle <= cfg.id2_angle_close + cfg.grab_close_tolerance_deg {
        GrabVerdict::Missed { pulse }
    } else {
        GrabVerdict::Held { pulse }
    }
}

fn angle_to_pulse(angle: f32) -> i32 {
    let a = config::get().arm;
    let span = (a.pulse_max - a.pulse_min) as f32;
    ((a.pulse_min as f32 + (angle / a.angle_max) * span).round() as i32)
        .clamp(a.pulse_min, a.pulse_max)
}

fn move_time(value: i32, fallback: i32) -> i32 {
    if value > 0 {
        value
    } else {
        fallback
    }
}

fn sleep_ms(ms: u64) {
    thread::sleep(Duration::from_millis(ms));
}

#[cfg(test)]
mod tests {
    use super::{
        angle_to_pulse, claw_verdict_from_pulse, parse_position_reply, pulse_to_angle,
        verify_grasp, GrabVerdict,
    };
    use crate::config;

    #[test]
    fn missing_feedback_retries_once_without_repeating_the_grab() {
        let mut calls = 0;
        assert!(matches!(
            verify_grasp(true, || {
                calls += 1;
                GrabVerdict::Unknown
            }),
            GrabVerdict::Unknown
        ));
        assert_eq!(calls, 2);
        let mut sequence = [GrabVerdict::Unknown, GrabVerdict::Held { pulse: 1400 }].into_iter();
        assert!(matches!(
            verify_grasp(true, || sequence.next().unwrap()),
            GrabVerdict::Held { .. }
        ));
        calls = 0;
        assert!(matches!(
            verify_grasp(true, || {
                calls += 1;
                GrabVerdict::Missed { pulse: 2000 }
            }),
            GrabVerdict::Missed { .. }
        ));
        assert_eq!(calls, 1);
    }

    #[test]
    fn converts_angles_to_pulses() {
        assert_eq!(angle_to_pulse(0.0), 500);
        assert_eq!(angle_to_pulse(270.0), 2500);
        assert_eq!(angle_to_pulse(135.0), 1500);
    }

    #[test]
    fn pulse_to_angle_inverts_the_mapping() {
        let cfg = config::Config::default().arm;
        for angle in [0.0, 40.0, 90.0, 140.0, 270.0] {
            let back = pulse_to_angle(angle_to_pulse(angle), &cfg);
            assert!((back - angle).abs() < 1.0, "{angle}° 往返成 {back}°");
        }
    }

    /// 只认位置回包:`#002P1500!` 正常解析,ID 不符/非位置/越界一律拒绝,
    /// 否则 `#002P!` 会读成 0 而把"没夹到"误判成"读到了"。
    #[test]
    fn parses_only_real_position_replies() {
        assert_eq!(parse_position_reply("#002P1500!", 2), Some(1500));
        assert_eq!(parse_position_reply("#002P800!\r\n", 2), Some(800));
        assert_eq!(parse_position_reply("#002P990", 2), None);
        assert_eq!(parse_position_reply("#002P0990T1000!", 2), None);
        assert_eq!(parse_position_reply("#002P!", 2), None);
        assert_eq!(parse_position_reply("#002PMOD1!", 2), None);
        assert_eq!(
            parse_position_reply("#001P1500!", 2),
            None,
            "别的舵机的回包"
        );
        assert_eq!(parse_position_reply("#002P9999!", 2), None, "超出脉宽量程");
        assert_eq!(parse_position_reply("", 2), None);
        assert_eq!(parse_position_reply("garbage", 2), None);
    }

    /// 判定只看闭合线:走到闭合角(含容差)以内 = 空合;被球顶在闭合线之上 = 夹住。
    #[test]
    fn board_profile_requires_real_closure_before_carrying() {
        let cfg: crate::config::Config =
            toml::from_str(include_str!("../profiles/01-safe-baseline.toml")).unwrap();
        for pulse in [None, Some(1500), Some(1537), Some(2501)] {
            assert_eq!(
                claw_verdict_from_pulse(pulse, &cfg.arm),
                GrabVerdict::Unknown
            );
        }
        assert_eq!(
            claw_verdict_from_pulse(Some(796), &cfg.arm),
            GrabVerdict::Missed { pulse: 796 }
        );
        assert_eq!(
            claw_verdict_from_pulse(Some(990), &cfg.arm),
            GrabVerdict::Held { pulse: 990 }
        );
    }

    #[test]
    fn claw_verdict_reads_the_closed_angle() {
        let mut cfg = config::Config::default().arm;
        cfg.id2_angle_close = 40.0;
        cfg.grab_close_tolerance_deg = 15.0;

        let close_pulse = angle_to_pulse(cfg.id2_angle_close);
        assert_eq!(
            claw_verdict_from_pulse(Some(close_pulse), &cfg),
            GrabVerdict::Missed { pulse: close_pulse }
        );
        // 容差以内(45° < 40+15)仍算空合:伺服回差/标定误差不该算成夹住。
        let slack_pulse = angle_to_pulse(cfg.id2_angle_close + cfg.grab_close_tolerance_deg - 2.0);
        assert!(matches!(
            claw_verdict_from_pulse(Some(slack_pulse), &cfg),
            GrabVerdict::Missed { .. }
        ));
        // 被球顶住:离闭合角还差一截(90°),就是夹到了。
        let blocked = angle_to_pulse(90.0);
        assert_eq!(
            claw_verdict_from_pulse(Some(blocked), &cfg),
            GrabVerdict::Held { pulse: blocked }
        );
        // 读不到位置:无法判定,交给调用方按"夹住"保持旧行为。
        assert_eq!(claw_verdict_from_pulse(None, &cfg), GrabVerdict::Unknown);
    }

    #[test]
    fn servo_time_is_zero_padded_to_four_digits_for_zp10s() {
        let mut arm = super::Arm::mock();
        crate::commands::take();
        arm.set_angle(2, 40.0, 160);
        arm.set_angle(0, 150.0, 500);
        arm.set_angle(1, 20.0, 1000);
        let events = crate::commands::take();
        let cmds: Vec<&str> = events
            .iter()
            .filter_map(|e| match e {
                crate::commands::Event::Servo(s) => Some(s.as_str()),
                _ => None,
            })
            .collect();
        assert_eq!(cmds.len(), 3);
        assert!(cmds[0].ends_with("T0160!"), "got {}", cmds[0]);
        assert!(cmds[1].ends_with("T0500!"), "got {}", cmds[1]);
        assert!(cmds[2].ends_with("T1000!"), "got {}", cmds[2]);
        for cmd in cmds {
            assert_eq!(cmd.len(), 15, "ZP10S frame must be 15 ASCII bytes: {cmd}");
        }
    }
}
