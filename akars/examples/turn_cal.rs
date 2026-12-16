use akars::linux::{self, PollFd};
use akars::motor::{Motor, MotorConfig};
use std::fs::{self, File};
use std::io::{self, IsTerminal, Write};
use std::path::Path;
use std::process::{self, Command, ExitCode};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

const MM_PER_TICK: f64 = 0.042088396126;
const PWM_LIMIT: i32 = 50;
const START_PWM: i32 = 44;
const CRUISE_PWM: i32 = 35;
const FINISH_PWM: i32 = 29;
const START_LIMIT: Duration = Duration::from_millis(150);
const START_TICKS: i64 = 180;
const SLOW_AT: i64 = 2100;
const BRAKE_AT: i64 = 2900;
const MAX_TICKS: i64 = 3900;
const MAX_DRIVE: Duration = Duration::from_millis(2500);
const STALL: Duration = Duration::from_millis(300);
const MEASURE_PAUSE: Duration = Duration::from_secs(30);
const RAW_HEADER: &str =
    "step,direction,start_left,start_right,end_left,end_right,drive_ms,imbalance_pct";
const WHEEL_HEADER: &str = "distance_mm,angle_deg,left_ticks,right_ticks";
const ORDER: [(&str, &str, i64); 6] = [
    ("左", "L", 1),
    ("右", "R", -1),
    ("左", "L", 1),
    ("右", "R", -1),
    ("左", "L", 1),
    ("右", "R", -1),
];
static CANCEL: AtomicBool = AtomicBool::new(false);
type Counts = (i32, i32);

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Manual,
    Timed,
}

extern "C" fn cancel(_: i32) {
    CANCEL.store(true, Ordering::SeqCst);
}

fn terminal_ready(timeout: i32) -> io::Result<bool> {
    let mut input = PollFd {
        fd: 0,
        events: linux::POLLIN,
        revents: 0,
    };
    let result = unsafe { linux::poll(&mut input, 1, timeout) };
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
        return Err(io::Error::other("收到停止请求，取消后续转向"));
    }
    if mode == Mode::Manual && terminal_ready(0)? {
        return Err(io::Error::other("转动或准备期间收到输入，已取消"));
    }
    Ok(())
}

fn prompt(message: &str) -> io::Result<String> {
    print!("{message} ");
    io::stdout().flush()?;
    while !terminal_ready(100)? {}
    let mut line = String::new();
    if io::stdin().read_line(&mut line)? == 0 || line.trim().eq_ignore_ascii_case("q") {
        return Err(io::Error::other("已退出，保留已记录的数据"));
    }
    Ok(line.trim().to_ascii_uppercase())
}

fn exclusive() -> io::Result<()> {
    let owners = Command::new("pidof")
        .args(["akars", "capture-bench"])
        .output()?;
    if !owners.status.success()
        || String::from_utf8_lossy(&owners.stdout).trim() != process::id().to_string()
    {
        return Err(io::Error::other(
            "底盘未确认空闲，请先结束其他控制或采集程序",
        ));
    }
    Ok(())
}

fn delta(start: Counts, end: Counts) -> [i64; 2] {
    [
        i64::from(end.0.wrapping_sub(start.0)),
        i64::from(end.1.wrapping_sub(start.1)),
    ]
}

fn settled(motor: &mut Motor, mode: Mode) -> io::Result<Counts> {
    let start = Instant::now();
    let mut anchor = motor.read_encoder()?;
    let mut since = Instant::now();
    while start.elapsed() < Duration::from_millis(950) {
        sleep(Duration::from_millis(20));
        guard(mode)?;
        let current = motor.read_encoder()?;
        if delta(anchor, current).iter().any(|ticks| ticks.abs() > 2) {
            anchor = current;
            since = Instant::now();
        } else if since.elapsed() >= Duration::from_millis(160) {
            return Ok(current);
        }
    }
    Err(io::Error::other("车轮未稳定，请检查地面和车轮"))
}

fn progress(start: Counts, current: Counts, direction: i64) -> io::Result<[i64; 2]> {
    let values = delta(start, current).map(|ticks| ticks * direction);
    if values
        .iter()
        .any(|ticks| !(-30..=MAX_TICKS).contains(ticks))
    {
        return Err(io::Error::other("编码器方向不符或单轮行程越界"));
    }
    if (values[0] - values[1]).abs() > 900 {
        return Err(io::Error::other("两轮行程差过大，请检查打滑或卡轮"));
    }
    Ok(values)
}

fn turn_pwm(elapsed: Duration, peaks: [i64; 2]) -> i32 {
    if peaks[0] + peaks[1] >= 2 * SLOW_AT {
        FINISH_PWM
    } else if elapsed >= START_LIMIT || peaks[0].max(peaks[1]) >= START_TICKS {
        CRUISE_PWM
    } else {
        START_PWM
    }
}

fn drive(
    motor: &mut Motor,
    start: Counts,
    direction: i64,
    last: &mut Counts,
    mode: Mode,
) -> io::Result<()> {
    let began = Instant::now();
    let mut previous = began;
    let mut advanced = [began; 2];
    let mut peaks = [0; 2];
    loop {
        guard(mode)?;
        if began.elapsed() >= MAX_DRIVE || previous.elapsed() > Duration::from_millis(120) {
            return Err(io::Error::other("单段转动或编码器采样超时"));
        }
        let speed = turn_pwm(began.elapsed(), peaks) * 100 / PWM_LIMIT;
        if direction > 0 {
            motor.left(speed);
        } else {
            motor.right(speed);
        }
        if motor.commanded_wheels() != [true, true] {
            return Err(io::Error::other("双轮驱动指令发送失败"));
        }
        sleep(Duration::from_millis(10));
        guard(mode)?;
        *last = motor.read_encoder()?;
        let values = progress(start, *last, direction)?;
        if previous.elapsed() > Duration::from_millis(120) || began.elapsed() >= MAX_DRIVE {
            return Err(io::Error::other("单段转动或编码器采样超时"));
        }
        previous = Instant::now();
        for index in 0..2 {
            if !(-40..=1100).contains(&(values[index] - peaks[index])) {
                return Err(io::Error::other("编码器出现反转或跳变"));
            }
            if values[index] >= peaks[index] + 6 {
                peaks[index] = values[index];
                advanced[index] = previous;
            } else if advanced[index].elapsed() >= STALL {
                let wheel = ["左轮", "右轮"][index];
                return Err(io::Error::other(format!(
                    "{wheel}连续 {} ms 无有效进展",
                    STALL.as_millis()
                )));
            }
        }
        let average = (values[0] + values[1]) / 2;
        if average >= BRAKE_AT {
            return Ok(());
        }
    }
}

fn turn_config() -> MotorConfig {
    MotorConfig {
        speed_scale: PWM_LIMIT,
        min_speed: 1,
        ppr: 4680,
        pwm_freq: 20000,
        ..MotorConfig::default()
    }
}

fn turn(direction: i64, mode: Mode) -> io::Result<(Counts, Counts, u128)> {
    exclusive()?;
    guard(mode)?;
    let mut motor = Motor::open(&turn_config())?;
    let start = settled(&mut motor, mode)?;
    let mut last = start;
    let began = Instant::now();
    let result = drive(&mut motor, start, direction, &mut last, mode);
    motor.brake();
    let elapsed = began.elapsed().as_millis();
    sleep(Duration::from_millis(80));
    motor.brake();
    sleep(Duration::from_millis(40));
    motor.standby();
    eprintln!(
        "direction={direction} start={start:?} brake={last:?} drive_ms={elapsed} result={result:?}"
    );
    if let Err(error) = result {
        let [left, right] = delta(start, last);
        return Err(io::Error::other(format!(
            "{error}。已请求制动，驱动 {elapsed} ms，左轮增量 {left}，右轮增量 {right}"
        )));
    }
    let end = settled(&mut motor, mode)?;
    let final_ticks = progress(start, end, direction)?;
    if final_ticks.iter().sum::<i64>() < 2 * (BRAKE_AT - 100) {
        return Err(io::Error::other("停车后计数异常，本段无效"));
    }
    Ok((start, end, elapsed))
}

fn parse_angle(value: &str) -> Option<f64> {
    value
        .parse()
        .ok()
        .filter(|angle| (60.0..=150.0).contains(angle))
}

fn measured_angle() -> io::Result<Option<f64>> {
    loop {
        let value =
            prompt("输入本次实测转角的正数度数，如 83.5。打滑或测不准输入 X 重做，Q 退出。")?;
        if value == "X" {
            return Ok(None);
        }
        if let Some(degrees) = parse_angle(&value) {
            return Ok(Some(degrees));
        }
        println!("本轮接受 60 至 150 度，方向由程序记录。超出范围请用 X 丢弃或 Q 退出。");
    }
}

fn summarize(folder: &Path, mut bases: [f64; 6]) -> io::Result<()> {
    bases.sort_by(f64::total_cmp);
    let median = (bases[2] + bases[3]) / 2.0;
    let spread = bases
        .iter()
        .map(|base| (base / median - 1.0).abs())
        .fold(0.0, f64::max);
    let ok = (30.0..=600.0).contains(&median) && spread <= 0.08;
    let mut summary = File::create_new(folder.join("result.txt"))?;
    writeln!(summary, "mm_per_tick={MM_PER_TICK}\nmedian_mm={median:.4}\nmax_deviation_pct={:.4}\nconsistent={ok}", spread * 100.0)?;
    if ok {
        writeln!(summary, "candidate_wheel_base_mm={median:.4}")?;
    }
    summary.sync_all()?;
    println!(
        "已记录左右各三次，最大相对偏差 {:.2}%。未改运行配置。",
        spread * 100.0
    );
    if !ok {
        return Err(io::Error::other(
            "轮距一致性未通过，请保留日志，不采用本次轮距",
        ));
    }
    println!("候选有效轮距 {median:.2} mm，仍需独立验证。");
    Ok(())
}

fn install_handlers(mode: Mode) {
    const SIGHUP: i32 = 1;
    const SIGQUIT: i32 = 3;
    const SIGTSTP: i32 = 20;
    if mode == Mode::Manual {
        unsafe { linux::signal(SIGHUP, cancel) };
    }
    for signal in [linux::SIGINT, SIGQUIT, linux::SIGTERM, SIGTSTP] {
        unsafe { linux::signal(signal, cancel) };
    }
}

fn wait_until(deadline: Instant) -> io::Result<()> {
    loop {
        guard(Mode::Timed)?;
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Ok(());
        }
        sleep(remaining.min(Duration::from_millis(50)));
    }
}

fn await_start(folder: &Path) -> io::Result<()> {
    let pid = process::id().to_string();
    let mut ready = File::create_new(folder.join("ready"))?;
    writeln!(ready, "{pid}")?;
    ready.sync_all()?;
    drop(ready);
    let deadline = Instant::now() + Duration::from_secs(10);
    let start = folder.join("start");
    while Instant::now() < deadline {
        guard(Mode::Timed)?;
        if start.try_exists()? && fs::read_to_string(&start)?.trim() == pid {
            return Ok(());
        }
        sleep(Duration::from_millis(50));
    }
    Err(io::Error::other("启动确认超时，本轮取消"))
}

fn imbalance_pct([left, right]: [i64; 2]) -> f64 {
    200.0 * (left.abs() - right.abs()).abs() as f64 / (left.abs() + right.abs()) as f64
}

fn save_angle(
    samples: &mut File,
    trace: &mut File,
    fields: &str,
    [left, right]: [i64; 2],
    angle: f64,
) -> io::Result<f64> {
    let base = (right + left) as f64 * MM_PER_TICK / angle.to_radians();
    writeln!(trace, "{fields},{angle},{base:.4},accepted")?;
    writeln!(samples, "0,{angle},{left},{right}")?;
    samples.sync_all()?;
    trace.sync_all()?;
    Ok(base)
}

fn new_results(folder: &Path) -> io::Result<(File, File)> {
    let mut samples = File::create_new(folder.join("wheels.csv"))?;
    let mut trace = File::create_new(folder.join("turns.csv"))?;
    writeln!(samples, "{WHEEL_HEADER}")?;
    writeln!(trace, "{RAW_HEADER},angle_deg,base_mm,status")?;
    samples.sync_all()?;
    trace.sync_all()?;
    Ok((samples, trace))
}

fn raw_delta(line: &str, index: usize) -> io::Result<[i64; 2]> {
    let invalid = || io::Error::other(format!("第 {} 段记录无效，请检查 raw.csv", index + 1));
    let columns: Vec<_> = line.split(',').collect();
    let (_, key, direction) = ORDER[index];
    if columns.len() != 8 || columns[0] != (index + 1).to_string() || columns[1] != key {
        return Err(invalid());
    }
    let count = |col: usize| columns[col].parse::<i32>().map_err(|_| invalid());
    let start = (count(2)?, count(3)?);
    let end = (count(4)?, count(5)?);
    let ticks = progress(start, end, direction)?;
    let change = delta(start, end);
    if ticks[0] + ticks[1] < 2 * (BRAKE_AT - 100) || imbalance_pct(change) > 20.0 {
        return Err(invalid());
    }
    Ok(change)
}

fn fit(folder: &Path, output: &Path, angles: &[String]) -> io::Result<()> {
    if !folder.join("complete").is_file() || angles.len() != ORDER.len() {
        return Err(io::Error::other("需要完整六段记录和六个实测角度"));
    }
    let raw = fs::read_to_string(folder.join("raw.csv"))?;
    let mut lines = raw.lines();
    if lines.next() != Some(RAW_HEADER) || lines.clone().count() != ORDER.len() {
        return Err(io::Error::other("转向记录不完整，请检查 raw.csv"));
    }
    let mut rows = Vec::new();
    for (index, line) in lines.enumerate() {
        let degrees = parse_angle(&angles[index]).ok_or_else(|| {
            io::Error::other(format!("第 {} 个角度应为 60 到 150 度的正数", index + 1))
        })?;
        rows.push((
            line,
            raw_delta(line, index)?,
            degrees * ORDER[index].2 as f64,
        ));
    }
    let (mut samples, mut trace) = new_results(output)?;
    let mut bases = [0.0; 6];
    for (index, (line, change, angle)) in rows.into_iter().enumerate() {
        bases[index] = save_angle(&mut samples, &mut trace, line, change, angle)?;
        println!(
            "第 {} 段 {angle:+}°，轮距 {:.2} mm",
            index + 1,
            bases[index]
        );
    }
    summarize(output, bases)
}

fn collect(folder: &Path, mode: Mode) -> io::Result<()> {
    if mode == Mode::Manual && (!io::stdin().is_terminal() || !io::stdout().is_terminal()) {
        return Err(io::Error::other("请从交互终端启动转向标定"));
    }
    install_handlers(mode);
    exclusive()?;
    let (mut samples, mut trace) = if mode == Mode::Timed {
        let mut raw = File::create_new(folder.join("raw.csv"))?;
        writeln!(raw, "{RAW_HEADER}")?;
        raw.sync_all()?;
        await_start(folder)?;
        (None, raw)
    } else {
        let (samples, trace) = new_results(folder)?;
        (Some(samples), trace)
    };
    let began = Instant::now();
    eprintln!("[turn] pwm={START_PWM}/{CRUISE_PWM}/{FINISH_PWM} start_ms={} start_ticks={START_TICKS} slow_at={SLOW_AT} brake_at={BRAKE_AT}", START_LIMIT.as_millis());
    println!("转向 PWM 起步 {START_PWM}，巡航 {CRUISE_PWM}，接近目标 {FINISH_PWM}。起步增强仅限前 {} ms，任一轮达到 {START_TICKS} 脉冲即提前降档。", START_LIMIT.as_millis());
    if mode == Mode::Manual {
        println!("小车会自行原地转动。清空周围，理顺网线，准备随时断电。每段从当前朝向量起。");
        println!(
            "转向期间按回车或 Ctrl+C 请求停车。另一个终端可用 sh /root/r6/field.sh turn-stop。"
        );
    }
    let mut bases = [0.0; 6];
    for (index, base) in bases.iter_mut().enumerate() {
        let step = index + 1;
        let (name, key, direction) = ORDER[index];
        loop {
            if mode == Mode::Timed {
                println!(
                    "+{} ms 第 {step}/6 段，等待 30 秒后向{name}转",
                    began.elapsed().as_millis()
                );
                wait_until(Instant::now() + MEASURE_PAUSE)?;
                println!("+{} ms 第 {step}/6 段开始", began.elapsed().as_millis());
            } else {
                let confirm = prompt(&format!(
                    "{step}/6 向{name}转。标记当前朝向并确认安全后输入 {key} 再回车，Q 退出。"
                ))?;
                if confirm != key {
                    println!("没有转动，请按当前方向提示确认。");
                    continue;
                }
                println!("一秒后向{name}转动一次，请勿触碰小车。");
                io::stdout().flush()?;
                if terminal_ready(1000)? {
                    return Err(io::Error::other("准备期间收到输入，已取消"));
                }
            }
            let (start, end, elapsed) = turn(direction, mode)?;
            let [left, right] = delta(start, end);
            let imbalance = imbalance_pct([left, right]);
            eprintln!("step={step} {key} start={start:?} end={end:?} drive_ms={elapsed} imbalance_pct={imbalance:.2}");
            let fields = format!(
                "{step},{key},{},{},{},{},{elapsed},{imbalance:.3}",
                start.0, start.1, end.0, end.1
            );
            println!("计数已稳定。左轮增量 {left}，右轮增量 {right}，不对称度 {imbalance:.1}%。");
            let Some(samples) = samples.as_mut() else {
                writeln!(trace, "{fields}")?;
                trace.sync_all()?;
                if imbalance > 20.0 {
                    return Err(io::Error::other("两轮不对称度超过 20%，终止本轮"));
                }
                break;
            };
            if imbalance > 20.0 {
                writeln!(trace, "{fields},,,imbalance")?;
                trace.sync_all()?;
                println!("两轮不对称度超过 20%，本段已丢弃。请检查地面、网线和车轮，排查后再确认或输入 Q 退出。");
                continue;
            }
            let Some(degrees) = measured_angle()? else {
                writeln!(trace, "{fields},,,discarded")?;
                trace.sync_all()?;
                continue;
            };
            let angle = degrees * direction as f64;
            *base = save_angle(samples, &mut trace, &fields, [left, right], angle)?;
            println!("已保存第 {step} 段，实测 {angle:+}°，推算轮距 {base:.2} mm。");
            break;
        }
    }
    if mode == Mode::Timed {
        guard(mode)?;
        File::create_new(folder.join("complete"))?.sync_all()?;
        println!("六段转向已完成。请用 sh /root/r6/field.sh turn-fit 录入六个实测角度。");
        Ok(())
    } else {
        summarize(folder, bases)
    }
}

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let result = match args.as_slice() {
        [flag] if flag == "--check" => exclusive().map(|()| {
            println!("转向标定程序就绪，PWM {START_PWM}/{CRUISE_PWM}/{FINISH_PWM}。定时模式首段及段间等 30 秒，左右各三次。仅检查进程，未打开串口。");
        }),
        [flag, folder] if flag == "--collect" => collect(Path::new(folder), Mode::Manual),
        [flag, folder] if flag == "--timed" => collect(Path::new(folder), Mode::Timed),
        [flag, folder, output, angles @ ..] if flag == "--fit" => {
            fit(Path::new(folder), Path::new(output), angles)
        }
        _ => Err(io::Error::other("请使用 sh /root/r6/field.sh turns-auto 或 turns")),
    };
    if let Err(error) = result {
        eprintln!("{error}");
        if !args.first().is_some_and(|flag| flag == "--fit") {
            println!("标定结束。{error}。请确认车轮实际停止，异常时立即断电。");
        }
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn startup_ends_on_time_or_first_wheel_progress() {
        assert_eq!(turn_pwm(Duration::ZERO, [0, 0]), 44);
        assert_eq!(turn_pwm(Duration::from_millis(149), [1, 7]), 44);
        assert_eq!(turn_pwm(Duration::from_millis(150), [1, 7]), 35);
        assert_eq!(turn_pwm(Duration::from_millis(40), [180, 100]), 35);
        assert_eq!(turn_pwm(Duration::from_millis(40), [100, 180]), 35);
    }

    #[test]
    fn both_directions_slow_before_braking() {
        for sign in [-1, 1] {
            let ticks = (2000 * sign, 2200 * sign);
            let peaks = progress((0, 0), ticks, i64::from(sign)).unwrap();
            assert_eq!(turn_pwm(Duration::from_millis(700), peaks), 29);
            assert!(progress((0, 0), ticks, i64::from(-sign)).is_err());
        }
    }

    #[test]
    fn timed_sequence_keeps_the_same_six_signed_samples() {
        assert_eq!(MEASURE_PAUSE, Duration::from_secs(30));
        for (index, key) in ["L", "R", "L", "R", "L", "R"].iter().enumerate() {
            let ticks = if *key == "L" { 3000 } else { -3000 };
            let row = format!(
                "{},{key},10,10,{},{},900,0",
                index + 1,
                ticks + 10,
                ticks + 10
            );
            assert_eq!(raw_delta(&row, index).unwrap(), [ticks, ticks]);
            assert!(raw_delta(&row, 5 - index).is_err());
        }
    }

    #[test]
    fn invalid_samples_cannot_be_used_for_fitting() {
        for angle in ["", "NaN", "-71", "0", "59.99", "150.1", "80 80"] {
            assert_eq!(parse_angle(angle), None);
        }
        assert_eq!(parse_angle("73.5"), Some(73.5));
        for line in [
            "1,L,0,0,3500,2710,900,0",
            "1,L,0,0,-3000,-3000,900,0",
            "1,L,0,0,1,7,300,0",
            "1,R,0,0,3000,3000,900,0",
            "1,L,0,0,3000",
        ] {
            assert!(raw_delta(line, 0).is_err());
        }
    }
}
