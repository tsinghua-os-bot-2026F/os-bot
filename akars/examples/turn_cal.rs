use akars::linux::{self, PollFd};
use akars::motor::{Motor, MotorConfig};
use std::fs::File;
use std::io::{self, IsTerminal, Write};
use std::path::Path;
use std::process::{self, Command, ExitCode};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

const MM_PER_TICK: f64 = 0.042088396126;
const BRAKE_AT: i64 = 2900;
const MAX_TICKS: i64 = 3900;
const MAX_DRIVE: Duration = Duration::from_millis(2500);
const STALL: Duration = Duration::from_millis(300);
static CANCEL: AtomicBool = AtomicBool::new(false);
type Counts = (i32, i32);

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

fn guard() -> io::Result<()> {
    if terminal_ready(0)? {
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

fn settled(motor: &mut Motor) -> io::Result<Counts> {
    let start = Instant::now();
    let mut anchor = motor.read_encoder()?;
    let mut since = Instant::now();
    while start.elapsed() < Duration::from_millis(950) {
        sleep(Duration::from_millis(20));
        guard()?;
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

fn drive(motor: &mut Motor, start: Counts, direction: i64, last: &mut Counts) -> io::Result<()> {
    let began = Instant::now();
    let mut previous = began;
    let mut advanced = [began; 2];
    let mut peaks = [0; 2];
    let mut speed = 24;
    loop {
        guard()?;
        if began.elapsed() >= MAX_DRIVE || previous.elapsed() > Duration::from_millis(120) {
            return Err(io::Error::other("单段转动或编码器采样超时"));
        }
        if direction > 0 {
            motor.left(speed);
        } else {
            motor.right(speed);
        }
        if motor.commanded_wheels() != [true, true] {
            return Err(io::Error::other("双轮驱动指令发送失败"));
        }
        sleep(Duration::from_millis(10));
        guard()?;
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
                return Err(io::Error::other("至少一个车轮持续无进展"));
            }
        }
        let average = (values[0] + values[1]) / 2;
        if average >= BRAKE_AT {
            return Ok(());
        }
        if average >= 2100 {
            speed = 18;
        }
    }
}

fn turn(direction: i64) -> io::Result<(Counts, Counts, u128)> {
    exclusive()?;
    guard()?;
    let mut motor = Motor::open(&MotorConfig {
        speed_scale: 50,
        min_speed: 22,
        ppr: 4680,
        pwm_freq: 20000,
        ..MotorConfig::default()
    })?;
    let start = settled(&mut motor)?;
    let mut last = start;
    let began = Instant::now();
    let result = drive(&mut motor, start, direction, &mut last);
    motor.brake();
    let elapsed = began.elapsed().as_millis();
    sleep(Duration::from_millis(80));
    motor.brake();
    sleep(Duration::from_millis(40));
    motor.standby();
    eprintln!(
        "direction={direction} start={start:?} brake={last:?} drive_ms={elapsed} result={result:?}"
    );
    result?;
    let end = settled(&mut motor)?;
    let final_ticks = progress(start, end, direction)?;
    if final_ticks.iter().sum::<i64>() < 2 * (BRAKE_AT - 100) {
        return Err(io::Error::other("停车后计数异常，本段无效"));
    }
    Ok((start, end, elapsed))
}

fn measured_angle() -> io::Result<Option<f64>> {
    loop {
        let value =
            prompt("输入本次实测转角的正数度数，如 83.5。打滑或测不准输入 X 重做，Q 退出。")?;
        if value == "X" {
            return Ok(None);
        }
        if let Ok(degrees) = value.parse::<f64>() {
            if (60.0..=150.0).contains(&degrees) {
                return Ok(Some(degrees));
            }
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

fn collect(folder: &Path) -> io::Result<()> {
    if !io::stdin().is_terminal() || !io::stdout().is_terminal() {
        return Err(io::Error::other("请从交互终端启动转向标定"));
    }
    const SIGHUP: i32 = 1;
    const SIGQUIT: i32 = 3;
    const SIGTSTP: i32 = 20;
    for signal in [SIGHUP, linux::SIGINT, SIGQUIT, linux::SIGTERM, SIGTSTP] {
        unsafe { linux::signal(signal, cancel) };
    }
    exclusive()?;
    let mut samples = File::create_new(folder.join("wheels.csv"))?;
    let mut trace = File::create_new(folder.join("turns.csv"))?;
    writeln!(samples, "distance_mm,angle_deg,left_ticks,right_ticks")?;
    writeln!(trace, "step,direction,start_left,start_right,end_left,end_right,drive_ms,imbalance_pct,angle_deg,base_mm,status")?;
    println!("小车会自行原地转动。清空周围，理顺网线，准备随时断电。每段从当前朝向量起。");
    println!("转向期间按回车或 Ctrl+C 请求停车。另一个终端可用 sh /root/r6/field.sh turn-stop。");
    let mut bases = [0.0; 6];
    for (index, base) in bases.iter_mut().enumerate() {
        let step = index + 1;
        let (name, key, direction) = if index % 2 == 0 {
            ("左", "L", 1)
        } else {
            ("右", "R", -1)
        };
        loop {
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
            let (start, end, elapsed) = turn(direction)?;
            let [left, right] = delta(start, end);
            let imbalance =
                200.0 * (left.abs() - right.abs()).abs() as f64 / (left.abs() + right.abs()) as f64;
            eprintln!("step={step} {key} start={start:?} end={end:?} drive_ms={elapsed} imbalance_pct={imbalance:.2}");
            let fields = format!(
                "{step},{key},{},{},{},{},{elapsed},{imbalance:.3}",
                start.0, start.1, end.0, end.1
            );
            println!("计数已稳定。左轮增量 {left}，右轮增量 {right}，不对称度 {imbalance:.1}%。");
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
            *base = (right + left) as f64 * MM_PER_TICK / angle.to_radians();
            writeln!(trace, "{fields},{angle},{base:.4},accepted")?;
            writeln!(samples, "0,{angle},{left},{right}")?;
            samples.sync_all()?;
            trace.sync_all()?;
            println!("已保存第 {step} 段，实测 {angle:+}°，推算轮距 {base:.2} mm。");
            break;
        }
    }
    summarize(folder, bases)
}

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let result = match args.as_slice() {
        [flag] if flag == "--check" => exclusive().map(|()| {
            println!("转向标定程序就绪，仅检查进程，未打开串口。每段限时 2.5 秒，左右各三次。");
        }),
        [flag, folder] if flag == "--collect" => collect(Path::new(folder)),
        _ => Err(io::Error::other("请使用 sh /root/r6/field.sh turns")),
    };
    if let Err(error) = result {
        eprintln!("{error}");
        println!("标定结束。{error}。请确认车轮实际停止，异常时立即断电。");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}
