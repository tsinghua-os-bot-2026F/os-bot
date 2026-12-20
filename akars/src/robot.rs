use crate::arm::{Arm, GrabVerdict};
use crate::bucket::{self, BucketOutcome, BucketPhase};
use crate::camera::UsbCamera;
use crate::config;
use crate::detector::Detection;

use crate::geometry::Kind;
use crate::motor::Motor;
use crate::navigation::{ExitCommand, Guidance, Sightings, Spatial};
use crate::odometry::{ArenaMap, Odometry};
use crate::race_trace::ControlSample;
use crate::tpu::{InferTiming, InferenceConfig, YoloModel};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

mod far_ball;
mod field;
#[cfg(feature = "imaging")]
pub mod grip_cal;
pub(crate) mod p0;
mod p3;
mod race;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Debug, Default)]
pub struct RobotConfig {
    pub camera_device: String,
    pub inference: InferenceConfig,
    pub stop_after_deposits: Option<u8>,
    /// Optional monotonic timestamp captured at process startup for `[boot-timing]` logs.
    pub boot_start: Option<Instant>,
    /// True when the caller already sent `arm.grab_pos()` during parallel hardware startup.
    pub arm_pre_homed: bool,
}

#[derive(Clone, Copy, Debug)]
enum RobotStatus {
    ChaseTennis,
    GrabTennis,
}

/// 抓取序列的各阶段。每段只在进入时发一次底盘/机械臂指令,之后按时间戳推进,
/// 主循环在整段抓取期间照常取帧、推理、打日志(不像脉冲版那样整段 sleep 掉)。
#[derive(Clone, Copy, Debug)]
enum GrabPhase {
    Idle,
    /// 太近:先后退一点再抓,免得把球顶飞。脉冲按墙钟定时一次跑完
    /// (见 `backoff_pulse`),结束立即刹车。
    Backoff,
    /// 后退脉冲后的静止观测窗:车已停住,等 EMA 吃进几帧新读数再复判距离。
    /// 这一段不动,所以帧节奏不会变成位移。
    BackoffSettle {
        until: Instant,
    },
    /// 抓取前盲转微调(补偿爪子相对相机的偏心,方向由 grab_turn_direction 决定)。
    /// 整段在一次调用里按墙钟跑完,见 `blind_turn_sequence`。
    Turn,
    Lowering {
        until: Instant,
    },
    Clamping {
        started: Instant,
        last_poll: Option<Instant>,
        prev_pulse: Option<i32>,
        stall_hits: u8,
        until: Instant,
    },
    Lifting {
        started: Instant,
        until: Instant,
    },
    /// 爪子闭合,等伺服到位。
    Closing {
        until: Instant,
    },
    /// 松开,等伺服到位。
    Releasing {
        until: Instant,
    },
    /// 爪子归位,到位后回到追球。
    Homing {
        until: Instant,
    },
}

/// 转向阶段。直道是连续的(不给差速),修正是离散的(脉冲 + 静置)—— 见 servo_step 的注释。
#[derive(Clone, Copy, Debug)]
enum SteerPhase {
    /// 偏差在车道内:两轮同速走直线。
    Straight,
    /// 跑偏了,正在发修正脉冲;dir = +1 右转 / -1 左转。
    Correcting { until: Instant, dir: i32 },
    /// 脉冲后静置:只走直线,等转动惯性停稳再评估。
    Settling { until: Instant },
}

/// “够近且居中”的抓取门控:EMA 压单帧框抖动,滞回防阈值线来回穿越,
/// 驻留用时间而不是帧数,消除帧率依赖(同一配置应同一距离触发)。
#[derive(Clone, Copy, Debug, Default)]
struct GrabGate {
    /// 滤波后的面积比;`0.0` 表示尚未播下种子,第一次观测直接取当帧值。
    ema: f32,
    /// 滞回状态:`ema ≥ grab_area` 进,`< grab_area − band` 出。
    engaged: bool,
    /// 连续满足 `engaged && centered` 的起始时刻;条件断了就清。
    since: Option<Instant>,
    /// 动态稳态确认:上一帧居中且 engaged 时的球框中心与宽度。
    prev_cx: Option<i32>,
    prev_w: Option<i32>,
    stable_frames: u8,
}

impl GrabGate {
    /// 把一帧原始面积推进滤波。抓取状态机期间也调用:只观测、不改转向。
    fn observe(&mut self, raw_area: f32, cfg: &config::Config) {
        let alpha = cfg.grab.area_filter_alpha.clamp(0.01, 1.0);
        self.ema = if self.ema > 0.0 {
            alpha.mul_add(raw_area, (1.0 - alpha) * self.ema)
        } else {
            raw_area
        };
    }

    /// 基于已观测的 ema 做滞回 + 驻留判定,`true` 表示驻留到点可交接抓取。
    #[cfg(test)]
    fn step(&mut self, centered: bool, cfg: &config::Config, now: Instant) -> bool {
        self.step_with_motion(centered, 0, 0, cfg, now)
    }

    /// 带稳态检测的滞回 + 驻留判定:时间窗到点或连续 2 帧框中心/宽度漂移 ≤ `settle_stable_px` 即触发。
    fn step_with_motion(
        &mut self,
        centered: bool,
        cx: i32,
        w: i32,
        cfg: &config::Config,
        now: Instant,
    ) -> bool {
        let band = cfg.grab.grab_area * cfg.grab.grab_hysteresis_frac.clamp(0.0, 0.9);
        if self.engaged {
            if self.ema < cfg.grab.grab_area - band {
                self.engaged = false;
            }
        } else if self.ema >= cfg.grab.grab_area {
            self.engaged = true;
        }

        if self.engaged && centered {
            let since = *self.since.get_or_insert(now);
            let time_ready =
                now.duration_since(since) >= Duration::from_millis(cfg.grab.grab_confirm_ms);
            let stable_ready = if cfg.grab.settle_stable_px > 0 {
                let tol = cfg.grab.settle_stable_px;
                let steady = matches!(
                    (self.prev_cx, self.prev_w),
                    (Some(pcx), Some(pw)) if (cx - pcx).abs() <= tol && (w - pw).abs() <= tol
                );
                if steady {
                    self.stable_frames = self.stable_frames.saturating_add(1);
                } else {
                    self.stable_frames = 0;
                }
                self.prev_cx = Some(cx);
                self.prev_w = Some(w);
                self.stable_frames >= 2
            } else {
                false
            };
            return time_ready || stable_ready;
        }
        self.since = None;
        self.prev_cx = None;
        self.prev_w = None;
        self.stable_frames = 0;
        false
    }

    /// 交接/取消/丢球后整体复位:下一颗球的接近要重新计时、重新滤波。
    fn reset(&mut self) {
        *self = Self::default();
    }
}

#[derive(Default, Clone, Copy, Debug)]
struct SettleSamples {
    samples: [(f32, bool); 3],
    count: usize,
    skip_next: bool,
}
impl SettleSamples {
    fn after_pulse() -> Self {
        Self {
            skip_next: true,
            ..Default::default()
        }
    }
    fn observe(&mut self, sample: Option<(f32, bool)>) {
        if std::mem::take(&mut self.skip_next) {
            return;
        }
        let Some(sample) = sample else {
            self.count = 0;
            return;
        };
        self.samples.rotate_left(1);
        self.samples[2] = sample;
        self.count = (self.count + 1).min(3);
    }
    fn decision(&self) -> Option<(f32, bool)> {
        if self.count < 3 {
            return None;
        }
        let mut samples = self.samples;
        samples.sort_by(|left, right| left.0.total_cmp(&right.0));
        Some((
            samples[1].0,
            samples.iter().filter(|item| item.1).count() >= 2,
        ))
    }
}

#[derive(Clone, Copy, Debug)]
struct RobotState {
    spatial: Spatial,
    ball_conf: f32,
    status: RobotStatus,
    area_ratio: f32,
    track: BallTrack,
    ball_cx: i32,
    // “够近且居中”门控(EMA+滞回+时间窗/稳态),取代旧的连续帧硬计数。
    gate: GrabGate,
    // 本次抓取已执行的 Backoff 重试次数,`start_grab` 清零。
    settle_samples: SettleSamples,
    last_steer_time: Option<Instant>,
    prev_ema: Option<(Instant, f32)>,
    blocked_clip: bool,
    backoff_retries: u32,
    unsafe_range: bool,
    // 连续漏检帧数;在宽限期内先保持不动等球重现,超过阈值才判定真丢并搜索。
    miss_count: i32,
    // 转向阶段:直线 / 修正脉冲 / 静置。
    steer_phase: SteerPhase,
    // 抓取状态机当前阶段。
    grab_phase: GrabPhase,
    // 机械臂是否已在逼近中预降，以及预降发出的时间戳（防止刚发出就提前闭爪空抓）。
    arm_pre_lowered_at: Option<Instant>,
    // 抬臂与找桶并行时的延迟夹爪校验截止时刻。
    pending_lift_verify: Option<Instant>,
    close_confirmed: bool,
    // 2D 里程计、桶位记忆、堵转、世界坐标冷却与多球空间地图。
    odom: Odometry,
    arena_map: ArenaMap,
    next_search_hint: Option<i32>,
    deposit_backoff_origin: Option<(crate::geometry::Pose, u32)>,
    needs_fresh_capture: bool,
    vel_pi: crate::odometry::VelocityPi,
    reverse_braked: bool,
    arm_lower_finish_at: Option<Instant>,
    last_transport_verify: Option<Instant>,
    transport_miss_streak: u8,
    transport: field::Transport,
    mission: p3::Mission,
    last_ball_area: f32,
    last_ball_bearing: f32,
    consecutive_misses: u8,
    search: BallSearch,
    pickup: field::PickupControl,
    scan: field::Scan,
    p0_review: bool,
    field_abort: Option<&'static str>,
    visual_age_ms: u64,
    candidates: field::Candidates,
    action: &'static str,
    enc_poll_div: u8,
    // 「抓起来 → 追蓝桶 → 放进桶」流程的状态机。
    /// 近距追球/对准防静摩擦停滞补偿（高摩擦地面下靠近球时自动抬升起步油门）。
    near_stall_anchor: Option<(Instant, f32, i32)>,
    near_stiction_boost: i32,
    bucket: bucket::BucketTrack,
}

impl Default for RobotState {
    fn default() -> Self {
        Self {
            spatial: Spatial::default(),
            ball_conf: 0.0,
            status: RobotStatus::ChaseTennis,
            area_ratio: 0.0,
            track: BallTrack::default(),
            ball_cx: 0,
            gate: GrabGate::default(),
            settle_samples: Default::default(),
            last_steer_time: None,
            prev_ema: None,
            blocked_clip: false,
            backoff_retries: 0,
            unsafe_range: false,
            miss_count: 0,
            steer_phase: SteerPhase::Straight,
            grab_phase: GrabPhase::Idle,
            arm_pre_lowered_at: None,
            pending_lift_verify: None,
            close_confirmed: false,
            odom: Odometry::default(),
            arena_map: ArenaMap::default(),
            next_search_hint: None,
            deposit_backoff_origin: None,
            needs_fresh_capture: false,
            vel_pi: Default::default(),
            reverse_braked: false,
            arm_lower_finish_at: None,
            last_transport_verify: None,
            transport_miss_streak: 0,
            transport: Default::default(),
            mission: Default::default(),
            last_ball_area: 0.0,
            last_ball_bearing: 0.0,
            consecutive_misses: 0,
            search: BallSearch::default(),
            pickup: Default::default(),
            scan: Default::default(),
            p0_review: false,
            field_abort: None,
            visual_age_ms: 0,
            candidates: Default::default(),
            action: "",
            enc_poll_div: 0,
            near_stall_anchor: None,
            near_stiction_boost: 0,
            bucket: bucket::BucketTrack::default(),
        }
    }
}

// 参考帧宽度。像素类阈值(如中心死区)以此为基准按分辨率缩放,保证不同分辨率下行为一致。
pub(crate) const REFERENCE_FRAME_WIDTH: f32 = 640.0;
// 基础中心死区(像素,基于 640 宽)。球中心偏离画面中心在此范围内即视为“已居中”,不再转向,避免对着中心反复微调。
pub(crate) const CENTER_MARGIN: i32 = 50;
// 中心死区随接近放大的系数。有效死区 = CENTER_MARGIN × (1 + 此值 × area_ratio);
// 抓球前不再追求亚像素级居中(抓取自带左转补偿),近处放宽容差直接消除小幅 hunting。
pub(crate) const MARGIN_PROXIMITY_GAIN: f32 = 2.0;

// ── 直线锁定(lane keeping) ───────────────────────────────────────────────
// 三轮车(前二主动轮 + 后一从动轮),相机落在主动轮连线上 ⇒ 两轮同速下发就是严格直线
// (同样的 PWM 给到两侧,ESP32 各自的转速 PID 会把它保持住)。
//
// 转向只在**跑偏**时发生:偏差超过 BREAK 起一个修正脉冲,脉冲结束(或刹车/过头)后静置
// 一段时间,再回到直线段重新评估。直道阶段一个差速都不给,所以不会"扭着过去"。
// 三个抗摆头的机制缺一不可:
//   1. 车道滞环(只在真跑偏时动作,不给检测抖动任何反应);
//   2. 脉冲 + 静置(离散校正,不在运动中去测量);
//   3. 预测刹车(用上一帧的行程量提前收油)。
pub(crate) const LANE_BREAK_PX: i32 = 80;

// ── 修正脉冲(跑偏后的离散校正) ──────────────────────────────────────────
// **幅值恒定、时长正比于偏差** —— 对"最小动作就是一大格"的底盘来说,这是唯一能做出
// 细修正的办法:用时间平均,而不是用更小的幅值(后者会被死区映射吃掉/转不动)。
// 时长沿用原 TURN_PULSE_* 那套(clamp 后 55~250ms),它们本来就是调出来的。
//
// 幅值分两档 —— 两种修正的手感不是一回事,实测结论也不同:
//   - 原地转(近处,bias = 0):22 = 原代码 TURN_SPEED,实测能转,别再动;
//   - 差速段(远处,bias > 0):同一个 22 会甩出一个又大又快的弧(外轮 forward+22),
//     到头来"幅度过大",所以单独给小一档。调它**不会**影响原地转。
//
// 这两个是**角速度**(转多少),不是行进速度(跑多快)。想提速别加它们 ——
// 加了只会甩得更猛、过头更多,而车并不会更快到球跟前。
//
// ── 帧率补偿(22 → 20) ─────────────────────────────────────────────────
// 上面那套是按 25fps 标定的,实测主循环只有 18fps。帧间隔 40ms → 55.6ms,脉冲结束
// 之后到下一帧决策之间的"滑行"多转 39%,这正是过头的来源,所以原地转速要按比例下调。
//
// 两条算法给的是同一个数:
//   1. 帧率等比:  22 × 18/25 = 15.84
//   2. 总转角不变: R' = R × (T+40)/(T+55.6),T∈[55,250] → 18.9 ~ 20.9
// 两者下沿都跌破实测静摩擦下限 20(见上面 CHASE_SPEED 那段的下限约束),
// 所以托底取 20 —— 更低的转速会"看着在下令、车不动"。
pub(crate) const TURN_PULSE_SPEED: i32 = 20;
pub(crate) const TURN_PULSE_SPEED_DIFF: i32 = 10;
pub(crate) const TURN_PULSE_GAIN_MS: f32 = 250.0;
pub(crate) const TURN_PULSE_MIN_MS: u64 = 55;
pub(crate) const TURN_PULSE_MAX_MS: u64 = 250;
// 脉冲后的静置:这段时间只走直线、不评估不修正,等转动惯性停稳再采下一帧。
//
// 这不是"低帧率时代遗留的 sleep",**而是相位裕度**:20fps + 约一帧延迟下,如果边转边测,
// 读到的偏差永远是"上一帧的旧值 + 这一帧还在转"的叠加,于是必然过头、左右摆。
// 摆头是在把这段静置删掉、改成"每帧连续修"之后才出现的 —— 别再把这条去掉。
pub(crate) const CORRECT_SETTLE_MS: u64 = 100;
// 预测刹车的收油点:剩余偏差 ≥ 此值 × “一帧行程”时继续转,≤ 1 个行程时提前结束脉冲。
// 2.0 = 多留一个行程的余量,抵掉轮子减速本身也要时间这件事。
pub(crate) const BRAKE_TRAVEL_MARGIN: f32 = 2.0;
// 接近阻尼下限。原地旋转时越近的球在画面里划过越快;
// 脉冲时长 × clamp(1 - area_ratio, 此值, 1),球越大(越近)脉冲压得越短,避免近处过冲。
pub(crate) const PROXIMITY_DAMP_MIN: f32 = 0.35;

// 原地转的距离阈值。area_ratio ≥ 此值时,修正脉冲把前进分量丢掉,两轮等幅反向
// (±TURN_PULSE_SPEED)—— 只转不走,免得近距离"边转边顶",用前进量把偏差推成位移。
// 两轮的差仍是 2×TURN_PULSE_SPEED,所以角速度不变,少的只是前冲。
// 直线/静置段不走这里(照常按 approach_speed 前进),所以接近不会因此停住。
pub(crate) const TURN_INPLACE_AREA: f32 = 0.20;

// ── 接近速度分级(面积比越大越近,越慢) ──────────────────────────────────
// 静止球场景下最直接的提速手段:远处快跑,近了减速,免得冲到跟前才发现要抓。
// 下限约束:20 是实测能推得动整车的最低档,低于它会"看着在下令、车不动"
// (映射后 PWM 太小,过不了静摩擦)。所以 NEAR 只能往上加,不能往下减。
// 上限约束:25cm 小车从 50cm 外冲过来刹不住,分级的意义就是提前把速度收下来 ——
// 越靠下的一档越要保守,冲过头是直接顶飞球。
//
// 映射后的实际 PWM(speed → map_deadzone(min_speed=15) → ×speed_scale 85%):
//   40 → 40% / 32 → 34% / 26 → 30%      (满量程 85%)
// 改之前是 26/22/20 → 30%/28%/26%,三档全挤在满量程三分之一附近 —— 这就是车慢的根源,
// 提速的空间一直在,只是当初按"能推到球就行"调的。
pub(crate) const CHASE_FAR_AREA: f32 = 0.15;
pub(crate) const CHASE_MID_AREA: f32 = 0.30;
pub(crate) const CHASE_SPEED_FAR: i32 = 40;
pub(crate) const CHASE_SPEED_MID: i32 = 32;
pub(crate) const CHASE_SPEED_NEAR: i32 = 26;

// ── 抓取状态机各段时长(按帧推进,不再阻塞主循环) ────────────────────────
// 太近时后退的时长。
pub(crate) const GRAB_BACKOFF_MS: u64 = 200;
// 抓取前每次盲转微调的时长。
pub(crate) const GRAB_TURN_MS: u64 = 250;
// 两次盲转微调之间的停稳间隔,以及爪子各动作后的等待。
pub(crate) const GRAB_TURN_GAP_MS: u64 = 100;
pub(crate) const GRAB_CLOSE_MS: u64 = 200;
pub(crate) const GRAB_RELEASE_MS: u64 = 100;
pub(crate) const GRAB_HOME_MS: u64 = 100;

// 球框面积占画面比 ≥ 此值 → 认为“够近可抓”,是触发抓取的主要距离阈值。
pub(crate) const GRAB_AREA: f32 = 0.40;
// 面积比 ≥ 此值 → “太近了”,先后退一点再抓,避免撞飞球。必须 > GRAB_AREA。
pub(crate) const GRAB_AREA_MAX: f32 = 0.55;

// 抓取前小幅盲转微调的次数(补偿爪子相对相机的安装偏心,把球挪到爪子正前方)。
pub(crate) const GRAB_TURN_COUNT: i32 = 3;
// 确认驻留窗(时间):"够近且居中"须连续保持这么久才真正执行抓取。用时间不用
// 帧数:帧数窗在 11fps 与 18fps 下驻留差近一倍,抓取距离会跟着相机卡跑。
pub(crate) const GRAB_CONFIRM_MS: u64 = 300;
// 面积比 EMA 系数:越大越贴当帧,越小越平滑(滞后 ≈ 1/α 帧)。单帧框宽/高
// 被量化和回归噪声抖动 ±几 px,直接比阈值会让确认计时反复复位。
pub(crate) const AREA_FILTER_ALPHA: f32 = 0.4;
// 触发线的滞回带宽,按 GRAB_AREA 的比例计:ema ≥ 阈值进 engage,< 阈值×(1−此值)
// 才退出。带内抖动不清计时,防阈值线来回穿越造成的抖档。
pub(crate) const GRAB_HYSTERESIS_FRAC: f32 = 0.1;
// 抓取起手"太近→再退"的重试上限;封顶后仍判太近(或在裁切区)就放弃本次抓取
// 回追球重新逼近,不再硬着头皮盲转。
pub(crate) const GRAB_BACKOFF_RETRY_MAX: u32 = 2;
// 球底"出镜头"判定的贴边余量(px):bbox 底边距画面底边不足此值即视为已被裁。
// 进入裁切区后面积比不再满足 1/z²、读数失真,唯一安全动作是后退脱离。
pub(crate) const BOTTOM_CLIP_PX: f32 = 4.0;
// 球框长宽差判裁切的阈值(px):球是刚体球,正常成像 w≈h(实测全框时差 ≤8px);
// 底部被画面边缘削掉后框高变矮,w−h 拉开(实测 8.4cm 贴脸裁切时 395×339,差 56px)。
// 比贴边信号更早也更稳,两条信号取并。
pub(crate) const BOTTOM_CLIP_ASPECT_PX: f32 = 20.0;
// 盲转脉冲期间重发目标速度的间隔(ms)。ESP32 锁存目标速度,重发是失效保护;
// 但脉冲的结束点必须由墙钟决定,不能靠"下一帧再发停止指令"。
const BLIND_TURN_RESEND_MS: u64 = 50;
// 丢失宽限帧数。看到过球后若漏检,先原地保持不动等它重现,连续漏检超过此值才判定真丢并开始搜索,
// 避免转向时的偶发漏检(运动模糊/擦边)立刻触发盲搜把球搞丢。
pub(crate) const LOST_GRACE_FRAMES: i32 = 8;

// 没检测到球时原地慢转搜索的速度。转得快=扫过一圈快,但盲转过头会甩过球再转回来,
// 所以它是"够快能扫到"的档,不是越快越好。
//
// ── 帧率补偿(24 → 20) ─────────────────────────────────────────────────
// 搜索是**连续旋转**(不是脉冲),所以"转过头"的量 = 转速 × 从球入画面到控制生效的
// 那几个帧。帧率 25→18 后帧间隔 40ms→55.6ms,同样的转速下这段多转 39% —— 这就是
// "球在眼前还是被甩过去"的来源,所以转速要按比例下调。
//   帧率等比: 24 × 18/25 = 17.28
// 下沿仍受实测静摩擦下限 20 约束(见上面 CHASE_SPEED 那段),故托底取 20。
pub(crate) const IDLE_SPEED: i32 = 20;
// 抓取前盲转微调的速度。**别单独动它**:它是和 GRAB_TURN_MS 配成一对标定出来的
// ——"3 次 × 250ms"对应爪子偏心需要补的那个角度。只加速度不改时长,转过的角度按比例
// 变大,球就被顶到爪子旁边而不是正前方了。要提速得两个一起按同比例改。
pub(crate) const GRAB_TURN_SPEED: i32 = 18;
// 太近(≥ GRAB_AREA_MAX)时的后退速度。快一点只是退得更远些,退多了下一轮自己会再靠上来。
pub(crate) const BACKWARD_SPEED: i32 = 24;

pub fn install_signal_handlers() {
    unsafe {
        crate::linux::signal(crate::linux::SIGINT, signal_handler);
        crate::linux::signal(crate::linux::SIGTERM, signal_handler);
    }
}

pub fn watch_lag_disconnect() {
    // Handle SIGHUP on the motor thread's regular shutdown path as well.
    unsafe {
        crate::linux::signal(1, signal_handler);
    }
}

extern "C" fn signal_handler(_: i32) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::SeqCst)
}

fn defer_map_renew(robot: &RobotState, cfg: &config::Config) -> bool {
    if robot.bucket.is_active() {
        return matches!(
            robot.bucket.phase(),
            BucketPhase::Braking { .. }
                | BucketPhase::DepositRelease { .. }
                | BucketPhase::DepositHome { .. }
                | BucketPhase::Backoff { .. }
        ) || (matches!(robot.bucket.phase(), BucketPhase::Approaching)
            && robot
                .bucket
                .last_area()
                .is_some_and(|area| area >= cfg.bucket.area_brake * 0.55));
    }
    !matches!(robot.grab_phase, GrabPhase::Idle)
        || robot.gate.engaged
        || robot.gate.ema >= cfg.grab.grab_area * 0.6
        || robot.arm_pre_lowered_at.is_some()
}

fn image_age_ms(stamp: crate::frame_feed::Stamp, cfg: &config::Config) -> u64 {
    cfg.localization.frame_delay_ms
        + stamp.delivered.elapsed().as_millis() as u64
        + stamp
            .delivered
            .saturating_duration_since(stamp.requested)
            .as_millis() as u64
            / 2
}

fn poll_position(
    robot: &mut RobotState,
    motor: &mut Motor,
    cfg: &config::Config,
    force: bool,
) -> Option<(f32, i32)> {
    let now = Instant::now();
    if (!cfg.chassis.use_encoder_odom && !cfg.mapping())
        || !motor.encoder_poll_ready()
        || (!force
            && robot.spatial.last_poll.is_some_and(|time| {
                now.saturating_duration_since(time) < Duration::from_millis(30)
            }))
    {
        return None;
    }
    robot.spatial.last_poll = Some(now);
    let Ok(ticks) = motor.read_encoder() else {
        if cfg.mapping() && motor.encoder_disconnected() {
            robot.spatial.local.invalidate();
            robot.spatial.forget();
        }
        return None;
    };
    let time = motor.encoder_sample_time.unwrap_or(now);
    if cfg.mapping() {
        let defer = defer_map_renew(robot, cfg);
        robot
            .spatial
            .encoder_wheels_guarded(ticks, time, motor.commanded_wheels(), defer, cfg);
    }
    if cfg.chassis.use_encoder_odom || cfg.smart() {
        let (_, angle, sum) =
            robot
                .odom
                .update_timed(ticks.0, ticks.1, &cfg.chassis, cfg.motor.ppr, time);
        if cfg.smart() && robot.spatial.quality != crate::odometry::Quality::Lost {
            let local = robot.spatial.local.odom;
            robot.odom.x_mm = local.x_mm;
            robot.odom.y_mm = local.y_mm;
            robot.odom.theta_rad = local.theta_rad;
        }
        return Some((angle, sum));
    }
    None
}

fn apply_guidance(command: Guidance, motor: &mut Motor, cfg: &config::Config) -> bool {
    match command {
        Guidance::Legacy | Guidance::Search | Guidance::Visual(_) => return false,
        Guidance::Hold => motor.brake(),
        Guidance::Rotate(_) if !cfg.map_control() => motor.brake(),
        Guidance::Shift(_) | Guidance::Arc(_, _) if !cfg.smart() => motor.brake(),
        Guidance::Rotate(speed) => {
            let signed = if cfg.chassis.turn_reverse {
                -speed
            } else {
                speed
            };
            motor.drive(signed, -signed);
        }
        Guidance::Shift(speed) => motor.drive(speed, speed),
        Guidance::Arc(left, right) => {
            if cfg.chassis.turn_reverse {
                motor.drive(right, left);
            } else {
                motor.drive(left, right);
            }
        }
    }
    true
}

#[expect(
    clippy::too_many_arguments,
    reason = "Explicit vision inputs and device handles"
)]
fn guide_ball<'a>(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    detections: &'a [Detection],
    image_w: i32,
    image_h: i32,
    near: bool,
    now: Instant,
    prev_offset: &mut Option<i32>,
    cfg: &config::Config,
) -> (&'a [Detection], bool) {
    if !near && far_ball::waiting_for_ball(robot, detections, cfg) {
        robot.spatial.guidance = Guidance::Hold;
        robot.spatial.reason = "p2_ball_review";
        return (&[], false);
    }
    let command = if cfg.planner.carry_guard {
        let command = p3::ball_command(robot, motor, detections, near, now, cfg);
        if matches!(command, Guidance::Rotate(_) | Guidance::Hold) {
            if !near || robot.field_abort.is_some() || robot.spatial.reason == "p3_pickup_blocked" {
                field::retract(robot, arm, now, cfg);
                robot.track = BallTrack::default();
                robot.gate.reset();
                robot.prev_ema = None;
                robot.vel_pi.reset();
            }
            return (&[], apply_guidance(command, motor, cfg));
        }
        command
    } else {
        robot.spatial.control(Kind::Ball, near, now, cfg)
    };
    if cfg.p0_visual() && p0::visual_control(&mut robot.spatial, command) {
        if let Guidance::Rotate(speed) = command {
            if !detections.iter().any(|item| item.cls == 0) {
                robot.next_search_hint = Some(speed.signum());
            }
        }
        // field::filter has already removed balls inside buckets. Keep the visual
        // track, including its own lost-frame brake, across map ID/range changes.
        return (detections, false);
    }
    let selected = match command {
        Guidance::Visual(index) => detections.get(index).map(|item| item.bbox),
        _ => None,
    };
    let reset = robot
        .spatial
        .reset_visual_track(robot.track.last, selected, cfg);
    if reset && (!near || (!cfg.assist() && command != Guidance::Legacy)) {
        robot.pickup.reset_view();
        robot.track = BallTrack::default();
        robot.gate.reset();
        robot.prev_ema = None;
        robot.miss_count = 0;
        robot.last_steer_time = None;
        robot.search = BallSearch::default();
        robot.unsafe_range = false;
        robot.steer_phase = SteerPhase::Straight;
        *prev_offset = None;
    }
    if let Guidance::Visual(index) = command {
        let chosen = detections.get(index..=index).unwrap_or(&[]);
        if robot.spatial.plan.locked.is_none() {
            robot.spatial.watch_pick(Some(index));
        }
        if cfg.smart() {
            robot.track.last = None;
        } else if let Some(bbox) = selected {
            if !robot
                .track
                .accepts_single(bbox, image_w, image_h, cfg.grab.lost_grace_frames)
            {
                robot.track = BallTrack::default();
                robot.gate.reset();
                robot.prev_ema = None;
                robot.miss_count = 0;
                robot.last_steer_time = None;
                robot.unsafe_range = false;
                robot.steer_phase = SteerPhase::Straight;
                *prev_offset = None;
            }
        }
        return (chosen, false);
    }
    if command == Guidance::Search {
        return (&[], false);
    }
    // Field search applies the planner's signed speed after checking wheel feedback.
    if cfg.navigation.scan_speed > 0 && matches!(command, Guidance::Rotate(_)) {
        if let Guidance::Rotate(speed) = command {
            robot.next_search_hint = Some(speed.signum());
        }
        if near || robot.pickup.waiting(now) {
            return (&[], false);
        }
        robot.track = BallTrack::default();
        return (&[], false);
    }
    if command != Guidance::Legacy {
        if cfg.assist() {
            match command {
                Guidance::Rotate(speed) => {
                    robot.track = BallTrack::default();
                    robot.next_search_hint = Some(speed.signum());
                }
                Guidance::Hold if !near => {
                    robot.track = BallTrack::default();
                }
                _ => {}
            }
        }
        field::retract(robot, arm, now, cfg);
        robot.gate.reset();
        robot.prev_ema = None;
        robot.last_steer_time = None;
        robot.vel_pi.reset();
        return (detections, apply_guidance(command, motor, cfg));
    }
    (detections, false)
}

fn guide_bucket(
    robot: &mut RobotState,
    motor: &mut Motor,
    buckets: &[bucket::BucketResult],
    near: bool,
    now: Instant,
    cfg: &config::Config,
) -> bool {
    if cfg.map_control() && robot.pending_lift_verify.is_some() {
        let command = if robot.close_confirmed
            && !near
            && buckets.is_empty()
            && robot.spatial.local.quality(now, cfg) == crate::odometry::Quality::Good
            && robot.spatial.alignment == crate::odometry::Alignment::Ok
        {
            match robot.spatial.control(Kind::Bucket, false, now, cfg) {
                Guidance::Rotate(speed)
                    if robot.spatial.quality == crate::odometry::Quality::Good =>
                {
                    Guidance::Rotate(speed.clamp(-30, 30))
                }
                _ => Guidance::Hold,
            }
        } else {
            Guidance::Hold
        };
        robot.spatial.guidance = command;
        robot.spatial.reason = "lift_verify";
        apply_guidance(command, motor, cfg);
        return true;
    }
    let command = robot.spatial.control(Kind::Bucket, near, now, cfg);
    follow_bucket(robot, motor, buckets, near, command, now, cfg)
}

fn follow_bucket(
    robot: &mut RobotState,
    motor: &mut Motor,
    buckets: &[bucket::BucketResult],
    near: bool,
    mut command: Guidance,
    now: Instant,
    cfg: &config::Config,
) -> bool {
    if cfg.p0_visual() && p0::visual_control(&mut robot.spatial, command) {
        if let Guidance::Rotate(speed) = command {
            if buckets.is_empty() && matches!(robot.bucket.phase(), BucketPhase::Find) {
                robot.bucket.set_hint(speed);
            }
        }
        // No target substitution, no map confirmation shortcut. The existing
        // HSV/hybrid tracker verifies centering, consecutive frames and loss.
        return false;
    }
    let previous = robot.bucket.previous_result();
    if cfg.dual_bucket() && near {
        // At the rim we often cannot range the cropped component anymore.
        // Never let an unrelated red blob take over a final approach or release.
        if let Some(last) = previous.filter(|_| {
            matches!(
                command,
                Guidance::Legacy | Guidance::Visual(_) | Guidance::Search
            )
        }) {
            let mut matches = buckets.iter().enumerate().filter(|(_, item)| {
                item.w * 2 >= last.w
                    && item.w <= last.w * 2
                    && crate::detector::cal_iou(last.bounds(), item.bounds()) > 0.28
            });
            let first = matches.next().map(|(index, _)| index);
            command = match first.filter(|_| matches.next().is_none()) {
                Some(index) if command == Guidance::Visual(index) => command,
                Some(index) if command == Guidance::Legacy => Guidance::Visual(index),
                _ => Guidance::Search,
            };
            robot.spatial.guidance = command;
            if command == Guidance::Search {
                robot.spatial.reason = "pair_lost";
            }
        }
    }
    if cfg.navigation.scan_speed > 0 && matches!(command, Guidance::Rotate(_)) {
        if !motor.encoder_healthy()
            || !robot
                .spatial
                .local
                .odom
                .has_fresh_velocity(now, Duration::from_millis(125))
        {
            robot.action = "map_bucket_wait";
            motor.brake();
            return true;
        }
        robot.action = "map_bucket_turn";
    }
    let selected = match command {
        Guidance::Visual(index) => buckets.get(index).copied(),
        _ => None,
    };
    let reset = robot.spatial.reset_visual_track(
        previous.map(bucket::BucketResult::bounds),
        selected.map(bucket::BucketResult::bounds),
        cfg,
    );
    let interrupted = cfg.assist()
        && previous.is_some()
        && matches!(command, Guidance::Hold | Guidance::Rotate(_));
    if !near && (reset || interrupted) {
        let prev_hint = robot.bucket.search_sign();
        robot.bucket.start();
        if cfg.assist() {
            robot.bucket.set_hint(prev_hint);
        }
    }
    match command {
        Guidance::Legacy => {}
        Guidance::Search => robot.bucket.bind_frame(None),
        Guidance::Visual(_) => robot
            .bucket
            .bind_frame_confirmed(selected, cfg.smart() && robot.spatial.target.is_some()),
        Guidance::Hold
            if robot.spatial.reason == "frame_rejected"
                || !matches!(robot.bucket.phase(), BucketPhase::Braking { .. }) =>
        {
            return apply_guidance(command, motor, cfg);
        }
        _ if near && !matches!(robot.bucket.phase(), BucketPhase::Find) => {
            robot.bucket.bind_frame(None)
        }
        _ => {
            if cfg.assist() {
                if let Guidance::Rotate(speed) = command {
                    robot.bucket.set_hint(speed);
                }
            }
            return apply_guidance(command, motor, cfg);
        }
    }
    false
}

#[derive(Default)]
struct ObservationHealth {
    consecutive: u8,
    errors: u64,
}

impl ObservationHealth {
    fn sample<Reading>(
        &mut self,
        sequence: u64,
        result: std::io::Result<Reading>,
    ) -> std::io::Result<Option<Reading>> {
        use std::io::ErrorKind;
        match result {
            Ok(reading) => {
                self.consecutive = 0;
                Ok(Some(reading))
            }
            Err(error) => {
                self.consecutive = self.consecutive.saturating_add(1);
                self.errors += 1;
                eprintln!(
                    "[observe] frame={sequence} encoder_error={error} consecutive={} total={}",
                    self.consecutive, self.errors
                );
                if self.consecutive >= crate::motor::ENCODER_FAIL_LIMIT
                    || !matches!(
                        error.kind(),
                        ErrorKind::TimedOut
                            | ErrorKind::WouldBlock
                            | ErrorKind::Interrupted
                            | ErrorKind::InvalidData
                    )
                {
                    return Err(error);
                }
                Ok(None)
            }
        }
    }
}

pub(crate) trait ObservationLink {
    fn read(&mut self) -> std::io::Result<((i32, i32), Instant)>;

    fn frame(
        &mut self,
        _input: &Sightings<'_>,
        _spatial: &Spatial,
        _ticks: (i32, i32),
    ) -> std::io::Result<bool> {
        Ok(false)
    }
}

impl ObservationLink for crate::motor::EncoderReader {
    fn read(&mut self) -> std::io::Result<((i32, i32), Instant)> {
        self.read()
    }
}

pub fn observe_map(
    camera: UsbCamera,
    model: YoloModel,
    mut reader: crate::motor::EncoderReader,
    inference: InferenceConfig,
    frames: u64,
) -> Result<(), Box<dyn std::error::Error>> {
    observe_with(camera, model, &mut reader, inference, frames)
}

pub(crate) fn observe_with(
    mut camera: UsbCamera,
    mut model: YoloModel,
    reader: &mut impl ObservationLink,
    mut inference: InferenceConfig,
    frames: u64,
) -> Result<(), Box<dyn std::error::Error>> {
    let cfg = config::get();
    let mut trace = crate::race_trace::MapTrace::from_env()
        .ok_or("AKARS_MAP_TRACE needs a new writable file")?;
    let mut samples = crate::race_trace::FieldSamples::from_env()?;
    let kind = match std::env::var("AKARS_MAP_TARGET").as_deref() {
        Ok("bucket") => Kind::Bucket,
        Ok("ball") | Err(std::env::VarError::NotPresent) => Kind::Ball,
        _ => return Err("AKARS_MAP_TARGET must be ball or bucket".into()),
    };
    let hybrid = cfg.bucket.vision_mode.active(model.model_classes());
    let ball_conf = inference.confidence_threshold;
    if hybrid {
        inference.confidence_threshold = ball_conf.min(cfg.bucket.yolo_conf);
    }
    let mut vision = bucket::BucketVision::default();
    let mut buckets = Vec::with_capacity(crate::world_map::BUCKETS);
    let mut buffer = crate::camera::CameraFrame::default();
    let mut detections = Vec::with_capacity(64);
    let mut spatial = Spatial::default();
    let mut far = far_ball::Review::new(&cfg, &model);
    camera.prepare(&cfg.chassis)?;
    let mut health = ObservationHealth::default();
    let mut last_encoder = None;
    let clock = Instant::now();
    let history = Duration::from_millis(cfg.localization.frame_delay_ms);
    let mut first_encoder = None;
    while !stop_requested() {
        if let Some((ticks, time)) = health.sample(0, reader.read())? {
            spatial.encoder(ticks, time, false, &cfg);
            last_encoder = Some(time);
            let start = *first_encoder.get_or_insert(time);
            if time.saturating_duration_since(start) >= history {
                break;
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let mut valid = 0;
    let mut failures = 0;
    let mut ball_frames = 0;
    let mut bucket_frames = 0;
    let mut max_age_us = 0;
    let mut max_encoder_gap_us = 0;
    let mut phase = "observe";
    let mut fatal_error = None;
    for sequence in 1..=frames {
        if stop_requested() {
            break;
        }
        let requested = Instant::now();
        let view = camera.frame_view(&mut buffer)?;
        let stamp = crate::frame_feed::Stamp {
            sequence,
            requested,
            delivered: Instant::now(),
        };
        let reading = health.sample(sequence, reader.read());
        let mut timing = crate::race_trace::FrameTiming {
            capture_us: stamp.delivered.duration_since(requested).as_micros(),
            encoder_us: stamp.delivered.elapsed().as_micros(),
            ..Default::default()
        };
        let Ok(Some((ticks, time))) = reading else {
            let now = Instant::now();
            phase = "encoder_error";
            failures += 1;
            spatial.reject_frame(crate::odometry::Alignment::EncoderError, now, &cfg);
            spatial.reason = phase;
            if let Some(output) = &mut samples {
                timing.age_us = now.duration_since(stamp.delivered).as_micros();
                output.encoder_error(sequence, view.width as i32, view.height as i32, timing)?;
            }
            fatal_error = reading.err();
            if fatal_error.is_some() || sequence == frames {
                break;
            }
            trace.record(phase, &spatial, &cfg);
            continue;
        };
        phase = "observe";
        timing.encoder_at_us = time.saturating_duration_since(clock).as_micros();
        timing.midpoint_us =
            requested.saturating_duration_since(clock).as_micros() + timing.capture_us / 2;
        timing.encoder_gap_us = last_encoder
            .replace(time)
            .map_or(0, |last| time.saturating_duration_since(last).as_micros());
        spatial.encoder(ticks, time, false, &cfg);
        model.infer_timed_into(
            &view,
            inference,
            Some(&mut timing.inference),
            &mut detections,
        )?;
        if let Some(review) = &mut far {
            review.check(
                &mut model,
                &view,
                stamp,
                inference,
                &mut timing.inference,
                &mut detections,
                ball_conf,
                far_ball::Window::Observe,
            )?;
        }
        let bucket_start = Instant::now();
        let frame = bucket::FrameView {
            pixels: view.pixels,
            width: view.width as i32,
            height: view.height as i32,
            planar: crate::camera::PlanarFormat::I422,
        };
        vision.detect_all(frame, &cfg.bucket, &mut buckets);
        if hybrid {
            bucket::verify_components(&mut buckets, frame, &detections, None, &cfg.bucket);
        }
        let now = Instant::now();
        timing.bucket_us = now.duration_since(bucket_start).as_micros();
        timing.age_us = now.duration_since(stamp.delivered).as_micros();
        let input = Sightings {
            stamp,
            frame,
            balls: Some(&detections),
            buckets: Some(&buckets),
            ball_conf,
            carrying: false,
        };
        spatial.observe(input, now, &cfg);
        if let Some(output) = &mut samples {
            output.record(&input, ticks, &spatial, &cfg, timing)?;
        }
        let complete = reader.frame(&input, &spatial, ticks)?;
        spatial.decide(kind, false, now, &cfg);
        let balls = count_balls(&detections, ball_conf);
        ball_frames += usize::from(balls > 0);
        bucket_frames += usize::from(!buckets.is_empty());
        max_age_us = max_age_us.max(timing.age_us);
        max_encoder_gap_us = max_encoder_gap_us.max(timing.encoder_gap_us);
        if sequence < frames && !complete {
            trace.record("observe", &spatial, &cfg);
        }
        if spatial.quality == crate::odometry::Quality::Lost {
            failures += 1;
        } else {
            valid += 1;
        }
        if sequence == 1 || sequence.is_multiple_of(30) || sequence == frames {
            eprintln!(
                "[observe] frame={sequence} ticks={ticks:?} pose={:?} quality={:?} detections={} buckets={} mapped={} prediction={:?} balls={balls} alignment={:?} guidance={} reason={} age_us={} forward_us={} encoder_gap_us={}",
                spatial.local.odom.pose(),
                spatial.quality,
                detections.len(),
                buckets.len(),
                spatial.world.objects().count(),
                spatial.plan.locked,
                spatial.alignment,
                spatial.guidance,
                spatial.reason,
                timing.age_us,
                timing.inference.forward_us,
                timing.encoder_gap_us
            );
        }
        if complete {
            break;
        }
    }
    trace.finish(phase, &spatial, &cfg)?;
    if let Some(review) = far {
        review.finish();
    }
    eprintln!(
        "[observe-summary] ball_frames={ball_frames} bucket_frames={bucket_frames} max_age_us={max_age_us} max_encoder_gap_us={max_encoder_gap_us}"
    );
    eprintln!(
        "[observe] usable_frames={valid} skipped={failures} encoder_errors={} resets={}",
        health.errors, spatial.local.resets
    );
    if let Some(error) = fatal_error {
        return Err(error.into());
    }
    if valid == 0 {
        return Err("no usable pose-aligned frames".into());
    }
    if cfg.dual_bucket() && kind == Kind::Bucket {
        spatial.log_bucket_pair();
        match spatial.target {
            Some(target) if target.source.is_some() => {
                let angle = target.bearing_rad.to_degrees();
                let side = if angle > 2. {
                    "左侧"
                } else if angle < -2. {
                    "右侧"
                } else {
                    "正前方"
                };
                eprintln!(
                    "[p2] 末帧选中{side}红桶 #{}，距轮轴约 {:.0} cm，角度 {angle:+.1}°",
                    target.id,
                    target.distance_mm / 10.
                );
            }
            Some(_) => eprintln!("[p2] 末帧仅有记忆目标，需要转向后重新确认。"),
            None => eprintln!("[p2] 末帧未锁定可测距的红桶，原因 {}", spatial.reason),
        }
    }
    Ok(())
}

fn count_balls(detections: &[Detection], confidence: f32) -> usize {
    detections
        .iter()
        .filter(|item| item.cls == 0 && item.score >= confidence)
        .count()
}

fn control_sample(robot: &RobotState, motor: &Motor, cfg: &config::Config) -> ControlSample {
    let spatial = &robot.spatial;
    let odom = if cfg.mapping() {
        &spatial.local.odom
    } else {
        &robot.odom
    };
    ControlSample {
        state: phase_label(robot),
        grab_gate: robot.gate.engaged,
        quality: spatial.quality,
        alignment: spatial.alignment,
        guidance: spatial.guidance,
        reason: if cfg.mapping() {
            spatial.reason
        } else {
            "disabled"
        },
        target: spatial.target.map_or(0, |target| target.id),
        pwm: motor.last_sent_pwm(),
        ticks: motor.last_encoder_ticks,
        encoder_age_us: motor.encoder_sample_time.map(|at| at.elapsed().as_micros()),
        encoder_failures: motor.encoder_failures,
        encoder_timeouts: motor.encoder_timeouts,
        v_mm_s: odom.v_mm_s,
        omega_rad_s: odom.omega_rad_s,
        tracked_bucket_cx: robot.bucket.previous_result().map(|bucket| bucket.cx),
        tracked_bucket_area: robot.bucket.last_area(),
        ..Default::default()
    }
}

#[derive(Default)]
struct DepositCount(u32);

impl DepositCount {
    fn finished(&mut self, single: bool, limit: Option<u8>, elapsed: Duration) -> bool {
        self.0 = self.0.saturating_add(1);
        if single || limit.is_some() {
            eprintln!(
                "[hunt] deposit sequence complete count={} elapsed_ms={}",
                self.0,
                elapsed.as_millis()
            );
        }
        if single {
            eprintln!("[hunt] single deposit sequence complete, stopping");
            return true;
        }
        limit.is_some_and(|maximum| self.0 >= u32::from(maximum))
    }
}

pub fn run_tennis_hunter(
    mut camera: UsbCamera,
    mut model: YoloModel,
    mut motor: Motor,
    mut arm: Arm,
    config: RobotConfig,
) {
    let mut robot = RobotState {
        ball_conf: config.inference.confidence_threshold,
        ..Default::default()
    };
    let classes = model.model_classes();
    let has_bucket = classes.is_some_and(|count| count >= 2);
    let bucket_cfg = config::get().bucket;
    let hybrid_bucket = bucket_cfg.vision_mode.active(classes);
    let mut inference = config.inference;
    if hybrid_bucket {
        inference.confidence_threshold = inference.confidence_threshold.min(bucket_cfg.yolo_conf);
    }
    eprintln!(
        "[bucket] classes={classes:?} vision={}",
        bucket_cfg.vision_mode.description(classes)
    );
    // 上一帧看到的居中偏差(像素)。预测刹车要用"两帧之间偏差缩了多少"当作一帧转动的
    // 行程量,所以它必须逐帧穿过主循环;上一帧没看到球时是 None,刹车自动让位给纯比例。
    let mut prev_offset: Option<i32> = None;
    let mut total_time = Duration::ZERO;
    let mut trace = crate::race_trace::Trace::from_env();
    let mut frame_count = 0u64;
    let mut frame_idx = 0u64;
    let (model_w, model_h) = model.input_dimensions();
    if model_w <= 0 || model_h <= 0 {
        eprintln!("[camera] invalid model input size: {}x{}", model_w, model_h);
        motor.standby();
        return;
    }
    eprintln!("[tpu] {}", model.summary());
    let hunter_start = Instant::now();
    let boot_origin = config.boot_start.unwrap_or(hunter_start);
    let mut deposits = DepositCount::default();
    let mut race = race::Race::default();
    let chassis = config::get().chassis;
    let prepare_start = Instant::now();
    let mut warmup_failures = 0u32;
    while let Err(err) = camera.prepare(&chassis) {
        motor.brake();
        warmup_failures = warmup_failures.saturating_add(1);
        if warmup_failures.is_power_of_two() {
            eprintln!("[camera] warmup failed: {err}");
        }
        if !config::get().race_recovery || stop_requested() {
            return;
        }
        sleep_us(300_000);
    }
    let prepare_ms = prepare_start.elapsed().as_secs_f64() * 1000.0;
    let mut frame = crate::camera::CameraFrame::default();
    let mut vision = bucket::BucketVision::default();
    let mut buckets = Vec::with_capacity(crate::world_map::BUCKETS);
    let mut map_trace = crate::race_trace::MapTrace::from_env();
    let initial = config::get();
    robot
        .mission
        .configure_court(&initial, config.stop_after_deposits);
    match p0::Trial::open(&initial, config.stop_after_deposits) {
        Ok(trial) => motor.p0_trial = trial,
        Err(error) => {
            eprintln!("[p0] trial rejected {error}");
            motor.standby();
            return;
        }
    }
    if initial.p0_visual() {
        eprintln!("[p0] brake=visual map=direction_only");
    }
    let mut far = far_ball::Review::new(&initial, &model);
    robot.p0_review = far.is_some();
    if motor.p0_trial.is_some() && initial.chassis.chase_speed_far >= 80 && !robot.p0_review {
        eprintln!("[p0] high-speed trial requires 384x224 far-ball review");
        motor.standby();
        return;
    }
    #[cfg(feature = "imaging")]
    let mut evidence = field::Evidence::from_env();
    if initial.mapping() {
        if initial.planner.carry_guard {
            eprintln!(
                "[p3] carry_guard=on detour={} clearance_mm={} yolo=every_frame",
                initial.planner.carry_detour, initial.planner.clearance_mm
            );
        }
        if initial.dual_bucket() {
            eprintln!(
                "[p2] red_buckets={} balls={:?} buckets={:?} limit={:?}",
                initial.world_map.max_buckets,
                initial.planner.ball_strategy,
                initial.planner.bucket_strategy,
                config.stop_after_deposits,
            );
        }
        eprintln!(
            "[map] enabled observe_only={} calibrated={} control={} assist_only={} strategy={:?}",
            initial.world_map.observe_only,
            initial.camera.calibrated && initial.localization.calibrated,
            initial.map_control(),
            initial.assist(),
            initial.planner.ball_strategy
        );
        poll_position(&mut robot, &mut motor, &initial, true);
    }
    let mut detections: Vec<Detection> = Vec::with_capacity(64);
    let mut p3_raw = Vec::<Detection>::new();

    let feed_start = Instant::now();
    let mapped = camera.mapped();
    let mode = if chassis.latest_frame && !mapped {
        crate::frame_feed::Latest::open(camera).map(|feed| (Some(feed), None))
    } else {
        crate::frame_feed::Requested::open(camera).map(|feed| (None, Some(feed)))
    };
    let (latest, mut requested) = match mode {
        Ok(feeds) => feeds,
        Err(err) => {
            motor.brake();
            eprintln!("[camera] thread start failed: {err}");
            if !initial.race_recovery {
                return;
            }
            let Some(feed) = race::reopen_camera(&config.camera_device, &initial) else {
                return;
            };
            (None, Some(feed))
        }
    };
    let feed_ms = feed_start.elapsed().as_secs_f64() * 1000.0;
    let mut first_frame_at: Option<Instant> = None;
    let mut first_infer_at: Option<Instant> = None;
    eprintln!(
        "[hunt] latest_frame={} async_tpu={} mmap={} capture_deadline_ms={}",
        latest.is_some(),
        chassis.async_tpu,
        mapped,
        crate::frame_feed::CONTROL_WAIT.as_millis()
    );
    let grab = config::get().grab;
    eprintln!(
        "[hunt] far={} near={} sweep_ms={} grab={:.3}..{:.3} aim={} width_range={} blind_turns={} bucket={} settled_width_px={}",
        chassis.chase_speed_far, chassis.chase_speed_near, chassis.explore_sweep_ms,
        grab.grab_area, grab.grab_area_max, grab.grab_offset_px, grab.clip_width_ranging,
        grab.grab_turn_count, bucket_enabled(), grab.settled_width_px
    );
    let mut fresh_after = Instant::now();
    let mut first_inference = true;
    let mut capture_failures = 0u64;
    let mut inference_failures = 0u64;
    let mut stale_frames = 0u64;
    let mut recent_bucket: Option<(Instant, i32)> = None;
    let mut previous_sequence = 0u64;

    if stop_requested() {
        motor.standby();
        eprintln!("[hunt] stopped before arm initialization");
        return;
    }
    if !config.arm_pre_homed {
        arm.grab_pos();
    }

    let loop_start = Instant::now();
    if let Some(t) = &mut motor.p0_trial {
        t.start = loop_start;
    }
    let mut phase = phase_label(&robot);
    let mut phase_start = loop_start;
    let mut exit_reason = "stop_requested";
    let mut capture_errors = 0u64;
    let mut inference_errors = 0u64;
    let mut stale_brakes = 0u64;
    let mut logs_capped = false;
    let mut log_check = loop_start;
    eprintln!("[hunt] waiting for first frame");
    // 一直跑到收到 SIGINT/SIGTERM 为止:调用方传入的帧数上限不再生效。
    while !stop_requested() {
        motor.trace_frame(None);
        if initial.race_recovery {
            if log_check.elapsed() >= Duration::from_secs(5) {
                race::cap_log(deposits.0);
                log_check = Instant::now();
            }
            if !logs_capped && loop_start.elapsed() >= Duration::from_secs(300) {
                // Offline mode has no overall deadline. Bound the two high-rate
                // traces so they cannot grow for the rest of a long search.
                trace = None;
                map_trace = None;
                logs_capped = true;
                eprintln!("[race] CSV recording complete, continuing hunt");
            }
            if race.complete(&robot, &motor, Instant::now(), &initial) {
                exit_reason = "goal_and_clear_sweep";
                break;
            }
            if race.recovering(&mut robot, &mut motor, &mut arm, &initial) {
                prev_offset = None;
                recent_bucket = None;
                fresh_after = Instant::now();
                sleep_us(25_000);
                continue;
            }
        }
        if let Some(reason) = robot.field_abort {
            motor.brake();
            exit_reason = reason;
            eprintln!("[hunt] stopping reason={reason}");
            break;
        }
        frame_idx += 1;
        let cfg = config::get();
        let current = phase_label(&robot);
        if current != phase {
            let now = Instant::now();
            eprintln!(
                "[phase] elapsed_ms={} seq={previous_sequence} from={phase} to={current} duration_ms={} ticks={:?} pwm={:?}",
                now.duration_since(loop_start).as_millis(),
                now.duration_since(phase_start).as_millis(),
                motor.last_encoder_ticks,
                motor.last_sent_pwm()
            );
            phase_start = now;
            phase = current;
        }

        if cfg.mapping()
            && (robot.bucket.is_active() && !robot.bucket.needs_vision()
                || !robot.bucket.is_active() && !grab_phase_needs_vision(robot.grab_phase))
        {
            poll_position(&mut robot, &mut motor, &cfg, false);
            if let Some(trace) = &mut map_trace {
                trace.record(phase_label(&robot), &robot.spatial, &cfg);
            }
        }

        // ── 1) 纯定时机械臂阶段 (Lowering/Clamping/Lifting/Closing/Releasing/Homing):
        // 不跑 YOLO 推理。有线实测仅在静止且仍有时间余量时采集阶段照片。
        // latest_frame 模式可在抓/抬阶段非阻塞地做查表桶扫描。
        if !robot.bucket.is_active() && !grab_phase_needs_vision(robot.grab_phase) {
            #[cfg(feature = "imaging")]
            if !cfg.race_recovery && cfg.grab.settled_pickup && !motor.is_commanding_motion() {
                if let Some(camera) = requested.as_mut() {
                    evidence.grip_phase(camera, &mut frame, frame_idx, robot.grab_phase, &cfg.arm);
                    if camera.failed() {
                        motor.brake();
                        capture_errors += 1;
                        exit_reason = "capture_deadline";
                        eprintln!("[hunt] stopping reason={exit_reason} phase=grip");
                        break;
                    }
                    if stop_requested() {
                        break;
                    }
                }
            }
            let interval = cfg.bucket.hint_interval_frames as u64;
            if !hybrid_bucket
                && interval > 0
                && frame_idx.is_multiple_of(interval)
                && matches!(
                    robot.grab_phase,
                    GrabPhase::Lowering { .. }
                        | GrabPhase::Clamping { .. }
                        | GrabPhase::Lifting { .. }
                )
            {
                if let Some(feed) = &latest {
                    if let Ok(stamp) =
                        feed.receive(&mut frame, fresh_after, Duration::from_millis(12))
                    {
                        previous_sequence = stamp.sequence;
                        if cfg.mapping() {
                            let view = bucket::FrameView {
                                pixels: &frame.pixels,
                                width: frame.width as i32,
                                height: frame.height as i32,
                                planar: crate::camera::PlanarFormat::I422,
                            };
                            vision.detect_all(view, &cfg.bucket, &mut buckets);
                            robot.spatial.observe(
                                Sightings {
                                    stamp,
                                    frame: view,
                                    balls: None,
                                    buckets: Some(&buckets),
                                    ball_conf: robot.ball_conf,
                                    carrying: false,
                                },
                                Instant::now(),
                                &cfg,
                            );
                        }
                        if let Some(target) = vision
                            .detect(
                                &frame.pixels,
                                frame.width as i32,
                                frame.height as i32,
                                crate::camera::PlanarFormat::I422,
                                cfg.bucket.min_area_fullres,
                                None,
                            )
                            .filter(|_| !hybrid_bucket)
                        {
                            recent_bucket = Some((
                                Instant::now(),
                                (target.cx - frame.width as i32 / 2).signum(),
                            ));
                        }
                    }
                }
            }
            let was_bucket = robot.bucket.is_active();
            advance_grab(&mut robot, &mut motor, &mut arm, bucket_enabled());
            if !was_bucket && robot.bucket.is_active() {
                apply_bucket_start_hint(&mut robot, &mut recent_bucket, &motor);
            }
            if std::mem::take(&mut robot.needs_fresh_capture) {
                recent_bucket = None;
                prev_offset = None;
                fresh_after = Instant::now();
            }
            sleep_us(8_000);
            continue;
        }

        // ── 2) 桶流程纯定时尾部 (DepositRelease/DepositHome/Backoff):
        // P3 samples the scene with drive braked at release and during retreat.
        if robot.bucket.is_active() && !robot.bucket.needs_vision() {
            let mut now = Instant::now();
            poll_pending_lift_verify(&mut robot, &mut motor, &mut arm, now, &cfg);
            if std::mem::take(&mut robot.needs_fresh_capture) {
                recent_bucket = None;
                prev_offset = None;
                fresh_after = Instant::now();
            }
            if !robot.bucket.is_active() {
                robot.deposit_backoff_origin = None;
                continue;
            }
            if cfg.race_recovery && race.release_pending(robot.bucket.phase(), &mut arm, now, &cfg)
            {
                motor.standby();
                sleep_us(25_000);
                continue;
            }
            if cfg.planner.carry_guard {
                let pose = robot.spatial.local.odom.pose();
                let distance = robot
                    .deposit_backoff_origin
                    .map_or(0., |(origin, _)| origin.backed_mm(pose.position));
                if let Some(label) =
                    robot
                        .mission
                        .exit_view(robot.bucket.phase(), distance, now, &cfg)
                {
                    motor.brake();
                    if let Some(camera) = requested.as_mut() {
                        frame_idx = frame_idx.saturating_add(1);
                        let start = Instant::now();
                        let read = camera.capture(&mut frame, start).map(|delivered| {
                            crate::frame_feed::Stamp {
                                sequence: frame_idx,
                                requested: start,
                                delivered,
                            }
                        });
                        let stamp = match check_capture_deadline(&mut motor, start, read) {
                            Ok(stamp) => {
                                capture_failures = 0;
                                stamp
                            }
                            Err(err) if cfg.race_recovery => {
                                capture_errors += 1;
                                capture_failures += 1;
                                race.vision_error(&mut robot);
                                robot.mission.retry_exit_view();
                                if !race::recover_camera(
                                    &mut requested,
                                    &config.camera_device,
                                    &cfg,
                                    &err,
                                    capture_failures,
                                ) {
                                    break;
                                }
                                fresh_after = Instant::now();
                                sleep_us(15_000);
                                continue;
                            }
                            Err(_) => {
                                exit_reason = "p3_exit_capture";
                                break;
                            }
                        };
                        let frame = frame.view();
                        let view = bucket::FrameView {
                            pixels: frame.pixels,
                            width: frame.width as i32,
                            height: frame.height as i32,
                            planar: crate::camera::PlanarFormat::I422,
                        };
                        let mut params = inference;
                        params.confidence_threshold =
                            params.confidence_threshold.min(field::HINT_CONF);
                        if let Err(e) =
                            model.infer_timed_into(&frame, params, None, &mut detections)
                        {
                            eprintln!("[p3-exit] phase={label} inference_error={e}");
                            if cfg.race_recovery {
                                inference_errors += 1;
                                race.vision_error(&mut robot);
                                robot.mission.retry_exit_view();
                                sleep_us(15_000);
                                continue;
                            }
                            exit_reason = "p3_exit_inference";
                            break;
                        }
                        vision.detect_all(view, &cfg.bucket, &mut buckets);
                        poll_position(&mut robot, &mut motor, &cfg, true);
                        robot.mission.screen_reds(
                            &robot.spatial,
                            stamp,
                            view.width,
                            view.height,
                            &mut buckets,
                            &cfg,
                        );
                        let at = Instant::now();
                        if !Spatial::expired(stamp, at) {
                            let sightings = Sightings {
                                stamp,
                                frame: view,
                                balls: Some(&detections),
                                buckets: Some(&buckets),
                                ball_conf: robot.ball_conf,
                                carrying: false,
                            };
                            robot.spatial.observe(sightings, at, &cfg);
                            robot.mission.observe(
                                &mut robot.spatial,
                                sightings,
                                &detections,
                                at,
                                &cfg,
                            );
                            #[cfg(feature = "imaging")]
                            evidence.p3(&frame, frame_idx, Some(label));
                            eprintln!("[p3-exit] seq={frame_idx} phase={label} backed_mm={distance:.1} quality={:?} alignment={:?}", robot.spatial.quality, robot.spatial.alignment);
                        } else {
                            eprintln!("[p3-quality] seq={frame_idx} reason=exit_stale_image");
                            if cfg.race_recovery {
                                stale_brakes += 1;
                                robot.mission.retry_exit_view();
                                continue;
                            }
                        }
                        previous_sequence = frame_idx;
                        fresh_after = Instant::now();
                        now = Instant::now();
                        if robot.bucket.is_in_backoff() && !Spatial::expired(stamp, now) {
                            let pause = robot.mission.retreat_captured(stamp, now);
                            robot.bucket.pause_backoff(pause);
                        }
                    }
                }
            }
            let mut exit_wheels = None;
            let backed_mm =
                if cfg.map_control() && cfg.planner.smart_exit && robot.bucket.is_in_backoff() {
                    let local = &robot.spatial.local;
                    let pose = local.odom.pose();
                    let resets = local.resets;
                    let (origin, epoch) =
                        *robot.deposit_backoff_origin.get_or_insert((pose, resets));
                    if cfg.race_recovery && cfg.planner.carry_guard && epoch != resets {
                        motor.brake();
                        exit_reason = "p3_exit_origin_lost";
                        break;
                    }
                    let distance = origin.backed_mm(pose.position);
                    let BucketPhase::Backoff { until } = robot.bucket.phase() else {
                        unreachable!()
                    };
                    let elapsed = Duration::from_millis(cfg.bucket.deposit_backoff_ms)
                        .saturating_sub(until.saturating_duration_since(now));
                    let reversing = now < until && distance < cfg.bucket.deposit_backoff_dist_mm;
                    let command = if !motor.encoder_healthy() || epoch != resets {
                        ExitCommand::FeedbackLost
                    } else if cfg.race_recovery && cfg.planner.carry_guard {
                        race.guarded_exit(&mut robot, distance, elapsed, now, &cfg)
                    } else if cfg.planner.carry_guard
                        && reversing
                        && !robot
                            .mission
                            .retreat_clear(&robot.spatial, distance, now, &cfg)
                    {
                        ExitCommand::Blocked
                    } else {
                        robot.spatial.exit_command(distance, elapsed, now, &cfg)
                    };
                    if cfg.race_recovery
                        && cfg.planner.carry_guard
                        && command == ExitCommand::Blocked
                        && (distance >= cfg.bucket.deposit_backoff_dist_mm
                            || (race.short_exit(&cfg) && distance >= cfg.planner.exit_straight_mm))
                    {
                        motor.brake();
                        exit_reason = "p3_exit_no_clear_pivot";
                        break;
                    }
                    match command {
                        ExitCommand::Straight => {}
                        ExitCommand::Arc(left, right) => exit_wheels = Some((left, right)),
                        reason => {
                            motor.brake();
                            if cfg.race_recovery {
                                robot.field_abort = Some(match reason {
                                    _ if robot.spatial.local.last_reset
                                        == crate::odometry::ResetCause::WheelStall
                                        && epoch != resets =>
                                    {
                                        "retreat_stalled"
                                    }
                                    ExitCommand::Blocked => "retreat_blocked",
                                    ExitCommand::InsufficientDistance => "retreat_short",
                                    _ => "retreat_feedback_lost",
                                });
                                continue;
                            }
                            eprintln!(
                                "[hunt] retreat aborted, reason={reason:?} backed_mm={distance:.1}"
                            );
                            exit_reason = "retreat_aborted";
                            break;
                        }
                    }
                    Some(distance)
                } else if robot.bucket.is_in_backoff()
                    && (cfg.chassis.use_encoder_odom || cfg.smart())
                    && cfg.bucket.deposit_backoff_dist_mm > 0.0
                {
                    poll_position(&mut robot, &mut motor, &cfg, !cfg.mapping());
                    if pose_trusted(&robot, &motor, &cfg) {
                        let (origin, _) = *robot
                            .deposit_backoff_origin
                            .get_or_insert((robot.odom.pose(), 0));
                        Some(robot.odom.pose().position.distance(origin.position))
                    } else {
                        None
                    }
                } else {
                    if !cfg.race_recovery || !cfg.planner.carry_guard {
                        robot.deposit_backoff_origin = None;
                    }
                    None
                };
            robot.bucket.set_exit_wheels(exit_wheels);
            let outcome = robot
                .bucket
                .step_timed_with_distance(&mut motor, &mut arm, now, backed_mm);
            if outcome == BucketOutcome::Finished {
                let goal = deposits.finished(
                    cfg.bucket.stop_after_deposit,
                    config.stop_after_deposits,
                    boot_origin.elapsed(),
                );
                if cfg.race_recovery {
                    race.after_deposit(goal, robot.spatial.local.resets);
                } else if goal {
                    exit_reason = "deposit_limit";
                    break;
                }
                poll_position(&mut robot, &mut motor, &cfg, true);
                robot.deposit_backoff_origin = None;
                prev_offset = None;
                recent_bucket = None;
                fresh_after = Instant::now();
                reset_after_bucket(&mut robot, &motor, Instant::now(), &cfg);
            }
            sleep_us(8_000);
            continue;
        }

        let capture_start = Instant::now();
        let read = if let Some(feed) = &latest {
            feed.receive(&mut frame, fresh_after, crate::frame_feed::CONTROL_WAIT)
        } else {
            requested
                .as_mut()
                .unwrap()
                .capture(&mut frame, capture_start)
                .map(|delivered| crate::frame_feed::Stamp {
                    sequence: frame_idx,
                    requested: capture_start,
                    delivered,
                })
        };
        let read = check_capture_deadline(&mut motor, capture_start, read);
        let (stamp, frame) = match read {
            Ok(stamp) => (stamp, frame.view()),
            Err(err) => {
                let elapsed_us = capture_start.elapsed().as_micros() as i64;
                let fatal = matches!(
                    err.kind(),
                    std::io::ErrorKind::TimedOut | std::io::ErrorKind::BrokenPipe
                );
                let reason = if fatal {
                    "capture_deadline"
                } else {
                    "camera_error"
                };
                on_frame_error(&mut robot, &mut motor, &mut arm);
                prev_offset = None;
                if let Some(trace) = &mut trace {
                    trace.sample(ControlSample {
                        sequence: previous_sequence.saturating_add(1),
                        state: "camera_error",
                        capture_us: elapsed_us,
                        reason,
                        guidance: Guidance::Hold,
                        target: 0,
                        ..control_sample(&robot, &motor, &cfg)
                    });
                }
                capture_errors += 1;
                if cfg.race_recovery {
                    race.vision_error(&mut robot);
                    capture_failures += 1;
                    if !race::recover_camera(
                        &mut requested,
                        &config.camera_device,
                        &cfg,
                        &err,
                        capture_failures,
                    ) {
                        break;
                    }
                    fresh_after = Instant::now();
                    sleep_us(15_000);
                    continue;
                }
                if fatal {
                    exit_reason = reason;
                    eprintln!("[hunt] stopping reason={reason} after_seq={previous_sequence} elapsed_us={elapsed_us} error={err}");
                    break;
                }
                capture_failures += 1;
                if capture_failures == 1 || capture_failures.is_multiple_of(30) {
                    eprintln!("[camera] frame failed: {err} consecutive={capture_failures}");
                }
                sleep_us(15_000);
                continue;
            }
        };
        if stop_requested() {
            break;
        }
        capture_failures = 0;
        motor.trace_frame(Some(stamp));
        let dropped = stamp
            .sequence
            .saturating_sub(previous_sequence)
            .saturating_sub(1);
        let capture_us = capture_start.elapsed().as_micros() as i64;
        if previous_sequence == 0 {
            first_frame_at = Some(Instant::now());
            eprintln!(
                "[hunt] first frame seq={} capture_us={capture_us}",
                stamp.sequence
            );
        }
        previous_sequence = stamp.sequence;
        let timing_enabled = trace.is_some();
        let mut record_failure = |state: &'static str, robot: &RobotState, motor: &Motor| {
            if let Some(trace) = &mut trace {
                trace.sample(ControlSample {
                    sequence: stamp.sequence,
                    state,
                    reason: state,
                    guidance: Guidance::Hold,
                    target: 0,
                    stop_confirmed: (state == "stop_unconfirmed").then_some(false),
                    capture_us,
                    age_us: stamp.delivered.elapsed().as_micros(),
                    ..control_sample(robot, motor, &cfg)
                });
            }
        };
        let log_frame = servo_log() || frame_idx == 1 || frame_idx.is_multiple_of(30);
        robot.enc_poll_div = robot.enc_poll_div.wrapping_add(1);

        // ── 3) Find / Approaching / Braking. P3 always needs a fresh ball frame.
        if robot.bucket.is_active() {
            #[cfg(feature = "imaging")]
            evidence.observe(&frame, stamp.sequence, &robot);
            let now = Instant::now();
            poll_pending_lift_verify(&mut robot, &mut motor, &mut arm, now, &cfg);
            if std::mem::take(&mut robot.needs_fresh_capture) {
                recent_bucket = None;
                fresh_after = Instant::now();
                prev_offset = None;
                continue;
            }
            if !robot.bucket.is_active() {
                prev_offset = None;
                continue;
            }
            if cfg.grab.settled_pickup {
                if !field::carry(&mut robot, &mut motor, &mut arm, Instant::now(), &cfg) {
                    #[cfg(feature = "imaging")]
                    evidence.transport(&frame, stamp.sequence, robot.action);
                    record_failure(robot.action, &robot, &motor);
                    prev_offset = None;
                    recent_bucket = None;
                    fresh_after = Instant::now();
                    robot.needs_fresh_capture = false;
                    continue;
                }
            } else {
                poll_transport_drop_verify(&mut robot, &mut motor, &mut arm, Instant::now(), &cfg);
            }
            if std::mem::take(&mut robot.needs_fresh_capture) {
                recent_bucket = None;
                fresh_after = Instant::now();
                prev_offset = None;
                continue;
            }
            let control_start = Instant::now();
            let prev_phase = robot.bucket.phase();
            let moving = motor.is_commanding_motion();
            let bucket_yolo = robot.bucket.needs_yolo(&cfg.bucket, has_bucket);
            let extra = cfg.map_control()
                && robot.spatial.allow_extra_inference(stamp.sequence, &cfg)
                && matches!(prev_phase, BucketPhase::Find | BucketPhase::Approaching)
                && !robot
                    .bucket
                    .last_area()
                    .is_some_and(|area| area >= cfg.bucket.area_brake);
            let run_yolo = cfg.planner.carry_guard || bucket_yolo || extra || race.needs_view();
            let mut inference = inference;
            if cfg.planner.carry_guard {
                inference.confidence_threshold =
                    inference.confidence_threshold.min(field::HINT_CONF);
            }
            let job = if run_yolo && cfg.chassis.async_tpu {
                Some(model.start_forward_async(&frame))
            } else {
                None
            };
            let tick_sum = if (cfg.chassis.use_encoder_odom || cfg.mapping())
                && motor.encoder_poll_ready()
                && (cfg.mapping()
                    || matches!(prev_phase, BucketPhase::Braking { .. })
                    || (matches!(prev_phase, BucketPhase::Approaching)
                        && cfg.bucket.instant_stop_release
                        && robot
                            .bucket
                            .last_area()
                            .is_some_and(|area| area >= cfg.bucket.area_brake))
                    || (matches!(prev_phase, BucketPhase::Find) && cfg.bucket.prior_turn_deg > 0.0)
                    || robot.enc_poll_div.is_multiple_of(2))
            {
                poll_position(&mut robot, &mut motor, &cfg, true).map(|sample| sample.1)
            } else {
                None
            };
            let view = bucket::FrameView {
                pixels: frame.pixels,
                width: frame.width as i32,
                height: frame.height as i32,
                planar: crate::camera::PlanarFormat::I422,
            };
            let mut bucket_timing = InferTiming::default();
            let candidate = if run_yolo {
                let timing = timing_enabled.then_some(&mut bucket_timing);
                let result = match job {
                    Some(Ok(job)) => {
                        thread::yield_now();
                        model.wait_forward_async_into(job, inference, timing, &mut detections)
                    }
                    Some(Err(error)) => Err(error),
                    None => model.infer_timed_into(&frame, inference, timing, &mut detections),
                };
                if let Err(error) = result {
                    on_frame_error(&mut robot, &mut motor, &mut arm);
                    prev_offset = None;
                    inference_errors += 1;
                    race.vision_error(&mut robot);
                    record_failure("bucket_inference_error", &robot, &motor);
                    eprintln!("[bucket] inference failed: {error}");
                    continue;
                }
                robot.spatial.inference_ms = control_start.elapsed().as_millis() as u64;
                bucket::verified_yolo_bucket(
                    view,
                    &detections,
                    robot.bucket.previous_result(),
                    &cfg.bucket,
                )
            } else {
                None
            };
            let mut guided = false;
            if cfg.mapping() {
                vision.detect_all(view, &cfg.bucket, &mut buckets);
                if bucket_yolo {
                    bucket::verify_components(
                        &mut buckets,
                        view,
                        &detections,
                        robot.bucket.previous_result(),
                        &cfg.bucket,
                    );
                }
                robot.mission.screen_reds(
                    &robot.spatial,
                    stamp,
                    view.width,
                    view.height,
                    &mut buckets,
                    &cfg,
                );
                let poll_now = Instant::now();
                if cfg.map_control() && Spatial::expired(stamp, poll_now) {
                    race.vision_error(&mut robot);
                    brake_stale_frame(&mut robot, &mut motor, &mut arm, &mut map_trace, &cfg);
                    stale_brakes += 1;
                    record_failure("stale_frame", &robot, &motor);
                    prev_offset = None;
                    continue;
                }
                let sightings = Sightings {
                    stamp,
                    frame: view,
                    balls: run_yolo.then_some(detections.as_slice()),
                    buckets: Some(&buckets),
                    ball_conf: robot.ball_conf,
                    carrying: true,
                };
                robot.spatial.observe(sightings, poll_now, &cfg);
                if race.needs_view() && cfg.planner.carry_guard {
                    robot.mission.observe(
                        &mut robot.spatial,
                        sightings,
                        &detections,
                        poll_now,
                        &cfg,
                    );
                }
                if race.needs_view()
                    && race.check_shift(
                        &mut robot,
                        &mut motor,
                        &cfg,
                        stamp,
                        !buckets.is_empty() || detections.iter().any(|item| item.cls == 0),
                    )
                {
                    continue;
                }
                let near = robot.spatial.continue_bucket(
                    robot.bucket.previous_result(),
                    &buckets,
                    view,
                    matches!(prev_phase, BucketPhase::Braking { .. }),
                    poll_now,
                    &cfg,
                );
                guided = if cfg.planner.carry_guard {
                    let guided = p3::guide(&mut robot, &mut motor, sightings, near, &cfg);
                    #[cfg(feature = "imaging")]
                    evidence.p3(&frame, stamp.sequence, robot.mission.photo.take());
                    guided
                } else {
                    guide_bucket(&mut robot, &mut motor, &buckets, near, poll_now, &cfg)
                };
            }
            let poll_now = Instant::now();
            let healthy = usable_pose(&robot, &motor, &cfg, poll_now);
            let pose_ok = pose_trusted(&robot, &motor, &cfg);
            let stopped = if cfg.assist() {
                bucket_stop_confirmed(
                    prev_phase,
                    &robot.spatial.local.odom,
                    motor.encoder_healthy(),
                    &cfg,
                    poll_now,
                )
            } else {
                bucket_stop_confirmed(prev_phase, &robot.odom, healthy, &cfg, poll_now)
            };
            robot.visual_age_ms = image_age_ms(stamp, &cfg);
            let outcome = if guided {
                BucketOutcome::Busy
            } else {
                let feedback = if motor.encoder_healthy() && cfg.bucket.predictive_approach {
                    let odom = if cfg.assist() {
                        &robot.spatial.local.odom
                    } else {
                        &robot.odom
                    };
                    bucket::ApproachFeedback::fresh(odom, poll_now, robot.visual_age_ms, &cfg)
                } else {
                    None
                };
                robot.bucket.set_approach_feedback(feedback);
                robot.bucket.step_with_hybrid(
                    view,
                    &mut motor,
                    &mut arm,
                    poll_now,
                    &mut vision,
                    &cfg.bucket,
                    has_bucket,
                    candidate,
                    stopped,
                    pose_ok.then_some(robot.odom.theta_rad),
                )
            };
            if motor.p0_trial.is_some() {
                p0::record_bucket(&mut motor, &robot, prev_phase, guided);
            }
            if outcome == BucketOutcome::StopUnconfirmed {
                record_failure("stop_unconfirmed", &robot, &motor);
                if cfg.race_recovery {
                    robot.field_abort = Some("stop_unconfirmed");
                    continue;
                }
                exit_reason = "stop_unconfirmed";
                eprintln!(
                    "[hunt] deposit aborted, no confirmed stop at bucket in {} ms",
                    cfg.bucket.stop_confirm_timeout_ms
                );
                break;
            }
            if cfg.mapping()
                && !matches!(prev_phase, BucketPhase::DepositRelease { .. })
                && matches!(robot.bucket.phase(), BucketPhase::DepositRelease { .. })
            {
                if cfg.planner.carry_guard {
                    robot
                        .mission
                        .release(&robot.spatial, stopped, poll_now, &cfg);
                }
                robot.spatial.release_at(poll_now, stopped, &cfg);
                if cfg.race_recovery && cfg.planner.carry_guard {
                    let local = &robot.spatial.local;
                    robot.deposit_backoff_origin = Some((local.odom.pose(), local.resets));
                }
            }
            if cfg.mapping() {
                if let Some(trace) = &mut map_trace {
                    trace.record(phase_label(&robot), &robot.spatial, &cfg);
                }
            }
            if pose_ok
                && !cfg.mapping()
                && !matches!(prev_phase, BucketPhase::DepositRelease { .. })
                && matches!(robot.bucket.phase(), BucketPhase::DepositRelease { .. })
            {
                robot.odom.record_bucket_here();
            }
            if let Some(ticks) = tick_sum.filter(|_| pose_ok) {
                if robot.odom.check_stall(
                    moving && motor.is_commanding_motion(),
                    ticks,
                    poll_now,
                    cfg.chassis.stall_timeout_ms,
                ) {
                    execute_stall_escape(&mut robot, &mut motor, &mut arm, &cfg);
                }
            }
            if std::mem::take(&mut robot.needs_fresh_capture) {
                fresh_after = Instant::now();
                recent_bucket = None;
                prev_offset = None;
            }
            let control_time = control_start.elapsed();
            if log_frame {
                eprintln!(
                    "[time] frame={} capture={:.1} ms [bucket]",
                    frame_idx,
                    capture_us as f32 / 1000.0
                );
            }
            let frame_time = Duration::from_micros(capture_us.max(0) as u64) + control_time;
            total_time += frame_time;
            frame_count += 1;
            let fps = if frame_time.as_secs_f32() > 0.0 {
                1.0 / frame_time.as_secs_f32()
            } else {
                0.0
            };
            let avg_fps = if total_time.as_secs_f32() > 0.0 {
                frame_count as f32 / total_time.as_secs_f32()
            } else {
                0.0
            };
            if log_frame {
                eprintln!(
                    "[FPS] {fps:.2} avg: {avg_fps:.2} ({:.1}ms, control={:.1}ms)",
                    frame_time.as_secs_f32() * 1000.0,
                    control_time.as_secs_f32() * 1000.0
                );
            }

            if let Some(trace) = &mut trace {
                trace.sample(ControlSample {
                    sequence: stamp.sequence,
                    capture_us,
                    forward_us: bucket_timing.forward_us,
                    field_action: robot.action,
                    visual_age_ms: Some(robot.visual_age_ms),
                    age_us: stamp.delivered.elapsed().as_micros(),
                    balls: run_yolo.then(|| count_balls(&detections, robot.ball_conf)),
                    buckets: cfg.mapping().then_some(buckets.len()),
                    stop_confirmed: matches!(prev_phase, BucketPhase::Braking { .. })
                        .then_some(stopped),
                    guided,
                    ..control_sample(&robot, &motor, &cfg)
                });
            }
            if outcome == BucketOutcome::Finished {
                let goal = deposits.finished(
                    cfg.bucket.stop_after_deposit,
                    config.stop_after_deposits,
                    boot_origin.elapsed(),
                );
                if cfg.race_recovery {
                    race.after_deposit(goal, robot.spatial.local.resets);
                } else if goal {
                    exit_reason = "deposit_limit";
                    break;
                }
                poll_position(&mut robot, &mut motor, &cfg, true);
                robot.deposit_backoff_origin = None;
                prev_offset = None;
                recent_bucket = None;
                fresh_after = Instant::now();
                reset_after_bucket(&mut robot, &motor, Instant::now(), &cfg);
            }
            continue;
        }

        // ── 4) 追球 / 抓取视觉阶段: YOLO 推理 (+ 可选 TPU 异步与桶提示/编码器重叠)。
        let image_w = frame.width as i32;
        let image_h = frame.height as i32;
        let interval = cfg.bucket.hint_interval_frames as u64;
        let should_hint = !hybrid_bucket
            && !cfg.map_control()
            && interval > 0
            && frame_idx.is_multiple_of(interval)
            && matches!(robot.grab_phase, GrabPhase::Idle);
        let poll_enc = (cfg.mapping() || cfg.chassis.use_encoder_odom)
            && motor.encoder_poll_ready()
            && (cfg.mapping()
                || cfg.chassis.async_tpu
                || cfg.chassis.vel_pi_kp > 0.0
                || cfg.chassis.reverse_brake_ms > 0
                || robot.enc_poll_div.is_multiple_of(2));
        let mut odom_sample: Option<(f32, i32)> = None;
        let mut timing = InferTiming::default();
        let mut inference = inference;
        if cfg.navigation.scan_speed > 0 {
            inference.confidence_threshold = inference.confidence_threshold.min(field::HINT_CONF);
        }

        let inference_result = if cfg.chassis.async_tpu {
            match model.start_forward_async(&frame) {
                Ok(job) => {
                    // TPU 硬件执行期间，CPU 并行做 1ms LUT 桶方位提示与编码器读数，
                    // 并主动让出单核时间片给采集线程完成 USB 帧拷入。
                    if should_hint {
                        if let Some(target) = vision.detect(
                            frame.pixels,
                            image_w,
                            image_h,
                            crate::camera::PlanarFormat::I422,
                            cfg.bucket.min_area_fullres,
                            None,
                        ) {
                            recent_bucket =
                                Some((Instant::now(), (target.cx - image_w / 2).signum()));
                        }
                    }
                    if poll_enc {
                        odom_sample = poll_position(&mut robot, &mut motor, &cfg, true);
                    }
                    thread::yield_now();
                    model.wait_forward_async_into(
                        job,
                        inference,
                        Some(&mut timing),
                        &mut detections,
                    )
                }
                Err(err) => Err(err),
            }
        } else {
            if should_hint {
                if let Some(target) = vision.detect(
                    frame.pixels,
                    image_w,
                    image_h,
                    crate::camera::PlanarFormat::I422,
                    cfg.bucket.min_area_fullres,
                    None,
                ) {
                    recent_bucket = Some((Instant::now(), (target.cx - image_w / 2).signum()));
                }
            }
            if poll_enc {
                odom_sample = poll_position(&mut robot, &mut motor, &cfg, true);
            }
            model.infer_timed_into(&frame, inference, Some(&mut timing), &mut detections)
        };
        let inference_result = inference_result.and_then(|()| {
            if let Some(review) = &mut far {
                let window = far_ball::Window::for_hunt(&robot, &motor, &cfg, Instant::now());
                review.check(
                    &mut model,
                    &frame,
                    stamp,
                    inference,
                    &mut timing,
                    &mut detections,
                    robot.ball_conf,
                    window,
                )?;
                if matches!(window, far_ball::Window::Search) && review.verifying() {
                    robot.scan.hold_for_review();
                }
            }
            Ok(())
        });
        let preprocess_us = timing.preprocess_us;

        if let Err(err) = inference_result {
            race.vision_error(&mut robot);
            on_frame_error(&mut robot, &mut motor, &mut arm);
            prev_offset = None;
            inference_errors += 1;
            record_failure("inference_error", &robot, &motor);
            inference_failures += 1;
            if inference_failures == 1 || inference_failures.is_multiple_of(30) {
                eprintln!("[detect] inference failed: {err} consecutive={inference_failures}");
            }
            continue;
        }
        inference_failures = 0;
        if stop_requested() {
            break;
        }
        if first_inference {
            first_inference = false;
            first_infer_at = Some(Instant::now());
            eprintln!("[hunt] first inference OK detections={}", detections.len());
        }

        if log_frame {
            eprintln!(
                "[time] frame={} capture={:.1} pre={:.1} fwd={:.1} post={:.1} ms",
                frame_idx,
                capture_us as f32 / 1000.0,
                preprocess_us as f32 / 1000.0,
                timing.forward_us as f32 / 1000.0,
                timing.postprocess_us as f32 / 1000.0,
            );
        }

        // 用 delivered.elapsed() 衡量真实像素年龄，不再把 VSYNC 等待时间算成帧过期。
        if (latest.is_some() || cfg.map_control()) && Spatial::expired(stamp, Instant::now()) {
            race.vision_error(&mut robot);
            brake_stale_frame(&mut robot, &mut motor, &mut arm, &mut map_trace, &cfg);
            stale_brakes += 1;
            record_failure("stale_frame", &robot, &motor);
            prev_offset = None;
            stale_frames += 1;
            if stale_frames == 1 || stale_frames.is_multiple_of(30) {
                eprintln!(
                    "[vision] braking: frame age={}ms exceeds 120ms count={stale_frames}",
                    stamp.delivered.elapsed().as_millis()
                );
            }
            continue;
        }
        stale_frames = 0;
        if hybrid_bucket {
            if let Some(bucket) = bucket::verified_yolo_bucket(
                bucket::FrameView {
                    pixels: frame.pixels,
                    width: frame.width as i32,
                    height: frame.height as i32,
                    planar: crate::camera::PlanarFormat::I422,
                },
                &detections,
                None,
                &cfg.bucket,
            ) {
                recent_bucket = Some((Instant::now(), (bucket.cx - image_w / 2).signum()));
            }
        }
        let invalidates_capture = matches!(robot.grab_phase, GrabPhase::Backoff)
            || (matches!(robot.grab_phase, GrabPhase::Turn) && cfg.grab.grab_turn_count > 0);
        let control_start = Instant::now();
        let was_bucket = robot.bucket.is_active();
        robot.action = "";
        robot.candidates = Default::default();
        let mut chosen = detections.as_slice();
        let mut guided = false;
        let sample_bucket = cfg.mapping()
            && (cfg.map_control() || hybrid_bucket || frame_idx.is_multiple_of(interval.max(1)));
        if cfg.mapping() {
            let view = bucket::FrameView {
                pixels: frame.pixels,
                width: image_w,
                height: image_h,
                planar: crate::camera::PlanarFormat::I422,
            };
            if sample_bucket {
                vision.detect_all(view, &cfg.bucket, &mut buckets);
                if hybrid_bucket {
                    bucket::verify_components(&mut buckets, view, &detections, None, &cfg.bucket);
                }
                robot.mission.screen_reds(
                    &robot.spatial,
                    stamp,
                    view.width,
                    view.height,
                    &mut buckets,
                    &cfg,
                );
                if cfg.assist() {
                    if cfg.navigation.scan_speed > 0 {
                        if cfg.planner.carry_guard {
                            p3_raw.clone_from(&detections);
                        }
                        robot.candidates = field::filter(
                            &mut detections,
                            &buckets,
                            robot.ball_conf,
                            stamp.sequence,
                        );
                        if cfg.race_recovery && detections.iter().any(|item| item.cls == 0) {
                            race.invalidate_sweep();
                        }
                    } else {
                        detections.retain(|item| {
                            item.cls != 0 || crate::navigation::outside_buckets(item.bbox, &buckets)
                        });
                    }
                    chosen = detections.as_slice();
                    if let Some(bucket) = buckets.iter().max_by_key(|item| item.w) {
                        recent_bucket = Some((Instant::now(), (bucket.cx - image_w / 2).signum()));
                    }
                }
            }
            let observed_at = Instant::now();
            if cfg.map_control() && Spatial::expired(stamp, observed_at) {
                race.vision_error(&mut robot);
                brake_stale_frame(&mut robot, &mut motor, &mut arm, &mut map_trace, &cfg);
                stale_brakes += 1;
                record_failure("stale_frame", &robot, &motor);
                prev_offset = None;
                continue;
            }
            robot.spatial.inference_ms = (timing.forward_us / 1000) as u64;
            let sightings = Sightings {
                stamp,
                frame: view,
                balls: Some(&detections),
                buckets: sample_bucket.then_some(buckets.as_slice()),
                ball_conf: robot.ball_conf,
                carrying: false,
            };
            robot.spatial.observe(sightings, observed_at, &cfg);
            if cfg.planner.carry_guard {
                robot
                    .mission
                    .observe(&mut robot.spatial, sightings, &p3_raw, observed_at, &cfg);
            }
            if race.needs_view() {
                let occupied = !sample_bucket || !buckets.is_empty() || robot.candidates.count > 0;
                if race.check_shift(&mut robot, &mut motor, &cfg, stamp, occupied) {
                    continue;
                }
            }
            if matches!(
                robot.grab_phase,
                GrabPhase::Idle | GrabPhase::BackoffSettle { .. }
            ) {
                let near = robot.gate.engaged
                    || robot.gate.ema >= cfg.grab.grab_area * 0.6
                    || robot.arm_pre_lowered_at.is_some();
                if (near
                    || (cfg.p2_race() && robot.track.missed < cfg.grab.lost_grace_frames)
                    || robot
                        .track
                        .last
                        .is_some_and(|bounds| bounds.w >= image_w as f32 * 0.1))
                    && robot.spatial.plan.locked.is_some()
                    && cfg.map_control()
                {
                    if let Some(last) = robot.track.last {
                        let mut consistent = detections.iter().enumerate().filter(|(_, item)| {
                            item.cls == 0
                                && item.score >= robot.ball_conf
                                && crate::detector::cal_iou(last, item.bbox) > 0.28
                        });
                        let source = consistent.next().map(|(index, _)| index);
                        if consistent.next().is_none() {
                            robot.spatial.near_match(Kind::Ball, source, observed_at);
                        }
                    }
                }
                if !matches!(robot.grab_phase, GrabPhase::Idle) {
                    if cfg.smart() && robot.spatial.plan.locked.is_some() {
                        chosen = robot
                            .spatial
                            .plan
                            .locked
                            .and_then(|id| robot.spatial.world.get(id))
                            .and_then(|item| item.source)
                            .and_then(|index| detections.get(index..=index))
                            .unwrap_or(&[]);
                    }
                } else {
                    (chosen, guided) = guide_ball(
                        &mut robot,
                        &mut motor,
                        &mut arm,
                        &detections,
                        image_w,
                        image_h,
                        near,
                        observed_at,
                        &mut prev_offset,
                        &cfg,
                    );
                }
            }
        }
        robot.visual_age_ms = image_age_ms(stamp, &cfg);
        prev_offset = if guided {
            None
        } else {
            handle_detections(
                chosen,
                image_w,
                image_h,
                prev_offset,
                &mut robot,
                &mut motor,
                &mut arm,
            )
        };
        if cfg.mapping() {
            if let Some(trace) = &mut map_trace {
                trace.record(phase_label(&robot), &robot.spatial, &cfg);
            }
        }

        #[cfg(feature = "imaging")]
        evidence.observe(&frame, stamp.sequence, &robot);
        #[cfg(feature = "imaging")]
        if cfg.planner.carry_guard {
            evidence.p3(&frame, stamp.sequence, robot.mission.photo.take());
        }
        let odom_sample = odom_sample
            .filter(|_| !robot.needs_fresh_capture && pose_trusted(&robot, &motor, &cfg));
        // 追球期若进入原地盲搜旋转，清除过期的视觉桶提示并累加 360° 扫描角。
        if robot.miss_count > 0
            && (robot.track.last.is_none() || robot.miss_count > cfg.grab.lost_grace_frames)
        {
            recent_bucket = None;
            if let Some((dth, _)) = odom_sample.filter(|_| robot.search.driving_until.is_none()) {
                robot.odom.accumulate_sweep(dth);
            }
        }
        if let Some((_, tick_sum)) = odom_sample {
            if robot.odom.check_stall(
                motor.is_commanding_motion(),
                tick_sum,
                Instant::now(),
                cfg.chassis.stall_timeout_ms,
            ) {
                execute_stall_escape(&mut robot, &mut motor, &mut arm, &cfg);
                fresh_after = Instant::now();
                recent_bucket = None;
                prev_offset = None;
            }
        }

        if !was_bucket && robot.bucket.is_active() {
            apply_bucket_start_hint(&mut robot, &mut recent_bucket, &motor);
        }
        if let Some(trace) = &mut trace {
            trace.sample(ControlSample {
                sequence: stamp.sequence,
                capture_us,
                forward_us: timing.forward_us,
                age_us: stamp.delivered.elapsed().as_micros(),
                area: if cfg.grab.settled_pickup && prev_offset.is_some() {
                    robot.last_ball_area
                } else {
                    robot.gate.ema
                },
                balls: Some(count_balls(&detections, robot.ball_conf)),
                buckets: sample_bucket.then_some(buckets.len()),
                raw_balls: (cfg.navigation.scan_speed > 0).then_some(robot.candidates.count),
                best_ball: robot.candidates.best,
                below_conf: (cfg.navigation.scan_speed > 0).then_some(robot.candidates.below),
                in_bucket: (cfg.navigation.scan_speed > 0).then_some(robot.candidates.masked),
                field_action: robot.action,
                visual_age_ms: Some(robot.visual_age_ms),
                offset_px: prev_offset,
                guided,
                ..control_sample(&robot, &motor, &cfg)
            });
        }
        if std::mem::take(&mut robot.needs_fresh_capture) || invalidates_capture {
            prev_offset = None;
            recent_bucket = None;
            fresh_after = Instant::now();
        }
        if log_frame {
            eprintln!(
                "[vision] seq={} skipped={} delivery_age_us={} request_age_us={}",
                stamp.sequence,
                dropped,
                stamp.delivered.elapsed().as_micros(),
                stamp.requested.elapsed().as_micros()
            );
        }
        let control_time = control_start.elapsed();
        let frame_time = Duration::from_micros(
            capture_us.max(0) as u64
                + preprocess_us.max(0) as u64
                + timing.forward_us.max(0) as u64
                + timing.postprocess_us.max(0) as u64,
        ) + control_time;
        total_time += frame_time;
        frame_count += 1;
        if frame_count == 1 && !stop_requested() {
            let ready_now = Instant::now();
            let first_frame_ms = first_frame_at.map_or(0.0, |t| {
                t.saturating_duration_since(loop_start).as_secs_f64() * 1000.0
            });
            let first_infer_ms = first_infer_at.zip(first_frame_at).map_or(0.0, |(ti, tf)| {
                ti.saturating_duration_since(tf).as_secs_f64() * 1000.0
            });
            let first_ctrl_ms = first_infer_at.map_or(0.0, |ti| {
                ready_now.saturating_duration_since(ti).as_secs_f64() * 1000.0
            });
            eprintln!(
                "[boot-timing] stage=hunter_ready total={:.1}ms hunter={:.1}ms prepare={:.1}ms feed={:.1}ms first_frame={:.1}ms first_infer={:.1}ms first_ctrl={:.1}ms",
                ready_now.saturating_duration_since(boot_origin).as_secs_f64() * 1000.0,
                ready_now.saturating_duration_since(hunter_start).as_secs_f64() * 1000.0,
                prepare_ms,
                feed_ms,
                first_frame_ms,
                first_infer_ms,
                first_ctrl_ms,
            );
            eprintln!(
                "[hunt] ready pid={} first_control_frame={frame_idx}",
                std::process::id()
            );
        }
        let fps = if frame_time.as_secs_f32() > 0.0 {
            1.0 / frame_time.as_secs_f32()
        } else {
            0.0
        };
        let avg_fps = if total_time.as_secs_f32() > 0.0 {
            frame_count as f32 / total_time.as_secs_f32()
        } else {
            0.0
        };
        if log_frame {
            eprintln!(
                "[FPS] {fps:.2} avg: {avg_fps:.2} ({:.1}ms, control={:.1}ms)",
                frame_time.as_secs_f32() * 1000.0,
                control_time.as_secs_f32() * 1000.0
            );
        }
    }

    motor.trace_frame(None);
    motor.brake();
    motor.standby();
    eprintln!("[hunt] BRAKE and STOP requested after {frame_idx} iterations, releasing resources");
    eprintln!(
        "[hunt-summary] reason={exit_reason} elapsed_ms={} iterations={frame_idx} frames={frame_count} last_seq={previous_sequence} deposits={} capture_errors={capture_errors} inference_errors={inference_errors} stale_brakes={stale_brakes} encoder_failures={} encoder_timeouts={} resets={} misses={} drops={}",
        loop_start.elapsed().as_millis(),
        deposits.0,
        motor.encoder_failures,
        motor.encoder_timeouts,
        robot.spatial.local.resets,
        robot.spatial.misses,
        robot.spatial.drops
    );
    if initial.mapping() {
        if let Some(trace) = &mut map_trace {
            if let Err(error) = trace.finish("stopped", &robot.spatial, &initial) {
                eprintln!("[map] trace failed {error}");
            }
        }
    }
    if let Some(trial) = motor.p0_trial.take() {
        trial.finish();
    }
    drop(trace);
    if let Some(review) = far {
        review.finish();
    }
    #[cfg(feature = "imaging")]
    evidence.save();
}

#[derive(Default, Clone, Copy, Debug)]
struct BallTrack {
    last: Option<crate::detector::Box2d>,
    missed: i32,
    consecutive: u32,
}

impl BallTrack {
    fn accepts_single(
        &self,
        bbox: crate::detector::Box2d,
        width: i32,
        height: i32,
        grace: i32,
    ) -> bool {
        let Some(last) = self.last.filter(|_| self.missed <= grace) else {
            return true;
        };
        let dx = (bbox.x - last.x) / width.max(1) as f32;
        let dy = (bbox.y - last.y) / height.max(1) as f32;
        let distance = dx * dx + dy * dy;
        let overlap = crate::detector::cal_iou(last, bbox);
        let scale = bbox.w / last.w.max(1e-3);
        let single_shift = (0.65..=1.55).contains(&scale) && dx.abs() <= 0.35 && dy.abs() <= 0.18;
        single_shift || distance <= 0.025 || overlap > 0.1
    }

    #[cfg(test)]
    fn select<'a>(
        &mut self,
        detections: &'a [Detection],
        width: i32,
        height: i32,
        grace: i32,
        recovery_max_area: Option<f32>,
    ) -> Option<&'a Detection> {
        self.select_with_odom(
            detections,
            width,
            height,
            grace,
            recovery_max_area,
            0.0,
            None,
            Instant::now(),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn select_with_odom<'a>(
        &mut self,
        detections: &'a [Detection],
        width: i32,
        height: i32,
        grace: i32,
        recovery_max_area: Option<f32>,
        ball_conf: f32,
        odom: Option<&Odometry>,
        now: Instant,
    ) -> Option<&'a Detection> {
        let cfg = config::get();
        let valid = detections.iter().filter(|item| {
            let bbox = item.bbox;
            item.cls == 0
                && recovery_max_area.is_none_or(|limit| {
                    let (eff_area, fatal_clip) =
                        effective_ball_area_ratio(item, width, height, &cfg);
                    !fatal_clip && eff_area < limit
                })
                && item.score.is_finite()
                && item.score > 0.0
                && item.score >= ball_conf
                && bbox.w > 0.0
                && bbox.h > 0.0
                && bbox.w <= width as f32
                && bbox.h <= height as f32
                && (0.0..=width as f32).contains(&bbox.x)
                && (0.0..=height as f32).contains(&bbox.y)
        });
        let selected = if let Some(last) = self.last.filter(|_| self.missed <= grace) {
            let single = valid.clone().take(2).count() == 1;
            valid
                .filter_map(|item| {
                    let dx = (item.bbox.x - last.x) / width as f32;
                    let dy = (item.bbox.y - last.y) / height as f32;
                    let distance = dx * dx + dy * dy;
                    let overlap = crate::detector::cal_iou(last, item.bbox);
                    let scale = item.bbox.w / last.w;
                    let single_shift = single
                        && (0.65..=1.55).contains(&scale)
                        && dx.abs() <= 0.35
                        && dy.abs() <= 0.18;
                    (single_shift || distance <= 0.025 || overlap > 0.1)
                        .then_some((item, overlap - distance))
                })
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .map(|pair| pair.0)
        } else {
            if config::get().chassis.multi_ball {
                valid.clone().max_by(|a, b| {
                    let sa = cooled_acquisition_score(
                        a, width, height, detections, ball_conf, odom, now,
                    );
                    let sb = cooled_acquisition_score(
                        b, width, height, detections, ball_conf, odom, now,
                    );
                    sa.total_cmp(&sb)
                })
            } else {
                valid.max_by(|a, b| (a.bbox.w * a.bbox.h).total_cmp(&(b.bbox.w * b.bbox.h)))
            }
        };
        if let Some(item) = selected {
            self.consecutive = self.consecutive.saturating_add(1);
            self.last = Some(item.bbox);
            self.missed = 0;
        } else {
            self.consecutive = 0;
            self.missed = self.missed.saturating_add(1);
        }
        selected
    }
    fn search_sign(&self, width: i32, hint: Option<i32>) -> i32 {
        if let Some(bbox) = self.last {
            if bbox.x < (width / 2) as f32 {
                -1
            } else {
                1
            }
        } else if let Some(dir) = hint.filter(|&d| d != 0) {
            dir.signum()
        } else {
            1
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct BallSearch {
    turning_since: Option<Instant>,
    driving_until: Option<Instant>,
    shifts: u8,
}

impl BallSearch {
    fn wheels(
        &mut self,
        now: Instant,
        direction: i32,
        full_turn: bool,
        chassis: &config::ChassisConfig,
    ) -> (i32, i32) {
        let creep = chassis.chase_speed_near.clamp(20, 30);
        if let Some(until) = self.driving_until {
            if now < until {
                return (creep, creep);
            }
            self.driving_until = None;
        }
        let turn = direction * if chassis.turn_reverse { -1 } else { 1 } * chassis.idle_speed;
        if let Some(start) = self.turning_since {
            let elapsed = now.saturating_duration_since(start);
            if chassis.explore_sweep_ms > 0
                && chassis.explore_drive_ms > 0
                && self.shifts < 2
                && (full_turn
                    || elapsed >= Duration::from_millis(chassis.explore_sweep_ms.max(1000)))
            {
                self.shifts += 1;
                self.turning_since = None;
                let drive_ms = chassis.explore_drive_ms.min(600);
                self.driving_until = Some(now + Duration::from_millis(drive_ms));
                eprintln!(
                    "[search] shift={} duration_ms={drive_ms} speed={creep}",
                    self.shifts
                );
                return (creep, creep);
            }
        } else {
            self.turning_since = Some(now);
            eprintln!("[search] sweep turn={turn} shifts={}", self.shifts);
        }
        (turn, -turn)
    }
}

fn phase_label(robot: &RobotState) -> &'static str {
    use crate::bucket::BucketPhase;
    match robot.bucket.phase() {
        BucketPhase::Find => "bucket_find",
        BucketPhase::Approaching => "bucket_approach",
        BucketPhase::Braking { .. } => "bucket_brake",
        BucketPhase::DepositRelease { .. } => "deposit_release",
        BucketPhase::DepositHome { .. } => "deposit_home",
        BucketPhase::Backoff { .. } => "deposit_backoff",
        BucketPhase::Idle => match robot.grab_phase {
            GrabPhase::Idle => "chase",
            GrabPhase::Turn => "turn",
            GrabPhase::Backoff => "backoff",
            GrabPhase::BackoffSettle { .. } => "settle",
            GrabPhase::Lowering { .. } => "lower",
            GrabPhase::Clamping { .. } => "clamp",
            GrabPhase::Lifting { .. } => "lift",
            GrabPhase::Closing { .. } => "closing",
            GrabPhase::Releasing { .. } => "release",
            GrabPhase::Homing { .. } => "home",
        },
    }
}

fn acquisition_score(
    item: &Detection,
    width: i32,
    height: i32,
    others: &[Detection],
    ball_conf: f32,
) -> f32 {
    let bbox = item.bbox;
    let width = width as f32;
    let height = height as f32;
    let extent = (bbox.w * bbox.h / (width * height)).sqrt();
    let center = (2.0 * bbox.x / width - 1.0).abs();
    let edge = bbox.x - bbox.w / 2.0 < width * 0.025 || bbox.x + bbox.w / 2.0 > width * 0.975;
    let crowded = others.iter().any(|other| {
        !std::ptr::eq(other, item)
            && other.cls == 0
            && other.score.is_finite()
            && other.score > 0.0
            && other.score >= ball_conf
            && (other.bbox.x - bbox.x).abs() < (bbox.w + other.bbox.w) * 0.58
            && (other.bbox.y - bbox.y).abs() < (bbox.h + other.bbox.h) * 0.58
    });
    extent
        * (1.0 - 0.40 * center - if edge { 0.16 } else { 0.0 } - if crowded { 0.16 } else { 0.0 })
}

fn grab_phase_needs_vision(phase: GrabPhase) -> bool {
    matches!(phase, GrabPhase::Idle | GrabPhase::BackoffSettle { .. })
}

fn bucket_stop_confirmed(
    phase: BucketPhase,
    odom: &Odometry,
    healthy: bool,
    cfg: &config::Config,
    now: Instant,
) -> bool {
    let BucketPhase::Braking { started, .. } = phase else {
        return false;
    };
    healthy
        && cfg.bucket.instant_stop_release
        && cfg.chassis.stop_v_mm_s > 0.0
        && odom.velocity_updated_after(started)
        && odom.is_physically_stopped(cfg.chassis.stop_v_mm_s, now)
        && (cfg.bucket.stop_confirm_timeout_ms == 0 || odom.wheels_stopped(cfg.chassis.stop_v_mm_s))
}

fn usable_pose(robot: &RobotState, motor: &Motor, cfg: &config::Config, now: Instant) -> bool {
    (cfg.chassis.use_encoder_odom || cfg.smart())
        && motor.encoder_healthy()
        && robot
            .odom
            .has_fresh_velocity(now, Duration::from_millis(160))
}

/// Pose `(x, y, theta)` is trustworthy whenever odometry is enabled, the encoder link
/// is healthy and at least one sample was integrated. Unlike [`usable_pose`] this does
/// NOT require a fresh velocity sample: the non-vision arm phases do not poll the
/// encoder for ~1 s while the chassis stands still, and the pose stays correct because
/// the next poll integrates the absolute tick delta. Use this for map / cooldown /
/// bucket-memory / heading features; use `usable_pose` for velocity-based control.
fn pose_trusted(robot: &RobotState, motor: &Motor, cfg: &config::Config) -> bool {
    (cfg.chassis.use_encoder_odom || cfg.smart())
        && motor.encoder_healthy()
        && robot.odom.has_pose()
}

fn reset_after_bucket(robot: &mut RobotState, motor: &Motor, now: Instant, cfg: &config::Config) {
    robot.mission.next_trip();
    robot.transport = Default::default();
    robot.vel_pi.reset();
    robot.reverse_braked = false;
    robot.last_transport_verify = None;
    robot.transport_miss_streak = 0;
    robot.status = RobotStatus::ChaseTennis;
    robot.miss_count = 0;
    robot.gate.reset();
    robot.steer_phase = SteerPhase::Straight;
    robot.ball_cx = 0;
    robot.track = BallTrack::default();
    robot.area_ratio = 0.0;
    robot.prev_ema = None;
    robot.pending_lift_verify = None;
    robot.search = BallSearch::default();
    robot.scan = Default::default();
    robot.pickup = Default::default();
    robot.deposit_backoff_origin = None;
    robot.odom.reset_sweep();
    robot.next_search_hint =
        if cfg.chassis.arena_map && cfg.chassis.multi_ball && pose_trusted(robot, motor, cfg) {
            robot.arena_map.nearest_ball_turn_hint(&robot.odom, now)
        } else {
            None
        };
}

fn apply_bucket_start_hint(
    robot: &mut RobotState,
    recent_bucket: &mut Option<(Instant, i32)>,
    motor: &Motor,
) {
    let trust_pose = pose_trusted(robot, motor, &config::get());
    if let Some((_, direction)) = recent_bucket
        .take()
        .filter(|(seen, _)| seen.elapsed() < Duration::from_secs(4))
    {
        robot.bucket.set_hint(direction);
    } else if let Some(direction) = robot.odom.bucket_turn_hint().filter(|_| trust_pose) {
        robot.bucket.set_hint(direction);
    }
}

fn poll_pending_lift_verify(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    now: Instant,
    cfg: &config::Config,
) {
    let Some(verify_at) = robot.pending_lift_verify else {
        return;
    };
    if now < verify_at {
        return;
    }
    robot.pending_lift_verify = None;
    motor.brake();
    let Some(verdict) = lift_verdict(arm, cfg) else {
        robot.close_confirmed = false;
        robot.pending_lift_verify = Some(now + Duration::from_millis(200));
        robot.needs_fresh_capture = true;
        return;
    };
    handle_lift_verify_result(robot, motor, arm, Instant::now(), cfg, verdict);
}

fn lift_verdict(arm: &mut Arm, cfg: &config::Config) -> Option<GrabVerdict> {
    if !cfg.race_recovery {
        return Some(arm.verify());
    }
    // A missing reply is not an empty claw. An actual open claw, however,
    // cannot hold the ball and must not pin the robot in the verification loop.
    let pulse = arm.read_claw_pulse_fast(Duration::from_millis(50), &cfg.arm)?;
    if !(cfg.arm.pulse_min..=cfg.arm.pulse_max).contains(&pulse) {
        return None;
    }
    Some(
        match crate::arm::claw_verdict_from_pulse(Some(pulse), &cfg.arm) {
            GrabVerdict::Unknown => GrabVerdict::Missed { pulse },
            verdict => verdict,
        },
    )
}

fn poll_transport_drop_verify(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    now: Instant,
    cfg: &config::Config,
) {
    if robot.pending_lift_verify.is_some()
        || !cfg.arm.grab_verify
        || cfg.bucket.transport_verify_ms == 0
        || !matches!(
            robot.bucket.phase(),
            BucketPhase::Find | BucketPhase::Approaching
        )
        // A PRAD poll can block up to 2x40 ms while the last wheel command stays latched.
        // Never go blind inside the bucket brake zone, where that coast could hit the rim.
        || (matches!(robot.bucket.phase(), BucketPhase::Approaching)
            && robot
                .bucket
                .last_area()
                .is_some_and(|area| area >= cfg.bucket.area_brake))
    {
        return;
    }
    let last = *robot.last_transport_verify.get_or_insert(now);
    if now.saturating_duration_since(last) < Duration::from_millis(cfg.bucket.transport_verify_ms) {
        return;
    }
    let dropped = transport_dropped(&mut robot.transport_miss_streak, || {
        arm.verify_once_fast(Duration::from_millis(40), &cfg.arm)
    });
    robot.last_transport_verify = Some(now.max(Instant::now()));
    if dropped {
        abort_transport(robot, motor, arm, cfg);
    }
}
fn transport_dropped(streak: &mut u8, mut read: impl FnMut() -> GrabVerdict) -> bool {
    match read() {
        GrabVerdict::Held { .. } => {
            *streak = 0;
            false
        }
        GrabVerdict::Unknown => false,
        GrabVerdict::Missed { .. } => {
            *streak = 1;
            if matches!(read(), GrabVerdict::Missed { .. }) {
                *streak = 2;
                true
            } else {
                *streak = 0;
                false
            }
        }
    }
}
fn abort_transport(robot: &mut RobotState, motor: &mut Motor, arm: &mut Arm, cfg: &config::Config) {
    robot.transport = Default::default();
    robot.mission.next_trip();
    if cfg.grab.settled_pickup {
        robot.pickup.recover(Instant::now(), cfg);
        robot.scan = Default::default();
    }
    if cfg.mapping() {
        robot.spatial.drop_ball(Instant::now());
    }
    eprintln!("[bucket] transport drop detected -> abort bucket & recover ball");
    robot.bucket.abort();
    motor.brake();
    arm.grab_pos();
    robot.vel_pi.reset();
    robot.reverse_braked = false;
    robot.gate.reset();
    robot.prev_ema = None;
    robot.miss_count = 0;
    robot.track = BallTrack::default();
    robot.steer_phase = SteerPhase::Straight;
    robot.last_transport_verify = None;
    robot.transport_miss_streak = 0;
    robot.search = BallSearch::default();
    robot.deposit_backoff_origin = None;
    robot.odom.reset_sweep();
    robot.grab_phase = GrabPhase::Homing {
        until: Instant::now() + Duration::from_millis(cfg.grab.grab_home_ms),
    };
    robot.needs_fresh_capture = true;
}

fn maybe_miss_backoff(robot: &mut RobotState, motor: &mut Motor, cfg: &config::Config) {
    if cfg.grab.settled_pickup {
        motor.brake();
        robot.pickup.recover(Instant::now(), cfg);
        robot.needs_fresh_capture = true;
        return;
    }
    if cfg.grab.miss_backoff_ms > 0 {
        let back = -cfg.chassis.backward_speed;
        drive_for(robot, motor, back, back, cfg.grab.miss_backoff_ms);
        motor.brake();
        robot.needs_fresh_capture = true;
    }
}

fn remove_grabbed_ball_from_map(robot: &mut RobotState, motor: &Motor, cfg: &config::Config) {
    if cfg.chassis.arena_map && cfg.chassis.multi_ball && pose_trusted(robot, motor, cfg) {
        let dist = approx_ball_dist_mm(robot.last_ball_area.max(cfg.grab.grab_area));
        let (bx, by) = robot.odom.project_ball(dist, robot.last_ball_bearing);
        robot.arena_map.remove_near(bx, by);
    }
}

fn handle_lift_verify_result(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    now: Instant,
    cfg: &config::Config,
    verdict: GrabVerdict,
) {
    eprintln!("[grab] stage=lift_check parallel=true verdict={verdict:?}");
    robot.last_transport_verify = None;
    robot.transport_miss_streak = 0;
    if matches!(verdict, GrabVerdict::Missed { .. })
        || (matches!(verdict, GrabVerdict::Unknown) && cfg.arm.grab_verify)
    {
        eprintln!("[grab] concurrent lift verify {verdict:?} -> abort bucket & resume chase");
        record_grab_miss(robot, motor, now, cfg);
        robot.bucket.abort();
        motor.brake();
        arm.grab_pos();
        maybe_miss_backoff(robot, motor, cfg);
        robot.vel_pi.reset();
        robot.reverse_braked = false;
        robot.prev_ema = None;
        robot.gate.reset();
        robot.steer_phase = SteerPhase::Straight;
        robot.grab_phase = GrabPhase::Homing {
            until: Instant::now() + Duration::from_millis(cfg.grab.grab_home_ms),
        };
    } else {
        remove_grabbed_ball_from_map(robot, motor, cfg);
        if cfg.mapping() {
            robot.spatial.verify(true, now, cfg);
        }
        robot.consecutive_misses = 0;
    }
}

fn execute_stall_escape(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    cfg: &config::Config,
) {
    if take_lowered_arm(robot) {
        arm.grab_pos();
    }
    robot.vel_pi.reset();
    robot.reverse_braked = false;
    eprintln!("[odom] chassis stall detected -> executing escape maneuver");
    let back = -cfg.chassis.backward_speed;
    drive_for(robot, motor, back, back, 250);
    let spin = cfg.chassis.idle_speed;
    drive_for(robot, motor, spin, -spin, 250);
    motor.brake();
    robot.needs_fresh_capture = true;
}

fn approx_ball_dist_mm(area_ratio: f32) -> f32 {
    160.0 * (0.40 / area_ratio.max(0.002)).sqrt()
}

fn ball_bearing_rad(cx: f32, image_w: i32) -> f32 {
    // Positive bearing = ball is to the left (CCW), matching Odometry::project_ball.
    let half = (image_w.max(2) as f32) * 0.5;
    -((cx - half) / half).clamp(-1.2, 1.2) * 0.55
}

fn cooled_acquisition_score(
    item: &Detection,
    width: i32,
    height: i32,
    others: &[Detection],
    ball_conf: f32,
    odom: Option<&Odometry>,
    now: Instant,
) -> f32 {
    let base = acquisition_score(item, width, height, others, ball_conf);
    if let Some(odom) = odom {
        let area = ball_area_ratio(item, width, height);
        let (bx, by) = odom.project_ball(
            approx_ball_dist_mm(area),
            ball_bearing_rad(item.bbox.x, width),
        );
        if odom.is_cooled_down(bx, by, now) {
            return base * 0.15;
        }
        return base * (1.0 + odom.bucket_proximity_bonus(bx, by));
    }
    base
}

fn record_grab_miss(robot: &mut RobotState, motor: &Motor, now: Instant, cfg: &config::Config) {
    if cfg.mapping() {
        robot.spatial.verify(false, now, cfg);
    }
    robot.consecutive_misses = robot.consecutive_misses.saturating_add(1);
    if cfg.chassis.multi_ball
        && cfg.grab.cooldown_sec > 0
        && robot.consecutive_misses >= 2
        && pose_trusted(robot, motor, cfg)
    {
        let dist = approx_ball_dist_mm(robot.last_ball_area.max(cfg.grab.grab_area));
        let (bx, by) = robot.odom.project_ball(dist, robot.last_ball_bearing);
        robot
            .odom
            .add_cooldown(bx, by, now, Duration::from_secs(cfg.grab.cooldown_sec));
        robot.consecutive_misses = 0;
        eprintln!(
            "[odom] repeated miss near ({bx:.0},{by:.0})mm -> cooldown {}s",
            cfg.grab.cooldown_sec
        );
    }
}

fn take_lowered_arm(robot: &mut RobotState) -> bool {
    robot.arm_pre_lowered_at.take().is_some() | robot.arm_lower_finish_at.take().is_some()
}

/// Static check opens only the camera. The separate, explicitly armed bench
/// check uses real wheels and a deliberately unavailable image, never the arm.
pub fn camera_deadline_probe(raised_drive: bool) -> std::io::Result<()> {
    use crate::frame_feed::{Requested, Stamp, CONTROL_WAIT};
    use std::io::{Error, ErrorKind};
    let mut buffer = crate::camera::CameraFrame::default();
    if !raised_drive {
        let mut feed = Requested::open(UsbCamera::open("/dev/cvi-usb-camera0")?)?;
        let mut longest = 0;
        for index in 1..=120 {
            if stop_requested() {
                return Err(ErrorKind::Interrupted.into());
            }
            let start = Instant::now();
            if let Err(err) = feed.capture(&mut buffer, start) {
                eprintln!("[camera-check] frame={index} waited={:?}", start.elapsed());
                return Err(err);
            }
            if (buffer.width, buffer.height, buffer.pixels.len()) != (640, 360, 640 * 360 * 2) {
                return Err(Error::other("unexpected camera output"));
            }
            longest = longest.max(start.elapsed().as_micros());
            thread::sleep(Duration::from_millis(30));
        }
        println!("[camera-check] frames=120 max_wait_us={longest} no_motor=true");
        return Ok(());
    }

    let (_hold, blocked) = std::sync::mpsc::channel::<()>();
    let mut feed = Requested::spawn(move |_| {
        blocked
            .recv()
            .map_err(|_| Error::from(ErrorKind::BrokenPipe))
    })?;
    let mut motor = Motor::open(&crate::motor::MotorConfig {
        speed_scale: 80,
        min_speed: 18,
        ..Default::default()
    })?;
    motor.try_brake()?;
    let before = motor.read_encoder()?;
    thread::sleep(Duration::from_millis(80));
    let origin = motor.read_encoder()?;
    if before.0.abs_diff(origin.0) > 4 || before.1.abs_diff(origin.1) > 4 || stop_requested() {
        return Err(Error::other("wheels not stationary or cancelled"));
    }
    let started = Instant::now();
    motor.drive(26, 26);
    if !motor.is_commanding_motion() {
        motor.try_brake()?;
        return Err(Error::other("drive not armed"));
    }
    let reply = feed.capture(&mut buffer, started).map(|delivered| Stamp {
        sequence: 1,
        requested: started,
        delivered,
    });
    let result = check_capture_deadline(&mut motor, started, reply);
    let elapsed = started.elapsed();
    let brake_requested = !motor.is_commanding_motion();
    motor.try_brake()?;
    let mut prev = motor.read_encoder()?;
    let mut still = 0;
    let mut samples = Vec::with_capacity(50);
    while started.elapsed() < Duration::from_millis(950) && !stop_requested() {
        thread::sleep(Duration::from_millis(20));
        let ticks = motor.read_encoder()?;
        samples.push((started.elapsed().as_micros(), ticks));
        if ticks.0.abs_diff(prev.0) <= 3 && ticks.1.abs_diff(prev.1) <= 3 {
            still += 1;
        } else {
            still = 0;
        }
        prev = ticks;
        if still >= 4 {
            break;
        }
    }
    motor.try_brake()?;
    motor.try_standby()?;
    println!(
        "[camera-check] brake_us={} origin={origin:?} last={prev:?} still={still}",
        elapsed.as_micros()
    );
    for (us, (l, r)) in samples {
        println!("ticks,{us},{l},{r}");
    }
    if !matches!(result, Err(err) if err.kind() == ErrorKind::TimedOut)
        || !brake_requested
        || elapsed > CONTROL_WAIT + Duration::from_millis(30)
        || still < 4
        || origin.0.abs_diff(prev.0) < 20
        || origin.1.abs_diff(prev.1) < 20
    {
        return Err(Error::other("inconclusive wheel travel, stop or deadline"));
    }
    println!("[camera-check] wheel feedback stopped");
    Ok(())
}

fn check_capture_deadline(
    motor: &mut Motor,
    start: Instant,
    read: std::io::Result<crate::frame_feed::Stamp>,
) -> std::io::Result<crate::frame_feed::Stamp> {
    let limit = crate::frame_feed::CONTROL_WAIT;
    if start.elapsed() >= limit || read.as_ref().is_ok_and(|s| s.requested.elapsed() >= limit) {
        motor.brake();
        return Err(std::io::ErrorKind::TimedOut.into());
    }
    if read.is_err() {
        motor.brake();
    }
    read
}

fn brake_stale_frame(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    trace: &mut Option<crate::race_trace::MapTrace>,
    cfg: &config::Config,
) {
    on_frame_error(robot, motor, arm);
    if cfg.planner.carry_guard && robot.mission.stale(&robot.spatial, Instant::now()) {
        robot.field_abort = Some("p3_stale_image");
    }
    if cfg.mapping() {
        robot
            .spatial
            .reject_frame(crate::odometry::Alignment::StaleImage, Instant::now(), cfg);
        if let Some(trace) = trace {
            trace.record("stale_frame", &robot.spatial, cfg);
        }
    }
}

fn on_frame_error(robot: &mut RobotState, motor: &mut Motor, arm: &mut Arm) {
    robot.pickup.reset_view();
    robot.spatial.nav.clear_target();
    if matches!(robot.grab_phase, GrabPhase::Turn) && robot.spatial.pending.is_some() {
        robot.spatial.verify(false, Instant::now(), &config::get());
    }
    robot.vel_pi.reset();
    robot.reverse_braked = false;
    motor.brake();
    robot.search.driving_until = None;
    robot.search.turning_since = None;
    robot.odom.reset_sweep();
    robot.unsafe_range = false;
    robot.last_steer_time = None;
    robot.gate.reset();
    robot.prev_ema = None;
    robot.track = BallTrack::default();
    robot.bucket.frame_error();
    robot.steer_phase = SteerPhase::Straight;
    field::retract(robot, arm, Instant::now(), &config::get());
    if matches!(
        robot.grab_phase,
        GrabPhase::Backoff | GrabPhase::BackoffSettle { .. } | GrabPhase::Turn
    ) {
        robot.grab_phase = GrabPhase::Idle;
        robot.status = RobotStatus::ChaseTennis;
    }
}

/// 球框面积 / 画面面积。尺度无关的距离代理(真实距离 ∝ 1/√area)。
fn ball_area_ratio(best: &Detection, image_w: i32, image_h: i32) -> f32 {
    let image_area = (image_w.max(1) * image_h.max(1)) as f32;
    (best.bbox.w * best.bbox.h) / image_area
}

/// 球框左右两边是否均未贴画边。
fn ball_horizontally_unclipped(best: &Detection, image_w: i32) -> bool {
    let x1 = best.bbox.x - best.bbox.w / 2.0;
    let x2 = best.bbox.x + best.bbox.w / 2.0;
    x1 > BOTTOM_CLIP_PX && x2 < image_w as f32 - BOTTOM_CLIP_PX
}

/// 带贴底宽反推的有效面积比与“不可逆贴脸”判定。
/// 仅用左右完整、仍能看见大半球体的框估距，允许高度有少量检测抖动。
fn effective_ball_area_ratio(
    best: &Detection,
    image_w: i32,
    image_h: i32,
    cfg: &config::Config,
) -> (f32, bool) {
    ball_area_with_clip_limit(
        best,
        image_w,
        image_h,
        cfg.grab.clip_width_ranging,
        cfg.grab.grab_area_max,
    )
}

fn ball_area_with_clip_limit(
    best: &Detection,
    image_w: i32,
    image_h: i32,
    clip_width_ranging: bool,
    clip_limit: f32,
) -> (f32, bool) {
    let raw = ball_area_ratio(best, image_w, image_h);
    let clipped = ball_bottom_clipped(best, image_h);
    if !clipped {
        return (raw, false);
    }
    if clip_width_ranging
        && ball_horizontally_unclipped(best, image_w)
        && (0.55..=1.08).contains(&(best.bbox.h / best.bbox.w))
    {
        let image_area = (image_w.max(1) * image_h.max(1)) as f32;
        let reconstructed = raw.max((best.bbox.w * best.bbox.w) / image_area);
        let fatal_clip = reconstructed >= clip_limit;
        return (reconstructed, fatal_clip);
    }
    (raw, true)
}

/// 面积增长率前瞻预测:按过去一帧面积变化率外推 `lookahead_ms` 后的面积，提前收油防过冲。
fn predicted_area_ratio(
    ema: f32,
    prev: Option<(Instant, f32)>,
    now: Instant,
    lookahead_ms: u64,
) -> f32 {
    if lookahead_ms == 0 {
        return ema;
    }
    let Some((t_prev, prev_ema)) = prev else {
        return ema;
    };
    let dt = now.saturating_duration_since(t_prev).as_secs_f32();
    if !(0.015..=0.20).contains(&dt) || ema <= prev_ema {
        return ema;
    }
    let rate = ((ema - prev_ema) / dt).min(2.5);
    ema + rate * (lookahead_ms as f32 / 1000.0)
}

/// 球框底边是否已贴出画面底边(球出镜头)。触球近距离下框底碰到画面边缘,
/// 面积被裁剪后不再满足 1/z²,距离读数失真且只能单调偏大,是"贴脸"的硬信号。
/// 两路信号取并:①框底贴到画面底边余量线;②框被削矮(w−h 超过长宽差阈值,
/// 球是刚体球、正常成像 w≈h,只有底部出画才会拉开这个差)。
fn ball_bottom_clipped(best: &Detection, image_h: i32) -> bool {
    let y2 = best.bbox.y + best.bbox.h / 2.0;
    let touches_bottom = y2 >= image_h as f32 - BOTTOM_CLIP_PX;
    let aspect_squashed = best.bbox.w - best.bbox.h > BOTTOM_CLIP_ASPECT_PX;
    touches_bottom || aspect_squashed
}

/// 处理一帧检测,返回这一帧的居中偏差(没看到球时 None,留给下一帧算行程量)。
fn handle_detections(
    detections: &[Detection],
    image_w: i32,
    image_h: i32,
    prev_offset: Option<i32>,
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
) -> Option<i32> {
    handle_at(
        detections,
        (image_w, image_h),
        prev_offset,
        robot,
        motor,
        arm,
        Instant::now(),
    )
}

fn handle_at(
    detections: &[Detection],
    (image_w, image_h): (i32, i32),
    prev_offset: Option<i32>,
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    now: Instant,
) -> Option<i32> {
    let cfg = config::get();

    // 抓取序列进行中:主循环照常取帧/推理/打日志,这里只按时间戳推进各阶段;
    // 但每帧仍观测面积 —— Backoff 到期的闭环复判要用(只测量,不转向)。
    let pose_valid = usable_pose(robot, motor, &cfg, now);
    let pose_ok = pose_trusted(robot, motor, &cfg);
    let odom_ref =
        (pose_ok && cfg.chassis.multi_ball && (cfg.grab.cooldown_sec > 0 || cfg.chassis.arena_map))
            .then_some(&robot.odom);
    if cfg.chassis.arena_map
        && cfg.chassis.multi_ball
        && pose_ok
        && matches!(robot.grab_phase, GrabPhase::Idle)
    {
        for item in detections {
            if item.cls == 0
                && item.score.is_finite()
                && item.score > 0.0
                && item.score >= robot.ball_conf
                && item.bbox.w > 0.0
                && item.bbox.h > 0.0
            {
                let area = ball_area_ratio(item, image_w, image_h);
                let (bx, by) = robot.odom.project_ball(
                    approx_ball_dist_mm(area),
                    ball_bearing_rad(item.bbox.x, image_w),
                );
                robot.arena_map.observe_ball(bx, by, now);
            }
        }
    }
    let selected = robot.track.select_with_odom(
        detections,
        image_w,
        image_h,
        cfg.grab.lost_grace_frames,
        (robot.blocked_clip && (cfg.chassis.multi_ball || cfg.map_control()))
            .then_some(cfg.grab.grab_area_max),
        robot.ball_conf,
        odom_ref,
        now,
    );
    if cfg.mapping() && robot.spatial.guidance == Guidance::Legacy {
        robot.spatial.watch_pick(selected.and_then(|selected| {
            detections
                .iter()
                .position(|item| std::ptr::eq(item, selected))
        }));
    }
    if !matches!(robot.grab_phase, GrabPhase::Idle) {
        if matches!(robot.grab_phase, GrabPhase::BackoffSettle { .. }) {
            robot.settle_samples.observe(
                selected.map(|item| effective_ball_area_ratio(item, image_w, image_h, &cfg)),
            );
        }
        if let Some(b) = selected {
            let (raw, fatal_clip) = effective_ball_area_ratio(b, image_w, image_h, &cfg);
            robot.gate.observe(raw, &cfg);
            if servo_log() {
                eprintln!(
                    "[grab] observe phase={:?} raw={:.3} ema={:.3} clipped={}",
                    robot.grab_phase, raw, robot.gate.ema, fatal_clip
                );
            }
        } else {
            robot.gate.reset();
        }
        advance_grab(robot, motor, arm, bucket_enabled());
        return None;
    }

    let Some(best) = selected else {
        robot.pickup.reset_view();
        robot.unsafe_range = false;
        robot.last_steer_time = None;
        robot.gate.reset();
        robot.prev_ema = None;
        robot.steer_phase = SteerPhase::Straight;
        robot.miss_count = robot.miss_count.saturating_add(1);
        robot.vel_pi.reset();
        robot.reverse_braked = false;
        robot.near_stall_anchor = None;
        robot.near_stiction_boost = 0;

        if robot.track.last.is_some() && robot.miss_count <= cfg.grab.lost_grace_frames {
            // 宽限期内:刚才还看得到球,先停住等它重现,别急着盲搜。
            // 冷启动或刚放完球尚未见过球(track.last == None)时直接开始搜球,不白等宽限帧。
            eprintln!(
                "[detect] missed {}/{} frames, holding",
                robot.miss_count, cfg.grab.lost_grace_frames
            );
            motor.brake();
        } else {
            field::retract(robot, arm, now, &cfg);
            robot.status = RobotStatus::ChaseTennis;
            if cfg.navigation.scan_speed > 0 {
                field::search(robot, motor, image_w, now, &cfg);
                return None;
            }
            let mut search_chassis = cfg.chassis;
            if cfg.map_control() {
                search_chassis.explore_drive_ms = 0;
            }
            let (left, right) = robot.search.wheels(
                now,
                robot.track.search_sign(image_w, robot.next_search_hint),
                pose_valid && robot.odom.swept_full_circle(),
                &search_chassis,
            );
            if robot.search.driving_until.is_some() {
                robot.odom.reset_sweep();
            }
            motor.drive(left, right);
        }
        return None;
    };
    robot.miss_count = 0;
    robot.next_search_hint = None;
    robot.search = BallSearch::default();
    robot.odom.reset_sweep();

    // A stationary ball can appear larger under the arm (324.64 px, area
    // 0.457 in grip FNeDhH/t009). Keep the old reconstruction ceiling only
    // after staging. PickupControl also checks motion against the entry frame.
    let clip_limit = if robot.arm_pre_lowered_at.is_some()
        && cfg.grab.settled_pickup
        && cfg.grab.settled_width_px > 0
        && (image_w, image_h) == (640, 360)
    {
        0.46
    } else {
        cfg.grab.grab_area_max
    };
    let (area_ratio, fatal_clip) = ball_area_with_clip_limit(
        best,
        image_w,
        image_h,
        cfg.grab.clip_width_ranging,
        clip_limit,
    );
    if !cfg.grab.settled_pickup && (fatal_clip || area_ratio >= cfg.grab.grab_area_max) {
        motor.brake();
        if take_lowered_arm(robot) {
            arm.grab_pos();
        }
        robot.gate.reset();
        robot.prev_ema = None;
        robot.steer_phase = SteerPhase::Straight;
        robot.last_steer_time = None;
        if robot.blocked_clip {
            return None;
        }
        if robot.unsafe_range {
            eprintln!(
                "[grab] unsafe range area={area_ratio:.3} clip={fatal_clip} cx={:.0} w={:.0} h={:.0} -> backoff",
                best.bbox.x, best.bbox.w, best.bbox.h
            );
            robot.status = RobotStatus::GrabTennis;
            begin_backoff(robot);
        } else {
            robot.unsafe_range = true;
        }
        return None;
    }
    robot.blocked_clip = false;
    robot.unsafe_range = false;
    let ball_cx = best.bbox.x as i32;
    let center = image_w / 2;

    // 滤波先于居中判定:近距离放大用的裕度也吃 ema,两者同一时刻口径一致。
    let prev_ema = robot.prev_ema;
    robot.gate.observe(area_ratio, &cfg);
    robot.prev_ema = Some((now, robot.gate.ema));
    let center_margin = if cfg.grab.settled_pickup {
        cfg.chassis.center_margin
    } else {
        proximity_center_margin(image_w, robot.gate.ema)
    };
    let aim = cfg.pickup_aim_px(image_w, robot.gate.ema);
    let offset = ball_cx - center - aim;
    let centered = offset.abs() <= center_margin;

    robot.area_ratio = area_ratio;
    robot.ball_cx = ball_cx;
    robot.last_ball_area = robot.gate.ema;
    robot.last_ball_bearing = ball_bearing_rad(best.bbox.x, image_w);

    if servo_log() || robot.track.consecutive == 1 || robot.track.consecutive.is_multiple_of(15) {
        eprintln!(
            "[detect] area={area_ratio:.3} ema={:.3} cx={ball_cx} off={offset} w={:.0} h={:.0} conf={:.3} centered={centered}",
            robot.gate.ema, best.bbox.w, best.bbox.h, best.score
        );
    }

    // 逼近中预降机械臂:当球已居中且进入预降区时提前下压 70% 行程，记录时间戳以便到抓区时保底走完物理下压时间。
    if cfg.grab.settled_pickup {
        let view = field::View {
            area: area_ratio,
            filtered: robot.gate.ema,
            offset,
            width: best.bbox.w.round() as i32,
            clipped: fatal_clip,
            age_ms: robot.visual_age_ms,
        };
        let action = field::pickup(robot, motor, arm, view, now, &cfg);
        if action == field::Pickup::Drive {
            let predicted =
                predicted_area_ratio(view.filtered, prev_ema, now, cfg.chassis.brake_lookahead_ms);
            let speed_area = predicted.max(area_ratio).min(cfg.grab.grab_area - 0.001);
            servo_step(
                offset,
                prev_offset,
                image_w,
                speed_area,
                false,
                robot,
                motor,
            );
        }
        return Some(offset);
    }

    if cfg.arm.pre_lower_area > 0.0
        && robot.arm_pre_lowered_at.is_none()
        && centered
        && !fatal_clip
        && robot.gate.ema >= cfg.arm.pre_lower_area
        && robot.gate.ema < cfg.grab.grab_area
    {
        arm.pre_lower();
        robot.arm_pre_lowered_at = Some(now);
    }

    // 确认驻留:时间窗到点、动态稳态连续满足，或编码器确认车体已物理停稳即交接抓取。
    let in_reach =
        area_ratio >= cfg.grab.grab_area * (1.0 - cfg.grab.grab_hysteresis_frac.clamp(0.0, 0.9));
    let mut fired = robot.gate.step_with_motion(
        centered && in_reach,
        ball_cx,
        best.bbox.w.round() as i32,
        &cfg,
        now,
    );
    let stop_odom = if cfg.assist() {
        &robot.spatial.local.odom
    } else {
        &robot.odom
    };
    if !fired
        && robot.gate.engaged
        && centered
        && in_reach
        && (cfg.chassis.use_encoder_odom
            || cfg.smart()
            || (cfg.assist()
                && cfg.arm.pre_lower_area > 0.
                && robot.spatial.quality != crate::odometry::Quality::Lost))
        && cfg.chassis.stop_v_mm_s > 0.0
        && motor.encoder_healthy()
        && robot
            .gate
            .since
            .is_some_and(|s| stop_odom.velocity_updated_after(s))
        && stop_odom.is_physically_stopped(cfg.chassis.stop_v_mm_s, now)
    {
        fired = true;
    }
    if robot.gate.engaged && centered {
        robot.vel_pi.reset();
        robot.near_stall_anchor = None;
        robot.near_stiction_boost = 0;
        robot.status = RobotStatus::GrabTennis;
        robot.steer_phase = SteerPhase::Straight;
        motor.brake();
        if fired {
            eprintln!(
                "[grab] confirmed area={area_ratio:.3} ema={:.3} cx={ball_cx} off={offset} w={:.0} h={:.0}",
                robot.gate.ema, best.bbox.w, best.bbox.h
            );
            start_grab(robot, robot.gate.ema);
        } else {
            maybe_brake_lower_finish(robot, arm, &cfg, now, centered, fatal_clip);
        }
        return Some(offset);
    }

    robot.status = RobotStatus::ChaseTennis;
    let speed_area = predicted_area_ratio(
        robot.gate.ema,
        prev_ema,
        now,
        cfg.chassis.brake_lookahead_ms,
    )
    .max(area_ratio);
    let mut brake_cfg = cfg;
    let assist_feedback = cfg.assist()
        && motor.encoder_healthy()
        && robot.spatial.quality != crate::odometry::Quality::Lost;
    let braking_odom = if assist_feedback {
        &robot.spatial.local.odom
    } else {
        &robot.odom
    };
    brake_cfg.chassis.use_encoder_odom = pose_valid || assist_feedback;
    let area_pre_brake = (centered && area_ratio >= cfg.grab.grab_area)
        || should_pre_brake(
            robot.gate.ema,
            speed_area,
            centered,
            braking_odom,
            &brake_cfg,
            now,
        );
    if area_pre_brake {
        pre_brake_actions(robot, motor, arm, &cfg, now, centered, fatal_clip);
        return Some(offset);
    }
    settle_lowered_arm_for_creep(robot, arm, &cfg, now, centered, fatal_clip);
    servo_step(
        offset,
        prev_offset,
        image_w,
        speed_area,
        robot.gate.engaged,
        robot,
        motor,
    );
    Some(offset)
}

fn reverse_pulse(chassis: &config::ChassisConfig) -> (i32, u64) {
    (
        -chassis.reverse_brake_speed.clamp(15, 45),
        chassis.reverse_brake_ms.min(80),
    )
}

/// The car left the pre-brake window after `lower_finish` already put the claw on the
/// floor (typically it stopped a little short of `grab_area` and must creep in).
/// - Still centered inside the finish zone: keep the claw down and creep straight in
///   (the open claw slides around the ball; no wasted re-lowering time).
/// - Otherwise (re-centering turn / area fell back): never sweep or turn with the claw
///   on the floor -- return to the 70% pre-lower hover and restart its physical timer,
///   instead of the old full `grab_pos()` lift that threw away ~0.5-1 s of arm travel.
fn settle_lowered_arm_for_creep(
    robot: &mut RobotState,
    arm: &mut Arm,
    cfg: &config::Config,
    now: Instant,
    centered: bool,
    fatal_clip: bool,
) {
    if robot.arm_lower_finish_at.is_none() {
        return;
    }
    if centered && !fatal_clip && robot.gate.ema >= cfg.arm.brake_lower_finish_area {
        return;
    }
    robot.arm_lower_finish_at = None;
    arm.pre_lower();
    robot.arm_pre_lowered_at = Some(now);
}
fn pre_lower_ready_ms(cfg: &config::ArmConfig) -> u64 {
    cfg.pre_lower_min_ms
        .max(cfg.pre_lower_finish_ms.max(100) as u64)
}

fn maybe_brake_lower_finish(
    robot: &mut RobotState,
    arm: &mut Arm,
    cfg: &config::Config,
    now: Instant,
    centered: bool,
    fatal_clip: bool,
) {
    if cfg.arm.brake_lower_finish_area > 0.0
        && cfg.grab.grab_turn_count == 0
        && robot.arm_lower_finish_at.is_none()
        && robot.arm_pre_lowered_at.is_some_and(|started| {
            now.saturating_duration_since(started)
                >= Duration::from_millis(pre_lower_ready_ms(&cfg.arm))
        })
        && centered
        && !fatal_clip
        && robot.gate.ema >= cfg.arm.brake_lower_finish_area
        && robot.gate.ema < cfg.grab.grab_area_max
    {
        arm.lower_finish();
        robot.arm_lower_finish_at = Some(now);
    }
}

fn pre_brake_actions(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    cfg: &config::Config,
    now: Instant,
    centered: bool,
    fatal_clip: bool,
) {
    robot.steer_phase = SteerPhase::Straight;
    robot.last_steer_time = None;
    robot.vel_pi.reset();
    let chassis = &cfg.chassis;
    let mut did_reverse_brake = false;
    if !robot.reverse_braked
        // Never kick the chassis backwards with the claw already on the floor.
        && robot.arm_lower_finish_at.is_none()
        && chassis.reverse_brake_ms > 0
        && chassis.reverse_brake_speed > 0
        && (chassis.use_encoder_odom || cfg.smart())
        && motor.encoder_healthy()
        && robot
            .odom
            .has_fresh_velocity(now, Duration::from_millis(160))
        && robot.odom.v_mm_s >= chassis.reverse_brake_min_v_mm_s.max(0.0)
        && robot.odom.v_mm_s > 0.0
    {
        let (speed, duration) = reverse_pulse(chassis);
        drive_for(robot, motor, speed, speed, duration);
        robot.reverse_braked = true;
        robot.needs_fresh_capture = true;
        did_reverse_brake = true;
    }
    motor.brake();
    let brake_now = if did_reverse_brake {
        Instant::now()
    } else {
        now
    };
    maybe_brake_lower_finish(robot, arm, cfg, brake_now, centered, fatal_clip);
}

fn should_pre_brake(
    ema: f32,
    speed_area: f32,
    centered: bool,
    odom: &Odometry,
    cfg: &config::Config,
    now: Instant,
) -> bool {
    if !centered {
        return false;
    }
    if cfg.chassis.brake_lookahead_ms > 0 && speed_area >= cfg.grab.grab_area {
        return true;
    }
    if cfg.chassis.use_encoder_odom
        && cfg.chassis.brake_decel_mm_s2 > 0.0
        && odom.has_fresh_velocity(now, Duration::from_millis(160))
    {
        let dist_rem =
            (approx_ball_dist_mm(ema) - approx_ball_dist_mm(cfg.grab.grab_area)).max(0.0);
        let brake_d = odom.braking_distance_mm(cfg.chassis.brake_decel_mm_s2, 50);
        if brake_d > 0.0 && dist_rem <= brake_d {
            return true;
        }
    }
    false
}

/// 每帧一次的转向决策,三个阶段:
/// - **Straight**:两轮同值 → 严格直线走,一个差速都不给;
/// - **Correcting**:跑偏了,发一个定幅值的修正脉冲,时长正比于偏差;
/// - **Settling**:脉冲后静置,只走直线,等转动惯性停稳再回去评估(相位裕度)。
fn servo_step(
    offset: i32,
    prev_offset: Option<i32>,
    image_w: i32,
    area_ratio: f32,
    engaged: bool,
    robot: &mut RobotState,
    motor: &mut Motor,
) {
    let cfg = config::get();
    servo_step_with_cfg(
        offset,
        prev_offset,
        image_w,
        area_ratio,
        engaged,
        robot,
        motor,
        &cfg,
    );
}

#[expect(
    clippy::too_many_arguments,
    reason = "Control inputs and device handles are passed explicitly"
)]
fn servo_step_with_cfg(
    offset: i32,
    prev_offset: Option<i32>,
    image_w: i32,
    area_ratio: f32,
    engaged: bool,
    robot: &mut RobotState,
    motor: &mut Motor,
    cfg: &config::Config,
) {
    let chassis = cfg.chassis;
    let now = Instant::now();
    // Near-ball stiction detector: if the car stalls right in front of the ball (either short of
    // grab_area or failing to pivot into center_margin on a high-friction floor), smoothly ramp
    // a bounded torque boost until the ball actually advances or aligns.
    if !cfg.grab.settled_pickup && (area_ratio >= cfg.grab.grab_area * 0.55 || engaged) {
        let (since, anchor_area, anchor_off) =
            *robot
                .near_stall_anchor
                .get_or_insert((now, area_ratio, offset.abs()));
        let progressed = area_ratio >= anchor_area + 0.015 || offset.abs() + 8 <= anchor_off;
        if progressed {
            robot.near_stall_anchor = Some((now, area_ratio, offset.abs()));
            robot.near_stiction_boost = 0;
        } else if now.saturating_duration_since(since) >= Duration::from_millis(320) {
            robot.near_stiction_boost = (robot.near_stiction_boost + 8).min(24);
            robot.near_stall_anchor = Some((now, area_ratio, offset.abs()));
        }
    } else {
        robot.near_stall_anchor = None;
        robot.near_stiction_boost = 0;
    }
    let mut forward = if engaged {
        robot.vel_pi.reset();
        0
    } else {
        closed_loop_forward_speed(
            area_ratio,
            cfg,
            motor.encoder_healthy(),
            &robot.odom,
            &mut robot.vel_pi,
            now,
        )
    };
    if cfg.grab.settled_pickup {
        forward = forward.min(field::approach_limit(area_ratio, cfg));
    }
    if forward > 0 && robot.near_stiction_boost > 0 {
        let cap = chassis
            .chase_speed_mid
            .max(chassis.chase_speed_near + 20)
            .clamp(30, 75);
        forward = (forward + robot.near_stiction_boost).min(cap);
    }
    if chassis.pd_kp > 0.0 {
        let far_off_axis = offset.abs() > image_w.max(1) / 4;
        if forward > 0 && !far_off_axis {
            // 连续 PD 全程贯通直达 grab_area，彻底消除 turn_inplace_area 处的 bang-bang 脉冲切换。
            let elapsed = robot
                .last_steer_time
                .replace(now)
                .map(|last| now.saturating_duration_since(last));
            let (left, right) =
                pd_wheel_speeds(offset, prev_offset, image_w, forward, elapsed, &chassis);
            robot.reverse_braked = false;
            motor.drive(left, right);
            robot.steer_phase = SteerPhase::Straight;
            return;
        }
        // forward == 0（已到抓取距离 engaged，或前瞻面积已达抓线但尚未居中）：
        // 按比例原地对准，以配置 turn_pulse_speed 的 80%（≥24）托底并叠加防静摩擦抬升，
        // 彻底避免高摩擦地面下在球前发低 PWM 僵死不动。
        robot.last_steer_time = None;
        robot.steer_phase = SteerPhase::Straight;
        let polarity = if chassis.turn_reverse { -1 } else { 1 };
        let dead = ((chassis.center_margin as f32) * image_w as f32
            / chassis.reference_frame_width.max(1.0))
        .round()
        .max(1.0) as i32;
        if offset.abs() <= dead {
            motor.brake();
        } else {
            let quarter = (image_w / 4).max(1) as f32;
            let max_spd = chassis.turn_pulse_speed.max(24);
            let floor_spd = (max_spd * 4 / 5).clamp(24, max_spd);
            let base_mag = ((offset.abs() as f32 / quarter) * max_spd as f32)
                .round()
                .clamp(floor_spd as f32, max_spd as f32) as i32;
            let mag = (base_mag + robot.near_stiction_boost).min((max_spd + 24).min(65));
            let turn = offset.signum() * polarity * mag;
            motor.drive(turn, -turn);
        }
        return;
    }
    robot.last_steer_time = None;
    advance_steer_phase(robot, offset, prev_offset, image_w, area_ratio, now);

    // 脉冲的前进分量:远处边走边修,近了归零 → 两轮等幅反向,原地转。
    let bias = turn_forward_bias(forward, area_ratio);
    // 全局转向极性:`[chassis] turn_reverse` 置 true 时镜像左右,追球/搜索/追桶共用。
    let polarity = if config::get().chassis.turn_reverse {
        -1
    } else {
        1
    };
    let turn = match robot.steer_phase {
        SteerPhase::Correcting { dir, .. } => steer_turn(dir, turn_amplitude(area_ratio), polarity),
        SteerPhase::Straight | SteerPhase::Settling { .. } => 0,
    };

    if servo_log() {
        eprintln!(
            "[servo] offset={offset} phase={:?} turn={turn} fwd={forward} bias={bias} brake={:.2} L={} R={}",
            robot.steer_phase,
            brake_scale(offset, prev_offset),
            bias + turn,
            bias - turn
        );
    }

    if turn == 0 {
        // 非脉冲段不看 bias:直线段该走还得走,不然近处永远靠不上去。
        if forward == 0 {
            // engage 后目标已钉死在触球前:站等居中时用刹死而不是 standby,
            // CMD_STOP 滑行会把确认驻留期间剩下的距离全部滑进触球。
            if engaged {
                motor.brake();
            } else {
                motor.standby();
            }
        } else {
            // 同值下发 = 严格直线。
            robot.reverse_braked = false;
            motor.drive(forward, forward);
        }
        return;
    }
    // 远处保留前进分量:两轮同向滚动,不会因为"原地转那点力矩过不了静摩擦"而卡住;
    // 近处(bias = 0)等幅反向 = 原地转(托底 ≥ 20 过静摩擦线),转完由直线段负责往前靠。
    if bias > 0 {
        robot.reverse_braked = false;
    }
    let turn = if bias == 0 && turn != 0 && turn.abs() < 20 {
        turn.signum() * 20
    } else {
        turn
    };
    motor.drive(bias + turn, bias - turn);
}

/// 把名义转向 `dir`(±1)与全局极性 `polarity`(±1)合成轮用的转向量。
/// `polarity` 来自 `[chassis] turn_reverse`:通道与物理左右反接的底盘用它把
/// 追球 / 搜索两条闭回路一起翻回正确方向(见 servo_step / handle_detections)。
/// 抓取盲转不接本极性,方向由 `[grab] grab_turn_direction` 单独指定。
/// 死区平滑连续 PD 轮速计算:死区边缘扣除死区半径消除阶跃，前进时内轮钳制 ≥ 1 防掉死区刹车。
fn pd_wheel_speeds(
    offset: i32,
    prev_offset: Option<i32>,
    image_w: i32,
    forward: i32,
    elapsed: Option<Duration>,
    chassis: &config::ChassisConfig,
) -> (i32, i32) {
    let dead_px = ((chassis.lane_break_px as f32) * image_w as f32
        / chassis.reference_frame_width.max(1.0))
    .round()
    .max(0.0) as i32;
    let limit = chassis.turn_pulse_speed_diff.clamp(0, 100);
    let turn = if offset.abs() <= dead_px {
        0
    } else {
        let excess = offset - offset.signum() * dead_px;
        let error = excess as f32 * 2.0 / image_w.max(1) as f32;
        let previous = prev_offset.map(|p| {
            let p_ex = if p.abs() <= dead_px {
                0
            } else {
                p - p.signum() * dead_px
            };
            p_ex as f32 * 2.0 / image_w.max(1) as f32
        });
        pd_correction(
            error,
            previous,
            elapsed,
            chassis.pd_kp,
            chassis.pd_kd,
            limit,
        )
    };
    let turn = if chassis.turn_reverse { -turn } else { turn };
    if forward > 0 {
        // Preserve the requested differential when the outside wheel reaches 100.
        let forward = forward.min(100 - turn.abs());
        (
            (forward + turn).clamp(1, 100),
            (forward - turn).clamp(1, 100),
        )
    } else {
        (turn.clamp(-100, 100), (-turn).clamp(-100, 100))
    }
}

fn pd_correction(
    error: f32,
    previous: Option<f32>,
    elapsed: Option<Duration>,
    kp: f32,
    kd: f32,
    limit: i32,
) -> i32 {
    let derivative = previous
        .zip(elapsed)
        .filter(|(_, dt)| (Duration::from_millis(10)..=Duration::from_millis(160)).contains(dt))
        .map_or(0.0, |(last, dt)| (error - last) / dt.as_secs_f32());
    let command = kp * error + kd * derivative;
    if command.is_finite() {
        command.round().clamp(-limit as f32, limit as f32) as i32
    } else {
        0
    }
}

fn steer_turn(dir: i32, amplitude: i32, polarity: i32) -> i32 {
    dir * amplitude * polarity
}

/// 直线段的前进速度:正常追球按面积分档;抓取门控已 engage 时归零。
/// engage 意味着"距离已经够了",剩下只差居中 —— 那应该原地转去等,
/// 边等边蹭会把触发距离变成"等居中的时长"的函数,和 grab_area 脱钩。
#[cfg(test)]
fn straight_forward(area_ratio: f32, engaged: bool) -> i32 {
    if engaged {
        0
    } else {
        approach_speed(area_ratio)
    }
}

/// 修正脉冲里保留多少前进分量:远处给全量(边走边修的差速),近处归零(原地转)。
fn turn_forward_bias(forward: i32, area_ratio: f32) -> i32 {
    if area_ratio >= config::get().chassis.turn_inplace_area {
        0
    } else {
        forward
    }
}

/// 修正脉冲的转向幅值,与 `turn_forward_bias` 同一个分界:近处原地转用实测过的
/// `TURN_PULSE_SPEED`,远处差速段用小一档的 `TURN_PULSE_SPEED_DIFF`。
fn turn_amplitude(area_ratio: f32) -> i32 {
    let chassis = config::get().chassis;
    if area_ratio >= chassis.turn_inplace_area {
        chassis.turn_pulse_speed
    } else {
        chassis.turn_pulse_speed_diff
    }
}

/// 调参开关:AKARS_SERVO_LOG=1 时每帧打印转向决策(默认关,省串口带宽)。
fn servo_log() -> bool {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var_os("AKARS_SERVO_LOG").is_some())
}

/// 功能开关：「抓起来 → 追桶 → 放进桶」流程，由配置文件
/// `[bucket] chase_bucket` 决定（缺省开）；临时调试还可用 `AKARS_NO_BUCKET`
/// 环境变量强制关掉，不必改卡上的配置。
fn bucket_enabled() -> bool {
    config::get().bucket.chase_bucket && std::env::var("AKARS_NO_BUCKET").is_err()
}

/// 推进转向阶段。
fn advance_steer_phase(
    robot: &mut RobotState,
    offset: i32,
    prev_offset: Option<i32>,
    image_w: i32,
    area_ratio: f32,
    now: Instant,
) {
    match robot.steer_phase {
        SteerPhase::Straight => {
            if offset.abs() > scaled_px(config::get().chassis.lane_break_px, image_w) {
                let dir = if offset >= 0 { 1 } else { -1 };
                robot.steer_phase = SteerPhase::Correcting {
                    until: now + Duration::from_millis(pulse_ms(offset, image_w, area_ratio)),
                    dir,
                };
            }
        }
        SteerPhase::Correcting { until, .. } => {
            // 提前结束脉冲的两种情况:预测刹车说到位了,或者偏差已经翻号(转过头)。
            let braked = brake_scale(offset, prev_offset) <= 0.0;
            let flipped = matches!(
                prev_offset,
                Some(prev) if prev != 0 && offset != 0 && prev.signum() != offset.signum()
            );
            if braked || flipped || now >= until {
                robot.steer_phase = SteerPhase::Settling {
                    until: now + Duration::from_millis(config::get().chassis.correct_settle_ms),
                };
            }
        }
        SteerPhase::Settling { until } => {
            if now >= until {
                robot.steer_phase = SteerPhase::Straight;
            }
        }
    }
}

/// 修正脉冲时长:幅值恒定,时长正比于偏差(时间平均 = 细修正),夹在实测区间内。
fn pulse_ms(offset: i32, image_w: i32, area_ratio: f32) -> u64 {
    let chassis = config::get().chassis;
    let half_width = (image_w / 2).max(1) as f32;
    let norm = (offset.abs() as f32 / half_width).min(1.0);
    let damp = (1.0 - area_ratio.max(0.0)).clamp(chassis.proximity_damp_min, 1.0);
    (chassis.turn_pulse_gain_ms * norm * damp).round().clamp(
        chassis.turn_pulse_min_ms as f32,
        chassis.turn_pulse_max_ms as f32,
    ) as u64
}

/// 按参考帧宽等比缩放一个像素阈值。
fn scaled_px(px: i32, image_w: i32) -> i32 {
    ((px as f32) * image_w as f32 / config::get().chassis.reference_frame_width)
        .round()
        .max(1.0) as i32
}

/// 预测刹车系数:1.0 = 全速转,0.0 = 停止转向。
///
/// 两帧之间偏差缩小的量,就是"转一帧能划掉多少像素"的实测值(`travel`)——不用标定
/// 焦距或轮径。剩余偏差不足一帧行程时继续全速转,下一帧必然读到过冲,而修正永远迟到
/// 一帧,这就是远处的转过头。所以在 `travel × BRAKE_TRAVEL_MARGIN` 处开始收油、
/// 到 `travel` 处完全停转,让本体惯性把它停在中心附近。
///
/// 上一帧没看到球时没有可靠的行程量,返回 1.0(退回纯比例控制)。
fn brake_scale(offset: i32, prev_offset: Option<i32>) -> f32 {
    let Some(prev) = prev_offset else {
        return 1.0;
    };
    let travel = (prev.abs() - offset.abs()) as f32;
    if travel <= 0.0 {
        // 没在收敛(还没转起来,或被前进带来的方位变化抵消)→ 不刹车。
        return 1.0;
    }
    let margin = config::get().chassis.brake_travel_margin;
    let room = offset.abs() as f32;
    ((room - travel) / (travel * (margin - 1.0))).clamp(0.0, 1.0)
}

/// 接近速度分级:远处快跑,近了减速。进入抓取距离(≥ GRAB_AREA)后返回 0,
/// 那时只该对准、不该再往前顶。
#[cfg(test)]
fn approach_speed(area_ratio: f32) -> i32 {
    approach_speed_with_cfg(area_ratio, &config::get())
}

fn relative_distance(area_ratio: f32, cfg: &config::Config) -> f32 {
    let inv_a = 1.0 / area_ratio.max(1e-5).sqrt();
    let inv_grab = 1.0 / cfg.grab.grab_area.max(1e-5).sqrt();
    let inv_far = 1.0 / cfg.chassis.chase_far_area.max(1e-5).sqrt();
    ((inv_a - inv_grab) / (inv_far - inv_grab).max(1e-4)).clamp(0.0, 1.0)
}
fn target_velocity_mm_s(area_ratio: f32, cfg: &config::Config) -> f32 {
    let far = cfg.chassis.target_v_far_mm_s.max(0.0);
    if area_ratio >= cfg.grab.grab_area {
        return 0.0;
    }
    if area_ratio <= cfg.chassis.chase_far_area {
        return far;
    }
    let near = cfg.chassis.target_v_near_mm_s.clamp(80.0f32.min(far), far);
    near + (far - near) * relative_distance(area_ratio, cfg).sqrt()
}
fn closed_loop_forward_speed(
    area_ratio: f32,
    cfg: &config::Config,
    encoder_healthy: bool,
    odom: &Odometry,
    pi: &mut crate::odometry::VelocityPi,
    now: Instant,
) -> i32 {
    let ff = approach_speed_with_cfg(area_ratio, cfg).clamp(0, 100);
    let chassis = &cfg.chassis;
    if ff == 0
        || !(chassis.use_encoder_odom || cfg.smart())
        || chassis.vel_pi_kp <= 0.0
        || chassis.target_v_far_mm_s <= 0.0
        || !encoder_healthy
        || !odom.has_fresh_velocity(now, Duration::from_millis(160))
    {
        pi.reset();
        return ff;
    }
    let trim = pi.update(
        target_velocity_mm_s(area_ratio, cfg),
        odom.v_mm_s,
        now,
        chassis.vel_pi_kp,
        chassis.vel_pi_ki,
        25.0,
    );
    (ff + trim.round() as i32).clamp(20, 95)
}

fn approach_speed_with_cfg(area_ratio: f32, cfg: &config::Config) -> i32 {
    if area_ratio >= cfg.grab.grab_area {
        0
    } else if cfg.chassis.smooth_approach {
        if area_ratio <= cfg.chassis.chase_far_area {
            return cfg.chassis.chase_speed_far;
        }
        // 按物理距离 z ∝ 1/√area 构造等减速度曲线 v = v_near + (v_far - v_near) * √z_rel。
        let z_rel = relative_distance(area_ratio, cfg);
        let speed = cfg.chassis.chase_speed_near as f32
            + (cfg.chassis.chase_speed_far - cfg.chassis.chase_speed_near) as f32 * z_rel.sqrt();
        speed.round() as i32
    } else if area_ratio < cfg.chassis.chase_far_area {
        cfg.chassis.chase_speed_far
    } else if area_ratio < cfg.chassis.chase_mid_area {
        cfg.chassis.chase_speed_mid
    } else {
        cfg.chassis.chase_speed_near
    }
}

/// 后退脉冲结束后的静止观测窗(ms):车已刹停,等抓取序列期间持续观测的
/// EMA 吃进几帧新读数再复判。没有这段窗,复判用的还是后退前的贴脸读数,
/// 就会一段接一段无限退。
const BACKOFF_SETTLE_MS: u64 = 200;

/// 一段后退脉冲:墙钟定时跑满 `grab_backoff_ms`（若启用编码器里程计且配置了
/// `backoff_dist_mm`，达到目标距离即提前刹停），结束立即刹车。
fn backoff_pulse_with_odom(robot: &mut RobotState, motor: &mut Motor, cfg: &config::Config) {
    let speed = -cfg.chassis.backward_speed;
    let max_ms = cfg.grab.grab_backoff_ms;
    if (cfg.chassis.use_encoder_odom || cfg.smart())
        && cfg.grab.backoff_dist_mm > 0.0
        && motor.encoder_poll_ready()
    {
        let mut origin = None;
        if poll_position(robot, motor, cfg, true).is_some() && pose_trusted(robot, motor, cfg) {
            origin = Some((robot.odom.x_mm, robot.odom.y_mm));
        }
        let deadline = Instant::now() + Duration::from_millis(max_ms);
        while !stop_requested() {
            motor.drive(speed, speed);
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            thread::sleep((deadline - now).min(Duration::from_millis(30)));
            if !motor.encoder_poll_ready() {
                continue;
            }
            if poll_position(robot, motor, cfg, true).is_some() && pose_trusted(robot, motor, cfg) {
                let (x0, y0) = *origin.get_or_insert((robot.odom.x_mm, robot.odom.y_mm));
                if robot.odom.distance_from(x0, y0) >= cfg.grab.backoff_dist_mm {
                    break;
                }
            }
        }
        motor.brake();
    } else {
        drive_for(robot, motor, speed, speed, max_ms);
        motor.brake();
    }
    robot.needs_fresh_capture = true;
}

/// 直接进入一段后退脉冲(球底出镜头时的贴脸脱离路径;内部重置门控,把
/// 这轮当全新的"太近"处理)。分段节奏与 start_grab 的太近分支一致。
fn begin_backoff(robot: &mut RobotState) {
    robot.unsafe_range = false;
    robot.vel_pi.reset();
    robot.reverse_braked = false;
    robot.gate.reset();
    robot.backoff_retries = 0;
    robot.steer_phase = SteerPhase::Straight;
    robot.grab_phase = GrabPhase::Backoff;
}

/// 确认够近且居中后进入抓取序列。太近的话先安排一段后退,否则直接开始左转微调。
fn start_grab(robot: &mut RobotState, area_ratio: f32) {
    robot.transport = Default::default();
    robot.vel_pi.reset();
    robot.reverse_braked = false;
    robot.near_stall_anchor = None;
    robot.near_stiction_boost = 0;
    let cfg = config::get();
    robot.gate.reset();
    robot.backoff_retries = 0;
    robot.steer_phase = SteerPhase::Straight;

    if area_ratio >= cfg.grab.grab_area_max {
        eprintln!("[grab] too close, backing up first");
        robot.grab_phase = GrabPhase::Backoff;
    } else {
        if cfg.mapping() {
            robot.spatial.start_grab();
        }
        robot.grab_phase = GrabPhase::Turn;
    }
}

/// 抓取序列走完最后一格之后的去向。
///
/// `verdict` 是抬臂结束时读回的夹爪判定:`Missed`(空合)时球根本不在爪上,
/// 无论 `bucket_mode` 都不能往下走 —— 去追桶就是抱着空爪跑一圈,
/// 所以直接走开爪归位的收尾,回追球重新逼近。
///
/// `bucket_mode` 为真且夹到了球:球已在手上,不进放开的三段收尾,而是直接转入
/// “追蓝桶 → 放进桶”流程(`robot.bucket.start()`),由主循环的 `bucket.is_active()`
/// 分支接管。为假(旧行为):回初始位置 → 原地松爪 → 继续追球。
///
/// 单独抽出来是因为 `arm.grab()` 阻塞约 3.7s(`arm.rs:62-75`),想验证这一段就得绕开它。
fn finish_grab(
    robot: &mut RobotState,
    motor: &Motor,
    now: Instant,
    bucket_mode: bool,
    verdict: GrabVerdict,
) {
    eprintln!("[grab] stage=lift_check parallel=false verdict={verdict:?}");
    robot.last_transport_verify = None;
    robot.transport_miss_streak = 0;
    let cfg = config::get();
    robot.track = BallTrack::default();
    robot.pending_lift_verify = None;
    if matches!(verdict, GrabVerdict::Missed { .. })
        || (matches!(verdict, GrabVerdict::Unknown) && cfg.arm.grab_verify)
    {
        // 空合:开爪归位后回追球,重新走一轮 追球 → 抓球,不进桶流程。
        eprintln!("[grab] {verdict:?} -> reopen and resume chase");
        record_grab_miss(robot, motor, now, &cfg);
        robot.gate.reset();
        robot.steer_phase = SteerPhase::Straight;
        robot.grab_phase = GrabPhase::Closing {
            until: now + Duration::from_millis(cfg.grab.grab_close_ms),
        };
        return;
    }
    robot.consecutive_misses = 0;
    if cfg.mapping() {
        robot.spatial.verify(true, now, &cfg);
    }
    if bucket_mode {
        // 与桶流程唯一的分岔点:不松爪,夹着球去找桶。
        eprintln!("[bucket] ball held -> searching for bucket");
        robot.grab_phase = GrabPhase::Idle;
        robot.status = RobotStatus::ChaseTennis;
        robot.gate.reset();
        robot.miss_count = 0;
        robot.steer_phase = SteerPhase::Straight;
        robot.bucket.start();
        return;
    }
    robot.grab_phase = GrabPhase::Closing {
        until: now + Duration::from_millis(cfg.grab.grab_close_ms),
    };
}

/// Backoff 到期的复判结果。旧行为是"盲退固定时长就直接盲转",退没退到位
/// 全看电池/地面;现在用抓取序列期间持续观测的 ema 重新量一次再分支。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BackoffNext {
    /// 仍然太近(面积达上限或球底仍出镜头)且重试未封顶:再退一段。
    ReBackoff,
    /// 落在可抓带内:停车，交回视觉确认偏移和驻留时间。
    Recheck,
    /// 退过头/球丢了/封顶仍贴脸:取消本次抓取,回追球重新逼近。
    Abort,
}

fn backoff_next(area: f32, clipped: bool, cfg: &config::Config, retries: u32) -> BackoffNext {
    // 裁切区里面积被钉在饱和值附近不再变化,ema 可能远低于 grab_area_max;
    // 所以"球底出镜头"单独就是"仍然太近",与面积判定取并。
    let too_close = area >= cfg.grab.grab_area_max || clipped;
    if too_close && retries < GRAB_BACKOFF_RETRY_MAX {
        BackoffNext::ReBackoff
    } else if too_close {
        // 重试封顶仍贴脸:盲转硬抓比放弃危险得多,回追球重新平滑逼近。
        BackoffNext::Abort
    } else if area < cfg.grab.grab_area {
        BackoffNext::Abort
    } else {
        BackoffNext::Recheck
    }
}

fn handle_backoff_abort(
    robot: &mut RobotState,
    motor: &mut Motor,
    cfg: &config::Config,
    area: f32,
    clipped: bool,
) {
    let still_close = clipped || area >= cfg.grab.grab_area_max;
    eprintln!("[grab] backoff ended median={area:.3} clipped={clipped} blocked={still_close}");
    motor.brake();
    if still_close && cfg.mapping() {
        robot.spatial.cooldown_blocked(Instant::now(), cfg);
    }
    robot.gate.reset();
    robot.prev_ema = None;
    robot.track = BallTrack::default();
    robot.blocked_clip = still_close;
    robot.grab_phase = GrabPhase::Idle;
    robot.status = RobotStatus::ChaseTennis;
    robot.steer_phase = SteerPhase::Straight;
}

/// 推进抓取状态机:每段只在进入时发一次指令,到期后切换下一段。
/// 底盘指令按帧重发(ESP32 锁存目标转速,重发只是保险,不会叠加)。
///
/// `bucket_mode` 决定抓完这一格球后的去向:真 → 转入追桶/放桶;假 → 原地松爪回追球。
fn advance_grab(robot: &mut RobotState, motor: &mut Motor, arm: &mut Arm, bucket_mode: bool) {
    advance_grab_with_cfg(
        robot,
        motor,
        arm,
        bucket_mode,
        &config::get(),
        Instant::now(),
    );
}

#[derive(Debug, PartialEq, Eq)]
enum ClampPollDecision {
    Continue,
    EarlyHeld,
    EarlyMissed,
}
fn eval_clamp_early_pulse(
    pulse: Option<i32>,
    prev_pulse: &mut Option<i32>,
    stall_hits: &mut u8,
    cfg: &config::ArmConfig,
) -> ClampPollDecision {
    use crate::arm::claw_verdict_from_pulse;
    let Some(current) = pulse else {
        *prev_pulse = None;
        *stall_hits = 0;
        return ClampPollDecision::Continue;
    };
    let verdict = claw_verdict_from_pulse(pulse, cfg);
    let previous = prev_pulse.replace(current);
    let stable = previous.is_some_and(|prev| {
        current.abs_diff(prev) <= cfg.clamp_stall_delta_pulse.max(1) as u32
            && std::mem::discriminant(&claw_verdict_from_pulse(Some(prev), cfg))
                == std::mem::discriminant(&verdict)
    });
    if !stable {
        *stall_hits = 0;
        return ClampPollDecision::Continue;
    }
    *stall_hits = stall_hits.saturating_add(1);
    if *stall_hits < cfg.clamp_stable_samples.max(2) - 1 {
        return ClampPollDecision::Continue;
    }
    match verdict {
        GrabVerdict::Held { .. } => ClampPollDecision::EarlyHeld,
        GrabVerdict::Missed { .. } if cfg.verify_after_close => ClampPollDecision::EarlyMissed,
        _ => ClampPollDecision::Continue,
    }
}

fn advance_grab_with_cfg(
    robot: &mut RobotState,
    motor: &mut Motor,
    arm: &mut Arm,
    bucket_mode: bool,
    cfg: &config::Config,
    now: Instant,
) {
    match robot.grab_phase {
        GrabPhase::Idle => {}

        GrabPhase::Backoff => {
            // 后退脉冲必须按墙钟/编码器距离跑完:位移是硬输出,不能由帧节奏决定。
            if take_lowered_arm(robot) {
                arm.grab_pos();
            }
            backoff_pulse_with_odom(robot, motor, cfg);
            robot.settle_samples = SettleSamples::after_pulse();
            robot.gate.reset();
            robot.grab_phase = GrabPhase::BackoffSettle {
                until: Instant::now() + Duration::from_millis(BACKOFF_SETTLE_MS),
            };
        }

        GrabPhase::BackoffSettle { until } => {
            if now < until {
                return;
            }
            // 车已静止:用这几帧观测到的中位数复判距离。
            motor.brake();
            let (area, clipped) = match robot.settle_samples.decision() {
                Some(reading) => reading,
                None if now.duration_since(until) < Duration::from_millis(450) => return,
                None => (0.0, false),
            };
            match backoff_next(area, clipped, cfg, robot.backoff_retries) {
                BackoffNext::ReBackoff => {
                    robot.backoff_retries += 1;
                    eprintln!(
                        "[grab] still too close (median={:.3} clipped={}), backing up again {}/{}",
                        area, clipped, robot.backoff_retries, GRAB_BACKOFF_RETRY_MAX
                    );
                    robot.grab_phase = GrabPhase::Backoff;
                }
                BackoffNext::Recheck => {
                    eprintln!("[grab] backoff median={area:.3} -> verify alignment");
                    robot.gate.reset();
                    robot.gate.observe(area, cfg);
                    robot.prev_ema = None;
                    robot.grab_phase = GrabPhase::Idle;
                    robot.status = RobotStatus::ChaseTennis;
                }
                BackoffNext::Abort => handle_backoff_abort(robot, motor, cfg, area, clipped),
            }
        }

        GrabPhase::Turn => {
            eprintln!("[grab] lowering, blind_turns={}", cfg.grab.grab_turn_count);
            let finished_at = robot.arm_lower_finish_at.take();
            let pre_lowered_at = robot.arm_pre_lowered_at.take();
            let had_blind_turn = cfg.grab.grab_turn_count > 0;
            if had_blind_turn {
                blind_turn_sequence(robot, motor);
                robot.needs_fresh_capture = true;
            }
            motor.brake();
            if stop_requested() {
                return;
            }
            let settle_ms = if let Some(finished) = finished_at.filter(|_| !had_blind_turn) {
                let remaining = cfg
                    .arm
                    .pre_lower_settle_ms
                    .saturating_sub(now.saturating_duration_since(finished).as_millis() as u64);
                let full = pre_lowered_at.map_or(0, |start| {
                    cfg.arm
                        .grab_settle_pre_close_ms
                        .saturating_sub(now.saturating_duration_since(start).as_millis() as u64)
                });
                remaining.max(full)
            } else if let Some(started_at) = pre_lowered_at.filter(|_| !had_blind_turn) {
                let elapsed_ms = now.saturating_duration_since(started_at).as_millis() as u64;
                let remaining_full = cfg.arm.grab_settle_pre_close_ms.saturating_sub(elapsed_ms);
                let min_pre_elapsed = pre_lower_ready_ms(&cfg.arm);
                if elapsed_ms < min_pre_elapsed {
                    // 预降刚发出不久、机械臂仍在半空：按完整下压时间补足剩余等待，严防空中提前闭爪。
                    arm.lower();
                    if cfg.arm.pre_lower_min_ms > 0 {
                        cfg.arm
                            .grab_settle_pre_close_ms
                            .max(cfg.arm.pre_lower_settle_ms)
                    } else {
                        remaining_full.max(cfg.arm.pre_lower_settle_ms)
                    }
                } else {
                    arm.lower_finish();
                    cfg.arm.pre_lower_settle_ms.max(remaining_full)
                }
            } else {
                arm.lower();
                cfg.arm.grab_settle_pre_close_ms
            };
            let lower_started = if had_blind_turn { Instant::now() } else { now };
            // 借机械臂物理下压的空闲窗口预热桶色 LUT，既不阻塞冷启动首帧，也不拖慢首次找桶。
            if bucket_mode {
                bucket::warmup_lut();
            }
            if settle_ms == 0 {
                // Concurrent `lower_finish` already completed during braking/dwell:
                // close the claw immediately without wasting an extra Lowering tick.
                eprintln!("[grab] closing claw");
                arm.close();
                robot.grab_phase = GrabPhase::Clamping {
                    started: lower_started,
                    until: lower_started + Duration::from_millis(cfg.arm.grab_settle_close_ms),
                    last_poll: None,
                    prev_pulse: None,
                    stall_hits: 0,
                };
            } else {
                robot.grab_phase = GrabPhase::Lowering {
                    until: lower_started + Duration::from_millis(settle_ms),
                };
            }
        }
        GrabPhase::Lowering { until } if now >= until => {
            if cfg.grab.settled_pickup && arm.lower_blocked(&cfg.arm) {
                motor.brake();
                thread::sleep(Duration::from_millis(75));
                if stop_requested() {
                    return;
                }
                if arm.lower_blocked(&cfg.arm) {
                    eprintln!("[pickup] lower blocked, reopen and realign");
                    record_grab_miss(robot, motor, Instant::now(), cfg);
                    arm.grab_pos();
                    robot.pickup.recover(Instant::now(), cfg);
                    robot.gate.reset();
                    robot.track = BallTrack::default();
                    robot.prev_ema = None;
                    robot.needs_fresh_capture = true;
                    robot.grab_phase = GrabPhase::Homing {
                        until: Instant::now() + Duration::from_millis(cfg.grab.grab_home_ms),
                    };
                    return;
                }
            }
            if stop_requested() {
                return;
            }
            eprintln!("[grab] closing claw");
            arm.close();
            let started = Instant::now();
            robot.grab_phase = GrabPhase::Clamping {
                started,
                until: started + Duration::from_millis(cfg.arm.grab_settle_close_ms),
                last_poll: None,
                prev_pulse: None,
                stall_hits: 0,
            };
        }
        GrabPhase::Clamping {
            started,
            until,
            mut last_poll,
            mut prev_pulse,
            mut stall_hits,
        } => {
            let decision = if now >= until {
                if cfg.arm.verify_after_close {
                    match arm.verify_once() {
                        GrabVerdict::Missed { pulse } => {
                            prev_pulse = Some(pulse);
                            ClampPollDecision::EarlyMissed
                        }
                        GrabVerdict::Held { pulse } => {
                            prev_pulse = Some(pulse);
                            ClampPollDecision::EarlyHeld
                        }
                        GrabVerdict::Unknown => {
                            prev_pulse = None;
                            ClampPollDecision::EarlyHeld
                        }
                    }
                } else {
                    ClampPollDecision::EarlyHeld
                }
            } else if cfg.arm.grab_verify
                && cfg.arm.clamp_early_poll_ms > 0
                && now.saturating_duration_since(started)
                    >= Duration::from_millis(cfg.arm.clamp_early_poll_ms)
                && last_poll.is_none_or(|last| {
                    now.saturating_duration_since(last)
                        >= Duration::from_millis(cfg.arm.clamp_early_interval_ms.max(15))
                })
            {
                let pulse = arm.read_claw_pulse_fast(Duration::from_millis(40), &cfg.arm);
                last_poll = Some(now.max(Instant::now()));
                eval_clamp_early_pulse(pulse, &mut prev_pulse, &mut stall_hits, &cfg.arm)
            } else {
                return;
            };
            match decision {
                ClampPollDecision::Continue => {
                    robot.grab_phase = GrabPhase::Clamping {
                        started,
                        until,
                        last_poll,
                        prev_pulse,
                        stall_hits,
                    }
                }
                ClampPollDecision::EarlyHeld => {
                    robot.close_confirmed = cfg.arm.grab_verify
                        && matches!(
                            crate::arm::claw_verdict_from_pulse(prev_pulse, &cfg.arm),
                            GrabVerdict::Held { .. }
                        );
                    if now < until {
                        eprintln!(
                            "[grab] PRAD stall early-held ({}ms, pulse {:?}) -> lifting",
                            now.saturating_duration_since(started).as_millis(),
                            prev_pulse
                        );
                    }
                    eprintln!("[grab] lifting");
                    if cfg.grab.settled_pickup
                        && robot.close_confirmed
                        && cfg.arm.held_tighten_deg > 0.
                    {
                        arm.lift_holding(&cfg.arm);
                    } else {
                        arm.lift();
                    }
                    let started = Instant::now();
                    robot.grab_phase = GrabPhase::Lifting {
                        started,
                        until: started + Duration::from_millis(cfg.arm.grab_settle_lift_ms),
                    };
                }
                ClampPollDecision::EarlyMissed => {
                    eprintln!(
                        "[grab] early verify missed (pulse {:?}) -> fast reopen without lifting",
                        prev_pulse
                    );
                    record_grab_miss(robot, motor, Instant::now(), cfg);
                    arm.grab_pos();
                    maybe_miss_backoff(robot, motor, cfg);
                    robot.gate.reset();
                    robot.track = BallTrack::default();
                    robot.steer_phase = SteerPhase::Straight;
                    robot.grab_phase = GrabPhase::Homing {
                        until: Instant::now() + Duration::from_millis(cfg.grab.grab_home_ms),
                    };
                }
            }
        }
        GrabPhase::Lifting { started, until } => {
            if now >= until {
                let Some(verdict) = lift_verdict(arm, cfg) else {
                    motor.brake();
                    robot.close_confirmed = false;
                    robot.grab_phase = GrabPhase::Lifting {
                        started,
                        until: now + Duration::from_millis(200),
                    };
                    return;
                };
                let missed = matches!(verdict, GrabVerdict::Missed { .. })
                    || (matches!(verdict, GrabVerdict::Unknown) && cfg.arm.grab_verify);
                if !missed {
                    remove_grabbed_ball_from_map(robot, motor, cfg);
                }
                if missed {
                    maybe_miss_backoff(robot, motor, cfg);
                }
                finish_grab(robot, motor, Instant::now(), bucket_mode, verdict);
            } else if bucket_mode
                && cfg.arm.lift_turn_delay_ms > 0
                && (!cfg.arm.verify_after_close || robot.close_confirmed)
                && now.saturating_duration_since(started)
                    >= Duration::from_millis(cfg.arm.lift_turn_delay_ms)
            {
                // 球已离地：不等整段抬臂走完，立即转入追桶转向，抬臂到期时异步补验夹爪。
                eprintln!("[bucket] ball cleared floor -> parallel lift & bucket search");
                robot.pending_lift_verify = Some(until);
                robot.grab_phase = GrabPhase::Idle;
                robot.status = RobotStatus::ChaseTennis;
                robot.gate.reset();
                robot.miss_count = 0;
                robot.steer_phase = SteerPhase::Straight;
                robot.track = BallTrack::default();
                robot.bucket.start();
            }
        }
        GrabPhase::Lowering { .. } => {}

        GrabPhase::Closing { until } => {
            if now < until {
                return;
            }
            arm.grab_pos();
            robot.grab_phase = GrabPhase::Releasing {
                until: now + Duration::from_millis(cfg.grab.grab_release_ms),
            };
        }

        GrabPhase::Releasing { until } => {
            if now < until {
                return;
            }
            arm.release();
            if cfg.mapping() && robot.spatial.world.carried.is_some() {
                robot.spatial.drop_ball(now);
            }
            robot.grab_phase = GrabPhase::Homing {
                until: now + Duration::from_millis(cfg.grab.grab_home_ms),
            };
        }

        GrabPhase::Homing { until } => {
            if now < until {
                return;
            }
            eprintln!("[grab] ball released, resuming chase");
            robot.grab_phase = GrabPhase::Idle;
            robot.status = RobotStatus::ChaseTennis;
            robot.gate.reset();
            robot.miss_count = 0;
        }
    }
}

/// 抓取盲转阶段左右轮的目标转速:方向直接由 `[grab] grab_turn_direction` 给出,
/// `Left` 为左轮回退、右轮前进(前-后/后-前),`Right` 镜像成左轮前进、右轮回退。
/// 不叠加底盘接线极性(那是追球/搜索的事)。
fn grab_turn_wheels(speed: i32, direction: config::GrabTurnDirection) -> (i32, i32) {
    match direction {
        config::GrabTurnDirection::Right => (speed, -speed),
        config::GrabTurnDirection::Left => (-speed, speed),
    }
}

/// 盲转微调的一步:按当前方向转 `ms`,或者静置 `ms` 等惯性停稳。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TurnStep {
    Drive(u64),
    Settle(u64),
}

/// 盲转微调的时间表。纯数据,单元测试直接钉住段序与时长。
///
/// 每段都是固定时长,而不是"转到看不见球为止"之类的闭环:爪子与相机之间有
/// 装配常量偏心,补的就是这个常量。末尾多留一段静置,停稳后再下爪。
fn blind_turn_plan(cfg: &config::Config) -> Vec<TurnStep> {
    if cfg.grab.grab_turn_count <= 0 {
        return Vec::new();
    }
    let turns = cfg.grab.grab_turn_count;
    let mut plan = Vec::with_capacity(turns as usize * 2);
    for i in 0..turns {
        if i > 0 {
            plan.push(TurnStep::Settle(cfg.grab.grab_turn_gap_ms));
        }
        plan.push(TurnStep::Drive(cfg.grab.grab_turn_ms));
    }
    plan.push(TurnStep::Settle(cfg.grab.grab_turn_gap_ms));
    plan
}

/// 按墙钟驱动一段,期间按固定节奏重发目标速度。结束点由 deadline 决定,
/// 而不是"下一次调用时再判断"——脉冲长度因此与主循环帧节奏无关。
fn drive_for(robot: &mut RobotState, motor: &mut Motor, left: i32, right: i32, ms: u64) {
    let cfg = config::get();
    let deadline = Instant::now() + Duration::from_millis(ms);
    loop {
        if stop_requested() {
            motor.brake();
            return;
        }
        motor.drive(left, right);
        if cfg.mapping()
            && deadline.saturating_duration_since(Instant::now()) > Duration::from_millis(18)
        {
            poll_position(robot, motor, &cfg, false);
        }
        let now = Instant::now();
        if now >= deadline {
            return;
        }
        thread::sleep((deadline - now).min(Duration::from_millis(BLIND_TURN_RESEND_MS)));
    }
}

/// 执行整段盲转微调。每段结束主动 brake 而不是 standby 滑行:滑行会把上一段的
/// 残余角动量带进下一段,每段实际转量就随"上一段结束时轮子转多快"漂。
fn blind_turn_sequence(robot: &mut RobotState, motor: &mut Motor) {
    let cfg = config::get();
    let (left, right) = grab_turn_wheels(cfg.grab.grab_turn_speed, cfg.grab.grab_turn_direction);
    for step in blind_turn_plan(&cfg) {
        if stop_requested() {
            motor.brake();
            return;
        }
        match step {
            TurnStep::Drive(ms) => {
                drive_for(robot, motor, left, right, ms);
                motor.brake();
            }
            TurnStep::Settle(ms) => thread::sleep(Duration::from_millis(ms)),
        }
    }
}

fn scaled_center_margin(image_w: i32) -> i32 {
    let chassis = config::get().chassis;
    ((chassis.center_margin as f32) * image_w as f32 / chassis.reference_frame_width)
        .round()
        .max(1.0) as i32
}

fn proximity_center_margin(image_w: i32, area_ratio: f32) -> i32 {
    let base = scaled_center_margin(image_w) as f32;
    let gain = config::get().chassis.margin_proximity_gain;
    (base * (1.0 + gain * area_ratio.max(0.0))).round().max(1.0) as i32
}

fn sleep_us(us: u64) {
    thread::sleep(Duration::from_micros(us));
}

#[cfg(test)]
mod tests {
    #[test]
    fn p0_blocked_camera_brakes_before_late_frame_and_rejects_reuse() {
        use crate::frame_feed::{Requested, Stamp, CONTROL_WAIT};
        let (wake, blocked) = std::sync::mpsc::channel::<()>();
        let mut feed = Requested::spawn(move |_| {
            blocked.recv().map_err(|_| std::io::ErrorKind::BrokenPipe)?;
            Ok(())
        })
        .unwrap();
        let mut buffer = crate::camera::CameraFrame::default();
        let mut motor = crate::motor::Motor::mock();
        motor.drive(70, 68);
        assert!(motor.is_commanding_motion());
        let start = std::time::Instant::now();
        let read = feed.capture(&mut buffer, start).map(|delivered| Stamp {
            requested: start,
            delivered,
            sequence: 53,
        });
        let err = super::check_capture_deadline(&mut motor, start, read).unwrap_err();
        let elapsed = start.elapsed();
        assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
        assert!(!motor.is_commanding_motion());
        assert!(elapsed >= CONTROL_WAIT && elapsed < CONTROL_WAIT * 3);
        eprintln!("camera stall -> mock brake in {elapsed:?}");
        wake.send(()).unwrap();
        assert!(feed
            .capture(&mut buffer, std::time::Instant::now())
            .is_err());
        assert!(feed.failed());
    }

    #[test]
    fn p0_camera_late_success_brakes_even_if_just_delivered() {
        let mut motor = crate::motor::Motor::mock();
        motor.drive(70, 70);
        let now = std::time::Instant::now();
        let late = crate::frame_feed::Stamp {
            sequence: 53,
            requested: now - std::time::Duration::from_micros(9_000_688),
            delivered: now,
        };
        assert!(super::check_capture_deadline(&mut motor, now, Ok(late)).is_err());
        assert!(!motor.is_commanding_motion());
    }

    #[test]
    fn p0_camera_requests_one_frame_per_control_step() {
        let mut feed = crate::frame_feed::Requested::spawn({
            let mut n = 0;
            move |buffer| {
                n += 1;
                buffer.pixels.clear();
                buffer.pixels.push(n);
                Ok(())
            }
        })
        .unwrap();
        let mut buffer = crate::camera::CameraFrame::default();
        for seq in 1..=8 {
            let now = std::time::Instant::now();
            assert!(feed.capture(&mut buffer, now).unwrap() >= now);
            assert_eq!(buffer.pixels, [seq]);
        }
    }

    #[test]
    fn observer_skips_transient_errors_and_bounds_recovery() {
        use std::io::{Error, ErrorKind};
        let mut health = super::ObservationHealth::default();
        let timeout = || Err::<i32, _>(Error::from(ErrorKind::TimedOut));
        assert_eq!(health.sample(0, timeout()).unwrap(), None);
        assert_eq!(health.sample(1, timeout()).unwrap(), None);
        assert_eq!(health.sample(2, Ok(17)).unwrap(), Some(17));
        assert_eq!(health.consecutive, 0);
        assert_eq!(health.sample(3, timeout()).unwrap(), None);
        assert_eq!(health.sample(4, timeout()).unwrap(), None);
        assert_eq!(
            health.sample(5, timeout()).unwrap_err().kind(),
            ErrorKind::TimedOut
        );
        assert_eq!(health.errors, 5);
        let mut health = super::ObservationHealth::default();
        assert!(health
            .sample::<i32>(0, Err(ErrorKind::BrokenPipe.into()))
            .is_err());
    }

    #[test]
    fn dual_class_chase_updates_bucket_hint_without_hsv_and_respects_ball_conf() {
        let mut items = [ball(100., 100., 20.), ball(480., 200., 100.)];
        items[0].score = 0.46;
        items[1].cls = 1;
        items[1].score = 0.7;
        let cfg = config::BucketConfig::default();
        let frame = crate::bucket::FrameView {
            pixels: &[],
            width: 640,
            height: 360,
            planar: crate::camera::PlanarFormat::I422,
        };
        assert!(
            crate::bucket::verified_yolo_bucket(frame, &items, None, &cfg)
                .unwrap()
                .cx
                > 320
        );
        assert!(BallTrack::default()
            .select_with_odom(&items, 640, 360, 3, None, 0.50, None, Instant::now())
            .is_none());
        // Low-score cls=0 (admitted when yolo_conf < ball_conf) must not trigger the
        // crowd penalty on a valid adjacent ball.
        let real = ball(320., 180., 30.);
        let mut sub_thresh = ball(326., 180., 30.);
        sub_thresh.score = 0.46;
        let with_noise = [real, sub_thresh];
        let clean = [real];
        assert_eq!(
            super::acquisition_score(&with_noise[0], 640, 360, &with_noise, 0.50),
            super::acquisition_score(&clean[0], 640, 360, &clean, 0.50)
        );
        // Bucket vision_mode=Hsv stays inactive even with a 2-class model.
        assert!(!config::BucketVisionMode::Hsv.active(Some(2)));
        assert!(config::BucketVisionMode::Hybrid.active(Some(2)));
        assert!(!config::BucketVisionMode::Hybrid.active(Some(1)));
    }

    #[test]
    fn p1_field_limit_preserves_single_and_unlimited_modes() {
        for count in [2, 3, 10] {
            let mut trial = super::DepositCount::default();
            for step in 1..=count {
                assert_eq!(
                    trial.finished(false, Some(count), Duration::ZERO),
                    step == count
                );
            }
        }
        assert!(super::DepositCount::default().finished(true, Some(10), Duration::ZERO));
        let mut continuous = super::DepositCount::default();
        for _ in 0..12 {
            assert!(!continuous.finished(false, None, Duration::ZERO));
        }
    }

    #[test]
    fn p0_moving_wheel_blocks_release_even_with_low_average_velocity() {
        let cfg = toml::from_str::<config::Config>(include_str!("../profiles/06-p0.toml")).unwrap();
        let started = Instant::now();
        let phase = super::BucketPhase::Braking {
            started,
            until: started + Duration::from_millis(cfg.bucket.brake_ms),
        };
        let mut odom = crate::odometry::Odometry::default();
        odom.update_timed(0, 0, &cfg.chassis, cfg.motor.ppr, started);
        let sample = started + Duration::from_millis(100);
        odom.update_timed(-100, 0, &cfg.chassis, cfg.motor.ppr, sample);
        assert!(odom.is_physically_stopped(cfg.chassis.stop_v_mm_s, sample));
        assert!(!super::bucket_stop_confirmed(
            phase, &odom, true, &cfg, sample
        ));
        let stopped = sample + Duration::from_millis(60);
        odom.update_timed(-100, 0, &cfg.chassis, cfg.motor.ppr, stopped);
        assert!(super::bucket_stop_confirmed(
            phase, &odom, true, &cfg, stopped
        ));
    }

    #[test]
    fn bucket_stop_requires_a_fresh_sample_after_braking_and_a_healthy_encoder() {
        let (mut cfg, mut robot, now) = feedback_fixture();
        cfg.bucket.instant_stop_release = true;
        cfg.chassis.stop_v_mm_s = 50.0;
        let phase = super::BucketPhase::Braking {
            started: now,
            until: now + Duration::from_millis(500),
        };
        robot.odom.v_mm_s = 0.0;
        assert!(!super::bucket_stop_confirmed(
            phase,
            &robot.odom,
            true,
            &cfg,
            now
        ));
        let sampled = now + Duration::from_millis(30);
        robot
            .odom
            .update_timed(0, 0, &cfg.chassis, cfg.motor.ppr, sampled);
        robot.odom.v_mm_s = 0.0;
        assert!(super::bucket_stop_confirmed(
            phase,
            &robot.odom,
            true,
            &cfg,
            sampled
        ));
        assert!(!super::bucket_stop_confirmed(
            phase,
            &robot.odom,
            false,
            &cfg,
            sampled
        ));
        assert!(!super::bucket_stop_confirmed(
            phase,
            &robot.odom,
            true,
            &cfg,
            sampled + Duration::from_millis(161)
        ));
        robot.odom.omega_rad_s = 0.7;
        assert!(!super::bucket_stop_confirmed(
            phase,
            &robot.odom,
            true,
            &cfg,
            sampled
        ));
    }

    #[test]
    fn pose_trusted_survives_stationary_arm_gap_but_rejects_unhealthy_encoder() {
        let (mut cfg, mut robot, now) = feedback_fixture();
        cfg.chassis.multi_ball = true;
        cfg.chassis.arena_map = true;
        cfg.grab.cooldown_sec = 15;
        let after_arm_gap = now + Duration::from_secs(1);
        robot.arena_map.observe_ball(300.0, 500.0, after_arm_gap);

        // 1. Healthy encoder whose velocity sample aged >160ms during stationary arm grab:
        //    2D pose is STILL valid for cooldown & ArenaMap search hints.
        let healthy_motor = Motor::mock();
        assert!(!super::usable_pose(
            &robot,
            &healthy_motor,
            &cfg,
            after_arm_gap
        ));
        assert!(super::pose_trusted(&robot, &healthy_motor, &cfg));
        for _ in 0..2 {
            super::record_grab_miss(&mut robot, &healthy_motor, after_arm_gap, &cfg);
        }
        let dist = super::approx_ball_dist_mm(robot.last_ball_area.max(cfg.grab.grab_area));
        let (x, y) = robot.odom.project_ball(dist, robot.last_ball_bearing);
        assert!(robot.odom.is_cooled_down(x, y, after_arm_gap));
        super::reset_after_bucket(&mut robot, &healthy_motor, after_arm_gap, &cfg);
        assert_eq!(robot.next_search_hint, Some(-1));

        // 2. Tripped/unhealthy encoder MUST NOT record cooldowns or emit search hints.
        let (_, mut bad_robot, _) = feedback_fixture();
        bad_robot
            .arena_map
            .observe_ball(300.0, 500.0, after_arm_gap);
        let mut tripped_motor = Motor::mock();
        tripped_motor.mock_encoder_failures(3);
        assert!(!super::pose_trusted(&bad_robot, &tripped_motor, &cfg));
        for _ in 0..2 {
            super::record_grab_miss(&mut bad_robot, &tripped_motor, after_arm_gap, &cfg);
        }
        assert!(!bad_robot.odom.is_cooled_down(x, y, after_arm_gap));
        super::reset_after_bucket(&mut bad_robot, &tripped_motor, after_arm_gap, &cfg);
        assert!(bad_robot.next_search_hint.is_none());
    }

    #[test]
    fn scan_waits_for_feedback_without_consuming_search_on_a_single_miss() {
        let mut motor = Motor::mock();
        let mut state = RobotState::default();
        let cfg = config::Config::default();
        let now = Instant::now();
        motor.mock_encoder_failures(1);
        super::field::search(&mut state, &mut motor, 640, now, &cfg);
        assert_eq!(state.action, "scan_feedback_wait");
        assert!(!state.scan.active());
        assert!(!motor.is_commanding_motion());
        assert_eq!(state.field_abort, None);
        motor.mock_encoder_failures(2);
        super::field::search(&mut state, &mut motor, 640, now, &cfg);
        assert_eq!(state.field_abort, Some("scan_feedback_lost"));
    }

    fn feedback_fixture() -> (config::Config, RobotState, Instant) {
        let mut cfg = config::Config::default();
        cfg.chassis.use_encoder_odom = true;
        cfg.chassis.vel_pi_kp = 0.045;
        cfg.chassis.target_v_far_mm_s = 680.;
        cfg.chassis.target_v_near_mm_s = 180.;
        cfg.chassis.reverse_brake_speed = 30;
        cfg.chassis.reverse_brake_ms = 1;
        let now = Instant::now();
        let mut robot = RobotState::default();
        robot.odom.update_timed(
            0,
            0,
            &cfg.chassis,
            cfg.motor.ppr,
            now - Duration::from_millis(50),
        );
        robot
            .odom
            .update_timed(500, 500, &cfg.chassis, cfg.motor.ppr, now);
        (cfg, robot, now)
    }
    #[test]
    fn velocity_pi_degrades_to_feedforward_when_encoder_unhealthy_or_stale() {
        let (mut cfg, mut robot, now) = feedback_fixture();
        let ff = super::approach_speed_with_cfg(0.01, &cfg);
        robot.odom.v_mm_s = 50.;
        for (enabled, healthy, age, expected) in [
            (true, true, 0, ff + 25),
            (true, false, 0, ff),
            (true, true, 161, ff),
            (false, true, 0, ff),
        ] {
            cfg.chassis.use_encoder_odom = enabled;
            assert_eq!(
                super::closed_loop_forward_speed(
                    0.01,
                    &cfg,
                    healthy,
                    &robot.odom,
                    &mut robot.vel_pi,
                    now + Duration::from_millis(age)
                ),
                expected
            );
        }
    }
    #[test]
    fn target_velocity_curve_is_bounded_and_monotone() {
        let (cfg, _, _) = feedback_fixture();
        assert_eq!(super::target_velocity_mm_s(0., &cfg), 680.);
        let mut last = 680.;
        for tick in 1..100 {
            let area = cfg.grab.grab_area * tick as f32 / 100.;
            let v = super::target_velocity_mm_s(area, &cfg);
            assert!((180.0..=last).contains(&v));
            last = v;
        }
        assert_eq!(super::target_velocity_mm_s(cfg.grab.grab_area, &cfg), 0.);
    }
    #[test]
    fn reverse_pulse_brake_fires_once_and_never_oscillates() {
        use crate::commands::{take, Event};
        let (mut cfg, mut robot, now) = feedback_fixture();
        robot.odom.v_mm_s = 400.;
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        for (enabled, speed, expected) in [
            (false, 400., false),
            (true, 200., false),
            (true, 400., true),
            (true, 400., false),
        ] {
            take();
            cfg.chassis.use_encoder_odom = enabled;
            robot.odom.v_mm_s = speed;
            super::pre_brake_actions(&mut robot, &mut motor, &mut arm, &cfg, now, true, false);
            let events = take();
            assert_eq!(
                events
                    .iter()
                    .any(|event| matches!(event, Event::Motor(0x10, _))),
                expected
            );
            assert!(events
                .iter()
                .any(|event| matches!(event, Event::Motor(0x12, _))));
        }
        assert!(robot.reverse_braked && robot.needs_fresh_capture);
    }
    #[test]
    fn reverse_pulse_brake_clamps_duration_and_speed() {
        let (mut cfg, _, _) = feedback_fixture();
        cfg.chassis.reverse_brake_ms = 500;
        cfg.chassis.reverse_brake_speed = 90;
        assert_eq!(super::reverse_pulse(&cfg.chassis), (-45, 80));
        cfg.chassis.reverse_brake_speed = 1;
        assert_eq!(super::reverse_pulse(&cfg.chassis), (-15, 80));
    }
    #[test]
    fn brake_lower_finish_skips_duplicate_command_and_trims_settle() {
        use crate::commands::{take, Event};
        let (mut cfg, mut robot, now) = feedback_fixture();
        cfg.arm.brake_lower_finish_area = 0.3;
        cfg.grab.grab_turn_count = 0;
        cfg.arm.pre_lower_finish_ms = 150;
        cfg.arm.pre_lower_settle_ms = 180;
        cfg.arm.grab_settle_pre_close_ms = 600;
        robot.gate.ema = 0.35;
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        robot.arm_pre_lowered_at = Some(now);
        super::pre_brake_actions(&mut robot, &mut motor, &mut arm, &cfg, now, true, false);
        assert!(robot.arm_lower_finish_at.is_none());
        robot.arm_pre_lowered_at = Some(now - Duration::from_secs(1));
        super::pre_brake_actions(&mut robot, &mut motor, &mut arm, &cfg, now, true, false);
        let fin_at = robot.arm_lower_finish_at.unwrap();
        // Partial overlap (100ms elapsed < 180ms settle): enters Lowering with 80ms left and no duplicate lower command.
        let mut partial = robot;
        partial.grab_phase = GrabPhase::Turn;
        take();
        super::advance_grab_with_cfg(
            &mut partial,
            &mut motor,
            &mut arm,
            true,
            &cfg,
            fin_at + Duration::from_millis(100),
        );
        assert!(
            matches!(partial.grab_phase, GrabPhase::Lowering { until } if until == fin_at + Duration::from_millis(180))
        );
        assert!(!take().iter().any(|event| matches!(event, Event::Servo(_))));

        // Full overlap (190ms elapsed >= 180ms settle): skips Lowering completely and jumps straight to arm.close() + Clamping!
        let end = fin_at + Duration::from_millis(190);
        robot.grab_phase = GrabPhase::Turn;
        take();
        super::advance_grab_with_cfg(&mut robot, &mut motor, &mut arm, true, &cfg, end);
        assert!(matches!(robot.grab_phase, GrabPhase::Clamping { .. }));
        let cmds: Vec<String> = take()
            .into_iter()
            .filter_map(|e| match e {
                Event::Servo(s) => Some(s),
                _ => None,
            })
            .collect();
        assert_eq!(
            cmds.len(),
            1,
            "only close (#002) should be emitted, got {cmds:?}"
        );
        assert!(
            cmds[0].starts_with("#002"),
            "expected claw close, got {cmds:?}"
        );
    }
    #[test]
    fn backoff_lifts_arm_if_lower_finish_was_triggered() {
        use crate::commands::{take, Event};
        let mut cfg = config::Config::default();
        cfg.grab.grab_backoff_ms = 1;
        let now = Instant::now();
        let mut robot = RobotState {
            arm_lower_finish_at: Some(now),
            grab_phase: GrabPhase::Backoff,
            ..Default::default()
        };
        take();
        super::advance_grab_with_cfg(
            &mut robot,
            &mut Motor::mock(),
            &mut Arm::mock(),
            true,
            &cfg,
            now,
        );
        let events = take();
        let arm = events
            .iter()
            .position(|e| matches!(e, Event::Servo(_)))
            .unwrap();
        let reverse = events
            .iter()
            .position(|e| matches!(e, Event::Motor(0x10, _)))
            .unwrap();
        assert!(arm < reverse);
        assert!(robot.arm_lower_finish_at.is_none() && robot.needs_fresh_capture);
    }
    fn clamp_fixture() -> (config::Config, RobotState, Instant) {
        let mut cfg = config::Config::default();
        cfg.arm.grab_verify = true;
        cfg.arm.clamp_early_poll_ms = 100;
        cfg.arm.clamp_early_interval_ms = 25;
        cfg.grab.miss_backoff_ms = 1;
        let now = Instant::now();
        let robot = RobotState {
            grab_phase: GrabPhase::Clamping {
                started: now - Duration::from_millis(140),
                until: now + Duration::from_secs(1),
                last_poll: None,
                prev_pulse: None,
                stall_hits: 0,
            },
            ..Default::default()
        };
        (cfg, robot, now)
    }
    #[test]
    fn field_clamp_traces_do_not_signal_a_grip_on_empty_closures() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let rows = include_str!("../calibration/field-data/fullcal-eHCjBd/arm_prad.csv");
        for (stage, duration) in [
            ("close_empty_sweep", "260"),
            ("ball_close_fast", "300"),
            ("ball_close_std", "420"),
        ] {
            let mut previous = None;
            let mut hits = 0;
            let mut empty = false;
            for row in rows.lines().skip(1) {
                let fields: Vec<_> = row.split(',').collect();
                if fields[0] != stage
                    || fields[1] != duration
                    || fields[2].parse::<u64>().unwrap() < cfg.arm.clamp_early_poll_ms
                {
                    continue;
                }
                let decision = super::eval_clamp_early_pulse(
                    Some(fields[5].parse().unwrap()),
                    &mut previous,
                    &mut hits,
                    &cfg.arm,
                );
                assert!(
                    !matches!(decision, super::ClampPollDecision::EarlyHeld),
                    "{row}"
                );
                empty |= matches!(decision, super::ClampPollDecision::EarlyMissed);
            }
            assert!(empty, "{stage}");
        }
    }

    #[test]
    fn field_clamp_replays_all_trigger_trials_against_post_lift_verdicts() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let mut counts = [0; 2];
        let mut decisions = Vec::new();
        let mut premature = 0;
        let mut delayed = 0;
        for run in [
            "grabcal-EejnfO",
            "grabcal-macmll",
            "grabcal-McEGHg",
            "grabcal-MHbOgB",
            "grabcal-McaoEm",
        ] {
            let read = |name: &str| {
                std::fs::read_to_string(format!("calibration/field-data/{run}/{name}.csv")).unwrap()
            };
            let pulses = read("arm_prad");
            for trial in read("spot_trials").lines().skip(1) {
                let fields: Vec<_> = trial.split(',').collect();
                assert_eq!(fields[14].parse::<i32>().unwrap(), cfg.arm.close_time_ms);
                let held = fields[17] == "held";
                let final_verdict = crate::arm::claw_verdict_from_pulse(
                    Some(fields[15].parse().unwrap()),
                    &cfg.arm,
                );
                assert_eq!(matches!(final_verdict, GrabVerdict::Held { .. }), held);
                counts[usize::from(held)] += 1;
                let readings: Vec<_> = pulses
                    .lines()
                    .skip(1)
                    .filter_map(|row| {
                        let data: Vec<_> = row.split(',').collect();
                        if data[0] != fields[0] || data[1] != "close" {
                            return None;
                        }
                        let elapsed = data[2].parse::<u64>().unwrap() + 20;
                        let pulse = data[5].parse::<i32>().ok().filter(|value| *value >= 0);
                        Some((elapsed, pulse))
                    })
                    .collect();
                let replay = |samples, offset, interval| {
                    let mut arm = cfg.arm;
                    arm.clamp_stable_samples = samples;
                    let mut previous = None;
                    let mut hits = 0;
                    let mut next = arm.clamp_early_poll_ms + offset;
                    readings.iter().find_map(|&(elapsed, pulse)| {
                        if elapsed < next || elapsed >= arm.grab_settle_close_ms {
                            return None;
                        }
                        next = elapsed + interval;
                        match super::eval_clamp_early_pulse(pulse, &mut previous, &mut hits, &arm) {
                            super::ClampPollDecision::Continue => None,
                            super::ClampPollDecision::EarlyHeld => Some((true, elapsed)),
                            super::ClampPollDecision::EarlyMissed => Some((false, elapsed)),
                        }
                    })
                };
                premature += usize::from(!held && matches!(replay(2, 0, 25), Some((true, _))));
                for interval in [cfg.arm.clamp_early_interval_ms, 32, 40, 50, 65, 90] {
                    for offset in [0, 8, 16, 24] {
                        let Some((early, elapsed)) =
                            replay(cfg.arm.clamp_stable_samples, offset, interval)
                        else {
                            assert!(interval > cfg.arm.clamp_early_interval_ms, "{run} {trial}");
                            delayed += 1;
                            continue;
                        };
                        assert_eq!(
                            held, early,
                            "{run} {trial} offset={offset} interval={interval}"
                        );
                        if offset == 0 && interval == cfg.arm.clamp_early_interval_ms {
                            decisions.push(elapsed);
                        }
                    }
                }
            }
        }
        decisions.sort_unstable();
        assert_eq!(counts, [20, 32]);
        assert_eq!(premature, 1);
        assert_eq!(delayed, 260);
        assert_eq!(decisions.len(), 52);
        assert_eq!(
            (decisions[0], decisions[25] + decisions[26], decisions[51]),
            (463, 994, 652)
        );
    }

    #[test]
    fn field_pre_lower_cannot_skip_the_measured_minimum_travel() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let now = Instant::now();
        let mut robot = RobotState {
            grab_phase: GrabPhase::Turn,
            arm_pre_lowered_at: Some(now - Duration::from_millis(500)),
            ..Default::default()
        };
        robot.gate.ema = 0.37;
        let mut arm = Arm::mock();
        super::maybe_brake_lower_finish(&mut robot, &mut arm, &cfg, now, true, false);
        assert!(robot.arm_lower_finish_at.is_none());
        super::advance_grab_with_cfg(&mut robot, &mut Motor::mock(), &mut arm, true, &cfg, now);
        assert!(
            matches!(robot.grab_phase, GrabPhase::Lowering { until } if until == now + Duration::from_millis(cfg.arm.grab_settle_pre_close_ms))
        );
    }

    #[test]
    fn pending_lift_turns_only_on_recent_memory_after_clamp_confirmation() {
        use crate::{
            geometry::{Kind, Measurement, Point, Pose},
            navigation::Guidance,
            odometry::Alignment,
            world_map::Observation,
        };
        let cfg: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let start = Instant::now();
        let mut robot = RobotState {
            pending_lift_verify: Some(start + Duration::from_secs(1)),
            ..Default::default()
        };
        robot.bucket.start();
        let mut motor = Motor::mock();
        let observation = Observation {
            measurement: Measurement {
                local: Point {
                    forward: 0.,
                    left: 900.,
                },
                error_mm: 25.,
                confidence: 0.94,
            },
            width: 145.,
            source: 0,
        };
        for step in 0..4 {
            let now = start + Duration::from_millis(step * 40);
            robot.spatial.encoder((0, 0), now, false, &cfg);
            robot.spatial.world.begin_frame(now, &cfg);
            robot
                .spatial
                .world
                .observe(Kind::Bucket, &[observation], Pose::default(), now, &cfg);
        }
        let now = start + Duration::from_millis(160);
        robot.spatial.world.begin_frame(now, &cfg);
        robot.spatial.alignment = Alignment::Ok;
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[],
            false,
            now,
            &cfg
        ));
        assert_eq!(robot.spatial.guidance, Guidance::Hold);
        robot.close_confirmed = true;
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[],
            false,
            now,
            &cfg
        ));
        assert_eq!(robot.spatial.guidance, Guidance::Rotate(-30));
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[],
            false,
            now + Duration::from_millis(150),
            &cfg
        ));
        assert_eq!(robot.spatial.guidance, Guidance::Hold);
    }

    #[test]
    fn pending_lift_cannot_approach_or_release_even_with_visible_bucket() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let now = Instant::now();
        let mut robot = RobotState {
            pending_lift_verify: Some(now + Duration::from_millis(100)),
            close_confirmed: true,
            ..Default::default()
        };
        robot.bucket.start();
        let mut motor = Motor::mock();
        crate::commands::take();
        let bucket = crate::bucket::BucketResult {
            x: 50,
            y: 5,
            w: 540,
            h: 350,
            cx: 320,
            cy: 180,
            area_ratio: 0.8,
        };
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[bucket],
            false,
            now,
            &cfg
        ));
        assert_eq!(robot.spatial.guidance, crate::navigation::Guidance::Hold);
        assert!(crate::commands::take()
            .iter()
            .all(|event| matches!(event, crate::commands::Event::Motor(0x12, _))));
    }

    #[test]
    fn clamp_early_exit_held_on_two_stationary_pulses() {
        let (cfg, mut robot, now) = clamp_fixture();
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        // Default ArmConfig: open=140° (pulse ~1537), close=90° (pulse ~1167), tol=15° (cutoff 105° ~1278).
        // Ball-held ~120° -> pulse ~1389 (strictly inside (105°, 132.5°]).
        let held_p = 1389;
        for (tick, pulse) in [
            (0, Some(held_p + 60)),
            (1, Some(held_p)),
            (2, None),
            (3, Some(held_p - 2)),
            (4, Some(held_p - 4)),
        ] {
            Arm::mock_pulses([pulse, None]);
            super::advance_grab_with_cfg(
                &mut robot,
                &mut motor,
                &mut arm,
                true,
                &cfg,
                now + Duration::from_millis(tick * 40),
            );
            assert_eq!(
                matches!(robot.grab_phase, GrabPhase::Lifting { .. }),
                tick == 4
            );
        }

        // Adversarial: claw stuck wide open at id2_angle_open (~140°, pulse 1537) for 2 polls
        // must NOT trigger a false EarlyHeld lift!
        let (cfg2, mut open_robot, now2) = clamp_fixture();
        for tick in [0u64, 40, 80] {
            Arm::mock_pulses([Some(1537), None]);
            super::advance_grab_with_cfg(
                &mut open_robot,
                &mut motor,
                &mut arm,
                true,
                &cfg2,
                now2 + Duration::from_millis(tick),
            );
            assert!(
                matches!(open_robot.grab_phase, GrabPhase::Clamping { .. }),
                "wide-open claw at id2_angle_open must never fire EarlyHeld"
            );
        }
    }

    #[test]
    fn lowered_arm_creep_and_engaged_clip_do_not_thrash_and_pi_trims_downward() {
        use crate::commands::{take, Event};
        let (mut cfg, mut robot, now) = feedback_fixture();
        cfg.arm.brake_lower_finish_area = 0.34;
        cfg.arm.pre_lower_area = 0.16;
        cfg.chassis.chase_speed_near = 28;
        let mut arm = Arm::mock();

        // 1. Centered creep inside finish zone keeps lowered claw without thrashing to grab_pos.
        robot.gate.ema = 0.36;
        robot.arm_pre_lowered_at = Some(now - Duration::from_millis(300));
        robot.arm_lower_finish_at = Some(now - Duration::from_millis(50));
        take();
        super::settle_lowered_arm_for_creep(&mut robot, &mut arm, &cfg, now, true, false);
        assert!(robot.arm_lower_finish_at.is_some());
        assert!(take().is_empty());

        // 2. Off-center creep lifts ONLY back to pre_lower (not full grab_pos) and clears finish timestamp.
        take();
        super::settle_lowered_arm_for_creep(&mut robot, &mut arm, &cfg, now, false, false);
        assert!(robot.arm_lower_finish_at.is_none());
        assert_eq!(robot.arm_pre_lowered_at, Some(now));
        assert!(take().iter().any(|e| matches!(e, Event::Servo(_))));

        // 3. Transport drop verify is skipped inside bucket brake zone to avoid blind coasting.
        let mut t_cfg = cfg;
        t_cfg.arm.grab_verify = true;
        t_cfg.bucket.transport_verify_ms = 1;
        t_cfg.bucket.area_brake = 0.55;
        let mut t_robot = RobotState::default();
        t_robot.bucket.force_approaching(0.65);
        t_robot.last_transport_verify = Some(now - Duration::from_secs(1));
        Arm::mock_pulses([Some(t_cfg.arm.pulse_min); 2]);
        super::poll_transport_drop_verify(&mut t_robot, &mut Motor::mock(), &mut arm, now, &t_cfg);
        assert!(
            t_robot.bucket.is_active(),
            "transport verify must skip PRAD polling inside bucket brake zone"
        );

        // 4. Fresh-battery downward PI trim can slow below chase_speed_near (28) down to stiction floor (20).
        let mut pi_cfg = cfg;
        pi_cfg.chassis.chase_speed_near = 28;
        pi_cfg.chassis.chase_speed_far = 68;
        pi_cfg.chassis.smooth_approach = true;
        pi_cfg.chassis.vel_pi_kp = 0.08;
        pi_cfg.chassis.target_v_far_mm_s = 680.0;
        pi_cfg.chassis.target_v_near_mm_s = 180.0;
        robot.odom.v_mm_s = 450.0;
        robot.vel_pi.reset();
        let cmd = super::closed_loop_forward_speed(
            0.38,
            &pi_cfg,
            true,
            &robot.odom,
            &mut robot.vel_pi,
            now,
        );
        assert!(
            (20..28).contains(&cmd),
            "fresh-battery overspeed near ball must trim below chase_speed_near (28) down to >=20, got {cmd}"
        );
    }
    #[test]
    fn clamp_early_exit_missed_aborts_when_verify_after_close_enabled() {
        for enabled in [false, true] {
            let (mut cfg, mut robot, now) = clamp_fixture();
            cfg.arm.verify_after_close = enabled;
            let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
            Arm::mock_pulses([Some(cfg.arm.pulse_min); 2]);
            for tick in [0, 50] {
                super::advance_grab_with_cfg(
                    &mut robot,
                    &mut motor,
                    &mut arm,
                    true,
                    &cfg,
                    now + Duration::from_millis(tick),
                );
            }
            assert_eq!(
                matches!(robot.grab_phase, GrabPhase::Homing { .. }),
                enabled
            );
            assert_eq!(robot.needs_fresh_capture, enabled);
        }
    }
    #[test]
    fn transport_verify_ignores_unknown_and_aborts_on_double_missed_without_cooldown() {
        let (mut cfg, mut robot, now) = feedback_fixture();
        cfg.arm.grab_verify = true;
        cfg.bucket.transport_verify_ms = 1;
        cfg.grab.cooldown_sec = 15;
        cfg.chassis.multi_ball = true;
        robot.consecutive_misses = 1;
        robot.bucket.start();
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        for (pair, drop) in [
            ([None, None], false),
            ([Some(cfg.arm.pulse_min), Some(cfg.arm.pulse_max)], false),
            ([Some(cfg.arm.pulse_min); 2], true),
        ] {
            robot.last_transport_verify = Some(now - Duration::from_secs(1));
            Arm::mock_pulses(pair);
            super::poll_transport_drop_verify(&mut robot, &mut motor, &mut arm, now, &cfg);
            assert_eq!(!robot.bucket.is_active(), drop);
        }
        assert!(matches!(robot.grab_phase, GrabPhase::Homing { .. }));
        assert!(robot.needs_fresh_capture);
        assert_eq!(robot.consecutive_misses, 1);
        assert!(robot.last_transport_verify.is_none());
        assert_eq!(robot.transport_miss_streak, 0);
    }
    use super::{
        advance_grab, advance_steer_phase, approach_speed, backoff_next, ball_bottom_clipped,
        blind_turn_plan, blind_turn_sequence, brake_scale, finish_grab, grab_turn_wheels,
        handle_detections, on_frame_error, proximity_center_margin, pulse_ms, scaled_center_margin,
        scaled_px, steer_turn, straight_forward, turn_amplitude, turn_forward_bias, BackoffNext,
        BallTrack, GrabGate, GrabPhase, RobotState, RobotStatus, SteerPhase, TurnStep,
        CHASE_SPEED_FAR, CHASE_SPEED_MID, CHASE_SPEED_NEAR, CORRECT_SETTLE_MS, GRAB_AREA,
        GRAB_BACKOFF_RETRY_MAX, LANE_BREAK_PX, TURN_INPLACE_AREA, TURN_PULSE_GAIN_MS,
        TURN_PULSE_MAX_MS, TURN_PULSE_MIN_MS, TURN_PULSE_SPEED, TURN_PULSE_SPEED_DIFF,
    };
    use crate::arm::{Arm, GrabVerdict};
    use crate::config::{self, GrabTurnDirection};
    use crate::detector::{Box2d, Detection};
    use crate::motor::Motor;
    use std::time::{Duration, Instant};

    const W: i32 = 640;

    /// 推进一帧转向阶段(无历史偏差)。
    fn step(robot: &mut RobotState, offset: i32, area_ratio: f32, now: Instant) {
        advance_steer_phase(robot, offset, None, W, area_ratio, now);
    }

    fn ball(x: f32, y: f32, size: f32) -> Detection {
        Detection {
            bbox: crate::detector::Box2d {
                x,
                y,
                w: size,
                h: size,
            },
            score: 0.9,
            ..Default::default()
        }
    }

    fn board_profile() -> config::Config {
        toml::from_str(include_str!("../profiles/01-safe-baseline.toml")).unwrap()
    }

    #[test]
    fn p0_control_sample_separates_commands_feedback_and_brakes() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let initial = super::control_sample(&robot, &motor, &cfg);
        assert_eq!(initial.pwm, None);
        assert_eq!(initial.ticks, None);
        assert_eq!(initial.encoder_age_us, None);
        motor.drive(-40, 45);
        motor.last_encoder_ticks = Some((-227, 300));
        motor.encoder_sample_time = Some(Instant::now() - Duration::from_millis(25));
        motor.encoder_failures = 1;
        robot.spatial.reason = "visual_only";
        robot.spatial.local.odom.v_mm_s = 25.0;
        robot.spatial.local.odom.omega_rad_s = 0.75;
        robot.bucket.force_approaching(0.2);
        let moving = super::control_sample(&robot, &motor, &cfg);
        assert!(matches!(moving.pwm, Some((left, right)) if left < 0 && right > 0));
        assert_eq!(moving.ticks, Some((-227, 300)));
        assert!(moving.encoder_age_us.unwrap() >= 25_000);
        assert_eq!(moving.encoder_failures, 1);
        assert_eq!(moving.reason, "visual_only");
        assert_eq!(moving.v_mm_s, 25.0);
        assert_eq!(moving.omega_rad_s, 0.75);
        assert_eq!(moving.tracked_bucket_area, Some(0.2));
        assert_eq!(moving.state, "bucket_approach");
        motor.brake();
        let braking = super::control_sample(&robot, &motor, &cfg);
        assert_eq!(braking.pwm, None);
        assert_eq!(braking.ticks, moving.ticks);
    }

    #[test]
    fn p0_visual_grab_verify_deposit_and_stop() {
        let mut cfg: config::Config =
            toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        cfg.grab.miss_backoff_ms = 0;
        config::with_test_config(cfg, || {
            use crate::bucket::{
                BucketOutcome, BucketPhase, BucketResult, BucketVision, FrameView,
            };
            use crate::geometry::{Kind, Measurement, Point, Pose};
            use crate::world_map::Observation;
            let mut robot = RobotState::default();
            let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
            let now = Instant::now();
            let observation = Observation {
                measurement: Measurement {
                    local: Point::polar(145., 0.),
                    error_mm: 24.,
                    confidence: 0.95,
                },
                width: 308.,
                source: 0,
            };
            for _ in 0..3 {
                robot
                    .spatial
                    .world
                    .observe(Kind::Ball, &[observation], Pose::default(), now, &cfg);
            }
            robot.spatial.quality = crate::odometry::Quality::Good;
            let mut stages = 0;
            for index in 0..=24 {
                let at = now - Duration::from_millis((25 - index) * 60);
                robot.spatial.encoder((0, 0), at, false, &cfg);
                // At width 205 the scaled aim is +54 px. Final pickup uses +64 px.
                let sample = if index < 2 {
                    ball(374., 180., 205.)
                } else if robot.arm_pre_lowered_at.is_some() {
                    let mut shadow = ball(386., 218., 324.64);
                    shadow.bbox.h = 284.;
                    assert!(super::effective_ball_area_ratio(&shadow, 640, 360, &cfg).1);
                    shadow
                } else {
                    ball(384., 180., 308.)
                };
                let offset = super::handle_at(
                    &[sample],
                    (640, 360),
                    None,
                    &mut robot,
                    &mut motor,
                    &mut arm,
                    at,
                );
                assert!(offset.is_some_and(|pixels| pixels.abs() <= 10));
                if index < 2 {
                    assert!(robot.arm_pre_lowered_at.is_none());
                }
                if robot.action == "stage" {
                    stages += 1;
                }
                if matches!(robot.grab_phase, GrabPhase::Turn) {
                    break;
                }
            }
            assert_eq!(stages, 1);
            assert!(matches!(robot.grab_phase, GrabPhase::Turn));
            assert!(!motor.is_commanding_motion());
            super::advance_grab_with_cfg(
                &mut robot,
                &mut motor,
                &mut arm,
                true,
                &cfg,
                Instant::now(),
            );
            let GrabPhase::Lowering { until } = robot.grab_phase else {
                panic!("missing lower stroke")
            };
            super::advance_grab_with_cfg(&mut robot, &mut motor, &mut arm, true, &cfg, until);
            let GrabPhase::Clamping { started, .. } = robot.grab_phase else {
                panic!("missing clamp")
            };
            for (elapsed, pulse) in [(436, 940), (496, 939), (556, 939)] {
                assert!(matches!(robot.grab_phase, GrabPhase::Clamping { .. }));
                Arm::mock_pulses([Some(pulse), None]);
                super::advance_grab_with_cfg(
                    &mut robot,
                    &mut motor,
                    &mut arm,
                    true,
                    &cfg,
                    started + Duration::from_millis(elapsed),
                );
            }
            let GrabPhase::Lifting { started, until } = robot.grab_phase else {
                panic!("missing lift")
            };
            assert!(robot.close_confirmed);
            let turning = started + Duration::from_millis(350);
            super::advance_grab_with_cfg(&mut robot, &mut motor, &mut arm, true, &cfg, turning);
            assert_eq!(robot.pending_lift_verify, Some(until));
            assert_eq!(robot.bucket.phase(), BucketPhase::Find);
            let target = BucketResult {
                x: 0,
                y: 0,
                w: 640,
                h: 360,
                cx: 320,
                cy: 180,
                area_ratio: 1.,
            };
            assert!(super::guide_bucket(
                &mut robot,
                &mut motor,
                &[target],
                true,
                turning,
                &cfg
            ));
            assert!(!motor.is_commanding_motion());
            for pulse in [Some(835), None] {
                let mut failed = robot;
                Arm::mock_pulses([pulse, None]);
                super::poll_pending_lift_verify(&mut failed, &mut motor, &mut arm, until, &cfg);
                assert!(!failed.bucket.is_active());
                assert!(failed.spatial.world.carried.is_none());
                assert!(matches!(failed.grab_phase, GrabPhase::Homing { .. }));
                assert!(!motor.is_commanding_motion());
            }
            Arm::mock_pulses([Some(951), None]);
            super::poll_pending_lift_verify(&mut robot, &mut motor, &mut arm, until, &cfg);
            assert!(robot.spatial.world.carried.is_some());
            let mut vision = BucketVision::default();
            let mut step_bucket = |robot: &mut RobotState, time: Instant, stopped: bool| {
                robot.bucket.bind_frame(Some(target));
                robot.bucket.step_with_hybrid(
                    FrameView {
                        width: 640,
                        height: 360,
                        pixels: &[],
                        planar: crate::camera::PlanarFormat::I422,
                    },
                    &mut motor,
                    &mut arm,
                    time,
                    &mut vision,
                    &cfg.bucket,
                    false,
                    None,
                    stopped,
                    None,
                );
            };
            for index in 1..=6 {
                step_bucket(&mut robot, until + Duration::from_millis(index * 60), false);
                if matches!(robot.bucket.phase(), BucketPhase::Braking { .. }) {
                    break;
                }
            }
            let BucketPhase::Braking { started, .. } = robot.bucket.phase() else {
                panic!("missing brake")
            };
            robot.spatial.encoder((0, 0), started, false, &cfg);
            let stopped_at = started + Duration::from_millis(100);
            robot.spatial.encoder((0, 0), stopped_at, false, &cfg);
            let stopped = super::bucket_stop_confirmed(
                robot.bucket.phase(),
                &robot.spatial.local.odom,
                true,
                &cfg,
                stopped_at,
            );
            assert!(stopped);
            step_bucket(&mut robot, stopped_at, stopped);
            let BucketPhase::DepositRelease { until } = robot.bucket.phase() else {
                panic!("missing release")
            };
            robot.spatial.release_at(stopped_at, stopped, &cfg);
            assert!(robot.spatial.world.carried.is_none());
            robot
                .bucket
                .step_timed_with_distance(&mut motor, &mut arm, until, None);
            let BucketPhase::Backoff { until } = robot.bucket.phase() else {
                panic!("missing retreat")
            };
            robot.bucket.step_timed_with_distance(
                &mut motor,
                &mut arm,
                until - Duration::from_millis(600),
                None,
            );
            assert!(motor.is_commanding_motion());
            assert_eq!(
                robot
                    .bucket
                    .step_timed_with_distance(&mut motor, &mut arm, until, None),
                BucketOutcome::Finished
            );
            assert!(!motor.is_commanding_motion());
            assert!(cfg.bucket.stop_after_deposit);
        });
    }

    #[test]
    fn p2_ambiguous_rim_cannot_release_even_when_stopped() {
        use crate::bucket::{BucketPhase, BucketResult, BucketVision, FrameView};
        let cfg: config::Config = toml::from_str(include_str!("../profiles/08-p2.toml")).unwrap();
        config::with_test_config(cfg, || {
            let mut robot = RobotState::default();
            let mut motor = Motor::mock();
            let mut arm = Arm::mock();
            let mut vision = BucketVision::default();
            let frame = FrameView {
                width: 640,
                height: 360,
                pixels: &[],
                planar: crate::camera::PlanarFormat::I422,
            };
            let rim = BucketResult {
                x: 0,
                y: 0,
                w: 640,
                h: 360,
                cx: 320,
                cy: 180,
                area_ratio: 1.,
            };
            robot.bucket.start();
            let mut step = |robot: &mut RobotState, time, stopped, results: &[BucketResult]| {
                if stopped {
                    assert!(!super::guide_bucket(
                        robot, &mut motor, results, true, time, &cfg
                    ));
                } else {
                    robot.bucket.bind_frame(Some(rim));
                }
                robot.bucket.step_with_hybrid(
                    frame,
                    &mut motor,
                    &mut arm,
                    time,
                    &mut vision,
                    &cfg.bucket,
                    false,
                    None,
                    stopped,
                    None,
                );
            };
            let now = Instant::now();
            for i in 1..=6 {
                step(
                    &mut robot,
                    now + Duration::from_millis(i * 60),
                    false,
                    &[rim],
                );
                if matches!(robot.bucket.phase(), BucketPhase::Braking { .. }) {
                    break;
                }
            }
            let BucketPhase::Braking { started, .. } = robot.bucket.phase() else {
                panic!("missing brake")
            };
            let ready = started + Duration::from_millis(cfg.bucket.min_brake_ms);
            step(&mut robot, ready, true, &[rim, rim]);
            assert_eq!(robot.spatial.reason, "pair_lost");
            assert!(matches!(robot.bucket.phase(), BucketPhase::Braking { .. }));
            step(&mut robot, ready + Duration::from_millis(60), true, &[rim]);
            assert!(matches!(
                robot.bucket.phase(),
                BucketPhase::DepositRelease { .. }
            ));
        });
    }

    #[test]
    fn assist_bucket_requires_fresh_visual_confirmation_across_turns() {
        use crate::bucket::{BucketPhase, BucketResult, BucketVision, FrameView};
        use crate::commands::{take, Event};
        use crate::geometry::{Kind, Measurement, Point, Pose};
        use crate::world_map::Observation;
        let mut cfg: config::Config =
            toml::from_str(include_str!("../profiles/05-map-smart.toml")).unwrap();
        cfg.world_map.bucket_confirm_frames = 1;
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        robot.spatial.quality = crate::odometry::Quality::Good;
        robot.bucket.start();
        let start = Instant::now();
        let result = BucketResult {
            x: 250,
            y: 80,
            w: 140,
            h: 140,
            cx: 320,
            cy: 150,
            area_ratio: 0.08,
        };
        let observation = Observation {
            measurement: Measurement {
                local: Point::polar(1000., 0.),
                error_mm: 30.,
                confidence: 0.95,
            },
            width: 140.,
            source: 0,
        };
        take();
        for step in 0..6 {
            let now = start + Duration::from_millis(step * 60);
            robot.spatial.world.begin_frame(now, &cfg);
            if step == 2 {
                assert!(super::guide_bucket(
                    &mut robot,
                    &mut motor,
                    &[],
                    false,
                    now,
                    &cfg
                ));
                assert_eq!(robot.bucket.confirm_count(), 0);
                continue;
            }
            robot
                .spatial
                .world
                .observe(Kind::Bucket, &[observation], Pose::default(), now, &cfg);
            assert!(!super::guide_bucket(
                &mut robot,
                &mut motor,
                &[result],
                false,
                now,
                &cfg
            ));
            robot.bucket.step_with_hybrid(
                FrameView {
                    pixels: &[],
                    width: 640,
                    height: 360,
                    planar: crate::camera::PlanarFormat::I422,
                },
                &mut motor,
                &mut arm,
                now,
                &mut BucketVision::default(),
                &cfg.bucket,
                false,
                None,
                false,
                None,
            );
            let expected = if step == 5 {
                BucketPhase::Approaching
            } else {
                BucketPhase::Find
            };
            assert_eq!(robot.bucket.phase(), expected);
        }
        assert!(take()
            .iter()
            .all(|event| matches!(event, Event::Motor(0x12, _))));
    }

    #[test]
    fn assist_actuator_rejects_translation_and_hands_visual_control_back() {
        use crate::commands::{take, Event};
        use crate::navigation::Guidance;
        let cfg = toml::from_str(include_str!("../profiles/05-map-smart.toml")).unwrap();
        let mut motor = Motor::mock();
        for blocked in [Guidance::Arc(31, 48), Guidance::Shift(28), Guidance::Hold] {
            take();
            assert!(super::apply_guidance(
                Guidance::Rotate(-63),
                &mut motor,
                &cfg
            ));
            let wheels: Vec<_> = take()
                .into_iter()
                .filter_map(|event| match event {
                    Event::Motor(0x10, payload) => {
                        Some(i16::from_be_bytes([payload[1], payload[2]]))
                    }
                    _ => None,
                })
                .collect();
            assert_eq!(wheels.len(), 2);
            assert!(wheels[0] < 0 && wheels[0] == -wheels[1]);
            assert!(super::apply_guidance(blocked, &mut motor, &cfg));
            assert!(!motor.is_commanding_motion());
            assert!(take()
                .iter()
                .all(|event| !matches!(event, Event::Motor(0x10, _))));
        }
        for visual in [Guidance::Visual(0), Guidance::Legacy, Guidance::Search] {
            assert!(!super::apply_guidance(visual, &mut motor, &cfg));
            assert!(take().is_empty());
        }
    }

    #[test]
    fn assist_guide_bucket_brakes_on_frame_rejected_when_near_and_preserves_turn_hint() {
        use crate::bucket::{BucketPhase, BucketResult, BucketVision, FrameView};
        use crate::commands::{take, Event};
        use crate::geometry::{Kind, Measurement, Point, Pose};
        use crate::odometry::{Alignment, Quality};
        use crate::world_map::Observation;

        let mut cfg: config::Config =
            toml::from_str(include_str!("../profiles/05-map-smart.toml")).unwrap();
        cfg.world_map.bucket_confirm_frames = 1;
        cfg.bucket.confirm_frames = 1;
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        robot.spatial.quality = Quality::Good;
        robot.bucket.start();
        let start = Instant::now();

        // 1) Remember a bucket to the LEFT (+left) so assist_turn sets search_sign = -1.
        let obs_left = Observation {
            measurement: Measurement {
                local: Point {
                    forward: 0.,
                    left: 900.,
                },
                error_mm: 30.,
                confidence: 0.95,
            },
            width: 140.,
            source: 0,
        };
        robot
            .spatial
            .world
            .observe(Kind::Bucket, &[obs_left], Pose::default(), start, &cfg);
        robot
            .spatial
            .world
            .begin_frame(start + Duration::from_millis(60), &cfg);
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[],
            false,
            start + Duration::from_millis(60),
            &cfg,
        ));
        assert_eq!(robot.bucket.search_sign(), -1);
        // Simulate brake/unseen hold resetting BucketHunter: search_sign must stay -1 (left),
        // not revert to initial_search_dir (+1 right).
        robot.spatial.local.odom.theta_rad = std::f32::consts::FRAC_PI_2;
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[],
            false,
            start + Duration::from_millis(120),
            &cfg,
        ));
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[],
            false,
            start + Duration::from_millis(360),
            &cfg,
        ));
        assert_eq!(robot.bucket.search_sign(), -1);

        // 2) Enter BucketPhase::Approaching near the bucket, then inject StaleImage:
        // guide_bucket MUST brake (CMD_BRAKE 0x12) and return true, never coast with standby!
        let close_bucket = BucketResult {
            x: 160,
            y: 40,
            w: 320,
            h: 280,
            cx: 320,
            cy: 180,
            area_ratio: 0.40,
        };
        robot.bucket.bind_frame_confirmed(Some(close_bucket), false);
        robot.bucket.step_with_hybrid(
            FrameView {
                pixels: &[],
                width: 640,
                height: 360,
                planar: crate::camera::PlanarFormat::I422,
            },
            &mut motor,
            &mut arm,
            start + Duration::from_millis(400),
            &mut BucketVision::default(),
            &cfg.bucket,
            false,
            None,
            false,
            None,
        );
        assert_eq!(robot.bucket.phase(), BucketPhase::Approaching);
        robot.spatial.alignment = Alignment::StaleImage;
        take();
        assert!(super::guide_bucket(
            &mut robot,
            &mut motor,
            &[close_bucket],
            true,
            start + Duration::from_millis(450),
            &cfg,
        ));
        assert_eq!(robot.spatial.reason, "frame_rejected");
        let events = take();
        assert!(
            !events.is_empty() && events.iter().all(|e| matches!(e, Event::Motor(0x12, _))),
            "expected CMD_BRAKE only on near frame_rejected, got {events:?}"
        );
    }

    #[test]
    fn assist_guide_ball_resets_stale_track_on_visual_close_and_hold() {
        use crate::bucket::FrameView;
        use crate::frame_feed::Stamp;
        use crate::navigation::Sightings;

        let cfg: config::Config =
            toml::from_str(include_str!("../profiles/05-map-smart.toml")).unwrap();
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        let start = Instant::now();
        robot.spatial.encoder((0, 0), start, false, &cfg);
        let t1 = start + Duration::from_millis(50);
        robot.spatial.encoder((0, 0), t1, false, &cfg);

        // Seed stale BallTrack on the far left (e.g. a previous ball).
        robot
            .track
            .select(&[ball(80., 180., 36.)], 640, 360, 8, None);
        assert!(robot.track.last.is_some());

        // Now a close bottom-clipped ball appears on the right (visual_close, plan.locked == None).
        let clipped_right = [Detection {
            score: 0.95,
            bbox: Box2d {
                x: 520.,
                y: 295.,
                w: 180.,
                h: 130.,
            },
            ..Default::default()
        }];
        robot.spatial.observe(
            Sightings {
                stamp: Stamp {
                    requested: t1,
                    delivered: t1,
                    sequence: 1,
                },
                frame: FrameView {
                    pixels: &[],
                    width: 640,
                    height: 360,
                    planar: crate::camera::PlanarFormat::I422,
                },
                balls: Some(&clipped_right),
                buckets: None,
                ball_conf: 0.5,
                carrying: false,
            },
            t1,
            &cfg,
        );
        let mut prev_offset = Some(-240);
        let (chosen, guided) = super::guide_ball(
            &mut robot,
            &mut motor,
            &mut arm,
            &clipped_right,
            640,
            360,
            false,
            t1,
            &mut prev_offset,
            &cfg,
        );
        assert!(!guided);
        assert_eq!(robot.spatial.reason, "visual_close");
        assert_eq!(chosen.len(), 1);
        assert!(prev_offset.is_none());
        // BallTrack MUST immediately accept the visual_close detection instead of stalling 8 frames!
        assert!(robot.track.select(chosen, 640, 360, 8, None).is_some());

        // StaleImage -> Guidance::Hold (!near) must also clear stale BallTrack.
        robot.spatial.alignment = crate::odometry::Alignment::StaleImage;
        let (_, hold_guided) = super::guide_ball(
            &mut robot,
            &mut motor,
            &mut arm,
            &clipped_right,
            640,
            360,
            false,
            t1 + Duration::from_millis(50),
            &mut prev_offset,
            &cfg,
        );
        assert!(hold_guided);
        assert!(robot.track.last.is_none());
    }

    #[test]
    fn board_search_sweeps_without_frame_count_reversals_and_bounds_blind_travel() {
        let mut search = super::BallSearch::default();
        let mut chassis = board_profile().chassis;
        let mut track = BallTrack::default();
        track.select(&[ball(70., 150., 40.)], 640, 360, 8, None);
        let start = Instant::now();
        let sweep = chassis.explore_sweep_ms;
        let drive = chassis.explore_drive_ms;
        assert!(sweep > 1000 && (1..=600).contains(&drive));
        let turn = (-chassis.idle_speed, chassis.idle_speed);
        let shift = (chassis.chase_speed_near, chassis.chase_speed_near);
        for cycle in 0..3 {
            let base = start + Duration::from_millis(cycle * (sweep + drive));
            for elapsed in (0..sweep).step_by(20) {
                track.missed += 1;
                let now = base + Duration::from_millis(elapsed);
                let sign = track.search_sign(640, Some(1));
                assert_eq!(search.wheels(now, sign, false, &chassis), turn);
            }
            let now = base + Duration::from_millis(sweep);
            let expected = if cycle < 2 { shift } else { turn };
            assert_eq!(search.wheels(now, -1, false, &chassis), expected);
        }
        chassis.turn_reverse = true;
        assert_eq!(search.wheels(start, -1, true, &chassis), (turn.1, turn.0));
        chassis.explore_drive_ms = 0;
        let mut disabled = super::BallSearch::default();
        disabled.wheels(start, 1, false, &chassis);
        let later = start + Duration::from_secs(60);
        assert_eq!(disabled.wheels(later, 1, true, &chassis), turn);
    }

    #[test]
    fn vision_error_and_reacquisition_cancel_search_travel() {
        let mut robot = RobotState::default();
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        robot.search.shifts = 1;
        robot.search.driving_until = Some(Instant::now() + Duration::from_secs(1));
        motor.drive(27, 27);
        on_frame_error(&mut robot, &mut motor, &mut arm);
        assert!(!motor.is_commanding_motion());
        assert!(robot.search.driving_until.is_none());
        assert_eq!(robot.search.shifts, 1);
        robot.search.driving_until = Some(Instant::now() + Duration::from_secs(1));
        handle_detections(
            &[ball(320., 160., 80.)],
            640,
            360,
            None,
            &mut robot,
            &mut motor,
            &mut arm,
        );
        assert_eq!(robot.search.shifts, 0);
        assert!(robot.search.driving_until.is_none());
    }

    #[test]
    fn board_grabs_in_the_logged_range_instead_of_reversing() {
        let cfg = board_profile();
        let mut clipped = ball(350., 226., 280.);
        clipped.bbox.h = 266.;
        let (area, unsafe_range) = super::effective_ball_area_ratio(&clipped, 640, 360, &cfg);
        assert!(!unsafe_range && area >= cfg.grab.grab_area);
        assert_eq!(backoff_next(0.314, false, &cfg, 0), BackoffNext::Recheck);
        assert_eq!(cfg.grab.grab_turn_count, 0);
        assert!(cfg.arm.grab_verify && cfg.bucket.chase_bucket);
        let start = Instant::now();
        let mut gate = GrabGate::default();
        for (index, observed) in [0.323, area, 0.314, 0.314, 0.314].into_iter().enumerate() {
            gate.observe(observed, &cfg);
            let now = start + Duration::from_millis(index as u64 * 45);
            assert_eq!(
                gate.step_with_motion(index >= 2, 350, 269, &cfg, now),
                index == 4
            );
        }
        assert_eq!(super::approach_speed_with_cfg(0.314, &cfg), 0);
        let far = super::approach_speed_with_cfg(0.006, &cfg);
        let mid = super::approach_speed_with_cfg(0.12, &cfg);
        let near = super::approach_speed_with_cfg(0.29, &cfg);
        assert!(far > 35 && far > mid && mid > near && near >= 20);
    }

    #[test]
    fn width_ranging_rejects_oversize_side_cut_and_sliver_even_during_dwell() {
        let cfg = board_profile();
        for (center, width, height) in [(350., 335., 270.), (90., 280., 240.), (350., 300., 95.)] {
            let mut item = ball(center, 360. - height / 2., width);
            item.bbox.h = height;
            assert!(super::effective_ball_area_ratio(&item, 640, 360, &cfg).1);
        }
        let mut robot = RobotState::default();
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        robot.gate.engaged = true;
        robot.gate.since = Some(Instant::now() - Duration::from_secs(1));
        robot.gate.ema = 0.44;
        for attempt in 1..=2 {
            handle_detections(
                &[ball(320., 180., 358.)],
                640,
                360,
                None,
                &mut robot,
                &mut motor,
                &mut arm,
            );
            assert!(!motor.is_commanding_motion());
            assert!(!robot.gate.engaged);
            assert_eq!(matches!(robot.grab_phase, GrabPhase::Backoff), attempt == 2);
        }
    }
    #[test]
    fn pd_damps_return_motion_and_rejects_old_derivative() {
        let step = |last, ms| {
            super::pd_correction(
                0.2,
                Some(last),
                Some(std::time::Duration::from_millis(ms)),
                40.,
                1.,
                15,
            )
        };
        assert_eq!(step(0.4, 50), 4);
        assert_eq!(step(0.4, 500), 8);
        assert_eq!(step(-1., 50), 15);
    }

    #[test]
    fn exhausted_backoff_can_switch_to_an_unclipped_ball() {
        let mut track = BallTrack::default();
        let items = [ball(320., 350., 80.), ball(190., 120., 40.)];
        assert_eq!(
            track
                .select(&items, 640, 360, 8, Some(0.46))
                .unwrap()
                .bbox
                .x,
            190.
        );
        assert!(track.select(&items[..1], 640, 360, 8, Some(0.46)).is_none());
    }

    #[test]
    fn tournament_reacquisition_prefers_center_and_spacing_at_equal_range() {
        let items = [
            ball(22., 110., 40.),
            ball(320., 110., 40.),
            ball(355., 110., 40.),
            ball(288., 210., 40.),
        ];
        let score = |index: usize| super::acquisition_score(&items[index], 640, 360, &items, 0.0);
        assert!(score(3) > score(1));
        assert!(score(3) > score(0));
    }

    #[test]
    fn old_and_squashed_samples_do_not_dominate_settle_window() {
        let mut samples = super::SettleSamples::after_pulse();
        for sample in [(0.863, true), (0.441, true), (0.371, false), (0.368, false)] {
            samples.observe(Some(sample));
        }
        assert_eq!(samples.decision(), Some((0.371, false)));
        samples.observe(None);
        assert_eq!(samples.decision(), None);
    }
    #[test]
    fn single_consistent_ball_survives_a_fast_pan() {
        let mut track = BallTrack::default();
        track.select(&[ball(100., 120., 36.)], 640, 360, 8, None);
        assert!(track
            .select(&[ball(300., 125., 40.)], 640, 360, 8, None)
            .is_some());
        assert!(track
            .select(&[ball(500., 125., 140.)], 640, 360, 8, None)
            .is_none());
    }

    #[test]
    fn replay_lock_survives_size_swaps_and_short_occlusion() {
        let mut track = BallTrack::default();
        let mut feed = |items: &[Detection]| {
            track
                .select(items, 640, 360, 2, None)
                .map(|item| item.bbox.x as i32)
        };
        assert_eq!(feed(&[ball(180., 160., 40.)]), Some(180));
        assert_eq!(
            feed(&[ball(182., 160., 39.), ball(480., 160., 50.)]),
            Some(182)
        );
        assert_eq!(feed(&[]), None);
        assert_eq!(
            feed(&[ball(185., 160., 37.), ball(490., 160., 55.)]),
            Some(185)
        );
        for _ in 0..3 {
            assert_eq!(feed(&[ball(480., 160., 50.)]), None);
        }
        assert_eq!(feed(&[ball(480., 160., 50.)]), Some(480));
    }
    #[test]
    fn cold_start_empty_frame_starts_search_immediately() {
        use crate::commands::{take, Event};
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        take();
        handle_detections(&[], 640, 360, None, &mut robot, &mut motor, &mut arm);
        assert!(motor.is_commanding_motion());
        let wheels: Vec<_> = take()
            .into_iter()
            .filter_map(|event| match event {
                Event::Motor(0x10, payload) => {
                    Some((payload[0], i16::from_be_bytes([payload[1], payload[2]])))
                }
                _ => None,
            })
            .collect();
        assert_eq!(wheels.len(), 2);
        assert_ne!(wheels[0].1, 0);
        assert_eq!(wheels, [(0, wheels[0].1), (1, -wheels[0].1)]);
    }

    #[test]
    fn empty_frames_hold_then_command_opposite_wheels_until_vision_error() {
        use crate::commands::{take, Event};
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        // Seed an active track so loss-grace holding applies when the ball temporarily disappears.
        let seeded = Detection {
            bbox: crate::detector::Box2d {
                x: 320.0,
                y: 180.0,
                w: 80.0,
                h: 80.0,
            },
            score: 0.9,
            cls: 0,
            batch_idx: 0,
        };
        handle_detections(&[seeded], 640, 360, None, &mut robot, &mut motor, &mut arm);
        for _ in 0..config::get().grab.lost_grace_frames {
            handle_detections(&[], 640, 360, None, &mut robot, &mut motor, &mut arm);
            assert!(!motor.is_commanding_motion());
        }
        take();
        handle_detections(&[], 640, 360, None, &mut robot, &mut motor, &mut arm);
        let wheels: Vec<_> = take()
            .into_iter()
            .filter_map(|event| match event {
                Event::Motor(0x10, payload) => {
                    Some((payload[0], i16::from_be_bytes([payload[1], payload[2]])))
                }
                _ => None,
            })
            .collect();
        assert_eq!(wheels.len(), 2);
        assert_ne!(wheels[0].1, 0);
        assert_eq!(wheels, [(0, wheels[0].1), (1, -wheels[0].1)]);
        on_frame_error(&mut robot, &mut motor, &mut arm);
        assert!(!motor.is_commanding_motion());
    }

    #[test]
    fn replay_cold_empty_centered_and_clipped_ball_commands() {
        use crate::commands::{take, Event};
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        for _ in 0..100 {
            handle_detections(&[], 640, 360, None, &mut robot, &mut motor, &mut arm);
        }
        assert!(matches!(robot.grab_phase, GrabPhase::Idle));
        assert!(take().iter().all(|event| matches!(event, Event::Motor(..))));
        let mut empty = BallTrack {
            missed: 5,
            ..Default::default()
        };
        let side = empty.search_sign(640, None);
        for missed in [33, 93, 153, 213, 1000] {
            empty.missed = missed;
            assert_eq!(empty.search_sign(640, None), side);
        }
        handle_detections(
            &[ball(320., 180., 22.)],
            640,
            360,
            None,
            &mut robot,
            &mut motor,
            &mut arm,
        );
        assert!(take()
            .iter()
            .any(|event| matches!(event,Event::Motor(0x10,p) if p[1..]!=[0,0])));
        robot = RobotState::default();
        for hit in 1..=2 {
            handle_detections(
                &[ball(320., 330., 60.)],
                640,
                360,
                None,
                &mut robot,
                &mut motor,
                &mut arm,
            );
            assert_eq!(matches!(robot.grab_phase, GrabPhase::Backoff), hit == 2);
        }
    }
    #[test]
    fn blocked_vision_wait_only_brakes_after_error_returns() {
        use crate::commands::{take, Event};
        use std::sync::mpsc;
        let (entered, wait_for_entry) = mpsc::sync_channel(0);
        let (release, blocked) = mpsc::sync_channel(0);
        let (complete, observed) = mpsc::channel();
        let worker = std::thread::spawn(move || {
            let mut robot = RobotState::default();
            let mut motor = Motor::mock();
            let mut arm = Arm::mock();
            motor.drive(35, 35);
            take();
            entered.send(()).unwrap();
            blocked.recv().unwrap();
            assert!(motor.is_commanding_motion());
            assert!(take().is_empty());
            on_frame_error(&mut robot, &mut motor, &mut arm);
            complete.send(take()).unwrap();
        });
        wait_for_entry.recv().unwrap();
        assert!(matches!(
            observed.recv_timeout(Duration::from_millis(150)),
            Err(mpsc::RecvTimeoutError::Timeout)
        ));
        release.send(()).unwrap();
        assert_eq!(
            observed.recv_timeout(Duration::from_secs(2)).unwrap(),
            vec![Event::Motor(0x12, vec![0]), Event::Motor(0x12, vec![1])]
        );
        worker.join().unwrap();
    }

    #[test]
    fn replay_failure_brakes_both_wheels_and_invalidates_pending_actions() {
        use crate::commands::{take, Event};
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        robot.grab_phase = GrabPhase::Turn;
        take();
        for _ in 0..3 {
            on_frame_error(&mut robot, &mut motor, &mut arm);
            assert_eq!(
                take(),
                vec![Event::Motor(0x12, vec![0]), Event::Motor(0x12, vec![1])]
            );
        }
        assert!(matches!(robot.grab_phase, GrabPhase::Idle));
        finish_grab(
            &mut robot,
            &Motor::mock(),
            Instant::now(),
            true,
            GrabVerdict::Unknown,
        );
        assert!(!robot.bucket.is_active());
    }

    #[test]
    fn scales_center_margin() {
        assert_eq!(scaled_center_margin(640), 50);
        assert_eq!(scaled_center_margin(320), 25);
    }

    #[test]
    fn margin_widens_with_proximity() {
        // Far away (tiny ball) stays near the base margin.
        assert_eq!(proximity_center_margin(640, 0.0), 50);
        // Close up (big ball) widens the dead zone to stop hunting.
        assert!(proximity_center_margin(640, 0.4) > scaled_center_margin(640));
    }

    #[test]
    fn scales_pixel_thresholds_with_frame_width() {
        assert_eq!(scaled_px(LANE_BREAK_PX, 640), LANE_BREAK_PX);
        assert_eq!(scaled_px(LANE_BREAK_PX, 320), LANE_BREAK_PX / 2);
    }

    #[test]
    fn small_drift_never_starts_a_correction() {
        // 车道内的偏差(含检测抖动)一律不修正 —— 这是不"摇头"的第一道保证。
        let now = Instant::now();
        let mut robot = RobotState::default();
        step(&mut robot, 0, 0.05, now);
        step(&mut robot, LANE_BREAK_PX / 2, 0.05, now);
        step(&mut robot, -LANE_BREAK_PX, 0.05, now);
        assert!(matches!(robot.steer_phase, SteerPhase::Straight));
    }

    #[test]
    fn drifting_out_starts_a_pulse_towards_the_ball() {
        let now = Instant::now();
        let mut robot = RobotState::default();
        step(&mut robot, -LANE_BREAK_PX - 1, 0.05, now);
        match robot.steer_phase {
            SteerPhase::Correcting { dir, .. } => assert_eq!(dir, -1, "球在左 → 左转"),
            other => panic!("expected Correcting, got {other:?}"),
        }

        let mut robot = RobotState::default();
        step(&mut robot, LANE_BREAK_PX + 1, 0.05, now);
        match robot.steer_phase {
            SteerPhase::Correcting { dir, .. } => assert_eq!(dir, 1, "球在右 → 右转"),
            other => panic!("expected Correcting, got {other:?}"),
        }
    }

    #[test]
    fn pulse_ends_then_settles_then_straightens() {
        let now = Instant::now();
        let mut robot = RobotState::default();
        step(&mut robot, 300, 0.05, now);
        let SteerPhase::Correcting { until, .. } = robot.steer_phase else {
            panic!("expected Correcting");
        };

        // 脉冲未到点:继续修,不能中途改主意。
        step(&mut robot, 300, 0.05, now + Duration::from_millis(1));
        assert!(matches!(robot.steer_phase, SteerPhase::Correcting { .. }));

        // 到点 → 静置(这段时间只走直线,等惯性停稳)。
        step(&mut robot, 300, 0.05, until);
        let SteerPhase::Settling {
            until: settle_until,
        } = robot.steer_phase
        else {
            panic!("expected Settling, got {:?}", robot.steer_phase);
        };
        assert_eq!(
            settle_until - until,
            Duration::from_millis(CORRECT_SETTLE_MS)
        );

        // 静置中即使偏差还很大也不修 —— 这就是相位裕度,防止边转边测导致左右摆。
        step(&mut robot, 300, 0.05, until + Duration::from_millis(1));
        assert!(matches!(robot.steer_phase, SteerPhase::Settling { .. }));

        // 静置结束 → 回到直线段(下一帧再决定要不要补一枪)。
        step(&mut robot, 300, 0.05, settle_until);
        assert!(matches!(robot.steer_phase, SteerPhase::Straight));
    }

    #[test]
    fn pulse_ends_early_when_braked_or_overshot() {
        // 预测刹车说"下一帧就要过线了" → 立刻收,别转满。
        let now = Instant::now();
        let mut robot = RobotState {
            steer_phase: SteerPhase::Correcting {
                until: now + Duration::from_millis(250),
                dir: 1,
            },
            ..Default::default()
        };
        // 上一帧偏差 300、这一帧 100(travel 200 ≥ room 100)→ 刹车到 0 → 结束脉冲。
        advance_steer_phase(&mut robot, 100, Some(300), W, 0.05, now);
        assert!(matches!(robot.steer_phase, SteerPhase::Settling { .. }));

        // 偏差翻号(转过头)→ 同样立刻收。
        let mut robot = RobotState {
            steer_phase: SteerPhase::Correcting {
                until: now + Duration::from_millis(250),
                dir: 1,
            },
            ..Default::default()
        };
        advance_steer_phase(&mut robot, -40, Some(120), W, 0.05, now);
        assert!(matches!(robot.steer_phase, SteerPhase::Settling { .. }));
    }

    #[test]
    fn pulse_ms_is_proportional_and_clamped() {
        // 偏差越大脉冲越长。
        let small = pulse_ms(100, W, 0.0);
        let big = pulse_ms(300, W, 0.0);
        assert!(big > small);
        // 拉满半屏 = 增益值,且不超上限。
        assert_eq!(pulse_ms(1000, W, 0.0), TURN_PULSE_MAX_MS);
        assert!((pulse_ms(W / 2, W, 0.0) as f32 - TURN_PULSE_GAIN_MS).abs() < 1.0);
        // 下限:极小的偏差也不会短到"来不及克服静摩擦"。
        assert_eq!(pulse_ms(1, W, 0.0), TURN_PULSE_MIN_MS);
    }

    #[test]
    fn pulse_shrinks_near_the_ball() {
        // 同一个偏差,球越近(area 越大)脉冲越短 —— 近处画面的角速度更快,容易过冲。
        let far = pulse_ms(300, W, 0.0);
        let near = pulse_ms(300, W, 0.5);
        assert!(near < far);
    }

    #[test]
    fn brake_scale_eases_off_as_the_ball_arrives() {
        // travel = 100px/帧:还剩 200px(2 个行程)→ 继续转。
        assert_eq!(brake_scale(200, Some(300)), 1.0);
        // 只剩 100px(1 个行程)→ 收油,交给惯性。
        assert_eq!(brake_scale(100, Some(200)), 0.0);
        // 更少 → 仍是 0(不会反向)。
        assert_eq!(brake_scale(40, Some(200)), 0.0);
        // 两者之间线性过渡。
        let mid = brake_scale(150, Some(250)); // travel 100, room 150
        assert!(mid > 0.0 && mid < 1.0);
    }

    #[test]
    fn brake_scale_needs_two_consecutive_sightings() {
        // 上一帧没看到球 → 没有可靠行程量,不刹车。
        assert_eq!(brake_scale(100, None), 1.0);
        // 偏差在变大(还没转起来 / 被前进带来的方位变化抵消)→ 不刹车。
        assert_eq!(brake_scale(120, Some(60)), 1.0);
    }

    #[test]
    fn brake_engages_earlier_when_turning_faster() {
        // 同一个剩余偏差,慢转(行程小)不刹车、快转(行程大)已经该停了 —— 远处转得快,
        // 于是自动更早收油,不用为远近各调一套参数。
        let slow = brake_scale(100, Some(110)); // travel 10
        let fast = brake_scale(100, Some(200)); // travel 100
        assert_eq!(slow, 1.0);
        assert_eq!(fast, 0.0);
    }

    #[test]
    fn turn_pulse_keeps_forward_bias_far_away() {
        // 远处:边走边修,前进分量照给 —— 两轮同向,只是快慢不同。
        assert_eq!(turn_forward_bias(CHASE_SPEED_FAR, 0.10), CHASE_SPEED_FAR);
        assert_eq!(
            turn_forward_bias(CHASE_SPEED_MID, TURN_INPLACE_AREA - 0.01),
            CHASE_SPEED_MID
        );
    }

    #[test]
    fn turn_pulse_turns_in_place_from_the_threshold_on() {
        // 0.2 起(含 0.2~0.4 整段)丢掉前进分量 → 两轮等幅反向 = 原地转。
        for area in [TURN_INPLACE_AREA, 0.25, 0.30, 0.35, GRAB_AREA] {
            let bias = turn_forward_bias(approach_speed(area), area);
            assert_eq!(bias, 0, "area={area} 应该原地转");
            assert_eq!(
                (bias + TURN_PULSE_SPEED, bias - TURN_PULSE_SPEED),
                (TURN_PULSE_SPEED, -TURN_PULSE_SPEED)
            );
        }
    }

    #[test]
    fn differential_turn_is_gentler_than_in_place() {
        // 差速段(远处)单独用小一档幅值,原地转那档不受影响。
        assert_eq!(turn_amplitude(0.10), TURN_PULSE_SPEED_DIFF);
        assert_eq!(
            turn_amplitude(TURN_INPLACE_AREA - 0.01),
            TURN_PULSE_SPEED_DIFF
        );
        assert_eq!(turn_amplitude(TURN_INPLACE_AREA), TURN_PULSE_SPEED);
        assert_eq!(turn_amplitude(0.30), TURN_PULSE_SPEED);
        const {
            assert!(
                TURN_PULSE_SPEED_DIFF < TURN_PULSE_SPEED,
                "差速段要比原地转轻"
            );
        }
        const {
            assert!(TURN_PULSE_SPEED_DIFF > 0);
        }
    }

    #[test]
    fn differential_turn_keeps_both_wheels_rolling_forward() {
        // 差速段的整个意义就是两轮同向滚动(不靠静摩擦硬顶),幅值不能大到让内轮反转。
        for area in [0.0, 0.10, 0.15, 0.19] {
            let forward = approach_speed(area);
            let bias = turn_forward_bias(forward, area);
            let turn = turn_amplitude(area);
            assert!(bias - turn > 0, "area={area} 内轮反转了:{bias} - {turn}");
            assert!(bias + turn > 0);
        }
    }

    #[test]
    fn in_place_turn_does_not_slow_the_rotation() {
        // 原地转和带前进分量的差速转,两轮之差同为 2×turn —— 角速度一样,少的只是前冲。
        let area = 0.25;
        let bias = turn_forward_bias(approach_speed(area), area);
        let (l, r) = (bias + TURN_PULSE_SPEED, bias - TURN_PULSE_SPEED);
        assert_eq!(l - r, 2 * TURN_PULSE_SPEED);
        assert_eq!(l + r, 0, "原地转:两轮等幅反向,没有净前进");
        // 阈值必须落在抓取距离之内,否则"近了原地转"永远不会发生。
        const {
            assert!(TURN_INPLACE_AREA < GRAB_AREA);
        }
    }

    /// `arm.grab()` 之后的收尾:进入 Closing,再由 Closing→Releasing→Homing 把球放开
    /// 并回到追球。这条链路是"抓完回到初始位置后放开,然后继续抓"的唯一实现。
    #[test]
    fn grab_tail_goes_home_then_releases() {
        let mut robot = RobotState::default();
        let now = Instant::now();
        finish_grab(
            &mut robot,
            &Motor::mock(),
            now,
            false,
            GrabVerdict::Held { pulse: 1200 },
        );

        // 不松爪、也不停在 Idle:先走归位/放开的三段。
        assert!(matches!(robot.grab_phase, GrabPhase::Closing { .. }));
    }

    /// 桶流程开启时,抓完最后一格不原地松爪:球保持在手上,直接交接给追桶状态机。
    #[test]
    fn finish_grab_hands_off_to_bucket_when_enabled() {
        let mut robot = RobotState::default();
        finish_grab(
            &mut robot,
            &Motor::mock(),
            Instant::now(),
            true,
            GrabVerdict::Held { pulse: 1200 },
        );
        // 不进 Closing/Releasing:抓取状态机复位,球夹着,交给桶流程。
        assert!(matches!(robot.grab_phase, GrabPhase::Idle));
        assert!(robot.bucket.is_active());
    }

    /// 空合(夹爪一路闭合到位):球没夹住,即使开了桶流程也不能去追桶 ——
    /// 得开爪归位后回追球,重新走一轮 追球 → 抓球。
    #[test]
    fn empty_claw_skips_the_bucket_and_rechases() {
        let mut robot = RobotState {
            status: RobotStatus::GrabTennis,
            gate: GrabGate {
                ema: 0.5,
                engaged: true,
                since: Some(Instant::now()),
                ..GrabGate::default()
            },
            ..RobotState::default()
        };
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        finish_grab(
            &mut robot,
            &Motor::mock(),
            Instant::now(),
            true,
            GrabVerdict::Missed { pulse: 790 },
        );

        assert!(!robot.bucket.is_active(), "空合不能进桶流程");
        assert!(
            matches!(robot.grab_phase, GrabPhase::Closing { .. }),
            "应走开爪归位的收尾"
        );
        assert!(
            !robot.gate.engaged && robot.gate.since.is_none(),
            "门控应复位"
        );

        // 收尾三段推完后必须回到追球,而不是停住。
        for phase in [
            GrabPhase::Closing {
                until: Instant::now() - Duration::from_millis(1),
            },
            GrabPhase::Releasing {
                until: Instant::now() - Duration::from_millis(1),
            },
            GrabPhase::Homing {
                until: Instant::now() - Duration::from_millis(1),
            },
        ] {
            robot.grab_phase = phase;
            advance_grab(&mut robot, &mut motor, &mut arm, true);
        }
        assert!(matches!(robot.grab_phase, GrabPhase::Idle));
        assert!(matches!(robot.status, RobotStatus::ChaseTennis));
        assert!(!robot.bucket.is_active());
    }

    /// 收尾三段走完必须回到追球状态 —— 否则抓一次就停机,不再抓下一个球。
    #[test]
    fn grab_release_tail_resumes_chase() {
        let mut robot = RobotState {
            status: RobotStatus::GrabTennis,
            miss_count: 5,
            // 残留的确认态:门控已 engage 且驻留计时已起头。
            gate: GrabGate {
                ema: 0.5,
                engaged: true,
                since: Some(Instant::now()),
                ..GrabGate::default()
            },
            ..RobotState::default()
        };
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());

        // 每个阶段都把 until 设成已过期,一次调用推进一步。
        robot.grab_phase = GrabPhase::Closing {
            until: Instant::now() - Duration::from_millis(1),
        };
        advance_grab(&mut robot, &mut motor, &mut arm, false);
        assert!(matches!(robot.grab_phase, GrabPhase::Releasing { .. }));

        robot.grab_phase = GrabPhase::Releasing {
            until: Instant::now() - Duration::from_millis(1),
        };
        advance_grab(&mut robot, &mut motor, &mut arm, false);
        assert!(matches!(robot.grab_phase, GrabPhase::Homing { .. }));

        robot.grab_phase = GrabPhase::Homing {
            until: Instant::now() - Duration::from_millis(1),
        };
        advance_grab(&mut robot, &mut motor, &mut arm, false);

        assert!(
            matches!(robot.grab_phase, GrabPhase::Idle),
            "应回到空闲,准备抓下一个球"
        );
        assert!(
            matches!(robot.status, RobotStatus::ChaseTennis),
            "应恢复追球"
        );
        assert_eq!(robot.miss_count, 0);
        assert!(
            !robot.gate.engaged && robot.gate.since.is_none() && robot.gate.ema == 0.0,
            "门控应整体复位,带新球重新计时/滤波"
        );
    }

    /// 后退脉冲一次调用跑满配置时长,然后进入静止观测窗 —— 退多少只由
    /// `grab_backoff_ms` 决定。旧实现单次调用只驱动 0ms、停在 Backoff 等下一帧,
    /// 帧一卡就多退一段(现场表现为"偶尔大幅后退")。
    #[test]
    fn backoff_pulse_runs_whole_duration_in_one_call() {
        let cfg = config::Config::default();
        let mut robot = RobotState {
            grab_phase: GrabPhase::Backoff,
            status: RobotStatus::GrabTennis,
            ..RobotState::default()
        };
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        let start = Instant::now();
        advance_grab(&mut robot, &mut motor, &mut arm, false);
        assert!(
            start.elapsed() >= Duration::from_millis(cfg.grab.grab_backoff_ms),
            "一次调用应把后退脉冲跑满,实际 {:?}",
            start.elapsed()
        );
        assert!(
            matches!(robot.grab_phase, GrabPhase::BackoffSettle { .. }),
            "退完先进观测窗,不该同一帧就去复判"
        );
    }

    /// 观测窗内不推进(车静止,只累积新读数);到期才按 ema 复判。
    #[test]
    fn backoff_settle_waits_for_fresh_frames_then_rejudges() {
        let cfg = config::Config::default();
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        let band = (cfg.grab.grab_area + cfg.grab.grab_area_max) / 2.0;

        let mut waiting = RobotState {
            grab_phase: GrabPhase::BackoffSettle {
                until: Instant::now() + Duration::from_secs(60),
            },
            gate: GrabGate {
                ema: band,
                ..GrabGate::default()
            },
            ..RobotState::default()
        };
        advance_grab(&mut waiting, &mut motor, &mut arm, false);
        assert!(
            matches!(waiting.grab_phase, GrabPhase::BackoffSettle { .. }),
            "观测窗未到期不该推进"
        );

        let mut expired = RobotState {
            grab_phase: GrabPhase::BackoffSettle {
                until: Instant::now() - Duration::from_millis(1),
            },
            gate: GrabGate {
                ema: band,
                ..GrabGate::default()
            },
            ..RobotState::default()
        };
        for _ in 0..3 {
            expired.settle_samples.observe(Some((band, false)));
        }
        advance_grab(&mut expired, &mut motor, &mut arm, false);
        assert!(matches!(expired.grab_phase, GrabPhase::Idle));
        assert_eq!(expired.gate.ema, band);
        assert!(expired.gate.since.is_none());
    }

    /// 盲转时间表:每段固定时长,段间静置,末尾留一段停稳再下爪。
    /// 旧实现把这套时序交给逐帧状态机推进,帧周期(~60ms,相机卡顿更久)
    /// 直接量化了脉冲长度 —— 同样的配置有时只转半截、有时一股脑转过去。
    #[test]
    fn blind_turn_plan_uses_fixed_duration_segments() {
        let cfg = config::Config::default();
        let plan = blind_turn_plan(&cfg);

        // 段序固定:转-停-转-停…-停。首段必须是转(否则先空等),末段必须是静置。
        assert_eq!(plan.first(), Some(&TurnStep::Drive(cfg.grab.grab_turn_ms)));
        assert_eq!(
            plan.last(),
            Some(&TurnStep::Settle(cfg.grab.grab_turn_gap_ms))
        );
        // 每段时长都取配置值,不掺任何"上一帧/下一帧"的量化。
        for step in &plan {
            match step {
                TurnStep::Drive(ms) => assert_eq!(*ms, cfg.grab.grab_turn_ms),
                TurnStep::Settle(ms) => assert_eq!(*ms, cfg.grab.grab_turn_gap_ms),
            }
        }
        // 有 count 次转就有 count 次停(段间 + 末尾各一次)。
        let count = cfg.grab.grab_turn_count.max(1) as usize;
        assert_eq!(plan.len(), count * 2);

        // 段数跟着 grab_turn_count 走。
        let mut more = cfg;
        more.grab.grab_turn_count = 4;
        assert_eq!(blind_turn_plan(&more).len(), 8);

        // 0 / 负数跳过盲转，支持闭环偏心对准 (grab_offset_px) 零盲转直下爪。
        let mut zero = cfg;
        zero.grab.grab_turn_count = 0;
        assert!(blind_turn_plan(&zero).is_empty());
        zero.grab.grab_turn_count = -2;
        assert!(blind_turn_plan(&zero).is_empty());
    }

    /// 整段盲转一次调用跑满全部计划时长 —— 脉冲长度由墙钟决定,
    /// 不随调用频次(帧节奏)伸缩。
    #[test]
    fn blind_turn_sequence_runs_whole_plan_in_one_call() {
        let cfg = config::Config::default();
        let turns = cfg.grab.grab_turn_count.max(1) as u64;
        let expected =
            Duration::from_millis(turns * (cfg.grab.grab_turn_ms + cfg.grab.grab_turn_gap_ms));
        let mut motor = Motor::mock();
        let start = Instant::now();
        blind_turn_sequence(&mut RobotState::default(), &mut motor);
        assert!(
            start.elapsed() >= expected,
            "盲转必须一次性跑满 {expected:?},实际 {:?}",
            start.elapsed()
        );
    }

    /// RobotState 必须保持 Copy:主循环把它当值传递。
    #[test]
    fn robot_state_stays_copy() {
        fn assert_copy<T: Copy>() {}
        assert_copy::<RobotState>();
    }

    #[test]
    fn approach_speed_grades_with_distance() {
        assert_eq!(approach_speed(0.05), CHASE_SPEED_FAR);
        assert_eq!(approach_speed(0.20), CHASE_SPEED_MID);
        assert_eq!(approach_speed(0.35), CHASE_SPEED_NEAR);
        // 已进入抓取距离:只对准,不再前进。
        assert_eq!(approach_speed(GRAB_AREA), 0);
        const {
            assert!(CHASE_SPEED_FAR > CHASE_SPEED_MID && CHASE_SPEED_MID > CHASE_SPEED_NEAR);
        }
        // 最低档不能低于实测能推得动整车的量级(老 CHASE_SPEED = 20)。
        const {
            assert!(CHASE_SPEED_NEAR >= 20);
        }
    }

    /// 抓取盲转方向把两轮目标镜像:`Left` 左转、`Right` 右转。
    #[test]
    fn grab_turn_direction_mirrors_wheels() {
        // Left:左轮回退、右轮前进 = 左转。
        assert_eq!(grab_turn_wheels(18, GrabTurnDirection::Left), (-18, 18));
        // Right:左右互换 = 右转。
        assert_eq!(grab_turn_wheels(18, GrabTurnDirection::Right), (18, -18));
        // 两种方向互为镜像,幅值不变(角速度大小不受方向影响)。
        let (l, r) = grab_turn_wheels(18, GrabTurnDirection::Left);
        let (rl, rr) = grab_turn_wheels(18, GrabTurnDirection::Right);
        assert_eq!((rl, rr), (r, l));
    }

    /// `[chassis] turn_reverse` 镜像所有闭环差的接线极性(追球/搜索/追桶,
    /// 见 `bucket.rs`);抓取盲转方向独立,由 `[grab] grab_turn_direction` 决定。
    #[test]
    fn turn_reverse_mirrors_closed_loops_not_blind_grab() {
        // 追球:球在左 (dir=-1)。默认极性不翻转 → 名义左转。
        assert_eq!(steer_turn(-1, TURN_PULSE_SPEED, 1), -TURN_PULSE_SPEED);
        // 通道反接 (polarity=-1) → 转向量镜像,经反接接线后物理仍朝球一侧。
        assert_eq!(steer_turn(-1, TURN_PULSE_SPEED, -1), TURN_PULSE_SPEED);
        // 幅值与极性无关,只改方向。
        assert_eq!(steer_turn(1, 12, -1).abs(), 12);
        // 抓取盲转不吃 turn_reverse:同一方向给出固定两轮目标,与极性开关无关。
        assert_eq!(grab_turn_wheels(18, GrabTurnDirection::Left), (-18, 18));
        assert_eq!(grab_turn_wheels(18, GrabTurnDirection::Right), (18, -18));
    }

    // ── 抓取门控:EMA + 滞回 + 时间窗 ────────────────────────────────

    /// 门控类测试的公共配置:触发线 0.30,带宽 10%(退出线 0.27),驻留 300ms。
    /// 不用全局默认值,免被常量调参带走。
    fn gate_cfg() -> config::Config {
        let mut cfg = config::Config::default();
        cfg.grab.grab_area = 0.30;
        cfg.grab.grab_area_max = 0.35;
        cfg.grab.grab_hysteresis_frac = 0.1;
        cfg.grab.grab_confirm_ms = 300;
        cfg.grab.area_filter_alpha = 0.4;
        cfg
    }

    /// 面积在阈值线 ±0.01 交替抖动:旧的"连续 5 帧原始面积 ≥ grab_area"硬计数永远
    /// 被抖动帧清零、永不抓取;EMA+滞回+时间窗驻留仍能在驻留到点后触发。
    /// 这条对旧计数实现是必失败回归。
    #[test]
    fn grab_gate_hysteresis_survives_area_jitter() {
        let cfg = gate_cfg();
        let t0 = Instant::now();
        let mut gate = GrabGate::default();
        let mut fired = false;
        for i in 0..16u64 {
            let raw = if i % 2 == 0 { 0.29 } else { 0.31 };
            gate.observe(raw, &cfg);
            if gate.step(true, &cfg, t0 + Duration::from_millis(i * 50)) {
                fired = true;
                break;
            }
        }
        assert!(fired, "面积交替抖动不应无限复位驻留计时");
        assert!(gate.engaged);
    }

    /// 驻留窗按时间不按帧数:同一面积序列,10fps 与 20fps 的触发时刻相对首次
    /// engage 都是 300ms 墙钟(旧帧数计数在 10fps 要 500ms、20fps 只要 250ms)。
    #[test]
    fn grab_gate_dwell_is_time_not_frame_based() {
        let cfg = gate_cfg();
        let t0 = Instant::now();
        for step_ms in [100u64, 50] {
            let mut gate = GrabGate::default();
            let mut fired_at = None;
            for i in 0..12u64 {
                gate.observe(0.35, &cfg);
                if gate.step(true, &cfg, t0 + Duration::from_millis(i * step_ms)) {
                    fired_at = Some(i * step_ms);
                    break;
                }
            }
            assert_eq!(
                fired_at,
                Some(300),
                "step={step_ms}ms 都应在 engage 后 300ms 触发"
            );
        }
    }

    /// 滞回:ema 跌不过 `grab_area - band` 就不退出 engage;跌出带宽才退出并清计时。
    #[test]
    fn grab_gate_disengages_below_hysteresis_band() {
        let cfg = gate_cfg();
        let t0 = Instant::now();
        let mut gate = GrabGate::default();
        gate.observe(0.31, &cfg);
        gate.step(true, &cfg, t0);
        assert!(gate.engaged);
        // 带内回落(0.29 > 0.27):仍 engaged。
        gate.observe(0.29, &cfg);
        gate.step(true, &cfg, t0 + Duration::from_millis(100));
        assert!(gate.engaged, "阈值带内抖动靠滞回保持 engage");
        // 持续低于退出线:退出并清掉驻留计时。
        for i in 0..3 {
            gate.observe(0.10, &cfg);
            gate.step(true, &cfg, t0 + Duration::from_millis(200 + i * 50));
        }
        assert!(!gate.engaged, "ema 跌过 grab_area - band 应退出");
        assert!(gate.since.is_none(), "退出后驻留计时应清零");
    }

    /// 门控已 engage 但还没居中时,直线段应停止前进:原地转等居中,
    /// 不能边等边蹭近,否则触发距离不再对应 grab_area。
    #[test]
    fn engaged_straight_holds_forward() {
        // 正常追球:直线段按面积分档前进。
        assert_eq!(straight_forward(0.10, false), approach_speed(0.10));
        assert_eq!(straight_forward(0.30, false), approach_speed(0.30));
        // engage 后,不管面积多大,直线段停住。
        assert_eq!(straight_forward(0.30, true), 0);
        assert_eq!(straight_forward(0.10, true), 0);
    }

    /// Backoff 到期的复判决策表:仍太近(面积达上限或球底出镜头)→再退
    /// (有重试上限),退过头/封顶仍贴脸→取消,落在带内→盲转。
    #[test]
    fn backoff_next_decision_table() {
        let cfg = gate_cfg(); // area=0.30, max=0.35
        assert_eq!(backoff_next(0.42, false, &cfg, 0), BackoffNext::ReBackoff);
        assert_eq!(
            backoff_next(0.42, false, &cfg, GRAB_BACKOFF_RETRY_MAX),
            BackoffNext::Abort,
            "重试封顶仍太近:回追球重新逼近,不盲抓"
        );
        assert_eq!(
            backoff_next(0.10, true, &cfg, 0),
            BackoffNext::ReBackoff,
            "裁切区面积读数失真(ema 被钉低),球底出镜头单独就构成继续后退"
        );
        assert_eq!(
            backoff_next(0.10, true, &cfg, GRAB_BACKOFF_RETRY_MAX),
            BackoffNext::Abort,
            "封顶后仍贴脸也不得硬抓"
        );
        assert_eq!(backoff_next(0.32, false, &cfg, 0), BackoffNext::Recheck);
        assert_eq!(
            backoff_next(0.25, false, &cfg, 0),
            BackoffNext::Abort,
            "退过头应回追球重新逼近"
        );
        assert_eq!(
            backoff_next(0.0, false, &cfg, 0),
            BackoffNext::Abort,
            "没看到球(未观测)不得硬抓"
        );
    }

    /// 球底贴出画面底边即判裁切;余量 BOTTOM_CLIP_PX 内算贴边。
    #[test]
    fn ball_bottom_clipped_boundary() {
        let mut d = Detection {
            bbox: Box2d {
                x: 320.0,
                y: 150.0,
                w: 300.0,
                h: 300.0,
            },
            ..Detection::default()
        }; // y2 = 300
        assert!(
            !ball_bottom_clipped(&d, 360),
            "框底远离底边、长宽等形不算裁切"
        );
        d.bbox.y = 208.0; // y2 = 358 = 360 - BOTTOM_CLIP_PX
        assert!(ball_bottom_clipped(&d, 360), "贴到余量线即算裁切");
        d.bbox.y = 207.0; // y2 = 357 < 358
        assert!(ball_bottom_clipped(&d, 360), "探进余量线以内同样算裁切");
        d.bbox.y = 205.0; // y2 = 355,距底边 5px > 4px 余量
        assert!(
            !ball_bottom_clipped(&d, 360),
            "余量外不判裁切,避免边缘抖动误触发"
        );
    }

    /// 长宽差信号:框被削矮(w−h 超 20px)时即使没贴到画面底边也算出镜头;
    /// 实测锚点:全框 303×295(差 8)不触发,裁切帧 395×339(差 56)触发。
    #[test]
    fn ball_clipped_by_aspect_distortion() {
        let mut d = Detection {
            bbox: Box2d {
                x: 320.0,
                y: 132.5,
                w: 303.0,
                h: 295.0,
            },
            ..Detection::default()
        }; // y2 = 280,armtest 最佳爪位,完整在框内
        assert!(
            !ball_bottom_clipped(&d, 360),
            "全框贴脸(差 8px)不该误触裁切判定"
        );
        d.bbox = Box2d {
            x: 320.0,
            y: 150.0,
            w: 395.0,
            h: 339.0,
        }; // y2 = 319,未贴底边,但 w−h = 56 > 20
        assert!(ball_bottom_clipped(&d, 360), "削矮畸变单独构成出镜头判定");
        d.bbox = Box2d {
            x: 320.0,
            y: 150.0,
            w: 300.0,
            h: 279.0,
        }; // w−h = 21,刚过阈值
        assert!(ball_bottom_clipped(&d, 360));
        d.bbox = Box2d {
            x: 320.0,
            y: 150.0,
            w: 300.0,
            h: 281.0,
        }; // w−h = 19,阈值内不触发
        assert!(!ball_bottom_clipped(&d, 360));
    }

    #[test]
    fn exhausted_backoff_stops_reversing_and_keeps_the_only_ball_visible() {
        let mut cfg = config::Config::default();
        cfg.chassis.multi_ball = false;
        cfg.grab.grab_backoff_ms = 20;
        let mut robot = RobotState {
            grab_phase: GrabPhase::BackoffSettle {
                until: Instant::now(),
            },
            ..RobotState::default()
        };
        let mut motor = Motor::mock();
        super::handle_backoff_abort(&mut robot, &mut motor, &cfg, 0.70, true);
        assert!(robot.blocked_clip);
        let mut arm = Arm::mock();
        for _ in 0..30 {
            handle_detections(
                &[ball(320., 180., 358.)],
                640,
                360,
                None,
                &mut robot,
                &mut motor,
                &mut arm,
            );
            assert!(matches!(robot.grab_phase, GrabPhase::Idle));
            assert!(!motor.is_commanding_motion());
            assert_eq!(robot.miss_count, 0);
        }
        handle_detections(
            &[ball(320., 180., 310.)],
            640,
            360,
            None,
            &mut robot,
            &mut motor,
            &mut arm,
        );
        assert!(!robot.blocked_clip);
        assert!(robot.gate.engaged);
    }

    #[test]
    fn distance_based_smooth_approach_and_predictive_braking() {
        let mut cfg = config::Config::default();
        cfg.chassis.smooth_approach = true;
        cfg.chassis.chase_far_area = 0.08;
        cfg.grab.grab_area = 0.40;
        cfg.chassis.chase_speed_far = 65;
        cfg.chassis.chase_speed_near = 25;

        let v_far = super::approach_speed_with_cfg(0.05, &cfg);
        let v_mid = super::approach_speed_with_cfg(0.16, &cfg);
        let v_near = super::approach_speed_with_cfg(0.36, &cfg);
        let v_stop = super::approach_speed_with_cfg(0.40, &cfg);
        assert_eq!(v_far, 65);
        assert!(
            v_mid > 45 && v_mid < 65,
            "mid speed should stay brisk: {v_mid}"
        );
        assert!(
            v_near >= 25 && v_near < v_mid,
            "near speed decelerates smoothly: {v_near}"
        );
        assert_eq!(v_stop, 0);

        // Predictive area lookahead projects positive growth rate forward.
        let t0 = Instant::now();
        let pred =
            super::predicted_area_ratio(0.36, Some((t0, 0.30)), t0 + Duration::from_millis(50), 60);
        assert!(pred > 0.40, "expected lookahead area > 0.40, got {pred}");
        assert_eq!(
            super::predicted_area_ratio(0.36, Some((t0, 0.30)), t0 + Duration::from_millis(50), 0),
            0.36
        );
    }

    #[test]
    fn full_speed_chase_keeps_steering_authority_in_both_directions() {
        let c = config::ChassisConfig {
            pd_kp: 36.,
            pd_kd: 0.,
            lane_break_px: 11,
            turn_pulse_speed_diff: 11,
            ..Default::default()
        };
        for speed in [90, 95, 100] {
            let drive = |px| super::pd_wheel_speeds(px, None, 640, speed, None, &c);
            assert_eq!(drive(0), (speed, speed));
            assert_eq!(drive(140), (100, 78));
            assert_eq!(drive(-140), (78, 100));
        }
    }

    #[test]
    fn continuous_pd_is_smooth_across_deadzone_and_keeps_inner_wheel_rolling() {
        let chassis = config::ChassisConfig {
            pd_kp: 36.0,
            pd_kd: 0.0,
            lane_break_px: 40,
            turn_pulse_speed_diff: 35,
            ..Default::default()
        };
        // Inside deadzone -> straight.
        assert_eq!(
            super::pd_wheel_speeds(40, None, 640, 30, None, &chassis),
            (30, 30)
        );
        // Just outside deadzone (+41px -> excess=1px) -> smooth (no big step jump!).
        let (l, r) = super::pd_wheel_speeds(41, None, 640, 30, None, &chassis);
        assert!(
            (l - r).abs() <= 2,
            "expected smooth deadzone exit, got ({l},{r})"
        );
        // Extreme error with modest forward -> inner wheel stays >= 1 (never 0 brake).
        let (l2, r2) = super::pd_wheel_speeds(320, None, 640, 20, None, &chassis);
        assert_eq!(r2, 1, "inner wheel must clamp to >= 1 while moving forward");
        assert!(l2 > r2);
    }

    #[test]
    fn clip_width_ranging_reconstructs_bottom_clipped_ball_area() {
        let mut cfg = gate_cfg(); // grab_area=0.30, grab_area_max=0.35
        cfg.grab.grab_area_max = 0.55;
        cfg.grab.clip_width_ranging = true;
        // Ball centered at x=320, w=300 (left=170, right=470 -> unclipped horizontally),
        // squashed vertically to h=220 touching bottom of 640x360 frame (y2=360).
        let clipped_ball = Detection {
            bbox: Box2d {
                x: 320.0,
                y: 250.0,
                w: 300.0,
                h: 220.0,
            },
            score: 0.9,
            ..Default::default()
        };
        let (area, fatal) = super::effective_ball_area_ratio(&clipped_ball, 640, 360, &cfg);
        let expect = (300.0 * 300.0) / (640.0 * 360.0); // ~0.3906 < 0.55
        assert!((area - expect).abs() < 1e-4);
        assert!(
            !fatal,
            "unclipped width in [grab_area, grab_area_max) should not panic-backoff"
        );

        // Disabled -> falls back to fatal clip.
        cfg.grab.clip_width_ranging = false;
        let (_, fatal_off) = super::effective_ball_area_ratio(&clipped_ball, 640, 360, &cfg);
        assert!(fatal_off);
    }

    #[test]
    fn grab_gate_steady_state_fires_early_when_ball_is_still() {
        let mut cfg = gate_cfg(); // grab_confirm_ms = 300
        cfg.grab.settle_stable_px = 4;
        let t0 = Instant::now();
        let mut gate = GrabGate::default();
        gate.observe(0.32, &cfg);
        // Frame 0: seed prev_cx/prev_w -> not yet fired.
        assert!(!gate.step_with_motion(true, 320, 180, &cfg, t0));
        // Frame 1 (35ms later): within 4px -> stable_frames=1.
        assert!(!gate.step_with_motion(true, 322, 181, &cfg, t0 + Duration::from_millis(35)));
        // Frame 2 (70ms later, far before 300ms): within 4px -> stable_frames=2 -> fires early!
        assert!(gate.step_with_motion(true, 321, 180, &cfg, t0 + Duration::from_millis(70)));
    }

    #[test]
    fn parallel_lift_turn_starts_bucket_and_recovers_on_dropped_ball() {
        let mut cfg = config::Config::default();
        cfg.arm.lift_turn_delay_ms = 180;
        cfg.arm.grab_settle_lift_ms = 650;
        let now = Instant::now();
        let mut robot = RobotState {
            grab_phase: GrabPhase::Lifting {
                started: now - Duration::from_millis(200),
                until: now + Duration::from_millis(450),
            },
            ..RobotState::default()
        };
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        super::advance_grab_with_cfg(&mut robot, &mut motor, &mut arm, true, &cfg, now);
        assert!(
            robot.bucket.is_active(),
            "should start bucket search after lift_turn_delay_ms"
        );
        assert!(robot.pending_lift_verify.is_some());
        assert!(matches!(robot.grab_phase, GrabPhase::Idle));

        // If mid-lift verify later sees Missed, abort bucket and return via Homing.
        super::handle_lift_verify_result(
            &mut robot,
            &mut motor,
            &mut arm,
            now + Duration::from_millis(500),
            &cfg,
            GrabVerdict::Missed { pulse: 800 },
        );
        assert!(!robot.bucket.is_active());
        assert!(matches!(robot.grab_phase, GrabPhase::Homing { .. }));
    }

    #[test]
    fn non_vision_arm_phases_are_decoupled_from_vision_loop() {
        let now = Instant::now();
        assert!(super::grab_phase_needs_vision(GrabPhase::Idle));
        assert!(super::grab_phase_needs_vision(GrabPhase::BackoffSettle {
            until: now
        }));
        assert!(!super::grab_phase_needs_vision(GrabPhase::Backoff));
        assert!(!super::grab_phase_needs_vision(GrabPhase::Turn));
        assert!(!super::grab_phase_needs_vision(GrabPhase::Lowering {
            until: now
        }));
        assert!(!super::grab_phase_needs_vision(GrabPhase::Clamping {
            started: now,
            until: now,
            last_poll: None,
            prev_pulse: None,
            stall_hits: 0
        }));
        assert!(!super::grab_phase_needs_vision(GrabPhase::Lifting {
            started: now,
            until: now
        }));
        assert!(!super::grab_phase_needs_vision(GrabPhase::Homing {
            until: now
        }));
    }

    #[test]
    fn continuous_pd_stays_smooth_through_turn_inplace_and_pre_brake_brakes_directly() {
        use crate::commands::{take, Event};
        let mut cfg = config::Config::default();
        cfg.chassis.pd_kp = 36.0;
        cfg.chassis.pd_kd = 0.0;
        cfg.chassis.lane_break_px = 40;
        cfg.chassis.turn_inplace_area = 0.20;
        cfg.chassis.turn_pulse_speed_diff = 18;
        cfg.chassis.smooth_approach = true;
        cfg.grab.grab_area = 0.38;
        cfg.chassis.brake_lookahead_ms = 60;

        // 1. At area 0.28 (> turn_inplace_area 0.20, < grab_area 0.38), PD keeps BOTH wheels rolling forward.
        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        take();
        super::servo_step_with_cfg(60, None, 640, 0.28, false, &mut robot, &mut motor, &cfg);
        let wheels: Vec<i16> = take()
            .into_iter()
            .filter_map(|e| match e {
                Event::Motor(0x10, p) => Some(i16::from_be_bytes([p[1], p[2]])),
                _ => None,
            })
            .collect();
        assert_eq!(wheels.len(), 2);
        assert!(
            wheels[0] > 0 && wheels[1] > 0,
            "PD above turn_inplace_area must stay continuous forward, got {wheels:?}"
        );
        assert!(matches!(robot.steer_phase, SteerPhase::Straight));

        // 1b. Adversarial: !engaged && !centered && lookahead area >= grab_area (forward == 0).
        // Must NEVER emit sub-stiction tiny torque like (5, -5); must floor in-place turn >= 20!
        take();
        super::servo_step_with_cfg(55, None, 640, 0.41, false, &mut robot, &mut motor, &cfg);
        let turn_wheels: Vec<i16> = take()
            .into_iter()
            .filter_map(|e| match e {
                Event::Motor(0x10, p) => Some(i16::from_be_bytes([p[1], p[2]])),
                _ => None,
            })
            .collect();
        assert_eq!(turn_wheels.len(), 2);
        assert!(
            turn_wheels[0] * turn_wheels[1] < 0 && turn_wheels[0].abs() >= 16,
            "lookahead forward==0 in PD mode must turn above stiction (speed>=20 -> pwm>=16 on mock), got {turn_wheels:?}"
        );

        // 2. Predictive pre-brake triggers cleanly on centered ball approaching grab_area
        // (and when encoder velocity exceeds kinematic braking distance).
        let now = Instant::now();
        assert!(super::should_pre_brake(
            0.35,
            0.40,
            true,
            &robot.odom,
            &cfg,
            now
        ));
        assert!(!super::should_pre_brake(
            0.35,
            0.40,
            false,
            &robot.odom,
            &cfg,
            now
        ));

        // Kinematic velocity pre-brake test (ppr=4680, wheel_d=62mm -> ~24 ticks/mm).
        cfg.chassis.brake_lookahead_ms = 0;
        cfg.chassis.use_encoder_odom = true;
        cfg.chassis.brake_decel_mm_s2 = 600.0;
        let t0 = Instant::now();
        robot
            .odom
            .update_timed(0, 0, &cfg.chassis, cfg.motor.ppr, t0);
        // Slow crawl (~100 mm/s): braking distance (~13mm) < dist_rem (~20.6mm) -> false.
        robot.odom.update_timed(
            120,
            120,
            &cfg.chassis,
            cfg.motor.ppr,
            t0 + Duration::from_millis(50),
        );
        assert!(!super::should_pre_brake(
            0.30,
            0.30,
            true,
            &robot.odom,
            &cfg,
            t0 + Duration::from_millis(60),
        ));
        // Brisk approach (~450 mm/s): braking distance >> dist_rem (~20.6mm) -> true.
        robot.odom.update_timed(
            680,
            680,
            &cfg.chassis,
            cfg.motor.ppr,
            t0 + Duration::from_millis(100),
        );
        assert!(super::should_pre_brake(
            0.30,
            0.30,
            true,
            &robot.odom,
            &cfg,
            t0 + Duration::from_millis(110),
        ));
    }

    #[test]
    fn pre_lower_uses_fast_lower_finish_and_miss_backoff_reverses() {
        use crate::commands::{take, Event};
        let mut cfg = config::Config::default();
        cfg.grab.grab_turn_count = 0;
        cfg.arm.pre_lower_finish_ms = 160;
        cfg.arm.pre_lower_settle_ms = 200;
        cfg.arm.grab_settle_pre_close_ms = 1200;
        cfg.grab.miss_backoff_ms = 30;

        let now = Instant::now();
        // Case A: pre_lower was issued 1100ms ago -> arm already descended 70%, uses fast T160! + 200ms settle.
        let mut robot = RobotState {
            grab_phase: GrabPhase::Turn,
            arm_pre_lowered_at: Some(now - Duration::from_millis(1100)),
            ..RobotState::default()
        };
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        take();
        super::advance_grab_with_cfg(&mut robot, &mut motor, &mut arm, true, &cfg, now);
        let GrabPhase::Lowering { until } = robot.grab_phase else {
            panic!("expected Lowering");
        };
        let wait_ms = until.saturating_duration_since(now).as_millis();
        assert_eq!(
            wait_ms, 200,
            "mature pre_lowered grab should use short pre_lower_settle_ms (200ms), got {wait_ms}ms"
        );
        let events = take();
        assert!(
            events
                .iter()
                .any(|e| matches!(e, Event::Servo(s) if s.ends_with("T0160!"))),
            "expected lower_finish T0160! command, got {events:?}"
        );

        // Case B (adversarial): pre_lower was issued ONLY 50ms ago -> arm still mid-air,
        // must wait full remaining settle time (1200 - 50 = 1150ms) and NOT close early!
        let mut fresh_pre = RobotState {
            grab_phase: GrabPhase::Turn,
            arm_pre_lowered_at: Some(now - Duration::from_millis(50)),
            ..RobotState::default()
        };
        take();
        super::advance_grab_with_cfg(&mut fresh_pre, &mut motor, &mut arm, true, &cfg, now);
        let GrabPhase::Lowering { until: until_b } = fresh_pre.grab_phase else {
            panic!("expected Lowering");
        };
        assert_eq!(
            until_b.saturating_duration_since(now).as_millis(),
            1150,
            "brand-new pre_lower (50ms ago) must wait full remaining physical travel time"
        );

        // Concurrent lift verify miss triggers miss_backoff_ms reverse + brake + fresh_capture.
        robot.bucket.start();
        take();
        super::handle_lift_verify_result(
            &mut robot,
            &mut motor,
            &mut arm,
            Instant::now(),
            &cfg,
            GrabVerdict::Missed { pulse: 800 },
        );
        assert!(robot.needs_fresh_capture);
        let miss_events = take();
        assert!(
            miss_events.iter().any(
                |e| matches!(e, Event::Motor(0x10, p) if i16::from_be_bytes([p[1], p[2]]) < 0)
            ),
            "miss_backoff_ms must reverse wheels before re-chasing"
        );
    }

    #[test]
    fn arena_map_sets_next_search_hint_after_bucket_deposit() {
        let mut cfg = config::Config::default();
        cfg.chassis.multi_ball = true;
        cfg.chassis.arena_map = true;
        cfg.chassis.use_encoder_odom = true;

        let now = Instant::now();
        let mut robot = RobotState::default();
        // Ball remembered to the left (+Y -> CCW -> hint = -1).
        robot.arena_map.observe_ball(300.0, 500.0, now);
        let prior = now - Duration::from_millis(30);
        robot
            .odom
            .update_timed(0, 0, &cfg.chassis, cfg.motor.ppr, prior);
        robot
            .odom
            .update_timed(0, 0, &cfg.chassis, cfg.motor.ppr, now);
        super::reset_after_bucket(&mut robot, &Motor::mock(), now, &cfg);
        assert_eq!(robot.next_search_hint, Some(-1));
        assert_eq!(robot.track.search_sign(640, robot.next_search_hint), -1);
    }

    #[test]
    fn near_ball_stiction_boost_ramps_forward_and_align_then_resets_on_progress() {
        use crate::commands::{take, Event};
        let mut cfg = config::Config::default();
        cfg.chassis.pd_kp = 36.0;
        cfg.chassis.pd_kd = 0.0;
        cfg.chassis.chase_speed_near = 27;
        cfg.chassis.chase_speed_mid = 44;
        cfg.chassis.turn_pulse_speed = 36;
        cfg.grab.grab_area = 0.30;

        let mut robot = RobotState::default();
        let mut motor = Motor::mock();
        // 1) Stalled right before grab_area (area=0.27) for >320ms -> forward command boosts.
        robot.near_stall_anchor = Some((Instant::now() - Duration::from_millis(400), 0.27, 0));
        take();
        super::servo_step_with_cfg(0, None, 640, 0.27, false, &mut robot, &mut motor, &cfg);
        assert_eq!(robot.near_stiction_boost, 8);
        let boosted: Vec<i16> = take()
            .into_iter()
            .filter_map(|e| match e {
                Event::Motor(0x10, p) => Some(i16::from_be_bytes([p[1], p[2]])),
                _ => None,
            })
            .collect();
        assert_eq!(boosted.len(), 2);
        assert!(boosted[0] > 30 && boosted[1] > 30, "got {boosted:?}");

        // 2) Stalled in-place align (area>=grab_area, off=-51) -> turn torque boosts above floor.
        robot.near_stall_anchor = Some((Instant::now() - Duration::from_millis(400), 0.31, 51));
        take();
        super::servo_step_with_cfg(-51, None, 640, 0.31, false, &mut robot, &mut motor, &cfg);
        assert_eq!(robot.near_stiction_boost, 16);
        let pivot: Vec<i16> = take()
            .into_iter()
            .filter_map(|e| match e {
                Event::Motor(0x10, p) => Some(i16::from_be_bytes([p[1], p[2]])),
                _ => None,
            })
            .collect();
        assert_eq!(pivot.len(), 2);
        assert!(pivot[0] < -35 && pivot[1] > 35, "got {pivot:?}");

        // 3) Once ball advances or aligns, boost clears immediately.
        super::servo_step_with_cfg(-30, None, 640, 0.33, false, &mut robot, &mut motor, &cfg);
        assert_eq!(robot.near_stiction_boost, 0);
    }
}
