//! 运行时控制参数:底盘运动、抓取时序、机械臂姿势、电机映射。
//!
//! 这些参数过去写死在 `robot.rs` / `arm.rs` 的 `const` 上,改一次就得重新编译。
//! 现在把它们外置到一份 TOML 配置(板端默认 `/root/akars.toml`),启动时读一次并
//! 装进全局 [`OnceLock`];调参只改配置文件、不用重编译。
//!
//! 设计要点:
//! - 默认值直接取自 `robot.rs` / `arm.rs` / `bucket.rs` 里原来的 `const`(单一真值来
//!   源),所以文件缺失、解析失败或字段缺省时逐项回退,行为与旧版本完全一致。
//! - 目标桶色只暴露颜色名(`[bucket] bucket_color = "blue"`);色相窗口、饱和度/亮度
//!   下限这些检测内情留在 `bucket.rs` 的预设表里,不摆到配置文件上。
//! - 控制函数通过 [`get`] 读取,不改签名;[`get`] 在未 [`init`] 时返回默认值,
//!   因此单元测试无需初始化即可确定性地跑到默认参数上。

use crate::arm::{
    ANGLE_MAX, GRAB_CLOSE_TOLERANCE_DEG, GRAB_VERIFY, ID2_ANGLE_CLOSE, ID2_ANGLE_OPEN, PULSE_MAX,
    PULSE_MIN, SERVO0_GRAB, SERVO0_LIFT, SERVO0_READY, SERVO1_GRAB, SERVO1_LIFT, SERVO1_READY,
};
use crate::bucket::{
    BUCKET_APPROACH_SPD, BUCKET_AREA_BRAKE, BUCKET_AREA_DEPOSIT, BUCKET_BRAKE_MS, BUCKET_BRAKE_SPD,
    BUCKET_CENTER_DEAD_ZONE, BUCKET_CONFIRM_CNT, BUCKET_DEPOSIT_BACKOFF_MS, BUCKET_DEPOSIT_MS,
    BUCKET_HOME_MS, BUCKET_K_TURN, BUCKET_LOST_FRAMES, BUCKET_MAX_BIAS, BUCKET_MIN_AREA_FULLRES,
    BUCKET_SEARCH_SPD,
};
use crate::motor::MotorConfig;
use crate::robot::{
    AREA_FILTER_ALPHA, BACKWARD_SPEED, BRAKE_TRAVEL_MARGIN, CENTER_MARGIN, CHASE_FAR_AREA,
    CHASE_MID_AREA, CHASE_SPEED_FAR, CHASE_SPEED_MID, CHASE_SPEED_NEAR, CORRECT_SETTLE_MS,
    GRAB_AREA, GRAB_AREA_MAX, GRAB_BACKOFF_MS, GRAB_CLOSE_MS, GRAB_CONFIRM_MS, GRAB_HOME_MS,
    GRAB_HYSTERESIS_FRAC, GRAB_RELEASE_MS, GRAB_TURN_COUNT, GRAB_TURN_GAP_MS, GRAB_TURN_MS,
    GRAB_TURN_SPEED, IDLE_SPEED, LANE_BREAK_PX, LOST_GRACE_FRAMES, MARGIN_PROXIMITY_GAIN,
    PROXIMITY_DAMP_MIN, REFERENCE_FRAME_WIDTH, TURN_INPLACE_AREA, TURN_PULSE_GAIN_MS,
    TURN_PULSE_MAX_MS, TURN_PULSE_MIN_MS, TURN_PULSE_SPEED, TURN_PULSE_SPEED_DIFF,
};
use serde::Deserialize;
use std::path::Path;
use std::sync::OnceLock;

/// 底盘运动参数:直线锁定、修正脉冲、接近速度分级、搜索/后退等。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct ChassisConfig {
    pub vel_pi_kp: f32,
    pub vel_pi_ki: f32,
    pub target_v_far_mm_s: f32,
    pub target_v_near_mm_s: f32,
    pub reverse_brake_ms: u64,
    pub reverse_brake_speed: i32,
    pub reverse_brake_min_v_mm_s: f32,
    /// 参考帧宽度,像素类阈值以此为基准按分辨率缩放。
    pub pd_kp: f32,
    pub pd_kd: f32,
    pub multi_ball: bool,
    pub smooth_approach: bool,
    pub latest_frame: bool,
    /// 面积增长前瞻制动时间(ms), 0 = 关闭。
    pub brake_lookahead_ms: u64,
    /// 是否轮询 ESP32 编码器 (0x22) 驱动 2D 里程计 / 桶记忆 / 堵转检测。
    pub use_encoder_odom: bool,
    pub wheel_diameter_mm: f32,
    pub wheel_base_mm: f32,
    pub encoder_left_sign: i32,
    pub encoder_right_sign: i32,
    /// 编码器堵转脱困超时(ms), 0 = 关闭。
    pub stall_timeout_ms: u64,
    /// 丢球搜索连续未见球触发有界换位探索的超时(ms), 0 = 关闭。
    pub explore_sweep_ms: u64,
    /// 有界换位探索的短距离直行时长(ms)。
    pub explore_drive_ms: u64,
    /// 是否启用 TPU 异步前向 (`CVI_NN_ForwardAsync`) 与下帧采集重叠。
    pub async_tpu: bool,
    /// 是否向相机驱动尝试锁定曝光/白平衡 (ioctl cmd 5, 老内核自动忽略)。
    pub lock_exposure: bool,
    pub cam_exposure_100us: u32,
    pub cam_gain: u16,
    pub cam_wb_temp_k: u16,
    pub cam_auto_wb: bool,
    /// `lock_exposure = true` 且未指定全手动曝光/白平衡时，锁定前丢弃的自动收敛预热帧数。
    pub cam_warmup_frames: u8,
    pub camera_mmap: bool,
    /// 是否启用 384x224 远球第二视窗复检。
    pub far_ball_review: bool,
    /// 编码器真实速度运动学制动减速度 (mm/s²), 0 = 关闭 (退回面积前瞻)。
    pub brake_decel_mm_s2: f32,
    /// 编码器判定车身已物理停稳的速度门限 (mm/s)。
    pub stop_v_mm_s: f32,
    /// 是否启用 12 槽世界坐标多球空间记忆地图 (`ArenaMap`)。
    pub arena_map: bool,
    pub reference_frame_width: f32,
    /// 基础中心死区(像素,基于 reference_frame_width)。
    pub center_margin: i32,
    /// 中心死区随接近放大的系数。
    pub margin_proximity_gain: f32,
    /// 车道滞环的跑偏判定阈值(像素)。
    pub lane_break_px: i32,
    /// 原地转修正脉冲的转向幅值(角速度)。
    pub turn_pulse_speed: i32,
    /// 差速段(远处)修正脉冲的转向幅值,比原地转轻一档。
    pub turn_pulse_speed_diff: i32,
    /// 修正脉冲时长增益:时长 = 增益 × 归一化偏差 × 接近阻尼。
    pub turn_pulse_gain_ms: f32,
    /// 修正脉冲时长下限(克服静摩擦的最短时长)。
    pub turn_pulse_min_ms: u64,
    /// 修正脉冲时长上限。
    pub turn_pulse_max_ms: u64,
    /// 脉冲后的静置时长(相位裕度,等转动惯性停稳)。
    pub correct_settle_ms: u64,
    /// 预测刹车的收油余量(以“一帧行程”为单位)。
    pub brake_travel_margin: f32,
    /// 接近阻尼下限:球越近脉冲压得越短,此处为下限。
    pub proximity_damp_min: f32,
    /// 原地转的面积阈值:area_ratio ≥ 此值时丢掉前进分量。
    pub turn_inplace_area: f32,
    /// 远/中分级的面积阈值:小于此值用 FAR 档。
    pub chase_far_area: f32,
    /// 中/近分级的面积阈值:小于此值用 MID 档。
    pub chase_mid_area: f32,
    /// 远处接近速度。
    pub chase_speed_far: i32,
    /// 中处接近速度。
    pub chase_speed_mid: i32,
    /// 近处接近速度(实测能推得动整车的最低档以上)。
    pub chase_speed_near: i32,
    /// 丢球后原地慢转搜索的速度。
    pub idle_speed: i32,
    /// 太近时的后退速度。
    pub backward_speed: i32,
    /// 全局转向极性:轮子通道与物理左右反接的底盘置 true。
    ///
    /// 一个开关同时翻转所有闭环差的左右方向:追球修正、丢球搜索、追桶趋近、
    /// 找桶旋转(接线反接补偿),让同一种补偿一致生效;正常接线保持 false。
    /// 抓取盲转方向由 `[grab] grab_turn_direction` 单独指定,不随本开关走。
    pub turn_reverse: bool,
}

impl Default for ChassisConfig {
    fn default() -> Self {
        Self {
            vel_pi_kp: 0.0,
            vel_pi_ki: 0.0,
            target_v_far_mm_s: 0.0,
            target_v_near_mm_s: 0.0,
            reverse_brake_ms: 0,
            reverse_brake_speed: 0,
            reverse_brake_min_v_mm_s: 280.0,
            pd_kp: 0.0,
            pd_kd: 0.0,
            multi_ball: false,
            smooth_approach: false,
            latest_frame: false,
            brake_lookahead_ms: 0,
            use_encoder_odom: false,
            wheel_diameter_mm: 62.0,
            wheel_base_mm: 160.0,
            encoder_left_sign: 1,
            encoder_right_sign: 1,
            stall_timeout_ms: 0,
            explore_sweep_ms: 0,
            explore_drive_ms: 550,
            async_tpu: false,
            lock_exposure: false,
            cam_exposure_100us: 0,
            cam_gain: 0,
            cam_wb_temp_k: 0,
            cam_auto_wb: false,
            cam_warmup_frames: 3,
            camera_mmap: false,
            far_ball_review: false,
            brake_decel_mm_s2: 0.0,
            stop_v_mm_s: 35.0,
            arena_map: false,
            reference_frame_width: REFERENCE_FRAME_WIDTH,
            center_margin: CENTER_MARGIN,
            margin_proximity_gain: MARGIN_PROXIMITY_GAIN,
            lane_break_px: LANE_BREAK_PX,
            turn_pulse_speed: TURN_PULSE_SPEED,
            turn_pulse_speed_diff: TURN_PULSE_SPEED_DIFF,
            turn_pulse_gain_ms: TURN_PULSE_GAIN_MS,
            turn_pulse_min_ms: TURN_PULSE_MIN_MS,
            turn_pulse_max_ms: TURN_PULSE_MAX_MS,
            correct_settle_ms: CORRECT_SETTLE_MS,
            brake_travel_margin: BRAKE_TRAVEL_MARGIN,
            proximity_damp_min: PROXIMITY_DAMP_MIN,
            turn_inplace_area: TURN_INPLACE_AREA,
            chase_far_area: CHASE_FAR_AREA,
            chase_mid_area: CHASE_MID_AREA,
            chase_speed_far: CHASE_SPEED_FAR,
            chase_speed_mid: CHASE_SPEED_MID,
            chase_speed_near: CHASE_SPEED_NEAR,
            idle_speed: IDLE_SPEED,
            backward_speed: BACKWARD_SPEED,
            turn_reverse: false,
        }
    }
}

/// 抓取盲转阶段的转向。机械臂/爪子相对相机的偏心方向随装配而变,不同小车需要
/// 不同的方向,故做成显式的 left/right,而不是跟着底盘接线极性走。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub enum GrabTurnDirection {
    /// 盲转阶段左转(左轮回退、右轮前进)。
    #[default]
    Left,
    /// 盲转阶段右转(左轮前进、右轮回退)。
    Right,
}

/// 抓取状态机各段的阈值与时长。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct GrabConfig {
    pub settled_pickup: bool,
    /// “够近可抓”的面积阈值。
    pub grab_area: f32,
    /// “太近了、先后退”的面积阈值,须大于 grab_area;相等时每次抓取起手都会
    /// 先退再复判(退到带内才盲转),实际抓取距离由复判而不是盲退时长决定。
    pub grab_area_max: f32,
    /// Target width at 640 pixels, with a +/- 12 px tolerance. Zero keeps area-only pickup.
    pub settled_width_px: i32,
    /// 抓取前盲转微调的次数(补偿爪子偏心); 0 = 跳过盲转(配合 grab_offset_px 闭环对准)。
    pub grab_offset_px: i32,
    pub grab_turn_count: i32,
    /// 球底贴边但左右未出画时, 用宽度 w²/(W*H) 反推等效面积(抗裁切失真)。
    pub clip_width_ranging: bool,
    /// 动态稳态确认阈值(px): >0 时连续 2 帧位移和宽变化在此内即提前确认停稳下爪。
    pub settle_stable_px: i32,
    /// 多球模式下连续抓空同一区域的冷却时长(秒), 0 = 关闭。
    pub cooldown_sec: u64,
    /// 编码器定距后退目标距离(mm), 0 = 纯按 grab_backoff_ms 定时。
    pub backoff_dist_mm: f32,
    /// 闭爪/抬臂判空合后的自动脱离后退时长(ms), 0 = 原地张爪重追。
    pub miss_backoff_ms: u64,
    /// 抓取前盲转微调的速度。
    pub grab_turn_speed: i32,
    /// 抓取前盲转微调的转向:left 左转、right 右转,按爪子相对相机的偏心方向选。
    pub grab_turn_direction: GrabTurnDirection,
    /// 面积比 EMA 系数(0~1):越小越平滑,单帧框抖动不直接碰阈值线。
    pub area_filter_alpha: f32,
    /// “够近”触发线的滞回带宽(占 grab_area 的比例):带内抖动不清驻留计时。
    pub grab_hysteresis_frac: f32,
    /// “够近且居中”须连续保持的驻留时长(毫秒)。用时间不用帧数,
    /// 否则确认窗随帧率跑(旧 grab_confirm_threshold 帧数口径已废弃)。
    pub grab_confirm_ms: u64,
    /// Zero keeps the legacy confirmation window for corrective motion.
    pub adjust_confirm_ms: u64,
    /// One forward arc may combine alignment and approach.
    pub arc_adjust: bool,
    /// Overlap partial lowering with braking. Full confirmation still required.
    pub pre_lower_early: bool,
    /// 丢失宽限帧数,超过才判定真丢并开始搜索。
    pub lost_grace_frames: i32,
    /// 太近时后退的时长。
    pub grab_backoff_ms: u64,
    /// 每次盲转微调的时长。
    pub grab_turn_ms: u64,
    /// 两次盲转之间的停稳间隔。
    pub grab_turn_gap_ms: u64,
    /// 爪子闭合后等待伺服到位的时长。
    pub grab_close_ms: u64,
    /// 松开后等待伺服到位的时长。
    pub grab_release_ms: u64,
    /// 爪子归位后回到追球前的等待时长。
    pub grab_home_ms: u64,
}

impl Default for GrabConfig {
    fn default() -> Self {
        Self {
            settled_pickup: false,
            grab_area: GRAB_AREA,
            grab_area_max: GRAB_AREA_MAX,
            settled_width_px: 0,
            grab_offset_px: 0,
            grab_turn_count: GRAB_TURN_COUNT,
            clip_width_ranging: false,
            settle_stable_px: 0,
            cooldown_sec: 15,
            backoff_dist_mm: 0.0,
            miss_backoff_ms: 0,
            grab_turn_speed: GRAB_TURN_SPEED,
            grab_turn_direction: GrabTurnDirection::default(),
            area_filter_alpha: AREA_FILTER_ALPHA,
            grab_hysteresis_frac: GRAB_HYSTERESIS_FRAC,
            grab_confirm_ms: GRAB_CONFIRM_MS,
            adjust_confirm_ms: 0,
            arc_adjust: false,
            pre_lower_early: false,
            lost_grace_frames: LOST_GRACE_FRAMES,
            grab_backoff_ms: GRAB_BACKOFF_MS,
            grab_turn_ms: GRAB_TURN_MS,
            grab_turn_gap_ms: GRAB_TURN_GAP_MS,
            grab_close_ms: GRAB_CLOSE_MS,
            grab_release_ms: GRAB_RELEASE_MS,
            grab_home_ms: GRAB_HOME_MS,
        }
    }
}

/// 目标桶色。配置文件里只写颜色名(`bucket_color = "blue"`)。
///
/// 色相窗口、饱和度/亮度下限是实现细节,放在 `bucket.rs` 的预设表里,由本枚举去查表 ——
/// 让使用者去调 H/S/V 只会调坏:窗口得盖住真实的深蓝/浅蓝,还被网球的黄绿挡着。
///
/// 只提供与网球(H 约 55~70)分得开的颜色:黄色正好压在球身上,选了会把手里那颗球当
/// 成桶,所以刻意不提供。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub enum BucketColor {
    /// 蓝色(默认)。
    #[default]
    Blue,
    /// 红色。
    Red,
    /// 绿色。
    Green,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub enum BucketVisionMode {
    #[default]
    Hsv,
    Hybrid,
}

impl BucketVisionMode {
    pub fn active(self, classes: Option<i32>) -> bool {
        self == Self::Hybrid && classes.is_some_and(|count| count >= 2)
    }
    pub fn description(self, classes: Option<i32>) -> &'static str {
        match (self, self.active(classes)) {
            (Self::Hsv, _) => "hsv",
            (_, true) => "hybrid (active)",
            _ => "hybrid -> hsv (no bucket class)",
        }
    }
}

/// 追桶/放桶参数:是否追桶、目标颜色、两级趋近速度、中心死区、找桶与放球时序。
///
/// 闭环比追球简单得多(桶是静止大目标),所以这里的值大多沿用参考实现;换颜色、
/// 换桶尺寸都是改这里,不用重编译。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct BucketConfig {
    pub vision_mode: BucketVisionMode,
    pub yolo_conf: f32,
    pub yolo_handoff_area: f32,
    pub yolo_color_verify: bool,
    pub yolo_min_color_ratio: f32,
    pub instant_stop_release: bool,
    pub min_brake_ms: u64,
    pub stop_confirm_timeout_ms: u64,
    pub prior_turn_deg: f32,
    pub prior_turn_speed: i32,
    pub prior_decel_deg: f32,
    pub transport_verify_ms: u64,
    /// 抓到球后是否进入“追桶 → 放球”循环;false 退回旧行为(抓完原地松爪再追球)。
    pub chase_bucket: bool,
    /// 目标桶色:只写颜色名,色相窗口那种内情不进配置文件。
    pub initial_search_dir: GrabTurnDirection,
    pub hint_interval_frames: u32,
    pub bucket_cx_offset_px: i32,
    /// 连通域最小填充度 area/(w*h), 过滤细碎反光条带; 0 = 关闭。
    pub min_fill_ratio: f32,
    /// 连通域质心最小纵坐标比例 cy/height, 过滤画面上方横幅/衣物; 0 = 关闭。
    pub min_cy_frac: f32,
    /// 近桶对准是否启用按桶宽自适应死区与比例降速转向。
    pub adaptive_dead_zone: bool,
    /// 松爪后是否将机械臂归位与倒车退离并行重叠。
    pub parallel_deposit_home: bool,
    pub stop_after_deposit: bool,
    /// 编码器定距投桶后退目标距离(mm), 0 = 纯按 deposit_backoff_ms 定时。
    pub deposit_backoff_dist_mm: f32,
    /// 强光高光空洞补偿: 当填充度 >= 0.65 且包围盒占满画面时用包围盒补偿面积比。
    pub specular_hole_fill: bool,
    /// 找桶时若桶面积比 >= 此值则 1 帧快速确认进入趋近; 0 = 关闭。
    pub fast_confirm_area: f32,
    /// 近桶对准首帧即进 Braking 计时 (消除 Approaching 与 Braking 双重刹车等待)。
    pub instant_brake_confirm: bool,
    pub bucket_color: BucketColor,
    /// 连通域最小面积(全分辨率像素数,色度网格上按采样率折算)。
    pub min_area_fullres: i32,
    /// 连续多少帧看到桶才确认(防抖)。
    pub confirm_frames: i32,
    /// 趋近中连续多少帧看不到桶 → 退回搜索。
    pub lost_frames: i32,
    /// 找不到桶时原地旋转搜索的速度。
    pub search_speed: i32,
    /// 趋近速度(远方一档)。
    pub approach_speed: i32,
    /// Use the calibrated red-bucket slowdown curve and fresh wheel feedback.
    pub predictive_approach: bool,
    /// Red area fraction at which to ease out of far cruise. 0.23 keeps the original curve.
    pub cruise_end_area: f32,
    /// 制动区(面积 ≥ area_brake)的蠕行速度。须高于“下单但车不动”的下限,且不高于
    /// approach_speed;加载时会被钳到合法区间(见 bucket.rs 的 `approach_speeds`)。
    pub brake_speed: i32,
    /// 进入制动区的面积比(降到蠕行速度,避免撞桶)。
    pub area_brake: f32,
    /// 够近可放球的面积比。
    pub area_deposit: f32,
    /// 比例转向增益:bias = k_turn × 偏差 / 半宽。
    pub k_turn: f32,
    /// 转向 bias 的上限(单轮加减的最大幅值)。
    pub max_bias: i32,
    /// 中心死区(全分辨率像素),偏差在此内不转。
    pub center_dead_zone: i32,
    /// 放球前的硬刹时长(ms)。
    pub brake_ms: u64,
    /// 松爪后等舵机走完的时长(ms)。
    pub deposit_ms: u64,
    /// 机械臂归位后、回追球前的等待(ms)。
    pub home_ms: u64,
    /// 放完球后的倒退时长(ms):车头几乎贴着桶,不退就原地旋转会蹭到桶壁。
    /// 只求退开、不求停准,所以按帧推进即可(不是抓球那个跑满墙钟的后退脉冲)。
    /// 0 = 不退。速度沿用 `[chassis] backward_speed`。
    pub deposit_backoff_ms: u64,
}

impl Default for BucketConfig {
    fn default() -> Self {
        Self {
            vision_mode: BucketVisionMode::Hsv,
            yolo_conf: 0.45,
            yolo_handoff_area: 0.55,
            yolo_color_verify: false,
            yolo_min_color_ratio: 0.12,
            instant_stop_release: false,
            min_brake_ms: 60,
            stop_confirm_timeout_ms: 0,
            prior_turn_deg: 0.0,
            prior_turn_speed: 0,
            prior_decel_deg: 30.0,
            transport_verify_ms: 0,
            chase_bucket: true,
            initial_search_dir: GrabTurnDirection::Right,
            hint_interval_frames: 0,
            bucket_cx_offset_px: 0,
            min_fill_ratio: 0.0,
            min_cy_frac: 0.0,
            adaptive_dead_zone: false,
            parallel_deposit_home: false,
            stop_after_deposit: false,
            deposit_backoff_dist_mm: 0.0,
            specular_hole_fill: false,
            fast_confirm_area: 0.0,
            instant_brake_confirm: false,
            bucket_color: BucketColor::default(),
            min_area_fullres: BUCKET_MIN_AREA_FULLRES,
            confirm_frames: BUCKET_CONFIRM_CNT,
            lost_frames: BUCKET_LOST_FRAMES,
            search_speed: BUCKET_SEARCH_SPD,
            approach_speed: BUCKET_APPROACH_SPD,
            predictive_approach: false,
            cruise_end_area: 0.23,
            brake_speed: BUCKET_BRAKE_SPD,
            area_brake: BUCKET_AREA_BRAKE,
            area_deposit: BUCKET_AREA_DEPOSIT,
            k_turn: BUCKET_K_TURN,
            max_bias: BUCKET_MAX_BIAS,
            center_dead_zone: BUCKET_CENTER_DEAD_ZONE,
            brake_ms: BUCKET_BRAKE_MS,
            deposit_ms: BUCKET_DEPOSIT_MS,
            home_ms: BUCKET_HOME_MS,
            deposit_backoff_ms: BUCKET_DEPOSIT_BACKOFF_MS,
        }
    }
}

/// 机械臂舵机姿势、脉标定与抓取动作时序。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct ArmConfig {
    pub brake_lower_finish_area: f32,
    pub clamp_early_poll_ms: u64,
    pub clamp_early_interval_ms: u64,
    pub clamp_stall_delta_pulse: i32,
    pub clamp_stable_samples: u8,
    pub pre_lower_min_ms: u64,
    /// 爪子张开角度(舵机2)。
    pub id2_angle_open: f32,
    /// 爪子闭合角度(舵机2)。
    pub id2_angle_close: f32,
    pub held_tighten_deg: f32,
    /// 舵机全量程角度,用于角度→脉宽映射。
    pub angle_max: f32,
    /// 脉宽下限(对应 0°)。
    pub pulse_min: i32,
    /// 脉宽上限(对应 angle_max)。
    pub pulse_max: i32,
    /// 舵机0 待抓/归位角度。
    pub servo0_ready: f32,
    /// 舵机1 待抓/归位角度。
    pub servo1_ready: f32,
    /// 舵机0 伸到最低(抓取)角度。
    pub servo0_grab: f32,
    /// 舵机1 伸到最低(抓取)角度。
    pub servo1_grab: f32,
    /// 舵机0 抬起(持球)角度。
    pub servo0_lift: f32,
    /// 舵机1 抬起(持球)角度。
    pub servo1_lift: f32,
    /// 抓取完成后是否读回夹爪闭合角度,据此判断有没有真的夹到球。
    pub grab_verify: bool,
    /// 空合判定容差(度):读回角度在闭合角以上此值以内仍算"空合"。
    pub grab_close_tolerance_deg: f32,
    /// 舵机0/1 预下探悬停角度 (<0 表示按 ready→grab 70% 自动插值)。
    pub servo0_pre_lower: f32,
    pub servo1_pre_lower: f32,
    /// 接近球且居中达到此面积比时提前预下探; 0 = 关闭。
    pub pre_lower_area: f32,
    /// 已预下探时完成最后 30% 下探的舵机运动时长 (ms) 与等待稳定时长 (ms)。
    pub pre_lower_finish_ms: i32,
    pub pre_lower_settle_ms: u64,
    /// 闭爪到位即做一次快速 PRAD 初验, 空合立刻放弃不白抬臂。
    pub verify_after_close: bool,
    /// 抬臂启动后延迟此毫秒(待球离地)立即并发转向找桶, 0 = 等完全抬完再找桶。
    pub lift_turn_delay_ms: u64,
    /// 每条 set_angle 指令的运动时长(time_ms)。
    pub lower_time_ms: i32,
    pub close_time_ms: i32,
    pub lift_time_ms: i32,
    pub release_time_ms: i32,
    pub grab_move_time_ms: i32,
    /// grab() 第 1 步(伸到最低、张爪)后的等待。
    pub grab_settle_pre_close_ms: u64,
    /// grab() 第 2 步(闭爪)后的等待。
    pub grab_settle_close_ms: u64,
    /// grab() 第 3 步(抬起)后的等待。
    pub grab_settle_lift_ms: u64,
}

impl Default for ArmConfig {
    fn default() -> Self {
        Self {
            brake_lower_finish_area: 0.0,
            clamp_early_poll_ms: 0,
            clamp_early_interval_ms: 25,
            clamp_stall_delta_pulse: 12,
            clamp_stable_samples: 2,
            pre_lower_min_ms: 0,
            id2_angle_open: ID2_ANGLE_OPEN,
            id2_angle_close: ID2_ANGLE_CLOSE,
            held_tighten_deg: 0.0,
            angle_max: ANGLE_MAX,
            pulse_min: PULSE_MIN,
            pulse_max: PULSE_MAX,
            servo0_ready: SERVO0_READY,
            servo1_ready: SERVO1_READY,
            servo0_grab: SERVO0_GRAB,
            servo1_grab: SERVO1_GRAB,
            servo0_lift: SERVO0_LIFT,
            servo1_lift: SERVO1_LIFT,
            grab_verify: GRAB_VERIFY,
            grab_close_tolerance_deg: GRAB_CLOSE_TOLERANCE_DEG,
            servo0_pre_lower: -1.0,
            servo1_pre_lower: -1.0,
            pre_lower_area: 0.0,
            pre_lower_finish_ms: 160,
            pre_lower_settle_ms: 200,
            verify_after_close: false,
            lift_turn_delay_ms: 0,
            lower_time_ms: 0,
            close_time_ms: 0,
            lift_time_ms: 0,
            release_time_ms: 0,
            grab_move_time_ms: 1000,
            grab_settle_pre_close_ms: 1500,
            grab_settle_close_ms: 1000,
            grab_settle_lift_ms: 1200,
        }
    }
}

/// 电机映射参数(`MotorConfig` 的可外置子集,`device` 仍走命令行)。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct MotorFileConfig {
    /// PWM 满量程缩放(百分比)。
    pub speed_scale: i32,
    /// 死区映射的速度下限。
    pub min_speed: i32,
    /// 编码器每转脉冲数。
    pub ppr: u16,
    /// PWM 频率。
    pub pwm_freq: u16,
}

impl Default for MotorFileConfig {
    fn default() -> Self {
        let motor = MotorConfig::default();
        Self {
            speed_scale: motor.speed_scale,
            min_speed: motor.min_speed,
            ppr: motor.ppr,
            pwm_freq: motor.pwm_freq,
        }
    }
}

/// 顶层配置:TOML 的五个 section。整份及每个 section 都允许缺省,缺省即回退到
/// 内置默认值。
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct Config {
    /// Opt-in continuous recovery for the offline P2 competition profile.
    pub race_recovery: bool,
    pub chassis: ChassisConfig,
    pub grab: GrabConfig,
    pub arm: ArmConfig,
    pub bucket: BucketConfig,
    pub motor: MotorFileConfig,
    pub localization: Localization,
    pub camera: CameraGeometry,
    pub world_map: WorldMapConfig,
    pub planner: PlannerConfig,
    pub navigation: NavigationConfig,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct Localization {
    pub enabled: bool,
    pub calibrated: bool,
    pub pose_history_ms: u64,
    pub max_pose_error_mm: f32,
    pub max_heading_error_deg: f32,
    pub vision_correction: bool,
    pub left_scale: f32,
    pub right_scale: f32,
    pub frame_delay_ms: u64,
}

impl Default for Localization {
    fn default() -> Self {
        Self {
            enabled: false,
            calibrated: false,
            pose_history_ms: 1000,
            max_pose_error_mm: 200.,
            max_heading_error_deg: 15.,
            vision_correction: true,
            left_scale: 1.,
            right_scale: 1.,
            frame_delay_ms: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct CameraGeometry {
    pub calibrated: bool,
    pub image_width: f32,
    pub image_height: f32,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub distortion: [f32; 5],
    pub height_mm: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub forward_mm: f32,
    pub left_mm: f32,
    pub ground_h: [f32; 9],
    pub ball_diameter_mm: f32,
    pub bucket_diameter_mm: f32,
    pub bucket_height_mm: f32,
    pub deposit_rim_mm: f32,
    pub claw_mask: [f32; 4],
    /// 地面投影允许的最小向下余弦。
    pub ground_min_down: f32,
}

impl Default for CameraGeometry {
    fn default() -> Self {
        Self {
            calibrated: false,
            image_width: 640.,
            image_height: 360.,
            fx: 520.,
            fy: 520.,
            cx: 320.,
            cy: 180.,
            distortion: [0.; 5],
            height_mm: 180.,
            pitch_deg: 15.,
            yaw_deg: 0.,
            forward_mm: 60.,
            left_mm: 0.,
            ground_h: [0.; 9],
            ball_diameter_mm: 66.,
            bucket_diameter_mm: 240.,
            bucket_height_mm: 250.,
            deposit_rim_mm: 160.,
            claw_mask: [0.28, 0.0, 0.72, 1.0],
            ground_min_down: 0.015,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct WorldMapConfig {
    pub enabled: bool,
    pub observe_only: bool,
    pub assist_only: bool,
    pub max_balls: usize,
    pub max_buckets: usize,
    /// Protect the two red landmarks and require a unique match at the rim.
    pub dual_red_buckets: bool,
    pub ball_memory_sec: u64,
    pub bucket_memory_sec: u64,
    pub ball_confirm_frames: u16,
    pub bucket_confirm_frames: u16,
    pub ball_merge_radius_mm: f32,
    pub bucket_merge_radius_mm: f32,
    pub min_confidence: f32,
    pub transport_ball_interval: u64,
    pub inference_budget_ms: u64,
}

impl Default for WorldMapConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            observe_only: true,
            assist_only: false,
            max_balls: 24,
            max_buckets: 8,
            dual_red_buckets: false,
            ball_memory_sec: 45,
            bucket_memory_sec: 300,
            ball_confirm_frames: 3,
            bucket_confirm_frames: 3,
            ball_merge_radius_mm: 100.,
            bucket_merge_radius_mm: 200.,
            min_confidence: 0.60,
            transport_ball_interval: 8,
            inference_budget_ms: 55,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Strategy {
    #[default]
    Nearest,
    RoundTrip,
    EstimatedTime,
    Global,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct PlannerConfig {
    /// Guard all loaded motion, including HSV-only final approach.
    pub carry_guard: bool,
    /// Separate permission for short, encoder-checked P3 waypoint steps.
    pub carry_detour: bool,
    pub discount: f32,
    pub bearing_lock: bool,
    pub contact_loop: bool,
    pub smart_exit: bool,
    pub tangent_avoidance: bool,
    pub exit_straight_mm: f32,
    pub ball_strategy: Strategy,
    pub bucket_strategy: Strategy,
    pub target_lock: bool,
    pub switch_advantage: f32,
    pub switch_confirm_frames: u16,
    pub max_grab_retries: u16,
    pub failed_ball_cooldown_sec: u64,
    pub travel_mm_s: f32,
    pub turn_deg_s: f32,
    pub arena_bounds_mm: [f32; 4],
    pub clearance_mm: f32,
}

impl Default for PlannerConfig {
    fn default() -> Self {
        Self {
            carry_guard: false,
            carry_detour: false,
            ball_strategy: Strategy::Nearest,
            discount: 0.95,
            bearing_lock: false,
            contact_loop: false,
            smart_exit: false,
            tangent_avoidance: false,
            exit_straight_mm: 110.,
            bucket_strategy: Strategy::Nearest,
            target_lock: true,
            switch_advantage: 0.20,
            switch_confirm_frames: 3,
            max_grab_retries: 2,
            failed_ball_cooldown_sec: 10,
            travel_mm_s: 350.,
            turn_deg_s: 100.,
            arena_bounds_mm: [0.; 4],
            clearance_mm: 180.,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ScanMode {
    #[default]
    Adaptive,
    Full,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, serde::Serialize)]
#[serde(default)]
pub struct NavigationConfig {
    pub scan_speed: i32,
    pub initial_scan: ScanMode,
    pub sector_count: usize,
    pub fast_turn_angle_deg: f32,
    pub slow_turn_angle_deg: f32,
    pub visual_align_angle_deg: f32,
    pub memory_guided_search: bool,
    pub turn_brake_ms: u64,
    pub search_timeout_ms: u64,
    pub max_scan_ms: u64,
}

impl Default for NavigationConfig {
    fn default() -> Self {
        Self {
            scan_speed: 0,
            initial_scan: ScanMode::Adaptive,
            sector_count: 24,
            fast_turn_angle_deg: 90.,
            slow_turn_angle_deg: 30.,
            visual_align_angle_deg: 10.,
            memory_guided_search: true,
            turn_brake_ms: 110,
            search_timeout_ms: 3800,
            max_scan_ms: 9000,
        }
    }
}

impl Config {
    pub(crate) fn p2_race(&self) -> bool {
        self.race_recovery && !self.planner.carry_guard && self.dual_bucket()
    }

    pub fn pickup_aim_px(&self, image_width: i32, area: f32) -> i32 {
        let full_at = if self.grab.settled_pickup { 0.68 } else { 1.0 };
        let fraction = (area / (self.grab.grab_area * full_at).max(0.001))
            .clamp(0., 1.)
            .sqrt();
        (self.grab.grab_offset_px as f32 * image_width as f32
            / self.chassis.reference_frame_width.max(1.)
            * fraction)
            .round() as i32
    }

    pub fn mapping(&self) -> bool {
        self.world_map.enabled && self.localization.enabled
    }

    pub fn map_control(&self) -> bool {
        self.mapping()
            && !self.world_map.observe_only
            && self.arm.grab_verify
            && (self.world_map.assist_only
                || (self.localization.calibrated && self.camera.calibrated))
            && self.mapping_valid()
    }

    pub fn smart(&self) -> bool {
        !self.world_map.assist_only && self.map_control()
    }

    pub fn assist(&self) -> bool {
        self.world_map.assist_only && self.map_control()
    }

    /// Only the single-ball field profile. Multi-deposit routing keeps its own arbitration.
    pub(crate) fn p0_visual(&self) -> bool {
        self.bucket.stop_after_deposit
            && self.grab.settled_pickup
            && !self.chassis.multi_ball
            && !self.dual_bucket()
            && self.assist()
    }

    pub fn dual_bucket(&self) -> bool {
        self.world_map.dual_red_buckets
    }

    pub fn mapping_valid(&self) -> bool {
        let map = self.world_map;
        let [min_x, min_y, max_x, max_y] = self.planner.arena_bounds_mm;
        self.camera.valid()
            && (!self.planner.carry_guard
                || (self.mapping()
                    && self.navigation.scan_speed > 0
                    && self.navigation.max_scan_ms > 0
                    && !self.chassis.latest_frame
                    && self.dual_bucket()
                    && self.chassis.multi_ball
                    && self.grab.settled_pickup
                    && self.planner.smart_exit
                    && self.bucket.deposit_backoff_dist_mm > self.planner.exit_straight_mm
                    && self.bucket.deposit_backoff_ms > 0
                    && map.ball_confirm_frames >= 3
                    && map.bucket_confirm_frames >= 3
                    && self.bucket.transport_verify_ms > 0
                    && self.bucket.stop_confirm_timeout_ms > 0
                    && (45..=85).contains(&self.bucket.approach_speed)
                    && (24..=42).contains(&self.bucket.search_speed)
                    && self.bucket.predictive_approach
                    && (50..=300).contains(&self.chassis.brake_lookahead_ms)
                    && self.planner.clearance_mm >= 180_f32.max(self.chassis.wheel_base_mm * 0.5)
                    && map.transport_ball_interval == 1))
            && (!self.planner.carry_detour
                || (self.planner.carry_guard
                    && self.planner.tangent_avoidance
                    && (if self.planner.arena_bounds_mm == [0.; 4] {
                        map.assist_only && !map.observe_only && !self.chassis.latest_frame
                    } else {
                        self.localization.calibrated && self.camera.calibrated
                    })
                    && self.motor.min_speed <= 22))
            && (!self.bucket.predictive_approach
                || (0.01..=0.23).contains(&self.bucket.cruise_end_area))
            && (!self.dual_bucket()
                || (map.max_buckets == 2
                    && map.assist_only
                    && self.planner.ball_strategy == Strategy::Global
                    && self.planner.bucket_strategy == Strategy::Global
                    && self.bucket.chase_bucket
                    && !self.bucket.stop_after_deposit
                    && self.bucket.bucket_color == BucketColor::Red
                    && self.bucket.vision_mode == BucketVisionMode::Hsv))
            && (self.navigation.scan_speed == 0
                || (map.assist_only
                    && (1..=self.chassis.idle_speed).contains(&self.navigation.scan_speed)))
            && (!self.grab.settled_pickup
                || (map.assist_only
                    && self.arm.grab_verify
                    && (0.0..=3.0).contains(&self.arm.held_tighten_deg)
                    && self.arm.id2_angle_close >= self.arm.held_tighten_deg
                    && (1..=40).contains(&self.chassis.center_margin)
                    && (0.0..=0.15).contains(&self.grab.grab_hysteresis_frac)
                    && self.grab.grab_turn_count == 0
                    && (0.15..=0.65).contains(&self.grab.grab_area)
                    && (self.grab.grab_area + 0.04..=0.85).contains(&self.grab.grab_area_max)
                    && matches!(self.grab.settled_width_px, 0 | 300..=320)
                    && (1..=20).contains(&self.grab.settle_stable_px)
                    && (50..=500).contains(&self.grab.grab_confirm_ms)
                    && (self.grab.adjust_confirm_ms == 0
                        || (50..=self.grab.grab_confirm_ms).contains(&self.grab.adjust_confirm_ms))
                    && (40..=200).contains(&self.grab.grab_backoff_ms)
                    && (5.0..=60.).contains(&self.chassis.stop_v_mm_s)
                    && (50.0..=3000.).contains(&self.chassis.brake_decel_mm_s2)
                    && self.arm.verify_after_close))
            && (!map.assist_only
                || (!map.observe_only
                    && !self.chassis.use_encoder_odom
                    && !self.chassis.arena_map
                    && self.chassis.explore_drive_ms == 0
                    && self.navigation.initial_scan == ScanMode::Adaptive
                    && self.navigation.turn_brake_ms <= 400
                    && (1..=100).contains(&self.motor.speed_scale)
                    && (0..=100).contains(&self.motor.min_speed)
                    && (1..=100).contains(&self.chassis.idle_speed)
                    && (1..=100).contains(&self.bucket.search_speed)))
            && self.localization.frame_delay_ms <= 170
            && self.motor.ppr > 0
            && (10.0..=300.).contains(&self.chassis.wheel_diameter_mm)
            && (30.0..=600.).contains(&self.chassis.wheel_base_mm)
            && matches!(self.chassis.encoder_left_sign, -1 | 1)
            && matches!(self.chassis.encoder_right_sign, -1 | 1)
            && (1.0..=1000.).contains(&self.localization.max_pose_error_mm)
            && (1.0..=45.).contains(&self.localization.max_heading_error_deg)
            && (1..=24).contains(&map.max_balls)
            && (1..=8).contains(&map.max_buckets)
            && self.navigation.fast_turn_angle_deg <= 180.
            && self.navigation.fast_turn_angle_deg > self.navigation.slow_turn_angle_deg
            && self.navigation.slow_turn_angle_deg > self.navigation.visual_align_angle_deg
            && self.navigation.visual_align_angle_deg > 0.
            && (400..=12000).contains(&self.navigation.search_timeout_ms)
            && (500..=20000).contains(&self.navigation.max_scan_ms)
            && (0.01..=1.).contains(&self.bucket.yolo_handoff_area)
            && (0.02..=1.).contains(&self.bucket.area_deposit)
            && self.planner.switch_confirm_frames > 0
            && (0.90..=1.0).contains(&self.planner.discount)
            && (100.0..=250.0).contains(&self.planner.exit_straight_mm)
            && self.planner.max_grab_retries > 0
            && self.planner.failed_ball_cooldown_sec <= 600
            && (100..=2000).contains(&self.localization.pose_history_ms)
            && (10.0..=600.).contains(&map.ball_merge_radius_mm)
            && (10.0..=600.).contains(&map.bucket_merge_radius_mm)
            && (0.1..=1.).contains(&map.min_confidence)
            && (4..=24).contains(&self.navigation.sector_count)
            && (0.0..=1.).contains(&self.planner.switch_advantage)
            && map.ball_confirm_frames > 0
            && map.bucket_confirm_frames > 0
            && map.ball_memory_sec > 0
            && map.bucket_memory_sec > 0
            && (0.5..=1.5).contains(&self.localization.left_scale)
            && (0.5..=1.5).contains(&self.localization.right_scale)
            && self
                .planner
                .arena_bounds_mm
                .iter()
                .all(|value| value.is_finite())
            && (self.planner.arena_bounds_mm == [0.; 4] || (min_x < max_x && min_y < max_y))
            && (1.0..=3200.).contains(&self.planner.travel_mm_s)
            && (1.0..=1080.).contains(&self.planner.turn_deg_s)
            && (0.0..=1000.).contains(&self.planner.clearance_mm)
    }
}

static CONFIG: OnceLock<Config> = OnceLock::new();

#[cfg(test)]
thread_local! {
    static TEST_CONFIG: std::cell::Cell<Option<Config>> = const { std::cell::Cell::new(None) };
}

#[cfg(test)]
pub(crate) fn with_test_config(cfg: Config, run: impl FnOnce()) {
    struct Restore(Option<Config>);
    impl Drop for Restore {
        fn drop(&mut self) {
            TEST_CONFIG.set(self.0);
        }
    }
    let _restore = Restore(TEST_CONFIG.replace(Some(cfg)));
    run();
}

/// 板端默认配置路径,与二进制 `/root/akars` 同目录。
pub const DEFAULT_CONFIG_PATH: &str = "/root/akars.toml";

/// 把加载好的配置装进全局,供各控制函数读取。仅第一次调用生效。
pub fn init(cfg: Config) {
    let _ = CONFIG.set(cfg);
}

/// 读取当前配置;未 [`init`] 时返回默认值(单元测试走这条路径)。
pub fn get() -> Config {
    #[cfg(test)]
    if let Some(cfg) = TEST_CONFIG.get() {
        return cfg;
    }
    CONFIG.get().copied().unwrap_or_default()
}

/// 从 `path` 加载 TOML 配置。
///
/// 文件不存在、读取失败或解析失败都不 panic,而是打印提示并回退到 [`Config::default`],
/// 保证程序总能起来。解析成功时,缺省字段由 `#[serde(default)]` 逐项填回默认值。
fn parse_config(text: &str) -> Result<(Config, Vec<String>), toml::de::Error> {
    let value: toml::Value = toml::from_str(text)?;
    let config: Config = value.clone().try_into()?;
    let schema = toml::Value::try_from(Config::default()).expect("config schema");
    let mut ignored = Vec::new();
    for (section, fields) in value.as_table().into_iter().flatten() {
        match schema.get(section) {
            None => ignored.push(section.clone()),
            Some(known) => {
                for (key, _) in fields.as_table().into_iter().flatten() {
                    if known.get(key).is_none() {
                        ignored.push(format!("{section}.{key}"));
                    }
                }
            }
        }
    }
    Ok((config, ignored))
}

pub fn checked(path: &Path) -> Result<Config, String> {
    let text =
        std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let (cfg, ignored) = parse_config(&text).map_err(|error| error.to_string())?;
    if !ignored.is_empty() {
        return Err(format!("unknown fields: {ignored:?}"));
    }
    if cfg.dual_bucket() && !cfg.assist() {
        return Err("dual_red_buckets requires two red HSV buckets and assisted global planning for balls and buckets".into());
    }
    if cfg.race_recovery && (!cfg.dual_bucket() || !cfg.chassis.multi_ball
        || cfg.bucket.stop_after_deposit || !cfg.grab.settled_pickup
        || (cfg.planner.carry_guard && (!cfg.planner.carry_detour || cfg.chassis.async_tpu
            || cfg.chassis.camera_mmap || cfg.world_map.transport_ball_interval != 1))
        || cfg.navigation.scan_speed <= 0 || !cfg.planner.smart_exit || !cfg.arm.verify_after_close
        || cfg.bucket.stop_confirm_timeout_ms == 0 || cfg.bucket.transport_verify_ms == 0
        || cfg.chassis.latest_frame || cfg.chassis.stall_timeout_ms != 0) {
        return Err("race_recovery requires P2 or guarded P3 dual buckets, verified pickup/exit and synchronous frames".into());
    }
    if cfg.bucket.stop_confirm_timeout_ms > 0
        && (!cfg.bucket.instant_stop_release
            || !(cfg.assist() || cfg.smart() || cfg.chassis.use_encoder_odom)
            || !(5.0..=100.).contains(&cfg.chassis.stop_v_mm_s)
            || cfg.bucket.stop_confirm_timeout_ms
                <= cfg.bucket.brake_ms.max(cfg.bucket.min_brake_ms))
    {
        return Err("invalid encoder stop confirmation parameters".into());
    }
    if (cfg.world_map.enabled || cfg.world_map.assist_only || cfg.grab.settled_pickup || cfg.navigation.scan_speed != 0
        || cfg.planner.carry_guard || cfg.planner.carry_detour)
        && (!cfg.mapping() || !cfg.mapping_valid())
    {
        return Err("invalid map or localization parameters".into());
    }
    Ok(cfg)
}

pub fn load(path: &Path) -> Config {
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(err) => {
            if err.kind() == std::io::ErrorKind::NotFound {
                eprintln!(
                    "[config] no config file at {}, using built-in defaults",
                    path.display()
                );
            } else {
                eprintln!(
                    "[config] failed to read {}: {err}; using built-in defaults",
                    path.display()
                );
            }
            return Config::default();
        }
    };

    match parse_config(&text) {
        Ok((cfg, ignored)) => {
            for path in ignored {
                eprintln!("[config] WARN: ignored unknown key {path}");
            }
            eprintln!("[config] loaded {}", path.display());
            cfg
        }
        Err(err) => {
            eprintln!(
                "[config] failed to parse {}: {err}; using built-in defaults",
                path.display()
            );
            Config::default()
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn workstream_b_defaults_are_safe_off() {
        let cfg = super::BucketConfig::default();
        assert_eq!(cfg.vision_mode, super::BucketVisionMode::Hsv);
        assert_eq!(
            (
                cfg.yolo_conf,
                cfg.yolo_handoff_area,
                cfg.yolo_color_verify,
                cfg.yolo_min_color_ratio
            ),
            (0.45, 0.55, false, 0.12)
        );
    }
    #[test]
    fn bucket_vision_mode_parses_and_rejects_invalid() {
        for (value, mode) in [
            ("hsv", super::BucketVisionMode::Hsv),
            ("hybrid", super::BucketVisionMode::Hybrid),
        ] {
            let text = format!("[bucket]\nvision_mode='{value}'");
            assert_eq!(
                super::parse_config(&text).unwrap().0.bucket.vision_mode,
                mode
            );
        }
        assert!(super::parse_config("[bucket]\nvision_mode='invalid'").is_err());
    }
    #[test]
    fn workstream_b_profiles_match_spec() {
        let cases = [
            (
                include_str!("../profiles/01-safe-baseline.toml"),
                super::BucketVisionMode::Hsv,
                0.45f32,
                0.55f32,
                false,
                0.12f32,
            ),
            (
                include_str!("../profiles/02-prelim-fast.toml"),
                super::BucketVisionMode::Hybrid,
                0.45f32,
                0.55f32,
                false,
                0.12f32,
            ),
            (
                include_str!("../profiles/03-finals-10ball.toml"),
                super::BucketVisionMode::Hybrid,
                0.50f32,
                0.55f32,
                true,
                0.12f32,
            ),
            (
                include_str!("../profiles/race-card.toml"),
                super::BucketVisionMode::Hsv,
                0.45f32,
                0.55f32,
                false,
                0.12f32,
            ),
        ];
        for (text, mode, conf, handoff, verify, min_ratio) in cases {
            let (cfg, ignored) = super::parse_config(text).unwrap();
            assert!(ignored.is_empty(), "{ignored:?}");
            assert_eq!(cfg.bucket.vision_mode, mode);
            assert_eq!(cfg.bucket.yolo_conf, conf);
            assert_eq!(cfg.bucket.yolo_handoff_area, handoff);
            assert_eq!(cfg.bucket.yolo_color_verify, verify);
            assert_eq!(cfg.bucket.yolo_min_color_ratio, min_ratio);
        }
    }

    #[test]
    fn workstream_a_defaults_are_safe_off() {
        let (cfg, unknown) = super::parse_config("").unwrap();
        assert!(unknown.is_empty());
        assert_eq!(cfg.chassis.vel_pi_kp, 0.0);
        assert_eq!(cfg.chassis.vel_pi_ki, 0.0);
        assert_eq!(cfg.chassis.target_v_far_mm_s, 0.0);
        assert_eq!(cfg.chassis.target_v_near_mm_s, 0.0);
        assert_eq!(cfg.chassis.reverse_brake_ms, 0);
        assert_eq!(cfg.chassis.reverse_brake_speed, 0);
        assert_eq!(cfg.chassis.reverse_brake_min_v_mm_s, 280.0);
        assert_eq!(cfg.arm.brake_lower_finish_area, 0.0);
        assert_eq!(cfg.arm.clamp_early_poll_ms, 0);
        assert_eq!(cfg.arm.clamp_early_interval_ms, 25);
        assert_eq!(cfg.arm.clamp_stall_delta_pulse, 12);
        assert!(!cfg.bucket.instant_stop_release);
        assert_eq!(cfg.bucket.min_brake_ms, 60);
        assert_eq!(cfg.bucket.prior_turn_deg, 0.0);
        assert_eq!(cfg.bucket.prior_turn_speed, 0);
        assert_eq!(cfg.bucket.prior_decel_deg, 30.0);
        assert_eq!(cfg.bucket.transport_verify_ms, 0);
    }
    #[test]
    fn workstream_a_profiles_match_spec() {
        let docs = [
            include_str!("../profiles/01-safe-baseline.toml"),
            include_str!("../profiles/02-prelim-fast.toml"),
            include_str!("../profiles/03-finals-10ball.toml"),
        ];
        for (index, text) in docs.into_iter().enumerate() {
            let values: toml::Value = text.parse().unwrap();
            assert_eq!(values["chassis"]["use_encoder_odom"].as_bool(), Some(false));
            assert_eq!(
                values["chassis"]["vel_pi_kp"].as_float(),
                Some([0.0, 0.045, 0.045][index])
            );
            assert_eq!(
                values["chassis"]["vel_pi_ki"].as_float(),
                Some([0.0, 0.025, 0.025][index])
            );
            assert_eq!(
                values["chassis"]["target_v_far_mm_s"].as_float(),
                Some([0.0, 680.0, 650.0][index])
            );
            assert_eq!(
                values["chassis"]["target_v_near_mm_s"].as_float(),
                Some([0.0, 180.0, 180.0][index])
            );
            assert_eq!(
                values["chassis"]["reverse_brake_ms"].as_integer(),
                Some([0, 45, 45][index])
            );
            assert_eq!(
                values["chassis"]["reverse_brake_speed"].as_integer(),
                Some([0, 30, 30][index])
            );
            assert_eq!(
                values["chassis"]["reverse_brake_min_v_mm_s"].as_float(),
                Some([280.0, 280.0, 280.0][index])
            );
            assert_eq!(
                values["arm"]["brake_lower_finish_area"].as_float(),
                Some([0.0, 0.34, 0.34][index])
            );
            assert_eq!(
                values["arm"]["clamp_early_poll_ms"].as_integer(),
                Some([0, 140, 140][index])
            );
            assert_eq!(
                values["arm"]["clamp_early_interval_ms"].as_integer(),
                Some([25, 25, 25][index])
            );
            assert_eq!(
                values["arm"]["clamp_stall_delta_pulse"].as_integer(),
                Some([12, 12, 12][index])
            );
            assert_eq!(
                values["bucket"]["instant_stop_release"].as_bool(),
                Some([false, true, true][index])
            );
            assert_eq!(
                values["bucket"]["min_brake_ms"].as_integer(),
                Some([60, 60, 60][index])
            );
            assert_eq!(
                values["bucket"]["prior_turn_deg"].as_float(),
                Some([0.0, 0.0, 0.0][index])
            );
            assert_eq!(
                values["bucket"]["prior_turn_speed"].as_integer(),
                Some([0, 55, 55][index])
            );
            assert_eq!(
                values["bucket"]["prior_decel_deg"].as_float(),
                Some([30.0, 30.0, 30.0][index])
            );
            assert_eq!(
                values["bucket"]["transport_verify_ms"].as_integer(),
                Some([0, 450, 450][index])
            );
        }
    }

    #[test]
    fn final_p0_to_p3_profiles_match_field_iteration() {
        let profiles = [
            include_str!("../profiles/06-p0.toml"),
            include_str!("../profiles/07-p1.toml"),
            include_str!("../profiles/08-p2.toml"),
            include_str!("../profiles/09-p3.toml"),
        ];
        for (index, text) in profiles.into_iter().enumerate() {
            let cfg: Config = toml::from_str(text).unwrap();
            assert!(cfg.mapping_valid(), "profile {index} failed mapping validation");
            assert!(!cfg.chassis.lock_exposure);
            assert_eq!(cfg.chassis.cam_exposure_100us, 0);
            assert!(cfg.chassis.cam_auto_wb);
            assert!(cfg.grab.settled_pickup);
            assert_eq!(cfg.grab.grab_offset_px, 64);
            assert_eq!(cfg.grab.settled_width_px, 308);
            assert_eq!((cfg.grab.adjust_confirm_ms, cfg.grab.grab_confirm_ms), (55, 105));
            assert!(cfg.grab.pre_lower_early && cfg.grab.arc_adjust);
            assert_eq!((cfg.chassis.pd_kp, cfg.chassis.pd_kd), (42., 2.8));
            assert_eq!((cfg.chassis.lane_break_px, cfg.chassis.turn_pulse_speed_diff), (8, 14));
            assert_eq!(cfg.planner.carry_guard, index == 3);
            assert_eq!(cfg.grab.grab_area, 0.38);
            assert_eq!(cfg.grab.grab_area_max, 0.43);
            assert!(cfg.chassis.far_ball_review);
            assert_eq!(cfg.chassis.chase_speed_far, 85);
            assert_eq!(cfg.bucket.approach_speed, 85);
            assert_eq!(cfg.chassis.brake_lookahead_ms, 100);
            assert_eq!(cfg.camera.ground_min_down, 0.010);
            match index {
                0 => {
                    assert!(!cfg.chassis.multi_ball);
                    assert_eq!(cfg.planner.ball_strategy, super::Strategy::Nearest);
                }
                1 => {
                    assert!(cfg.chassis.multi_ball);
                    assert_eq!(cfg.planner.ball_strategy, super::Strategy::Global);
                    assert_eq!(cfg.planner.bucket_strategy, super::Strategy::Global);
                    assert!(!cfg.dual_bucket());
                }
                2 | 3 => {
                    assert!(cfg.chassis.multi_ball);
                    assert!(cfg.dual_bucket());
                    assert_eq!(cfg.world_map.max_buckets, 2);
                }
                _ => unreachable!(),
            }
        }
    }
    use super::{get, BucketColor, BucketConfig, Config, GrabTurnDirection};

    /// 缺省字段回退到内置默认,给出的字段生效。
    #[test]
    fn identifies_legacy_card_keys_and_loads_migrated_card() {
        let (_, keys) =
            super::parse_config("[grab]\ngrab_verify=true\n[bucket]\nlift_area=0.5").unwrap();
        assert_eq!(keys, vec!["bucket.lift_area", "grab.grab_verify"]);
        let (card, keys) = super::parse_config(include_str!("../profiles/race-card.toml")).unwrap();
        assert!(keys.is_empty(), "{keys:?}");
        assert!(card.arm.grab_verify);
        assert_eq!(card.arm.grab_close_tolerance_deg, 15.0);
    }

    #[test]
    fn partial_override_keeps_defaults() {
        let toml = r#"
[chassis]
turn_pulse_speed = 33
"#;
        // 只给 chassis.turn_pulse_speed,其它 chassis 字段以及 grab/arm/motor 整段都缺省。
        let cfg: Config = toml::from_str(toml).unwrap();
        assert_eq!(cfg.chassis.turn_pulse_speed, 33);
        assert_eq!(
            cfg.chassis.turn_pulse_speed_diff,
            Config::default().chassis.turn_pulse_speed_diff
        );
        assert_eq!(cfg.grab, Config::default().grab);
        assert_eq!(cfg.arm, Config::default().arm);
    }

    /// 未 init 时 get() 走默认值,保证控制函数的单测确定性。
    #[test]
    fn get_returns_default_before_init() {
        assert_eq!(get(), Config::default());
    }

    /// `[bucket]` 段:给出的字段生效,其余逐项回退默认 —— 追桶参数改配置文件即可。
    #[test]
    fn bucket_section_overrides_defaults() {
        let cfg: Config = toml::from_str(
            "[bucket]\nbucket_color = \"red\"\napproach_speed = 30\narea_deposit = 0.85\n",
        )
        .unwrap();
        assert_eq!(cfg.bucket.bucket_color, BucketColor::Red);
        assert_eq!(cfg.bucket.approach_speed, 30);
        assert_eq!(cfg.bucket.area_deposit, 0.85);
        assert_eq!(
            cfg.bucket.search_speed,
            BucketConfig::default().search_speed
        );
        assert_eq!(cfg.bucket.home_ms, BucketConfig::default().home_ms);
    }

    /// 目标色只认颜色名,缺省是蓝。
    #[test]
    fn bucket_colour_parses_and_defaults() {
        assert_eq!(Config::default().bucket.bucket_color, BucketColor::Blue);
        let cfg: Config = toml::from_str("[bucket]\nbucket_color = \"green\"\n").unwrap();
        assert_eq!(cfg.bucket.bucket_color, BucketColor::Green);
    }

    /// 拼错的颜色名会让整份文件解析失败(加载器打印警告后全走默认),而不是静默
    /// 挑一个别的窗口 —— 挑错了车会对着一面墙追很久。
    #[test]
    fn unknown_bucket_colour_is_rejected() {
        assert!(toml::from_str::<Config>("[bucket]\nbucket_color = \"purple\"\n").is_err());
    }

    /// 仓库里的 `akars.example.toml` 必须能整份解析:serde 会静默忽略拼错的键名,
    /// 只有真解析一次才能发现(例如把 min_area_fullres 打成 trl_min_area_fullres)。
    #[test]
    fn example_toml_parses_and_keeps_bucket_values() {
        let cfg: Config = toml::from_str(include_str!("../akars.example.toml"))
            .expect("akars.example.toml 解析失败");
        // 抽几个键确认确实落进了结构体(改示例里的标定值时同步更新这里)。
        assert_eq!(cfg.bucket.bucket_color, BucketColor::Blue);
        assert_eq!(cfg.bucket.min_area_fullres, 1000);
        assert_eq!(cfg.bucket.k_turn, 20.0);
        // 只写部分键的文件仍应保留其它 section 的默认值。
        assert!(cfg.bucket.chase_bucket);
    }

    /// chase_bucket 在 `[bucket]` 段,缺省为开,TOML 显式写 false 才关掉追桶循环。
    #[test]
    fn chase_bucket_parses_and_defaults() {
        assert!(Config::default().bucket.chase_bucket);
        let cfg: Config = toml::from_str("[bucket]\nchase_bucket = false\n").unwrap();
        assert!(!cfg.bucket.chase_bucket);
    }

    /// grab_turn_direction 接受 "left"/"right",缺省回退到 Left。
    #[test]
    fn grab_turn_direction_parses_and_defaults() {
        let cfg: Config = toml::from_str("[grab]\ngrab_turn_direction = \"right\"\n").unwrap();
        assert_eq!(cfg.grab.grab_turn_direction, GrabTurnDirection::Right);
        assert_eq!(
            Config::default().grab.grab_turn_direction,
            GrabTurnDirection::Left
        );
    }

    #[test]
    fn all_round3_profiles_parse_with_zero_unknown_keys() {
        for (name, text) in [
            (
                "01-safe-baseline",
                include_str!("../profiles/01-safe-baseline.toml"),
            ),
            (
                "02-prelim-fast",
                include_str!("../profiles/02-prelim-fast.toml"),
            ),
            (
                "03-finals-10ball",
                include_str!("../profiles/03-finals-10ball.toml"),
            ),
        ] {
            let (cfg, ignored) =
                super::parse_config(text).unwrap_or_else(|e| panic!("{name} parse failed: {e}"));
            assert!(ignored.is_empty(), "{name} has unknown keys: {ignored:?}");
            let fast = name != "01-safe-baseline";
            assert_eq!(cfg.chassis.latest_frame, fast, "{name} latest_frame");
            assert_eq!(cfg.chassis.async_tpu, fast, "{name} async_tpu");
            assert!(!cfg.chassis.camera_mmap, "{name} camera_mmap");
            assert!(
                cfg.arm.grab_verify,
                "{name} should keep grab_verify enabled"
            );
        }
    }
}
