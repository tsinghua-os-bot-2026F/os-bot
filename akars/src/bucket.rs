//! 彩色桶识别 + 「抓起来 → 找桶 → 放进去」的状态机。**默认目标是蓝色**
//! (`[bucket] bucket_color`,预设表见 `color_preset`)。
//!
//! 移植自 /tmp/aka-rk3588（同类小车的 C++ 实现）：
//!   - 检测器：`test_cmds.cpp:458-704`（`_rgb2hsv` / `_is_red` / `_find_red_boxes`）
//!   - 状态机：`tennis.cpp:329-441`（FIND_BUCKET / APPROACH_BUCKET）+ `:340-361`（DEPOSIT）
//!
//! 四处与参考**故意不同**，原因写在各处的注释里：
//!   1. 检测跑在**色度网格**上（320×240），不是全分辨率 RGB —— 零拷贝路径下用户态
//!      根本没有像素，只有 ioctl 4 拷回来的 I420/I422。颜色本来就只在色度里，
//!      而面积比是尺度无关的，所以 0.90 / 0.70 这些阈值原值就可用。
//!   2. `BUCKET_SEARCH_SPD` 用 24（本仓库 `IDLE_SPEED`）而不是参考的 12 ——
//!      12 映射后 PWM 约 20%，低于 `robot.rs` 注释里实测的"下单但车不动"线。
//!   3. 趋近用**独立的连续比例差速**，不接 `robot.rs` 的 `servo_step` —— 参考就是连续
//!      比例；我们的球道因为连续修正会摆头才改成脉冲+静置（见 `robot.rs:98-128`）。
//!      桶是静止大目标、末端还有 350ms 硬刹托底，所以这里回归连续控制，且完全隔离在
//!      本模块内，不会渗进追球逻辑。但接线极性补偿是共享的：左右方向同样过
//!      `[chassis] turn_reverse`，和追球/丢球搜索/找桶旋转同源，不然轮子通道反接的
//!      底盘在追桶时会左右反向。
//!   4. 舵机角度不搬（两边标定不同），只搬时序。
//!   5. **目标色可配**:参考写死红色,我们用蓝色。颜色判据(色相窗口 + S/V 下限 + 早退
//!      用的色度平面)全部收在 `color_preset` 这张预设表里,配置文件只写颜色名
//!      (`[bucket] bucket_color = "blue"`);其余代码颜色无关,加一种颜色只加一行。

use crate::arm::Arm;
use crate::camera::PlanarFormat;
use crate::config;
use crate::motor::Motor;
use std::sync::OnceLock;
use std::time::{Duration, Instant};

// ── 趋近参数的**内置默认值**（与参考同名同值）─────────────────────────────
//
// 下列常量全部可以通过配置文件 `[bucket]` 段覆盖（`config::BucketConfig`）。
// 这里只留默认值，作为单一真值来源：`config.rs` 的默认值直接取这些常量，
// 所以配置文件缺项时行为与硬编码时代完全一致，改参数则不用重编译。

/// 桶面积比 ≥ 此值 → 够近，可以放球。
pub(crate) const BUCKET_AREA_DEPOSIT: f32 = 0.90;
/// 桶面积比 ≥ 此值 → 进入制动区，降到蠕行速度（避免撞桶）。
pub(crate) const BUCKET_AREA_BRAKE: f32 = 0.70;
pub(crate) const BUCKET_APPROACH_SPD: i32 = 25;
/// 制动区（面积 ≥ 0.70）的蠕行速度。
///
/// **不能照抄参考的 5**。参考写 5，但它的 `min_speed` 同样是 15，所以 5 映射后只有
/// 15% PWM —— 而本车实测"推得动整车"的下限是 26%（速度 20，见 `MIN_MOVING_SPEED`）。
/// 5 只有下限的六成，车原地不动；不动则面积不涨，于是永远卡在 0.70~0.89 出不去。
/// 参考那边多半也没真跑进过制动区。
///
/// 取 22：高于下限且留一点余量，又明显低于趋近档 25，两级才还有意义。
pub(crate) const BUCKET_BRAKE_SPD: i32 = 22;
/// 实测能推得动整车的最低速度档。低于它 PWM 过不了静摩擦，车"看着在下令、不动"
/// （来源：`robot.rs` 接近速度分级那段的实测结论，值 20 → 26% PWM）。
/// 这条是**护栏不是参数**：不顺配置文件下发，两级速度都按它钳制（见 `approach_speeds`）。
const MIN_MOVING_SPEED: i32 = 20;

/// 两级趋近速度的加载期归一化。
///
/// 踩过这个坑：参考的制动档 5 映射后只有 15% PWM，车在制动区里根本不动，而面积又不会
/// 再涨，于是永远卡在 0.70~0.89 —— 场上表现为"靠近桶就站住"。
/// 这几个值原本用编译期断言锁死（谁调回去都过不了编译）；参数外置到配置文件之后编译期
/// 看不到取值，所以改成在这里钳制：两档都抬到能推动整车的下限，制动档不超过趋近档。
fn approach_speeds(cfg: &config::BucketConfig) -> (i32, i32) {
    let approach = cfg.approach_speed.clamp(MIN_MOVING_SPEED, 100);
    let brake = cfg.brake_speed.clamp(MIN_MOVING_SPEED, approach);
    (approach, brake)
}

/// 转向增益：bias = K × 偏差 / 半宽，夹在 ±MAX_BIAS。
pub(crate) const BUCKET_K_TURN: f32 = 20.0;
pub(crate) const BUCKET_MAX_BIAS: i32 = 8;
/// 中心死区（全分辨率像素）。注意它比追球的死区紧得多：桶是大目标，不需要亚像素级对准。
pub(crate) const BUCKET_CENTER_DEAD_ZONE: i32 = 15;
/// 找不到桶时原地右转的速度。**故意不用参考的 12**，见文件头注释。
pub(crate) const BUCKET_SEARCH_SPD: i32 = 24;
/// 趋近中连续多少帧看不到桶 → 退回搜索。
pub(crate) const BUCKET_LOST_FRAMES: i32 = 10;
/// 连续多少帧看到桶 → 确认（防抖）。
pub(crate) const BUCKET_CONFIRM_CNT: i32 = 3;
/// 放球前的硬刹时长。参考在停车前整段 `motor.brake()`，我们分帧重发。
pub(crate) const BUCKET_BRAKE_MS: u64 = 350;
/// 松爪后等舵机走完，再让机械臂归位。
pub(crate) const BUCKET_DEPOSIT_MS: u64 = 500;
/// 归位后等一小会儿再回追球，别让底盘在手臂还在摆的时候就起步。
pub(crate) const BUCKET_HOME_MS: u64 = 100;
/// 放完球后的**倒退时长**（ms）。车头此刻几乎贴着桶，不退就直接“原地旋转找球”，
/// 车身一扫就扫到桶壁。
///
/// 这里只求“退开一点”，不要求停准 —— 所以按帧推进的定时相就够用，不走抓球那个
/// 跑满墙钟的后退脉冲（那个是为了退准）。0 = 不退（旧行为）。速度不给新参数，
/// 直接用 `[chassis] backward_speed`：和“抓球时太近先退”是同一个物理动作。
pub(crate) const BUCKET_DEPOSIT_BACKOFF_MS: u64 = 300;
/// 连通域的最小面积（**全分辨率像素数**，色度网格上按采样率折算）。
pub(crate) const BUCKET_MIN_AREA_FULLRES: i32 = 1000;

/// 调参开关：AKARS_BUCKET_LOG=1 时每帧打印桶状态机的决策（默认关）。
fn bucket_log() -> bool {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var_os("AKARS_BUCKET_LOG").is_some())
}

/// 全局转向极性：`[chassis] turn_reverse` 置 true 时镜像左右，与追球修正/
/// 丢球搜索共用同一份接线补偿。抓取盲转不吃本开关（看 `grab_turn_direction`）。
fn turn_polarity() -> i32 {
    if config::get().chassis.turn_reverse {
        -1
    } else {
        1
    }
}

// ── 检测器 ────────────────────────────────────────────────────────────────

/// 一个目标色连通域的包围盒。**`x, y` 是左上角**（沿用参考 `BucketBox` 的约定）——
/// 不要套用 `detector::Box2d` 的中心约定，两边含义相反。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BucketBox {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
    pub area: i32,
}

/// 检测结果。坐标已换算回**全分辨率 640×480 坐标系**，这样下游的控制常数
/// （死区 15px、半宽 320、K_TURN）与参考逐字一致，不用重新标定。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BucketResult {
    /// 最大连通域的采样数 / 色度网格面积。与"全分辨率目标色像素占比"等价：
    /// 分子分母同时被采样率除，比值不变。
    pub area_ratio: f32,
    pub cx: i32,
    pub cy: i32,
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
}

impl BucketResult {
    pub fn bounds(self) -> crate::detector::Box2d {
        crate::detector::Box2d {
            x: self.cx as f32,
            y: self.cy as f32,
            w: self.w as f32,
            h: self.h as f32,
        }
    }
}

pub(crate) fn verify_components(
    results: &mut Vec<BucketResult>,
    view: FrameView<'_>,
    detections: &[crate::detector::Detection],
    previous: Option<BucketResult>,
    cfg: &config::BucketConfig,
) {
    // 1) Retain HSV components backed by either near-field HSV handoff or a verified YOLO bucket.
    results.retain(|result| {
        previous.is_some_and(|last| {
            last.area_ratio >= cfg.yolo_handoff_area * 0.7
                && result.area_ratio >= cfg.yolo_handoff_area
                && (last.cx - result.cx).abs() < view.width / 4
        }) || detections.iter().any(|item| {
            item.cls == 1
                && item.score >= cfg.yolo_conf
                && (item.bbox.x - result.cx as f32).abs() < item.bbox.w * 0.6
                && (item.bbox.y - result.cy as f32).abs() < item.bbox.h * 0.6
                && verified_yolo_bucket(view, std::slice::from_ref(item), None, cfg).is_some()
        })
    });
    // 2) True hybrid fusion: add verified YOLO buckets that HSV missed (e.g. distant/glare/shadow).
    for item in detections {
        if item.cls != 1 {
            continue;
        }
        let Some(yolo_box) = verified_yolo_bucket(view, std::slice::from_ref(item), None, cfg)
        else {
            continue;
        };
        let already_covered = results.iter().any(|existing| {
            crate::detector::cal_iou(existing.bounds(), yolo_box.bounds()) > 0.25
                || ((existing.cx - yolo_box.cx).abs() < yolo_box.w.max(existing.w) / 2
                    && (existing.cy - yolo_box.cy).abs() < yolo_box.h.max(existing.h) / 2)
        });
        if !already_covered {
            if results.len() < crate::world_map::BUCKETS {
                results.push(yolo_box);
            } else if let Some(smallest) = results
                .iter_mut()
                .min_by(|a, b| a.area_ratio.total_cmp(&b.area_ratio))
            {
                if yolo_box.area_ratio > smallest.area_ratio {
                    *smallest = yolo_box;
                }
            }
        }
    }
}

/// 色度网格的布局：告诉检测器该去哪里读 U/V、每个采样点覆盖多大的亮度块。
#[derive(Clone, Copy, Debug)]
struct ChromaLayout {
    cw: i32,
    ch: i32,
    /// 每个采样点横向/纵向覆盖的全分辨率像素数（I420 是 2×2，I422 是 2×1）。
    sx: i32,
    sy: i32,
    u_off: usize,
    v_off: usize,
}

impl ChromaLayout {
    fn for_format(planar: PlanarFormat, w: i32, h: i32) -> Self {
        let luma = w as usize * h as usize;
        match planar {
            // Y 满分辨率 + U/V 各 1/4（横纵都减半）。
            PlanarFormat::I420 => Self {
                cw: w / 2,
                ch: h / 2,
                sx: 2,
                sy: 2,
                u_off: luma,
                v_off: luma + luma / 4,
            },
            // Y 满分辨率 + U/V 横向减半、纵向不减。
            PlanarFormat::I422 => Self {
                cw: w / 2,
                ch: h,
                sx: 2,
                sy: 1,
                u_off: luma,
                v_off: luma + luma / 2,
            },
        }
    }

    fn sample_count(&self) -> usize {
        (self.cw * self.ch) as usize
    }
}

/// 在一帧平面 YUV 里找最大的目标色连通域；找不到返回 `None`。
///
/// `min_area_fullres` 用**全分辨率像素数**表达（与参考的 `min_area=1000` 同量纲），
/// 内部按采样率折算到色度网格。
pub fn detect_bucket(
    frame: &[u8],
    width: i32,
    height: i32,
    planar: PlanarFormat,
    min_area_fullres: i32,
) -> Option<BucketResult> {
    BucketVision::default().detect(frame, width, height, planar, min_area_fullres, None)
}

#[derive(Default)]
pub struct BucketVision {
    #[cfg(test)]
    #[allow(dead_code)]
    mask: Vec<u8>,
    components: Components,
}

impl BucketVision {
    pub fn detect_all(
        &mut self,
        frame: FrameView<'_>,
        cfg: &config::BucketConfig,
        results: &mut Vec<BucketResult>,
    ) {
        results.clear();
        let (width, height) = (frame.width, frame.height);
        if width <= 0 || height <= 0 {
            return;
        }
        let layout = ChromaLayout::for_format(frame.planar, width, height);
        if frame.pixels.len() < layout.v_off + layout.sample_count() {
            return;
        }
        let (grid_h, eff_sy, row_step) =
            if frame.planar == PlanarFormat::I422 && height >= 64 && height % 2 == 0 {
                (layout.ch / 2, 2, 2)
            } else {
                (layout.ch, layout.sy, 1)
            };
        let min_area = (cfg.min_area_fullres / (layout.sx * eff_sy)).max(1);
        detect_boxes_fused(
            frame.pixels,
            width as usize,
            &layout,
            grid_h,
            row_step,
            cfg.bucket_color,
            min_area,
            &mut self.components,
        );
        for component in &self.components.boxes {
            if let Some(result) = Self::pick_box_result(
                std::slice::from_ref(component),
                width,
                height,
                &layout,
                eff_sy,
                (layout.cw * grid_h) as usize,
                None,
                None,
                cfg,
            ) {
                if results.len() < crate::world_map::BUCKETS {
                    results.push(result);
                } else if let Some(smallest) = results
                    .iter_mut()
                    .min_by(|first, second| first.area_ratio.total_cmp(&second.area_ratio))
                {
                    if result.area_ratio > smallest.area_ratio {
                        *smallest = result;
                    }
                }
            }
        }
    }

    pub fn detect(
        &mut self,
        frame: &[u8],
        width: i32,
        height: i32,
        planar: PlanarFormat,
        min_area_fullres: i32,
        previous: Option<BucketResult>,
    ) -> Option<BucketResult> {
        let cfg = config::get().bucket;
        self.detect_with_cfg(
            frame,
            width,
            height,
            planar,
            min_area_fullres,
            previous,
            &cfg,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn detect_with_cfg(
        &mut self,
        frame: &[u8],
        width: i32,
        height: i32,
        planar: PlanarFormat,
        min_area_fullres: i32,
        previous: Option<BucketResult>,
        cfg: &config::BucketConfig,
    ) -> Option<BucketResult> {
        if width <= 0 || height <= 0 {
            return None;
        }
        let layout = ChromaLayout::for_format(planar, width, height);
        let needed = layout.v_off + layout.sample_count();
        if frame.len() < needed {
            return None;
        }

        // For I422 frames of real camera resolution (>= 64px even height), subsample chroma
        // vertically 2x to match I420's 2x2 grid (half the CPU work, identical area ratio).
        let (grid_h, eff_sy, row_step) =
            if planar == PlanarFormat::I422 && height >= 64 && height % 2 == 0 {
                (layout.ch / 2, 2i32, 2usize)
            } else {
                (layout.ch, layout.sy, 1usize)
            };
        let grid_samples = (layout.cw * grid_h) as usize;
        let min_area_grid = (min_area_fullres / (layout.sx * eff_sy)).max(1);

        detect_boxes_fused(
            frame,
            width as usize,
            &layout,
            grid_h,
            row_step,
            cfg.bucket_color,
            min_area_grid,
            &mut self.components,
        );

        Self::pick_box_result(
            &self.components.boxes,
            width,
            height,
            &layout,
            eff_sy,
            grid_samples,
            previous,
            None,
            cfg,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn detect_near_anchor(
        &mut self,
        frame: &[u8],
        width: i32,
        height: i32,
        planar: PlanarFormat,
        min_area_fullres: i32,
        anchor_cx: i32,
        max_dx: i32,
        cfg: &config::BucketConfig,
    ) -> Option<BucketResult> {
        if width <= 0 || height <= 0 {
            return None;
        }
        let layout = ChromaLayout::for_format(planar, width, height);
        let needed = layout.v_off + layout.sample_count();
        if frame.len() < needed {
            return None;
        }

        let (grid_h, eff_sy, row_step) =
            if planar == PlanarFormat::I422 && height >= 64 && height % 2 == 0 {
                (layout.ch / 2, 2i32, 2usize)
            } else {
                (layout.ch, layout.sy, 1usize)
            };
        let grid_samples = (layout.cw * grid_h) as usize;
        let min_area_grid = (min_area_fullres / (layout.sx * eff_sy)).max(1);

        detect_boxes_fused(
            frame,
            width as usize,
            &layout,
            grid_h,
            row_step,
            cfg.bucket_color,
            min_area_grid,
            &mut self.components,
        );

        Self::pick_box_result(
            &self.components.boxes,
            width,
            height,
            &layout,
            eff_sy,
            grid_samples,
            None,
            Some((anchor_cx, max_dx.max(0))),
            cfg,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn pick_box_result(
        boxes: &[BucketBox],
        width: i32,
        height: i32,
        layout: &ChromaLayout,
        eff_sy: i32,
        grid_samples: usize,
        previous: Option<BucketResult>,
        anchor_gate: Option<(i32, i32)>,
        cfg: &config::BucketConfig,
    ) -> Option<BucketResult> {
        let best = boxes
            .iter()
            .filter(|item| {
                if cfg.min_fill_ratio > 0.0 {
                    let bbox_area = (item.w.max(1) * item.h.max(1)) as f32;
                    if (item.area as f32 / bbox_area) < cfg.min_fill_ratio {
                        return false;
                    }
                }
                if cfg.min_cy_frac > 0.0 {
                    let cy_full = (item.y + item.h / 2) * eff_sy;
                    if (cy_full as f32 / height as f32) < cfg.min_cy_frac {
                        return false;
                    }
                }
                if let Some((anchor_cx, max_dx)) = anchor_gate {
                    let cx = (item.x + item.w / 2) * layout.sx;
                    if (cx - anchor_cx).abs() > max_dx {
                        return false;
                    }
                }
                previous.is_none_or(|last| {
                    let cx = (item.x + item.w / 2) * layout.sx;
                    let cy = (item.y + item.h / 2) * eff_sy;
                    let scale = item.w as f32 * layout.sx as f32 / last.w.max(1) as f32;
                    let horizontal_limit = if boxes.len() == 1 && (0.65..=1.55).contains(&scale) {
                        width * 2 / 5
                    } else {
                        width / 4
                    };
                    (cx - last.cx).abs() <= horizontal_limit && (cy - last.cy).abs() <= height / 3
                })
            })
            .max_by_key(|item| {
                let overlap = previous.map_or(0, |last| {
                    let cx = (item.x + item.w / 2) * layout.sx;
                    let cy = (item.y + item.h / 2) * eff_sy;
                    -(cx - last.cx).abs() - (cy - last.cy).abs()
                });
                (overlap, item.area)
            })?;

        // 色度网格坐标 → 全分辨率坐标。
        let x = best.x * layout.sx;
        let y = best.y * eff_sy;
        let w = best.w * layout.sx;
        let h = best.h * eff_sy;
        let raw_area_ratio = best.area as f32 / grid_samples as f32;
        let area_ratio = if cfg.specular_hole_fill {
            let bbox_grid_area = (best.w.max(1) * best.h.max(1)) as f32;
            let fill_ratio = best.area as f32 / bbox_grid_area;
            if fill_ratio >= 0.65 && w >= width * 9 / 10 && h >= height * 17 / 20 {
                let bbox_full_ratio = (w as f32 * h as f32) / (width as f32 * height as f32);
                raw_area_ratio.max(bbox_full_ratio * 0.95)
            } else {
                raw_area_ratio
            }
        } else {
            raw_area_ratio
        };
        Some(BucketResult {
            area_ratio,
            cx: x + w / 2,
            cy: y + h / 2,
            x,
            y,
            w,
            h,
        })
    }
}

/// 诊断用：把画面里"有颜色"（够饱和、够亮）的采样点的 H/S/V 均值报出来。
///
/// 用来对着真桶标定颜色：`detect_bucket` 判不出来时，这里能告诉你桶的实际色相
/// 落在哪 —— 比如"均值 H=25"就说明该把 `bucket_color` 换成 `red`，"均值 H=215"
/// 却报 not found 说明 `blue` 的窗口漏了它。**它故意不走早退那道判据**：那道是给
/// "当前目标色"用的，而标定恰恰要知道"当前目标色之外还有什么颜色"。
///
/// 用法是把桶怼近相机再跑 `capture --bucket`：均值会被画面里所有饱和色一起拉动，
/// 桶占满画面时才等于桶的颜色。它只用来读数定阈值，不参与控制。
///
/// 注意均值是跨 0/360 卷绕取的：蓝色（240）离接缝远，量蓝色很准；
/// 红色（0/360 正好是接缝）会被拉偏，只能当粗参考。
pub fn bucket_color_stats(
    frame: &[u8],
    width: i32,
    height: i32,
    planar: PlanarFormat,
) -> Option<(i32, i32, i32, usize)> {
    if width <= 0 || height <= 0 {
        return None;
    }
    let layout = ChromaLayout::for_format(planar, width, height);
    if frame.len() < layout.v_off + layout.sample_count() {
        return None;
    }
    let w = width as usize;
    // 和检测器用同一条 S/V 下限(取自目标色预设),只是**不卡色相** —— 这正是标定要看的
    // 东西:被阈值卡掉的那些像素到底是什么色相。
    let preset = target_color();
    let (mut hs, mut ss, mut vs, mut n) = (0i64, 0i64, 0i64, 0usize);
    for cy in 0..layout.ch as usize {
        for cx in 0..layout.cw as usize {
            let (h, s, v) = sample_hsv(frame, w, &layout, cx, cy);
            if s < preset.min_sat || v < preset.min_val {
                continue;
            }
            hs += h as i64;
            ss += s as i64;
            vs += v as i64;
            n += 1;
        }
    }
    if n == 0 {
        return None;
    }
    Some((
        (hs / n as i64) as i32,
        (ss / n as i64) as i32,
        (vs / n as i64) as i32,
        n,
    ))
}

/// 取一个色度采样点，重建出它的 (H, S, V)。
/// 亮度取该采样点覆盖的亮度块均值（I420: 2×2，I422: 2×1）—— 检测器和标定都走这里，
/// 保证"哪里算目标色"和"看到的色相是多少"用的是同一套几何。
fn sample_hsv(
    frame: &[u8],
    width: usize,
    layout: &ChromaLayout,
    cx: usize,
    cy: usize,
) -> (i32, i32, i32) {
    let idx = cy * layout.cw as usize + cx;
    let u = frame[layout.u_off + idx];
    let v = frame[layout.v_off + idx];

    let (mut sum, mut n) = (0u32, 0u32);
    for dy in 0..layout.sy as usize {
        let row = cy * layout.sy as usize + dy;
        for dx in 0..layout.sx as usize {
            sum += frame[row * width + cx * layout.sx as usize + dx] as u32;
            n += 1;
        }
    }
    let (r, g, b) = yuv_to_rgb((sum / n) as u8, u, v);
    rgb2hsv(r, g, b)
}

/// 32 KB L1-resident 2-bit tri-state YUV color LUT (32 Y × 64 U × 64 V = 131,072 cells).
/// Code 0 = provably outside preset, 1 = provably inside preset, 2 = boundary (exact fallback).
/// Guarantees 100% bit-exact parity with `yuv_to_rgb + rgb2hsv + preset.matches` while
/// skipping float HSV conversion on >97% of pixels.
struct ColorLut {
    packed: Box<[u8; 32_768]>,
}

impl ColorLut {
    fn build(color: config::BucketColor) -> Self {
        let preset = color_preset(color);
        let mut packed = Box::new([0u8; 32_768]);
        for yi in 0..32usize {
            let y0 = (yi << 3) as i32;
            let y1 = y0 + 7;
            for ui in 0..64usize {
                let u0 = (ui << 2) as i32;
                let u1 = u0 + 3;
                for vi in 0..64usize {
                    let v0 = (vi << 2) as i32;
                    let v1 = v0 + 3;
                    let state = classify_yuv_cell(y0, y1, u0, u1, v0, v1, color, &preset);
                    let cell = (yi << 12) | (ui << 6) | vi;
                    packed[cell >> 2] |= state << ((cell & 3) * 2);
                }
            }
        }
        Self { packed }
    }

    #[inline(always)]
    fn lookup(&self, y: u8, u: u8, v: u8) -> u8 {
        let cell = (((y as usize) >> 3) << 12) | (((u as usize) >> 2) << 6) | ((v as usize) >> 2);
        (self.packed[cell >> 2] >> ((cell & 3) * 2)) & 3
    }
}

#[inline]
#[expect(
    clippy::too_many_arguments,
    reason = "Classification takes the sampled channels and both target palettes"
)]
fn classify_yuv_cell(
    y0: i32,
    y1: i32,
    u0: i32,
    u1: i32,
    v0: i32,
    v1: i32,
    color: config::BucketColor,
    preset: &ColorPreset,
) -> u8 {
    match preset.guard {
        ChromaGuard::LowU(limit) if u1 < limit as i32 => return 0,
        ChromaGuard::LowV(limit) if v1 < limit as i32 => return 0,
        _ => {}
    }

    // Exact monotone RGB bounds over [y0..y1] × [u0..u1] × [v0..v1].
    let r_min = (y0 + ((91881 * (v0 - 128)) >> 16)).clamp(0, 255);
    let r_max = (y1 + ((91881 * (v1 - 128)) >> 16)).clamp(0, 255);
    let g_min = (y0 - ((22554 * (u1 - 128) + 46802 * (v1 - 128)) >> 16)).clamp(0, 255);
    let g_max = (y1 - ((22554 * (u0 - 128) + 46802 * (v0 - 128)) >> 16)).clamp(0, 255);
    let b_min = (y0 + ((116130 * (u0 - 128)) >> 16)).clamp(0, 255);
    let b_max = (y1 + ((116130 * (u1 - 128)) >> 16)).clamp(0, 255);

    let cmax_hi = r_max.max(g_max).max(b_max);
    if cmax_hi < preset.min_val {
        return 0;
    }
    let cmax_lo = r_min.max(g_min).max(b_min);
    let cmin_lo = r_min.min(g_min).min(b_min);
    let delta_hi = (cmax_hi - cmin_lo).max(0);
    if delta_hi == 0 || (cmax_lo > 0 && delta_hi * 255 / cmax_lo < preset.min_sat) {
        return 0;
    }

    // Provably all-OUT hue checks.
    match color {
        config::BucketColor::Blue => {
            if b_max <= r_min || b_max <= g_min {
                return 0;
            }
            if r_max < g_min && 60 * (g_min - r_max) >= 41 * delta_hi {
                return 0;
            }
            if r_min > g_max && 60 * (r_min - g_max) >= 22 * delta_hi {
                return 0;
            }
        }
        config::BucketColor::Red => {
            if r_max < g_min || r_max < b_min {
                return 0;
            }
            if g_min > b_max && 60 * (g_min - b_max) >= 22 * delta_hi {
                return 0;
            }
            if b_min > g_max && 60 * (b_min - g_max) >= 21 * delta_hi {
                return 0;
            }
        }
        config::BucketColor::Green => {
            if g_max <= r_min || g_max <= b_min {
                return 0;
            }
            if r_min > b_max && 60 * (r_min - b_max) >= 41 * delta_hi {
                return 0;
            }
            if b_min > r_max && 60 * (b_min - r_max) >= 42 * delta_hi {
                return 0;
            }
        }
    }

    // Provably all-IN checks (strict 1-degree safety margin against f32 truncation).
    let cmin_hi = r_max.min(g_max).min(b_max);
    let delta_lo = cmax_lo - cmin_hi;
    if cmax_lo >= preset.min_val && delta_lo > 0 && delta_lo * 255 / cmax_hi >= preset.min_sat {
        let all_in = match color {
            config::BucketColor::Blue => {
                b_min > r_max
                    && b_min > g_max
                    && (r_min >= g_max || 60 * (g_max - r_min) <= 39 * delta_lo)
                    && (r_max <= g_min || 60 * (r_max - g_min) <= 20 * delta_lo)
            }
            config::BucketColor::Red => {
                r_min > g_max
                    && r_min > b_max
                    && (g_max <= b_min || 60 * (g_max - b_min) <= 20 * delta_lo)
                    && (b_max <= g_min || 60 * (b_max - g_min) <= 19 * delta_lo)
            }
            config::BucketColor::Green => {
                g_min > r_max
                    && g_min > b_max
                    && (r_max <= b_min || 60 * (r_max - b_min) <= 39 * delta_lo)
                    && (b_max <= r_min || 60 * (b_max - r_min) <= 40 * delta_lo)
            }
        };
        if all_in {
            return 1;
        }
    }

    2
}

fn color_lut(color: config::BucketColor) -> &'static ColorLut {
    static BLUE: OnceLock<ColorLut> = OnceLock::new();
    static RED: OnceLock<ColorLut> = OnceLock::new();
    static GREEN: OnceLock<ColorLut> = OnceLock::new();
    match color {
        config::BucketColor::Blue => BLUE.get_or_init(|| ColorLut::build(color)),
        config::BucketColor::Red => RED.get_or_init(|| ColorLut::build(color)),
        config::BucketColor::Green => GREEN.get_or_init(|| ColorLut::build(color)),
    }
}

/// Pre-build the configured bucket color's 32 KB L1 LUT at startup so the first
/// bucket-search frame does not stall 4-8 ms during table construction.
pub fn warmup_lut() {
    let _ = color_lut(config::get().bucket.bucket_color);
}

#[inline(always)]
fn swar_all_lt_limit(bytes: &[u8], offset: usize, add_mask: u64) -> bool {
    let word = u64::from_ne_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
        bytes[offset + 4],
        bytes[offset + 5],
        bytes[offset + 6],
        bytes[offset + 7],
    ]);
    ((word | word.wrapping_add(add_mask)) & 0x8080_8080_8080_8080) == 0
}

#[inline(always)]
fn matches_yuv_fast(y: u8, u: u8, v: u8, lut: &ColorLut, preset: &ColorPreset) -> bool {
    match lut.lookup(y, u, v) {
        0 => false,
        1 => true,
        _ => {
            let (r, g, b) = yuv_to_rgb(y, u, v);
            let (h, s, val) = rgb2hsv(r, g, b);
            preset.matches(h, s, val)
        }
    }
}

/// Fused single-pass LUT color classification + RLE 4-connected union-find labeling.
/// Eliminates the intermediate mask buffer pass completely.
#[allow(clippy::too_many_arguments)]
fn detect_boxes_fused(
    frame: &[u8],
    width: usize,
    layout: &ChromaLayout,
    grid_h: i32,
    row_step: usize,
    color: config::BucketColor,
    min_area: i32,
    storage: &mut Components,
) {
    let Components {
        runs,
        parents,
        bounds,
        boxes,
    } = storage;
    boxes.clear();
    runs.clear();
    parents.clear();
    bounds.clear();

    let cw = layout.cw as usize;
    let gh = grid_h as usize;
    if cw == 0 || gh == 0 {
        return;
    }
    let preset = color_preset(color);
    let lut = color_lut(color);
    let is_i420 = layout.sy == 2;
    let mut preceding = 0..0;

    for gy in 0..gh {
        let chroma_row = gy * row_step;
        let u_row = &frame[layout.u_off + chroma_row * cw..layout.u_off + (chroma_row + 1) * cw];
        let v_row = &frame[layout.v_off + chroma_row * cw..layout.v_off + (chroma_row + 1) * cw];
        let y_row0_off = chroma_row * layout.sy as usize * width;
        let y_row0 = &frame[y_row0_off..y_row0_off + width];
        let y_row1 = if is_i420 {
            &frame[y_row0_off + width..y_row0_off + 2 * width]
        } else {
            y_row0
        };

        let first = runs.len();
        let mut prev = preceding.start;
        let mut col = 0usize;
        let guard_swar: Option<(&[u8], u64)> = match preset.guard {
            ChromaGuard::LowU(limit) if limit <= 128 => {
                Some((u_row, u64::from_ne_bytes([128 - limit; 8])))
            }
            ChromaGuard::LowV(limit) if limit <= 128 => {
                Some((v_row, u64::from_ne_bytes([128 - limit; 8])))
            }
            _ => None,
        };
        while col < cw {
            if let Some((g_row, add_mask)) = guard_swar {
                while col + 8 <= cw && swar_all_lt_limit(g_row, col, add_mask) {
                    col += 8;
                }
                if col >= cw {
                    break;
                }
            }
            let u = u_row[col];
            let v = v_row[col];
            if preset.guard.excludes(u, v) {
                col += 1;
                continue;
            }
            let y_avg = if is_i420 {
                let x = col * 2;
                ((y_row0[x] as u32
                    + y_row0[x + 1] as u32
                    + y_row1[x] as u32
                    + y_row1[x + 1] as u32)
                    >> 2) as u8
            } else {
                let x = col * 2;
                ((y_row0[x] as u32 + y_row0[x + 1] as u32) >> 1) as u8
            };
            if !matches_yuv_fast(y_avg, u, v, lut, &preset) {
                col += 1;
                continue;
            }

            let left = col;
            col += 1;
            while col < cw {
                let u = u_row[col];
                let v = v_row[col];
                if preset.guard.excludes(u, v) {
                    break;
                }
                let y_avg = if is_i420 {
                    let x = col * 2;
                    ((y_row0[x] as u32
                        + y_row0[x + 1] as u32
                        + y_row1[x] as u32
                        + y_row1[x + 1] as u32)
                        >> 2) as u8
                } else {
                    let x = col * 2;
                    ((y_row0[x] as u32 + y_row0[x + 1] as u32) >> 1) as u8
                };
                if !matches_yuv_fast(y_avg, u, v, lut, &preset) {
                    break;
                }
                col += 1;
            }
            let right = col;
            let id = runs.len();
            runs.push(Run {
                left,
                right,
                row: gy,
            });
            parents.push(id as i32);
            while prev < preceding.end && runs[prev].right <= left {
                prev += 1;
            }
            let mut candidate = prev;
            while candidate < preceding.end && runs[candidate].left < right {
                let root = uf_find(parents, candidate);
                parents[root] = id as i32;
                candidate += 1;
            }
        }
        preceding = first..runs.len();
    }

    bounds.resize(
        runs.len(),
        BucketBox {
            x: layout.cw,
            y: grid_h,
            w: 0,
            h: 0,
            area: 0,
        },
    );
    for (index, run) in runs.iter().enumerate() {
        let root = uf_find(parents, index);
        let bbox = &mut bounds[root];
        let right = if bbox.area == 0 {
            run.right as i32
        } else {
            (bbox.x + bbox.w).max(run.right as i32)
        };
        bbox.x = bbox.x.min(run.left as i32);
        bbox.y = bbox.y.min(run.row as i32);
        bbox.w = right - bbox.x;
        bbox.h = run.row as i32 + 1 - bbox.y;
        bbox.area += (run.right - run.left) as i32;
    }
    boxes.extend(
        bounds
            .iter()
            .filter(|bbox| bbox.area >= min_area.max(1))
            .copied(),
    );
}

/// 逐采样点判目标色，生成 0/1 掩膜（测试及基准对拍路径，使用同一 32 KB L1 LUT）。
#[cfg(test)]
fn build_color_mask(frame: &[u8], width: i32, layout: &ChromaLayout, mask: &mut Vec<u8>) {
    let w = width as usize;
    let color = config::get().bucket.bucket_color;
    let preset = color_preset(color);
    let lut = color_lut(color);
    mask.resize(layout.sample_count(), 0);
    mask.fill(0);
    for cy in 0..layout.ch as usize {
        for cx in 0..layout.cw as usize {
            let idx = cy * layout.cw as usize + cx;
            let u = frame[layout.u_off + idx];
            let v = frame[layout.v_off + idx];
            if preset.guard.excludes(u, v) {
                continue;
            }
            let (mut sum, mut n) = (0u32, 0u32);
            for dy in 0..layout.sy as usize {
                let row = cy * layout.sy as usize + dy;
                for dx in 0..layout.sx as usize {
                    sum += frame[row * w + cx * layout.sx as usize + dx] as u32;
                    n += 1;
                }
            }
            if matches_yuv_fast((sum / n) as u8, u, v, lut, &preset) {
                mask[idx] = 1;
            }
        }
    }
}

/// BT.601 定点 YUV→RGB，系数与 `image_bridge.rs:317-355` 保持一致
/// （同一条色彩链路，不然两处对"红"的判断会被不同的矩阵悄悄错开）。
fn yuv_to_rgb(y: u8, u: u8, v: u8) -> (u8, u8, u8) {
    let y = y as i32;
    let u = u as i32 - 128;
    let v = v as i32 - 128;
    let r = y + ((91881 * v) >> 16);
    let g = y - ((22554 * u + 46802 * v) >> 16);
    let b = y + ((116130 * u) >> 16);
    (clamp_u8(r), clamp_u8(g), clamp_u8(b))
}

fn clamp_u8(v: i32) -> u8 {
    v.clamp(0, 255) as u8
}

/// RGB → HSV，**逐字照搬参考**（`test_cmds.cpp:470-488`），包括两个怪癖：
/// 红区的取模 `(G-B) % (delta*6)`，以及负色相 `+360` 回绕后**先转 int 再返回**。
/// 它不是教科书写法，但阈值是针对它的输出调出来的 —— 改了它，`color_preset` 里的窗口就挪了。
fn rgb2hsv(r: u8, g: u8, b: u8) -> (i32, i32, i32) {
    let (r, g, b) = (r as i32, g as i32, b as i32);
    let cmax = r.max(g).max(b);
    let cmin = r.min(g).min(b);
    let delta = cmax - cmin;

    let v = cmax;
    let s = if cmax == 0 { 0 } else { delta * 255 / cmax };
    if delta == 0 {
        return (0, s, v);
    }

    let h = if cmax == r {
        60.0 * ((g - b) % (delta * 6)) as f32 / delta as f32
    } else if cmax == g {
        60.0 * ((b - r) as f32 / delta as f32 + 2.0)
    } else {
        60.0 * ((r - g) as f32 / delta as f32 + 4.0)
    };
    let h = if h < 0.0 { h + 360.0 } else { h };
    (h as i32, s, v)
}

// ── 目标色预设 ──────────────────────────────────────────────────────────
//
// 色相/饱和度这些数值**只出现在这张表里**:配置文件只写颜色名
// (`[bucket] bucket_color = "blue"`),`config::BucketColor` 到这里查判据。
//
// 本仓 `rgb2hsv` 约定:红=0/360、黄=60、绿=120、青=180、纯蓝=240、品红=300。
// 三种颜色的 S/V 下限都沿用参考的 S≥80、V≥50。

/// 一种目标色的完整判据。
#[derive(Clone, Copy, Debug)]
pub struct ColorPreset {
    /// 颜色名,与 TOML 取值一致(日志用)。
    pub name: &'static str,
    /// 窗口一端:不跨接缝时是下界;跨接缝(`wrap`)时是贴着 360 那一段的起点。
    pub hue_min: i32,
    /// 窗口另一端:不跨接缝时是上界;跨接缝时是贴着 0 那一段的终点。
    pub hue_max: i32,
    /// 窗口是否横跨 0/360 接缝(红)。
    pub wrap: bool,
    /// 饱和度下限(0~255)。
    pub min_sat: i32,
    /// 亮度下限(0~255)。
    pub min_val: i32,
    /// 无损早退:哪个色度平面低到阈值以下就一定不是这个颜色。
    guard: ChromaGuard,
}

impl ColorPreset {
    /// `(h, s, v)` 是否落在目标色窗口内。
    fn matches(&self, h: i32, s: i32, v: i32) -> bool {
        if s < self.min_sat || v < self.min_val {
            return false;
        }
        if self.wrap {
            h >= self.hue_min || h <= self.hue_max
        } else {
            (self.hue_min..=self.hue_max).contains(&h)
        }
    }

    /// 色相窗口的可读形式(日志用):跨接缝时写成两段。
    pub fn hue_window_label(&self) -> String {
        if self.wrap {
            format!("H≥{} 或 H≤{}", self.hue_min, self.hue_max)
        } else {
            format!("H∈[{},{}]", self.hue_min, self.hue_max)
        }
    }
}

/// 单平面色度早退判据:那个平面的值低于阈值就一定不是目标色。
///
/// 它是**无损**的(写错只会丢早退、变慢,不会漏检),所以按色相的主通道挑一项就够:
/// 蓝色时 `cmax == B`,而 `Cb - 128 = 0.5B - 0.169R - 0.331G ≥ 0` 恒成立(最坏情况
/// R=G=B 是灰、S=0,本来就过不了判据),所以 Cb 明显低于 128 的像素(绿/红/黄背景)
/// 一定不是蓝;120 是给定点换算留的舍入余量。红看 Cr(V 平面),对称。
/// 绿/青的 U、V 会同时越过 128(H 越靠青 U 越高),没有单平面判据,只能走全路径。
#[derive(Clone, Copy, Debug)]
enum ChromaGuard {
    /// U(Cb) 低于此值 → 不是目标色。
    LowU(u8),
    /// V(Cr) 低于此值 → 不是目标色。
    LowV(u8),
    /// 没有单平面判据。
    None,
}

impl ChromaGuard {
    fn excludes(self, u: u8, v: u8) -> bool {
        match self {
            ChromaGuard::LowU(limit) => u < limit,
            ChromaGuard::LowV(limit) => v < limit,
            ChromaGuard::None => false,
        }
    }
}

/// 颜色名 → 判据。加一种颜色只加一个分支、一行测试。
fn color_preset(color: config::BucketColor) -> ColorPreset {
    match color {
        // 蓝窗**别按"240 两边各放 20"来取**。这个约定下 R=0 时 `H = 60×(4 - G/B)`,
        // 只要蓝里带一点绿,色相就往下漂 —— 真实的蓝桶(深蓝 R=0/G=90/B=170)落在 208,
        // 浅蓝 (100,160,220) 落在 210,紫蓝 (80,60,200) 才到 248;取 [220,260] 会把最
        // 常见的几种蓝全漏掉。所以用 OpenCV 惯例的蓝色区间:0-180 制的 H∈[100,130],
        // 换算到本约定就是 [200,260] —— 盖住上述所有蓝,同时把青(180)挡在外面。
        config::BucketColor::Blue => ColorPreset {
            name: "blue",
            hue_min: 200,
            hue_max: 260,
            wrap: false,
            min_sat: 80,
            min_val: 50,
            guard: ChromaGuard::LowU(120),
        },
        // 红色正好横跨 0/360 接缝:直窗口 [340,20] 会一个字都匹配不上,必须回绕。
        config::BucketColor::Red => ColorPreset {
            name: "red",
            hue_min: 340,
            hue_max: 20,
            wrap: true,
            min_sat: 80,
            min_val: 50,
            guard: ChromaGuard::LowV(120),
        },
        // 绿窗居中于 120:上界 160 把青(180)挡在外面,下界 80 与网球的黄绿(55~70)
        // 留出间隔 —— 手里夹着的那颗球不会被当成桶。
        config::BucketColor::Green => ColorPreset {
            name: "green",
            hue_min: 80,
            hue_max: 160,
            wrap: false,
            min_sat: 80,
            min_val: 50,
            guard: ChromaGuard::None,
        },
    }
}

/// 当前配置的目标色判据。`capture --bucket` 用它打印"按什么判"。
pub fn target_color() -> ColorPreset {
    color_preset(config::get().bucket.bucket_color)
}

/// 两遍扫描 + 并查集的 4-连通域标记，照搬参考 `test_cmds.cpp:497-576`。
/// 输入是色度网格上的 0/1 掩膜，返回面积 ≥ `min_area`（采样数）的连通域。
#[cfg(test)]
fn find_boxes(mask: &[u8], cw: i32, ch: i32, min_area: i32) -> Vec<BucketBox> {
    let mut storage = Components::default();
    label_boxes(mask, cw, ch, min_area, &mut storage);
    storage.boxes
}

#[derive(Default)]
struct Components {
    runs: Vec<Run>,
    parents: Vec<i32>,
    bounds: Vec<BucketBox>,
    boxes: Vec<BucketBox>,
}

struct Run {
    left: usize,
    right: usize,
    row: usize,
}

#[cfg(test)]
fn label_boxes(mask: &[u8], cw: i32, ch: i32, min_area: i32, storage: &mut Components) {
    let Components {
        runs,
        parents,
        bounds,
        boxes,
    } = storage;
    boxes.clear();
    runs.clear();
    parents.clear();
    bounds.clear();
    let width = cw as usize;
    let height = ch as usize;
    if width == 0 || height == 0 || mask.len() < width * height {
        return;
    }
    let mut preceding = 0..0;
    for (row, pixels) in mask[..width * height].chunks_exact(width).enumerate() {
        let first = runs.len();
        let mut prev = preceding.start;
        let mut column = 0;
        while column < width {
            if pixels[column] == 0 {
                column += 1;
                continue;
            }
            let left = column;
            column += 1;
            while column < width && pixels[column] != 0 {
                column += 1;
            }
            let right = column;
            let id = runs.len();
            runs.push(Run { left, right, row });
            parents.push(id as i32);
            while prev < preceding.end && runs[prev].right <= left {
                prev += 1;
            }
            let mut candidate = prev;
            while candidate < preceding.end && runs[candidate].left < right {
                let root = uf_find(parents, candidate);
                parents[root] = id as i32;
                candidate += 1;
            }
        }
        preceding = first..runs.len();
    }
    bounds.resize(
        runs.len(),
        BucketBox {
            x: cw,
            y: ch,
            w: 0,
            h: 0,
            area: 0,
        },
    );
    for (index, run) in runs.iter().enumerate() {
        let root = uf_find(parents, index);
        let bbox = &mut bounds[root];
        let right = if bbox.area == 0 {
            run.right as i32
        } else {
            (bbox.x + bbox.w).max(run.right as i32)
        };
        bbox.x = bbox.x.min(run.left as i32);
        bbox.y = bbox.y.min(run.row as i32);
        bbox.w = right - bbox.x;
        bbox.h = run.row as i32 + 1 - bbox.y;
        bbox.area += (run.right - run.left) as i32;
    }
    boxes.extend(
        bounds
            .iter()
            .filter(|bbox| bbox.area >= min_area.max(1))
            .copied(),
    );
}

/// 并查集 find，路径减半（避免递归，同参考的 while 写法）。
fn uf_find(parent: &mut [i32], mut x: usize) -> usize {
    while parent[x] as usize != x {
        parent[x] = parent[parent[x] as usize];
        x = parent[x] as usize;
    }
    x
}

// ── 趋近控制 ──────────────────────────────────────────────────────────────

/// The same steering law applies to the legacy and calibrated speed curves.
fn steer(cfg: &config::BucketConfig, spd: i32, off: i32, half_w: i32, polarity: i32) -> (i32, i32) {
    let half_w = half_w.max(1);
    let bias = if off.abs() <= cfg.center_dead_zone {
        0
    } else {
        (cfg.k_turn * off as f32 / half_w as f32) as i32
    };
    let bias = bias.clamp(-cfg.max_bias, cfg.max_bias) * polarity;
    // Reduce the common speed first, so clipping the faster wheel cannot halve the turn.
    let spd = spd.min(100 - bias.abs().min(100));
    ((spd + bias).clamp(-100, 100), (spd - bias).clamp(-100, 100))
}

fn bucket_approach_command(area_ratio: f32, cx: i32, half_w: i32, polarity: i32) -> (i32, i32) {
    let settings = config::get();
    let cfg = settings.bucket;
    let (approach_spd, brake_spd) = approach_speeds(&cfg);
    let half_w = half_w.max(1);
    let off = cx - half_w;
    let spd = if area_ratio >= cfg.area_brake {
        brake_spd
    } else if settings.grab.settled_pickup {
        let distance = ((cfg.area_brake - 0.04 - area_ratio) / 0.23).clamp(0., 1.);
        let cruise = approach_spd.min(settings.chassis.chase_speed_mid);
        let target = cruise + ((approach_spd - cruise) as f32 * distance).round() as i32;
        if off.abs() > half_w / 3 {
            cruise
        } else {
            target
        }
    } else {
        approach_spd
    };
    steer(&cfg, spd, off, half_w, polarity)
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct ApproachFeedback {
    pub speed: f32,
    pub stop_mm: f32,
}

impl ApproachFeedback {
    pub(crate) fn fresh(
        odom: &crate::odometry::Odometry,
        now: Instant,
        age_ms: u64,
        settings: &config::Config,
    ) -> Option<Self> {
        let chassis = &settings.chassis;
        if !odom.has_fresh_velocity(now, Duration::from_millis(85))
            || age_ms > 170
            || !odom.v_mm_s.is_finite()
            || !chassis.brake_decel_mm_s2.is_finite()
            || chassis.brake_decel_mm_s2 <= 1.
        {
            return None;
        }
        let latency = age_ms
            .saturating_add(chassis.brake_lookahead_ms / 2)
            .max(120);
        Some(Self {
            speed: odom.v_mm_s,
            stop_mm: odom.braking_distance_mm(chassis.brake_decel_mm_s2, latency),
        })
    }
}

// S1 motion.csv (2026-12-17): at 23/35/50/70/80% red the measured remaining
// travel was about 360/205/92/40/20 mm. Interpolate conservative budgets,
// never use them to authorize release. Commands are logical speeds, not PWM.
pub(crate) fn return_curve(area: f32, cfg: &config::BucketConfig) -> (f32, f32) {
    let (far, slow) = approach_speeds(cfg);
    // Shed the extra cruise speed before the original 23% landmark. The measured
    // distance budget is independent of the requested speed, including below 23%.
    let end = cfg.cruise_end_area.clamp(0.01, 0.23);
    let entry = if end < 0.23 { far.min(70).max(slow) } else { far };
    if area < 0.23 {
        let budget = 650. - 330. * (area / 0.23).clamp(0., 1.);
        // At 13% red the 85 trials still had about 650 mm of travel.
        // Higher cruises must shed their extra speed before joining that curve.
        let (start, speed) = if far > 85 && end < 0.13 {
            let join = 85.max(slow);
            if area < 0.13 {
                let t = ((area - end) / (0.13 - end)).clamp(0., 1.);
                return (far as f32 + (join - far) as f32 * t, budget);
            }
            (0.13, join)
        } else {
            (end, far)
        };
        let t = ((area - start) / (0.23 - start).max(f32::EPSILON)).clamp(0., 1.);
        return (speed as f32 + (entry - speed) as f32 * t, budget);
    }
    let knots = [
        (0.23, entry as f32, 320.),
        (0.30, 58., 218.),
        (0.35, 51., 166.),
        (0.40, 46., 130.),
        (cfg.area_brake, 32., 80.),
        (0.60, 27., 52.),
        (0.70, 24., 32.),
        (0.80, slow as f32, 16.),
    ];
    for &[(a, command, budget), (b, next, remaining)] in knots.array_windows::<2>() {
        if area <= b {
            let t = ((area - a) / (b - a)).clamp(0., 1.);
            return (
                command + (next - command) * t,
                budget + (remaining - budget) * t,
            );
        }
    }
    (slow as f32, 16.)
}

// None requests an active brake, never a release. A high water mark keeps a
// cropped or flickering red component from putting us back in the fast zone.
fn return_speed(
    peak: f32,
    off: i32,
    half: i32,
    feedback: Option<ApproachFeedback>,
    cfg: &config::BucketConfig,
) -> Option<i32> {
    let (far, slow) = approach_speeds(cfg);
    let (target, budget) = return_curve(peak, cfg);
    let target = (target.round() as i32).clamp(slow, far);
    let Some(fb) = feedback else {
        return Some(if peak >= cfg.area_brake {
            slow
        } else {
            target.min(46)
        });
    };
    if fb.speed > 95. && fb.stop_mm > budget {
        return None;
    }
    let limit = if off.abs() > half.max(1) / 3 || fb.speed < -35. {
        if peak >= cfg.area_brake {
            slow
        } else {
            46
        }
    } else {
        far
    };
    // Ease down as the predicted stopping distance consumes the margin.
    let fraction = ((budget - fb.stop_mm) / (budget * 0.20)).clamp(0., 1.);
    let speed = slow + ((target - slow) as f32 * fraction).round() as i32;
    Some(speed.min(limit.max(slow)))
}

// ── 状态机 ────────────────────────────────────────────────────────────────

/// 放球后的倒退时长 → 目的地相。`ms = 0` 表示不退，直接收工（旧行为）。
fn deposit_backoff_phase(ms: u64, now: Instant) -> Option<BucketPhase> {
    (ms > 0).then(|| BucketPhase::Backoff {
        until: now + Duration::from_millis(ms),
    })
}

/// 一帧的只读视图，打包成**一个**参数。
///
/// 拆成四个散参数（pixels / width / height / planar）时，任何一处传错都不会报错 ——
/// 只会拿错的几何去算，静默出一堆垃圾。打包之后类型系统替我们盯着这件事。
#[derive(Clone, Copy, Debug)]
pub struct FrameView<'a> {
    pub pixels: &'a [u8],
    pub width: i32,
    pub height: i32,
    pub planar: PlanarFormat,
}

pub fn select_yolo_bucket(
    detections: &[crate::detector::Detection],
    width: i32,
    height: i32,
    previous: Option<BucketResult>,
    cfg: &config::BucketConfig,
) -> Option<BucketResult> {
    select_candidate(detections, width, height, previous, cfg, |_| true)
}
fn select_candidate(
    detections: &[crate::detector::Detection],
    width: i32,
    height: i32,
    previous: Option<BucketResult>,
    cfg: &config::BucketConfig,
    accept: impl Fn(BucketResult) -> bool,
) -> Option<BucketResult> {
    if width <= 0 || height <= 0 {
        return None;
    }
    detections
        .iter()
        .filter_map(|item| {
            let bounds = item.bbox;
            if item.cls != 1
                || !item.score.is_finite()
                || item.score < cfg.yolo_conf
                || ![bounds.x, bounds.y, bounds.w, bounds.h]
                    .into_iter()
                    .all(f32::is_finite)
                || bounds.w <= 0.0
                || bounds.h <= 0.0
            {
                return None;
            }
            let left = (bounds.x - bounds.w * 0.5).floor().clamp(0., width as f32) as i32;
            let right = (bounds.x + bounds.w * 0.5).ceil().clamp(0., width as f32) as i32;
            let top = (bounds.y - bounds.h * 0.5).floor().clamp(0., height as f32) as i32;
            let bottom = (bounds.y + bounds.h * 0.5).ceil().clamp(0., height as f32) as i32;
            let (w, h) = (right - left, bottom - top);
            let result = BucketResult {
                x: left,
                y: top,
                w,
                h,
                cx: left + w / 2,
                cy: top + h / 2,
                area_ratio: (w as f32 / width as f32) * (h as f32 / height as f32),
            };
            if w <= 0
                || h <= 0
                || (result.cy as f32) < cfg.min_cy_frac * height as f32
                || !accept(result)
            {
                return None;
            }
            let consistent = previous.is_some_and(|prev| {
                (result.cx - prev.cx).abs() <= width / 4
                    && (result.cy - prev.cy).abs() <= height / 4
            });
            Some((consistent, item.score * result.area_ratio, result))
        })
        .max_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)))
        .map(|entry| entry.2)
}
pub fn verified_yolo_bucket(
    frame: FrameView<'_>,
    detections: &[crate::detector::Detection],
    previous: Option<BucketResult>,
    cfg: &config::BucketConfig,
) -> Option<BucketResult> {
    if !cfg.yolo_color_verify {
        return select_yolo_bucket(detections, frame.width, frame.height, previous, cfg);
    }
    select_candidate(
        detections,
        frame.width,
        frame.height,
        previous,
        cfg,
        |candidate| {
            bbox_target_color_ratio(frame, candidate, cfg.bucket_color) >= cfg.yolo_min_color_ratio
        },
    )
}
pub fn bbox_target_color_ratio(
    frame: FrameView<'_>,
    region: BucketResult,
    color: config::BucketColor,
) -> f32 {
    let (width, height) = (frame.width, frame.height);
    if width <= 0 || height <= 0 || width % 2 != 0 || height % 2 != 0 {
        return 0.;
    }
    let layout = ChromaLayout::for_format(frame.planar, width, height);
    if frame.pixels.len() < layout.v_off + layout.sample_count() {
        return 0.;
    }
    let (left, right) = (
        region.x.clamp(0, width),
        region.x.saturating_add(region.w).clamp(0, width),
    );
    let (top, bottom) = (
        region.y.clamp(0, height),
        region.y.saturating_add(region.h).clamp(0, height),
    );
    let lut = color_lut(color);
    let preset = color_preset(color);
    let mut total = 0;
    let mut hits = 0;
    for row in (top..bottom).step_by(((bottom - top) / 32).max(layout.sy) as usize) {
        for col in (left..right).step_by(((right - left) / 32).max(layout.sx) as usize) {
            let idx = (row / layout.sy * layout.cw + col / layout.sx) as usize;
            hits += i32::from(matches_yuv_fast(
                frame.pixels[(row * width + col) as usize],
                frame.pixels[layout.u_off + idx],
                frame.pixels[layout.v_off + idx],
                lut,
                &preset,
            ));
            total += 1;
        }
    }
    hits as f32 / total.max(1) as f32
}

/// 桶流程是否还在进行中。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BucketOutcome {
    Busy,
    StopUnconfirmed,
    /// 放球完成，调用方负责复位球侧状态并回到追球。
    Finished,
}

/// 桶流程的阶段。与 `robot.rs` 的 `GrabPhase` 同构：进入某段时发一次动作，
/// 之后按时间戳推进，主循环照常取帧打日志。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BucketPhase {
    /// 未启用（默认）。
    Idle,
    /// 旋转搜索目标色桶；看到后连续确认若干帧。
    Find,
    /// 已确认，差速对准并趋近。
    Approaching,
    /// 够近，硬刹 350ms（参考在停车前整段 brake）。
    Braking { started: Instant, until: Instant },
    /// 已松爪，等舵机走完再把机械臂归位。
    DepositRelease { until: Instant },
    /// 机械臂归位中，之后放球尾部结束。
    DepositHome { until: Instant },
    /// 归位后倒退一小段，把车头从桶边挪开，然后交还追球。
    Backoff { until: Instant },
}

/// 桶流程的全部状态。必须保持 `Copy` —— `RobotState` 依赖它。
#[derive(Clone, Copy, Debug)]
pub struct BucketTrack {
    approach_feedback: Option<ApproachFeedback>,
    peak_area: f32,
    exit_wheels: Option<(i32, i32)>,
    mapped: Option<Option<BucketResult>>,
    mapped_confirmed: bool,
    phase: BucketPhase,
    /// 连续看到桶的帧数（防抖）。
    confirm: i32,
    /// 连续看不到桶的帧数（趋近中用它决定退回搜索）。
    lost: i32,
    previous: Option<BucketResult>,
    last_find_theta: Option<f32>,
    find_turned_rad: f32,
    near_hsv_locked: bool,
    prior_done: bool,
    search_sign: i32,
    aligning_since: Option<Instant>,
}

impl Default for BucketTrack {
    fn default() -> Self {
        Self {
            approach_feedback: None,
            peak_area: 0.,
            mapped: None,
            exit_wheels: None,
            mapped_confirmed: false,
            phase: BucketPhase::Idle,
            confirm: 0,
            lost: 0,
            previous: None,
            last_find_theta: None,
            find_turned_rad: 0.0,
            near_hsv_locked: false,
            prior_done: false,
            search_sign: 1,
            aligning_since: None,
        }
    }
}

impl BucketTrack {
    pub(crate) fn set_approach_feedback(&mut self, feedback: Option<ApproachFeedback>) {
        self.approach_feedback = feedback;
    }

    fn drive_approach(
        &mut self,
        motor: &mut Motor,
        r: BucketResult,
        off: i32,
        half: i32,
        cfg: &config::BucketConfig,
        feedback: Option<ApproachFeedback>,
    ) {
        let base = if cfg.predictive_approach {
            self.peak_area = self.peak_area.max(r.area_ratio);
            let Some(speed) = return_speed(self.peak_area, off, half, feedback, cfg) else {
                motor.brake();
                if let (Some(trial), Some(fb)) = (&mut motor.p0_trial, feedback) {
                    trial.predictive_brake(r.area_ratio, off, fb.stop_mm);
                }
                if bucket_log() {
                    eprintln!(
                        "[bucket] predictive brake area={:.3} feedback={feedback:?}",
                        r.area_ratio
                    );
                }
                return;
            };
            steer(cfg, speed, off, half, turn_polarity())
        } else {
            bucket_approach_command(r.area_ratio, half + off, half, turn_polarity())
        };
        let (left, right) =
            crate::robot::p0::bucket_command(motor, base, r.area_ratio, off, half, cfg, feedback);
        motor.drive(left, right);
        if bucket_log() {
            eprintln!(
                "[bucket] approach area={:.3} cx={} off={} L={} R={}",
                r.area_ratio, r.cx, off, left, right
            );
        }
    }

    pub(crate) fn set_exit_wheels(&mut self, wheels: Option<(i32, i32)>) {
        self.exit_wheels = wheels;
    }
    pub(crate) fn bind_frame(&mut self, candidate: Option<BucketResult>) {
        self.mapped = Some(candidate);
        self.mapped_confirmed = false;
    }
    pub(crate) fn bind_frame_confirmed(
        &mut self,
        candidate: Option<BucketResult>,
        map_confirmed: bool,
    ) {
        self.mapped = Some(candidate);
        self.mapped_confirmed = map_confirmed && candidate.is_some();
    }
    /// 桶流程是不是正在进行（主循环据此决定走不走拷贝路径）。
    pub fn is_active(&self) -> bool {
        !matches!(self.phase, BucketPhase::Idle)
    }

    /// Whether the current bucket phase requires a fresh camera frame.
    pub fn needs_vision(&self) -> bool {
        matches!(
            self.phase,
            BucketPhase::Find | BucketPhase::Approaching | BucketPhase::Braking { .. }
        )
    }

    /// Abort an in-flight bucket search/approach (e.g. mid-lift verify detected a dropped ball).
    pub fn abort(&mut self) {
        self.approach_feedback = None;
        self.peak_area = 0.;
        self.mapped = None;
        self.mapped_confirmed = false;
        self.last_find_theta = None;
        self.find_turned_rad = 0.0;
        self.near_hsv_locked = false;
        self.prior_done = false;
        self.phase = BucketPhase::Idle;
        self.confirm = 0;
        self.lost = 0;
        self.previous = None;
        self.aligning_since = None;
    }

    /// Area ratio of the most recently tracked bucket blob, if any.
    pub fn last_area(&self) -> Option<f32> {
        self.previous.map(|r| r.area_ratio)
    }

    #[cfg(test)]
    pub(crate) fn force_phase(&mut self, phase: BucketPhase) {
        self.phase = phase;
    }

    #[cfg(test)]
    pub(crate) fn force_approaching(&mut self, area_ratio: f32) {
        self.phase = BucketPhase::Approaching;
        self.previous = Some(BucketResult {
            area_ratio,
            cx: 320,
            cy: 240,
            x: 0,
            y: 0,
            w: 640,
            h: 480,
        });
    }

    /// Whether the bucket flow is currently in the post-deposit reverse backoff phase.
    pub fn is_in_backoff(&self) -> bool {
        matches!(self.phase, BucketPhase::Backoff { .. })
    }

    pub(crate) fn pause_backoff(&mut self, pause: Duration) {
        if let BucketPhase::Backoff { until } = &mut self.phase {
            *until += pause;
        }
    }

    pub(crate) fn end_backoff(&mut self, now: Instant) {
        if self.is_in_backoff() {
            self.exit_wheels = None;
            self.phase = BucketPhase::Backoff { until: now };
        }
    }

    pub(crate) fn retry_exit(&mut self, now: Instant, cfg: &config::BucketConfig) {
        if self.is_in_backoff() {
            self.exit_wheels = None;
            self.phase = BucketPhase::Backoff {
                until: now + Duration::from_millis(cfg.deposit_backoff_ms),
            };
        }
    }

    /// Advance non-vision timed deposit tail phases (`DepositRelease / DepositHome / Backoff`)
    /// without needing a camera frame.
    pub fn step_timed_only(
        &mut self,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
    ) -> BucketOutcome {
        self.step_timed_with_distance(motor, arm, now, None)
    }

    /// Advance non-vision timed deposit tail phases with optional encoder-measured reverse
    /// distance (`backed_mm`) for early distance-terminated backoff exit.
    pub fn step_timed_with_distance(
        &mut self,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
        backed_mm: Option<f32>,
    ) -> BucketOutcome {
        let cfg = config::get().bucket;
        self.step_timed_with_cfg(motor, arm, now, &cfg, backed_mm)
    }

    fn step_timed_with_cfg(
        &mut self,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
        cfg: &config::BucketConfig,
        backed_mm: Option<f32>,
    ) -> BucketOutcome {
        match self.phase {
            BucketPhase::Idle => BucketOutcome::Finished,
            BucketPhase::DepositRelease { until } => {
                motor.standby();
                if now < until {
                    return BucketOutcome::Busy;
                }
                // Keep the arm raised while reversing clear of the bucket rim; lowering before
                // backoff hooks the open claw on the rim.
                if let Some(phase) = deposit_backoff_phase(cfg.deposit_backoff_ms, now) {
                    self.phase = phase;
                    return BucketOutcome::Busy;
                }
                arm.grab_pos();
                self.phase = BucketPhase::DepositHome {
                    until: now + Duration::from_millis(cfg.home_ms),
                };
                BucketOutcome::Busy
            }
            BucketPhase::DepositHome { until } => {
                motor.standby();
                if now < until {
                    return BucketOutcome::Busy;
                }
                self.finish()
            }
            BucketPhase::Backoff { until } => {
                let reached_dist = cfg.deposit_backoff_dist_mm > 0.0
                    && backed_mm.is_some_and(|d| d >= cfg.deposit_backoff_dist_mm);
                if now < until && !reached_dist {
                    if let Some((left, right)) = self.exit_wheels.take() {
                        motor.drive(left, right);
                    } else {
                        motor.backward(config::get().chassis.backward_speed);
                    }
                    return BucketOutcome::Busy;
                }
                motor.brake();
                arm.grab_pos();
                eprintln!(
                    "[bucket] deposit: backed off (dist={backed_mm:?}mm), lowering arm clear of rim"
                );
                if cfg.parallel_deposit_home || cfg.home_ms == 0 {
                    return self.finish();
                }
                self.phase = BucketPhase::DepositHome {
                    until: now + Duration::from_millis(cfg.home_ms),
                };
                BucketOutcome::Busy
            }
            _ => BucketOutcome::Busy,
        }
    }

    pub(crate) fn phase(&self) -> BucketPhase {
        self.phase
    }

    #[cfg(test)]
    pub fn confirm_count(&self) -> i32 {
        self.confirm
    }

    #[cfg(test)]
    pub fn lost_count(&self) -> i32 {
        self.lost
    }

    /// 抓到球之后进入：开始找桶。调用方此时夹爪闭合、球在手上。
    pub fn start(&mut self) {
        self.mapped = None;
        *self = Self {
            phase: BucketPhase::Find,
            search_sign: if config::get().bucket.initial_search_dir
                == config::GrabTurnDirection::Left
            {
                -1
            } else {
                1
            },
            ..Self::default()
        };
    }

    /// 收尾：清干净状态并把控制权交回追球。
    fn finish(&mut self) -> BucketOutcome {
        self.last_find_theta = None;
        self.find_turned_rad = 0.0;
        self.near_hsv_locked = false;
        self.prior_done = false;
        self.phase = BucketPhase::Idle;
        self.confirm = 0;
        self.lost = 0;
        if bucket_log() {
            eprintln!("[bucket] done -> back to chase");
        }
        BucketOutcome::Finished
    }

    /// 推进一帧。`frame` 是拷贝路径(ioctl 4)拿到的平面 YUV 原始字节 ——
    /// 相机 I/O 留在调用方，这里只吃字节，所以单测能直接喂合成帧。
    pub fn step(
        &mut self,
        frame: FrameView<'_>,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
    ) -> BucketOutcome {
        self.step_with_vision(frame, motor, arm, now, &mut BucketVision::default())
    }
    fn find_speed(&mut self, cfg: &config::BucketConfig, theta: Option<f32>) -> i32 {
        let slow = if cfg.search_speed > 0 {
            cfg.search_speed.clamp(MIN_MOVING_SPEED, 100)
        } else {
            return 0;
        };
        let Some(angle) = theta.filter(|value| value.is_finite()) else {
            // Pose lost mid fast-turn: the turned angle can no longer be measured, so
            // never keep spinning fast blind -- fall back to slow search for good.
            if self.last_find_theta.take().is_some() {
                self.prior_done = true;
            }
            return slow;
        };
        if self.prior_done || cfg.prior_turn_deg <= 0.0 || cfg.prior_turn_speed <= slow || slow > 75
        {
            return slow;
        }
        if let Some(previous) = self.last_find_theta.replace(angle) {
            self.find_turned_rad += crate::odometry::wrap_angle(angle - previous).abs();
        }
        if self.find_turned_rad
            < (cfg.prior_turn_deg - cfg.prior_decel_deg.max(0.0))
                .max(0.0)
                .to_radians()
        {
            cfg.prior_turn_speed.clamp(slow.max(MIN_MOVING_SPEED), 75)
        } else {
            self.prior_done = true;
            slow
        }
    }
    pub fn set_hint(&mut self, direction: i32) {
        if direction != 0 {
            self.search_sign = direction.signum();
        }
    }

    pub(crate) fn search_sign(&self) -> i32 {
        self.search_sign
    }

    pub fn frame_error(&mut self) {
        match self.phase {
            BucketPhase::Braking { .. } => {
                self.lost = self.lost.saturating_add(1);
                if self.lost > 2 {
                    self.phase = BucketPhase::Approaching;
                    self.confirm = 0;
                    self.aligning_since = None;
                }
            }
            BucketPhase::Find | BucketPhase::Approaching => {
                self.confirm = 0;
                self.previous = None;
                self.lost = self.lost.saturating_add(1);
            }
            _ => {}
        }
    }
    pub fn previous_result(&self) -> Option<BucketResult> {
        self.previous
    }
    pub fn needs_yolo(&self, cfg: &config::BucketConfig, has_yolo_bucket: bool) -> bool {
        has_yolo_bucket
            && cfg.vision_mode == config::BucketVisionMode::Hybrid
            && !self.near_hsv_locked
            && matches!(self.phase, BucketPhase::Find | BucketPhase::Approaching)
    }
    fn approach_result(
        &mut self,
        frame: FrameView<'_>,
        vision: &mut BucketVision,
        cfg: &config::BucketConfig,
        hybrid: bool,
        candidate: Option<BucketResult>,
    ) -> Option<BucketResult> {
        let previous = self.previous;
        let deposit = if cfg.area_deposit.is_finite() {
            cfg.area_deposit.clamp(0.02, 1.0)
        } else {
            BUCKET_AREA_DEPOSIT
        };
        let raw_handoff = if cfg.yolo_handoff_area.is_finite() {
            cfg.yolo_handoff_area
        } else {
            0.55
        };
        let handoff = raw_handoff.clamp(0.01, deposit - 0.001);
        if !hybrid || self.near_hsv_locked {
            let result = vision.detect_with_cfg(
                frame.pixels,
                frame.width,
                frame.height,
                frame.planar,
                cfg.min_area_fullres,
                previous,
                cfg,
            );
            if hybrid && result.is_some_and(|r| r.area_ratio < handoff * 0.65) {
                // Unlock back to YOLO on the next frame without discarding this valid
                // frame or falsely triggering standby/lost-to-Find.
                self.near_hsv_locked = false;
            }
            return result;
        }
        let (anchor, min_area, tolerance) = match candidate {
            Some(r) if r.area_ratio >= handoff => (r, handoff * 0.75, frame.width / 4),
            None if previous.is_some_and(|r| r.area_ratio >= handoff * 0.70) => {
                (previous?, handoff, frame.width / 3)
            }
            _ => return candidate,
        };
        if let Some(result) = vision
            .detect_near_anchor(
                frame.pixels,
                frame.width,
                frame.height,
                frame.planar,
                cfg.min_area_fullres,
                anchor.cx,
                tolerance,
                cfg,
            )
            .filter(|r| r.area_ratio >= min_area)
        {
            self.near_hsv_locked = true;
            return Some(result);
        }
        candidate
    }
    pub fn step_with_vision(
        &mut self,
        frame: FrameView<'_>,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
        vision: &mut BucketVision,
    ) -> BucketOutcome {
        self.step_with_vision_ext(frame, motor, arm, now, vision, false, None)
    }
    #[expect(
        clippy::too_many_arguments,
        reason = "Control inputs and device handles are passed explicitly"
    )]
    pub fn step_with_vision_ext(
        &mut self,
        frame: FrameView<'_>,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
        vision: &mut BucketVision,
        physically_stopped: bool,
        odom_theta_rad: Option<f32>,
    ) -> BucketOutcome {
        self.step_with_feedback(
            frame,
            motor,
            arm,
            now,
            vision,
            &config::get().bucket,
            physically_stopped,
            odom_theta_rad,
        )
    }

    #[cfg(test)]
    fn step_with_vision_and_cfg(
        &mut self,
        frame: FrameView<'_>,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
        vision: &mut BucketVision,
        cfg: &config::BucketConfig,
    ) -> BucketOutcome {
        self.step_with_feedback(frame, motor, arm, now, vision, cfg, false, None)
    }
    #[expect(
        clippy::too_many_arguments,
        reason = "Control inputs and device handles are passed explicitly"
    )]
    fn step_with_feedback(
        &mut self,
        frame: FrameView<'_>,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
        vision: &mut BucketVision,
        cfg: &config::BucketConfig,
        physically_stopped: bool,
        odom_theta_rad: Option<f32>,
    ) -> BucketOutcome {
        self.step_with_hybrid(
            frame,
            motor,
            arm,
            now,
            vision,
            cfg,
            false,
            None,
            physically_stopped,
            odom_theta_rad,
        )
    }
    #[expect(
        clippy::too_many_arguments,
        reason = "Explicit frame, devices and control feedback"
    )]
    pub fn step_with_hybrid(
        &mut self,
        frame: FrameView<'_>,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
        vision: &mut BucketVision,
        cfg: &config::BucketConfig,
        has_yolo_bucket: bool,
        yolo_bucket: Option<BucketResult>,
        physically_stopped: bool,
        odom_theta_rad: Option<f32>,
    ) -> BucketOutcome {
        let feedback = self.approach_feedback.take();
        let hybrid = has_yolo_bucket && cfg.vision_mode == config::BucketVisionMode::Hybrid;
        let mapped = self.mapped.take();
        let mapped_confirmed = std::mem::take(&mut self.mapped_confirmed);
        if let Some(Some(result)) = mapped.filter(|_| hybrid) {
            let threshold = cfg
                .yolo_handoff_area
                .clamp(0.01, cfg.area_deposit.clamp(0.02, 1.) - 0.001);
            if result.area_ratio >= threshold {
                self.near_hsv_locked = true;
            } else if result.area_ratio < threshold * 0.65 {
                self.near_hsv_locked = false;
            }
        }
        let (width, height, planar) = (frame.width, frame.height, frame.planar);
        let offset =
            (cfg.bucket_cx_offset_px.clamp(-320, 320) as i64 * i64::from(width) / 640) as i32;
        let center = width / 2 + offset;
        match self.phase {
            BucketPhase::Idle => BucketOutcome::Finished,

            BucketPhase::Braking { started, until } => {
                let elapsed = now.saturating_duration_since(started);
                let require_stop = cfg.stop_confirm_timeout_ms > 0;
                if require_stop && elapsed >= Duration::from_millis(cfg.stop_confirm_timeout_ms) {
                    motor.brake();
                    return BucketOutcome::StopUnconfirmed;
                }
                let current = mapped.unwrap_or_else(|| {
                    vision.detect_with_cfg(
                        frame.pixels,
                        width,
                        height,
                        planar,
                        cfg.min_area_fullres,
                        self.previous,
                        cfg,
                    )
                });
                let near = current.is_some_and(|r| {
                    let dead = near_align_dead_zone(cfg, r.w);
                    r.area_ratio >= cfg.area_deposit * 0.85
                        && (r.cx - center).abs() <= dead.saturating_mul(2)
                });
                let ready = current.is_some_and(|r| {
                    let dead = near_align_dead_zone(cfg, r.w);
                    r.area_ratio >= cfg.area_deposit && (r.cx - center).abs() <= dead
                });
                if !near || (now >= until && !ready) {
                    self.lost = self.lost.saturating_add(1);
                    motor.brake();
                    if self.lost > 2 {
                        self.phase = BucketPhase::Approaching;
                        self.confirm = 0;
                        self.aligning_since = None;
                    }
                    return BucketOutcome::Busy;
                }
                self.previous = current;
                self.lost = 0;
                let stopped = cfg.instant_stop_release
                    && physically_stopped
                    && ready
                    && elapsed >= Duration::from_millis(cfg.min_brake_ms);
                if (require_stop || now < until) && !stopped {
                    motor.brake();
                    return BucketOutcome::Busy;
                }
                // 停稳 → 松爪，球落进桶里。
                motor.standby();
                arm.release();
                self.phase = BucketPhase::DepositRelease {
                    until: now + Duration::from_millis(cfg.deposit_ms),
                };
                eprintln!("[bucket] deposit: braking done, released ball");
                BucketOutcome::Busy
            }

            BucketPhase::DepositRelease { .. }
            | BucketPhase::DepositHome { .. }
            | BucketPhase::Backoff { .. } => self.step_timed_with_cfg(motor, arm, now, cfg, None),

            BucketPhase::Find => {
                match if let Some(locked) = mapped {
                    locked
                } else if hybrid {
                    yolo_bucket
                } else {
                    vision.detect_with_cfg(
                        frame.pixels,
                        width,
                        height,
                        planar,
                        cfg.min_area_fullres,
                        self.previous,
                        cfg,
                    )
                } {
                    Some(r) => {
                        self.prior_done = true;
                        self.last_find_theta = None;
                        self.previous = Some(r);
                        self.confirm = if mapped_confirmed {
                            cfg.confirm_frames.max(self.confirm + 1)
                        } else {
                            self.confirm + 1
                        };
                        self.lost = 0;
                        let fast_confirmed =
                            cfg.fast_confirm_area > 0.0 && r.area_ratio >= cfg.fast_confirm_area;
                        if self.confirm >= cfg.confirm_frames || fast_confirmed {
                            self.phase = BucketPhase::Approaching;
                            self.confirm = 0;
                            self.peak_area = r.area_ratio;
                            if mapped_confirmed && r.area_ratio < cfg.area_deposit {
                                self.drive_approach(
                                    motor,
                                    r,
                                    r.cx - center,
                                    width / 2,
                                    cfg,
                                    feedback,
                                );
                            } else {
                                motor.brake();
                            }
                            eprintln!(
                                "[bucket] confirmed (fast={} map={}), area={:.3} -> approach",
                                fast_confirmed, mapped_confirmed, r.area_ratio
                            );
                        } else {
                            // Active brake arrests spin inertia immediately upon spotting the bucket.
                            motor.brake();
                            if bucket_log() {
                                eprintln!(
                                    "[bucket] find: seen {}/{} area={:.3}",
                                    self.confirm, cfg.confirm_frames, r.area_ratio
                                );
                            }
                        }
                    }
                    None => {
                        self.previous = None;
                        self.confirm = 0;
                        self.lost = self.lost.saturating_add(1);
                        // 参考固定右转；不按"最后看到的一侧"回摆，因为桶可能从未出现过。
                        // 轮速过极性镜像后，日志里的"右转"始终指物理右转，与丢球搜索一致。
                        let p = turn_polarity() * self.search_sign;
                        let speed = self.find_speed(cfg, odom_theta_rad);
                        motor.drive(p * speed, -p * speed);
                        if bucket_log() || self.lost == 1 || self.lost % 120 == 0 {
                            eprintln!(
                                "[bucket] searching sign={} lost={}",
                                self.search_sign, self.lost
                            );
                        }
                    }
                }
                BucketOutcome::Busy
            }

            BucketPhase::Approaching => {
                match mapped.unwrap_or_else(|| {
                    self.approach_result(frame, vision, cfg, hybrid, yolo_bucket)
                }) {
                    None => {
                        self.confirm = 0;
                        self.lost = self.lost.saturating_add(1);
                        if self.lost > cfg.lost_frames {
                            self.previous = None;
                            self.aligning_since = None;
                            self.prior_done = true;
                            self.near_hsv_locked = false;
                            self.phase = BucketPhase::Find;
                            self.confirm = 0;
                            motor.standby();
                        } else {
                            // 短暂丢失：站住等它回来，别接着往前冲。
                            motor.standby();
                        }
                        if bucket_log() {
                            eprintln!("[bucket] approach: lost {}/{}", self.lost, cfg.lost_frames);
                        }
                    }
                    Some(r) => {
                        self.lost = 0;
                        self.previous = Some(r);
                        if r.area_ratio >= cfg.area_deposit {
                            self.peak_area = self.peak_area.max(r.area_ratio);
                            let start = *self.aligning_since.get_or_insert(now);
                            if now.saturating_duration_since(start) >= Duration::from_secs(2) {
                                self.start();
                                self.prior_done = true;
                                motor.brake();
                                return BucketOutcome::Busy;
                            }
                            let align_off = r.cx - center;
                            let dead = near_align_dead_zone(cfg, r.w);
                            if align_off.abs() > dead {
                                self.confirm = 0;
                                let turn_spd = near_align_turn_speed(cfg, align_off.abs(), width);
                                let turn = align_off.signum() * turn_polarity() * turn_spd;
                                motor.drive(turn, -turn);
                                return BucketOutcome::Busy;
                            }
                            motor.brake();
                            if hybrid && !self.near_hsv_locked {
                                // Still waiting for near-field HSV handoff while centered;
                                // guarded by `aligning_since` above so it can never livelock.
                                self.confirm = 0;
                                return BucketOutcome::Busy;
                            }
                            self.confirm += 1;
                            let needed = if cfg.instant_brake_confirm {
                                1
                            } else {
                                cfg.confirm_frames.max(2)
                            };
                            if self.confirm < needed {
                                return BucketOutcome::Busy;
                            }
                            self.phase = BucketPhase::Braking {
                                started: now,
                                until: now + Duration::from_millis(cfg.brake_ms),
                            };
                            motor.brake();
                            eprintln!(
                                "[bucket] area={:.3} -> brake {}ms",
                                r.area_ratio, cfg.brake_ms
                            );
                        } else {
                            self.confirm = 0;
                            self.aligning_since = None;
                            self.drive_approach(motor, r, r.cx - center, width / 2, cfg, feedback);
                        }
                    }
                }
                BucketOutcome::Busy
            }
        }
    }
}

fn near_align_dead_zone(cfg: &config::BucketConfig, blob_w: i32) -> i32 {
    if cfg.adaptive_dead_zone {
        cfg.center_dead_zone.max((blob_w / 14).min(45))
    } else {
        cfg.center_dead_zone
    }
}

fn near_align_turn_speed(cfg: &config::BucketConfig, abs_offset: i32, width: i32) -> i32 {
    if cfg.adaptive_dead_zone {
        let quarter = (width / 4).max(1) as f32;
        let scaled = (abs_offset as f32 / quarter * cfg.search_speed as f32).round() as i32;
        scaled.clamp(MIN_MOVING_SPEED, cfg.search_speed.max(MIN_MOVING_SPEED))
    } else {
        cfg.search_speed
    }
}

#[cfg(test)]
mod tests {
    fn hybrid_cfg() -> config::BucketConfig {
        config::BucketConfig {
            vision_mode: config::BucketVisionMode::Hybrid,
            confirm_frames: 1,
            lost_frames: 0,
            ..Default::default()
        }
    }
    fn sample_box(area: f32) -> BucketResult {
        BucketResult {
            x: 0,
            y: 0,
            w: 640,
            h: 480,
            cx: 320,
            cy: 240,
            area_ratio: area,
        }
    }
    fn view(pixels: &[u8]) -> FrameView<'_> {
        FrameView {
            pixels,
            width: 640,
            height: 480,
            planar: PlanarFormat::I420,
        }
    }
    fn hybrid_tick(
        rig: &mut Rig,
        cfg: &config::BucketConfig,
        frame: &[u8],
        candidate: Option<BucketResult>,
        dual: bool,
    ) {
        rig.track.step_with_hybrid(
            view(frame),
            &mut rig.motor,
            &mut rig.arm,
            Instant::now(),
            &mut BucketVision::default(),
            cfg,
            dual,
            candidate,
            false,
            None,
        );
    }
    #[test]
    fn fast_return_rejoins_the_measured_curve_without_increasing_brake_budget() {
        let settings: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let base = settings.bucket;
        let reference = config::BucketConfig {
            approach_speed: 85,
            cruise_end_area: 0.13,
            ..base
        };
        for (speed, _, end, _) in crate::robot::p0::SPEED_TRIALS {
            let cfg = config::BucketConfig {
                approach_speed: speed,
                cruise_end_area: end,
                ..base
            };
            assert_eq!(return_curve(end, &cfg).0, speed as f32);
            assert_eq!(return_curve(0.23, &cfg), (70., 320.));
            assert_eq!(return_speed(0.1, 0, 320, None, &cfg), Some(46));
            let fast = Some(ApproachFeedback { speed: 605., stop_mm: 310. });
            assert_eq!(return_speed(0.08, 0, 320, fast, &cfg), Some(speed));
            let bias = cfg.max_bias;
            let outer = (speed + bias).min(100);
            assert_eq!(steer(&cfg, speed, 160, 320, 1), (outer, outer - 2 * bias));
            assert_eq!(steer(&cfg, speed, -160, 320, 1), (outer - 2 * bias, outer));
            assert_eq!(return_speed(0.30, 0, 320, fast, &cfg), None);
            let mut last = speed as f32;
            for i in 0..=1000 {
                let area = i as f32 / 1000.;
                let (cmd, budget) = return_curve(area, &cfg);
                let original = return_curve(area, &base);
                assert!(cmd <= last && cmd >= 20.);
                assert_eq!(budget, original.1);
                if speed > 85 && area >= 0.13 {
                    assert_eq!(cmd, return_curve(area, &reference).0);
                }
                if area >= 0.23 {
                    assert_eq!(cmd, original.0);
                }
                last = cmd;
            }
        }
    }

    #[test]
    fn calibrated_returns_use_the_same_far_command_and_brake_on_overspeed() {
        for profile in [
            include_str!("../profiles/06-p0.toml"),
            include_str!("../profiles/07-p1.toml"),
            include_str!("../profiles/08-p2.toml"),
        ] {
            let settings: config::Config = toml::from_str(profile).unwrap();
            let cfg = &settings.bucket;
            assert!(settings.assist() && cfg.predictive_approach);
            let cruising = Some(ApproachFeedback {
                speed: 495.,
                stop_mm: 214.,
            });
            let settled = Some(ApproachFeedback {
                speed: 30.,
                stop_mm: 4.,
            });
            let expected_far = return_curve(0.20, cfg).0.round() as i32;
            assert_eq!(return_speed(0.20, 0, 320, cruising, cfg), Some(expected_far));
            assert_eq!(return_speed(0.20, 150, 320, cruising, cfg), Some(46));
            assert_eq!(return_speed(0.35, 0, 320, cruising, cfg), None);
            assert_eq!(
                return_speed(0.2, 0, 320, None, cfg),
                Some(settings.chassis.chase_speed_mid)
            );
            assert_eq!(return_speed(0.5, 0, 320, None, cfg), Some(20));
            assert_eq!(return_speed(0.5, 0, 320, settled, cfg), Some(32));
            assert_eq!(return_speed(0.8, 0, 320, settled, cfg), Some(20));
            let mut last = cfg.approach_speed;
            for i in 0..90 {
                let speed = return_speed(i as f32 / 100., 0, 320, settled, cfg).unwrap();
                assert!((cfg.brake_speed..=last).contains(&speed));
                last = speed;
            }
        }
    }

    #[test]
    fn stale_wheels_or_frame_disable_fast_return() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/06-p0.toml")).unwrap();
        let t = Instant::now();
        let mut odom = crate::odometry::Odometry::default();
        odom.update_timed(0, 0, &cfg.chassis, cfg.motor.ppr, t);
        let now = t + Duration::from_millis(50);
        odom.update_timed(-500, 500, &cfg.chassis, cfg.motor.ppr, now);
        let fast = ApproachFeedback::fresh(&odom, now, 75, &cfg).unwrap();
        let slow = ApproachFeedback::fresh(&odom, now, 140, &cfg).unwrap();
        assert!(slow.stop_mm > fast.stop_mm && fast.stop_mm > 0.);
        assert!(ApproachFeedback::fresh(&odom, now, 171, &cfg).is_none());
        assert!(
            ApproachFeedback::fresh(&odom, now + Duration::from_millis(86), 75, &cfg).is_none()
        );
    }

    #[test]
    fn mapped_bucket_brakes_on_first_frame_and_resets_after_each_trip() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/08-p2.toml")).unwrap();
        config::with_test_config(cfg, || {
            let mut rig = Rig::new();
            let frame = no_bucket_frame();
            let tick = |rig: &mut Rig, area, speed, stop_mm| {
                rig.track.bind_frame_confirmed(Some(sample_box(area)), true);
                rig.track
                    .set_approach_feedback(Some(ApproachFeedback { speed, stop_mm }));
                hybrid_tick(rig, &cfg.bucket, &frame, None, false);
                rig.motor.last_sent_pwm()
            };
            rig.track.start();
            assert_eq!(tick(&mut rig, 0.6, 420., 162.), None);
            assert_eq!(rig.track.phase(), BucketPhase::Approaching);
            let near = tick(&mut rig, 0.81, 30., 4.).unwrap();
            assert_eq!(tick(&mut rig, 0.18, 30., 4.), Some(near));
            rig.track.start();
            assert!(tick(&mut rig, 0.18, 30., 4.).unwrap().0 > near.0);
        });
    }

    #[test]
    fn mapped_hsv_handoff_requires_fresh_confirmation_before_release() {
        let mut rig = Rig::new();
        let cfg = hybrid_cfg();
        let frame = bucket_frame();
        rig.track.phase = BucketPhase::Approaching;
        for _ in 0..2 {
            rig.track.bind_frame(Some(sample_box(0.99)));
            hybrid_tick(&mut rig, &cfg, &frame, None, true);
        }
        assert!(rig.track.near_hsv_locked);
        assert!(matches!(rig.track.phase(), BucketPhase::Braking { .. }));
        let now = Instant::now();
        rig.track.phase = BucketPhase::Braking {
            started: now,
            until: now,
        };
        rig.track.bind_frame(None);
        hybrid_tick(&mut rig, &cfg, &frame, None, true);
        assert!(matches!(rig.track.phase(), BucketPhase::Braking { .. }));
        rig.track.bind_frame(Some(sample_box(0.99)));
        hybrid_tick(&mut rig, &cfg, &frame, None, true);
        assert!(matches!(
            rig.track.phase(),
            BucketPhase::DepositRelease { .. }
        ));
        assert!(rig.track.mapped.is_none());
    }
    #[test]
    fn hybrid_verify_components_adds_yolo_buckets_missed_by_hsv_and_dedups() {
        let cfg = config::BucketConfig {
            yolo_color_verify: false,
            yolo_conf: 0.45,
            min_cy_frac: 0.2,
            ..hybrid_cfg()
        };
        let frame = bucket_frame();
        let view = view(&frame);
        let yolo_only = crate::detector::Detection {
            cls: 1,
            score: 0.85,
            bbox: crate::detector::Box2d {
                x: 420.,
                y: 260.,
                w: 80.,
                h: 90.,
            },
            ..Default::default()
        };
        // Case 1: HSV missed the bucket completely -> YOLO bucket is added.
        let mut results = Vec::new();
        verify_components(&mut results, view, &[yolo_only], None, &cfg);
        assert_eq!(results.len(), 1);
        assert_eq!(results[0].cx, 420);
        // Case 2: HSV already found an overlapping bucket -> deduplicated (still len 1).
        let hsv_match = BucketResult {
            x: 382,
            y: 215,
            w: 76,
            h: 88,
            cx: 420,
            cy: 259,
            area_ratio: 0.022,
        };
        let mut results = vec![hsv_match];
        verify_components(&mut results, view, &[yolo_only], None, &cfg);
        assert_eq!(results.len(), 1);
    }
    #[test]
    fn map_confirmed_bucket_handoff_enters_approaching_on_first_frame() {
        let mut rig = Rig::new();
        rig.track.start();
        let cfg = config::BucketConfig {
            confirm_frames: 3,
            fast_confirm_area: 0.0,
            ..hybrid_cfg()
        };
        let frame = bucket_frame();
        rig.track.bind_frame_confirmed(Some(sample_box(0.20)), true);
        hybrid_tick(&mut rig, &cfg, &frame, None, false);
        assert!(matches!(rig.track.phase(), BucketPhase::Approaching));
    }
    #[test]
    fn hybrid_find_ignores_red_distractor_and_locks_only_on_yolo_bucket() {
        let mut rig = Rig::new();
        rig.track.start();
        let cfg = config::BucketConfig {
            bucket_color: config::BucketColor::Red,
            ..hybrid_cfg()
        };
        let mut red = bucket_frame();
        let size = 640 * 480;
        red[..size].fill(76);
        red[size..size + size / 4].fill(85);
        red[size + size / 4..].fill(255);
        hybrid_tick(&mut rig, &cfg, &red, None, true);
        assert_eq!(rig.track.phase(), BucketPhase::Find);
        hybrid_tick(&mut rig, &cfg, &red, Some(sample_box(0.1)), true);
        assert_eq!(rig.track.phase(), BucketPhase::Approaching);
    }
    #[test]
    fn hybrid_handoff_latches_hsv_with_hysteresis_and_stops_needing_yolo() {
        let mut rig = Rig::new();
        let cfg = hybrid_cfg();
        rig.track.phase = BucketPhase::Approaching;
        for fraction in [0.56, 0.50, 0.54] {
            let frame = synthetic(
                640,
                480,
                PlanarFormat::I420,
                &[(0, 0, ((640.0 * fraction) as usize / 2) * 2, 480)],
            );
            hybrid_tick(&mut rig, &cfg, &frame, Some(sample_box(0.56)), true);
            assert!(rig.track.near_hsv_locked);
            assert!(!rig.track.needs_yolo(&cfg, true));
        }
        hybrid_tick(&mut rig, &cfg, &small_bucket_frame(), None, true);
        assert!(!rig.track.near_hsv_locked);
        assert_eq!(rig.track.phase(), BucketPhase::Approaching);
        assert!(rig.track.needs_yolo(&cfg, true));
    }
    #[test]
    fn hybrid_deposit_without_hsv_lock_aligns_and_expires_instead_of_livelocking() {
        let mut rig = Rig::new();
        let cfg = hybrid_cfg();
        let start = Instant::now();
        rig.track.phase = BucketPhase::Approaching;
        // YOLO reports area >= area_deposit on a frame with no target-color pixels (e.g. glare).
        let empty = no_bucket_frame();
        rig.track.step_with_hybrid(
            view(&empty),
            &mut rig.motor,
            &mut rig.arm,
            start,
            &mut BucketVision::default(),
            &cfg,
            true,
            Some(sample_box(0.95)),
            false,
            None,
        );
        assert_eq!(rig.track.phase(), BucketPhase::Approaching);
        assert!(!rig.track.near_hsv_locked);
        // After 2 s without HSV lock, the watchdog must escape back to Find instead of deadlocking.
        rig.track.step_with_hybrid(
            view(&empty),
            &mut rig.motor,
            &mut rig.arm,
            start + Duration::from_secs(2),
            &mut BucketVision::default(),
            &cfg,
            true,
            Some(sample_box(0.95)),
            false,
            None,
        );
        assert_eq!(rig.track.phase(), BucketPhase::Find);
    }
    #[test]
    fn hybrid_handoff_respects_anchor_width_and_one_third_drop_tolerance() {
        let mut rig = Rig::new();
        let cfg = hybrid_cfg();
        rig.track.phase = BucketPhase::Approaching;
        // Previous YOLO box was narrow (w=180) and off to the right (cx=500),
        // while ultra-close HSV fills [0..600] (cx=300, dx=200 <= 640/3=213, scale=3.3x).
        rig.track.previous = Some(BucketResult {
            x: 410,
            y: 120,
            w: 180,
            h: 240,
            cx: 500,
            cy: 240,
            area_ratio: 0.42,
        });
        let close = synthetic(640, 480, PlanarFormat::I420, &[(0, 0, 600, 480)]);
        hybrid_tick(&mut rig, &cfg, &close, None, true);
        assert!(rig.track.near_hsv_locked);
        assert_eq!(rig.track.phase(), BucketPhase::Approaching);
    }
    #[test]
    fn hybrid_ultra_close_yolo_drop_falls_back_to_hsv_without_losing_bucket() {
        let mut rig = Rig::new();
        let cfg = hybrid_cfg();
        rig.track.phase = BucketPhase::Approaching;
        rig.track.previous = Some(sample_box(0.42));
        hybrid_tick(&mut rig, &cfg, &bucket_frame(), None, true);
        assert!(rig.track.near_hsv_locked);
        assert_ne!(rig.track.phase(), BucketPhase::Find);
    }
    #[test]
    fn yolo_bbox_color_verify_rejects_wrong_color_bucket() {
        let region = sample_box(1.);
        let frame = bucket_frame();
        assert!(bbox_target_color_ratio(view(&frame), region, config::BucketColor::Blue) > 0.5);
        assert!(bbox_target_color_ratio(view(&frame), region, config::BucketColor::Red) < 0.12);
    }
    #[test]
    fn hybrid_degrades_to_hsv_when_single_class_model() {
        let cfg = hybrid_cfg();
        let mut rig = Rig::new();
        rig.track.start();
        assert!(!rig.track.needs_yolo(&cfg, false));
        hybrid_tick(&mut rig, &cfg, &bucket_frame(), None, false);
        assert_eq!(rig.track.phase(), BucketPhase::Approaching);
    }

    fn step_feedback(
        rig: &mut Rig,
        frame: &[u8],
        cfg: &config::BucketConfig,
        now: Instant,
        stopped: bool,
        theta: Option<f32>,
    ) {
        rig.track.step_with_feedback(
            FrameView {
                pixels: frame,
                width: 640,
                height: 480,
                planar: PlanarFormat::I420,
            },
            &mut rig.motor,
            &mut rig.arm,
            now,
            &mut BucketVision::default(),
            cfg,
            stopped,
            theta,
        );
    }
    #[test]
    fn p0_release_waits_for_stop_past_nominal_brake_or_aborts_without_opening() {
        let now = Instant::now();
        let full = bucket_frame();
        for profile in [
            include_str!("../profiles/06-p0.toml"),
            include_str!("../profiles/07-p1.toml"),
        ] {
            let cfg = toml::from_str::<config::Config>(profile).unwrap().bucket;
            for confirm in [true, false] {
                let mut rig = Rig::new();
                let braking = BucketPhase::Braking {
                    started: now,
                    until: now + Duration::from_millis(cfg.brake_ms),
                };
                rig.track.phase = braking;
                crate::commands::take();
                for elapsed in [99, 350, 355, 614, 756] {
                    rig.track.bind_frame(Some(sample_box(1.)));
                    step_feedback(
                        &mut rig,
                        &full,
                        &cfg,
                        now + Duration::from_millis(elapsed),
                        elapsed == 99,
                        None,
                    );
                    assert_eq!(rig.track.phase(), braking);
                    assert!(!rig.motor.is_commanding_motion());
                }
                let elapsed = if confirm {
                    800
                } else {
                    cfg.stop_confirm_timeout_ms
                };
                rig.track.bind_frame(Some(sample_box(1.)));
                let result = rig.track.step_with_feedback(
                    view(&full),
                    &mut rig.motor,
                    &mut rig.arm,
                    now + Duration::from_millis(elapsed),
                    &mut BucketVision::default(),
                    &cfg,
                    confirm,
                    None,
                );
                if confirm {
                    assert_eq!(result, BucketOutcome::Busy);
                    assert!(matches!(
                        rig.track.phase(),
                        BucketPhase::DepositRelease { .. }
                    ));
                } else {
                    assert_eq!(result, BucketOutcome::StopUnconfirmed);
                    assert_eq!(rig.track.phase(), braking);
                    assert!(crate::commands::take()
                        .iter()
                        .all(|event| !matches!(event, crate::commands::Event::Servo(_))));
                }
            }
        }
    }

    #[test]
    fn bucket_braking_instant_stop_respects_min_brake_ms_and_ready() {
        let now = Instant::now();
        let cfg = config::BucketConfig {
            instant_stop_release: true,
            min_brake_ms: 60,
            ..Default::default()
        };
        let full = bucket_frame();
        let missing = no_bucket_frame();
        let mut rig = Rig::new();
        rig.track.phase = BucketPhase::Braking {
            started: now,
            until: now + Duration::from_millis(350),
        };
        for (delta, stopped, frame, released) in [
            (59, true, &full, false),
            (60, false, &full, false),
            (70, true, &missing, false),
            (80, true, &full, true),
        ] {
            step_feedback(
                &mut rig,
                frame,
                &cfg,
                now + Duration::from_millis(delta),
                stopped,
                None,
            );
            assert_eq!(
                matches!(rig.track.phase(), BucketPhase::DepositRelease { .. }),
                released
            );
        }
    }
    #[test]
    fn bucket_prior_fast_turn_handles_pi_wrap_and_decelerates() {
        use crate::commands::{take, Event};
        let cfg = config::BucketConfig {
            prior_turn_deg: 90.,
            prior_decel_deg: 30.,
            prior_turn_speed: 55,
            search_speed: 30,
            confirm_frames: 1,
            lost_frames: 0,
            ..Default::default()
        };
        let now = Instant::now();
        let mut rig = Rig::new();
        rig.track.start();
        assert_eq!(rig.track.find_speed(&cfg, None), 30);
        assert_eq!(rig.track.find_speed(&cfg, Some(175f32.to_radians())), 55);
        assert_eq!(rig.track.find_speed(&cfg, Some((-175f32).to_radians())), 55);
        assert!((rig.track.find_turned_rad.to_degrees() - 10.).abs() < 0.01);
        assert_eq!(rig.track.find_speed(&cfg, Some((-120f32).to_radians())), 30);
        // Losing pose mid fast-turn must permanently fall back to slow search.
        rig.track.start();
        assert_eq!(rig.track.find_speed(&cfg, Some(0.)), 55);
        assert_eq!(rig.track.find_speed(&cfg, None), 30);
        assert!(rig.track.prior_done);
        assert_eq!(rig.track.find_speed(&cfg, Some(0.1)), 30);
        rig.track.start();
        take();
        step_feedback(&mut rig, &small_bucket_frame(), &cfg, now, false, Some(0.));
        assert!(take()
            .iter()
            .any(|event| matches!(event, Event::Motor(0x12, _))));
        assert!(rig.track.prior_done);
        step_feedback(&mut rig, &no_bucket_frame(), &cfg, now, false, Some(0.));
        assert_eq!(rig.track.phase(), BucketPhase::Find);
        assert_eq!(rig.track.find_speed(&cfg, Some(0.)), 30);
        rig.track.abort();
        assert!(!rig.track.prior_done && rig.track.last_find_theta.is_none());
    }
    #[test]
    fn prior_speed_stays_above_static_friction_and_below_cap() {
        let mut cfg = config::BucketConfig {
            search_speed: 5,
            prior_turn_deg: 180.,
            prior_turn_speed: 100,
            ..Default::default()
        };
        let mut track = BucketTrack::default();
        assert_eq!(track.find_speed(&cfg, None), 20);
        assert_eq!(track.find_speed(&cfg, Some(0.)), 75);
        cfg.search_speed = 0;
        assert_eq!(track.find_speed(&cfg, None), 0);
    }
    use super::*;
    use crate::arm::Arm;
    use crate::motor::Motor;

    const W: i32 = 640;
    const H: i32 = 480;

    /// BT.601 正向（测试侧），与 `yuv_to_rgb` 的定点逆变换配对使用。
    fn rgb_to_yuv601(r: u8, g: u8, b: u8) -> (u8, u8, u8) {
        let (r, g, b) = (r as f32, g as f32, b as f32);
        let y = 0.299 * r + 0.587 * g + 0.114 * b;
        let cb = 128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b;
        let cr = 128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b;
        (
            y.round().clamp(0.0, 255.0) as u8,
            cb.round().clamp(0.0, 255.0) as u8,
            cr.round().clamp(0.0, 255.0) as u8,
        )
    }

    /// 测试用的"桶"颜色：纯蓝（H=240，落在 blue 窗正中）。
    /// 换目标色时改这里和 `color_preset` 的预设表，其余测试跟着走。
    const TEST_BUCKET_RGB: (u8, u8, u8) = (0, 0, 255);

    /// 造一帧平面 YUV：灰底 + 若干纯目标色矩形（全分辨率坐标，必须偶数对齐，
    /// 这样每个色度采样点覆盖的亮度块要么全是目标色要么全灰，边界不含糊）。
    fn synthetic(
        w: usize,
        h: usize,
        planar: PlanarFormat,
        rects: &[(usize, usize, usize, usize)],
    ) -> Vec<u8> {
        synthetic_rgb(w, h, planar, rects, TEST_BUCKET_RGB)
    }

    fn synthetic_rgb(
        w: usize,
        h: usize,
        planar: PlanarFormat,
        rects: &[(usize, usize, usize, usize)],
        rgb: (u8, u8, u8),
    ) -> Vec<u8> {
        let y_size = w * h;
        let c_size = match planar {
            PlanarFormat::I420 => w * h / 4,
            PlanarFormat::I422 => w * h / 2,
        };
        let mut f = vec![128u8; y_size + c_size * 2];
        let (ry, ru, rv) = rgb_to_yuv601(rgb.0, rgb.1, rgb.2);
        for &(x, y, rw, rh) in rects {
            assert!(
                x % 2 == 0 && y % 2 == 0 && rw % 2 == 0 && rh % 2 == 0,
                "测试矩形必须偶数对齐"
            );
            assert!(
                x + rw <= w && y + rh <= h,
                "测试矩形越界:{x},{y},{rw},{rh} 不在 {w}×{h} 内"
            );
            for row in y..y + rh {
                f[row * w + x..row * w + x + rw].fill(ry);
            }
            let cw = w / 2;
            let (v_off, row_scale) = match planar {
                PlanarFormat::I420 => (y_size + c_size, 2usize),
                PlanarFormat::I422 => (y_size + c_size, 1usize),
            };
            for row in y..y + rh {
                if row_scale == 2 && row % 2 != 0 {
                    continue;
                }
                let crow = row / row_scale;
                for col in (x..x + rw).step_by(2) {
                    let idx = crow * cw + col / 2;
                    f[y_size + idx] = ru;
                    f[v_off + idx] = rv;
                }
            }
        }
        f
    }

    #[test]
    fn p2_small_red_buckets_map_on_opposite_sides_only_after_confirmation() {
        use crate::detector::Box2d;
        use crate::frame_feed::Stamp;
        use crate::geometry::{Kind, Point};
        use crate::navigation::{Sightings, Spatial};
        let mut cfg: config::Config = toml::from_str(include_str!("../profiles/08-p2.toml")).unwrap();
        cfg.race_recovery = true;
        // Two 40x40 silhouettes with 400 and 448 red pixels after glare,
        // plus a solid 360-pixel distractor. Both feet are near the horizon.
        let pixels = synthetic_rgb(640, 360, PlanarFormat::I422, &[
            (200, 150, 40, 6), (200, 156, 4, 34), (204, 156, 2, 12),
            (416, 150, 40, 8), (416, 158, 4, 32), (300, 160, 18, 20),
        ], (240, 10, 10));
        let frame = FrameView { pixels: &pixels, width: 640, height: 360, planar: PlanarFormat::I422 };
        let mut vision = BucketVision::default();
        let mut buckets = Vec::new();
        vision.detect_all(frame, &cfg.bucket, &mut buckets);
        assert!(buckets.is_empty());
        cfg.bucket.min_area_fullres = 400;
        vision.detect_all(frame, &cfg.bucket, &mut buckets);
        assert_eq!(buckets.len(), 2);
        let mut spatial = Spatial::default();
        let t = Instant::now();
        spatial.encoder((0, 0), t, false, &cfg);
        spatial.encoder((0, 0), t + Duration::from_millis(50), false, &cfg);
        for sequence in 1..=3 {
            let now = t + Duration::from_millis(50 * (sequence + 1));
            spatial.encoder((0, 0), now, false, &cfg);
            spatial.observe(Sightings {
                stamp: Stamp { sequence, requested: now, delivered: now },
                frame, balls: None, buckets: Some(&buckets), ball_conf: 0.5, carrying: true,
            }, now, &cfg);
            let landmarks: Vec<_> = spatial.world.objects()
                .filter(|it| it.kind == Kind::Bucket && it.eligible(now, &cfg)).collect();
            if sequence < 3 {
                assert!(landmarks.is_empty());
            } else {
                assert_eq!(landmarks.len(), 2);
                assert!(landmarks[0].position.left * landmarks[1].position.left < 0.);
                for it in landmarks {
                    assert!((3900.0..=4200.).contains(&it.position.distance(Point::default())));
                    assert!(it.confidence < 0.8);
                }
            }
        }
        let b = buckets[0].bounds();
        for bad in [Box2d { x: 18., ..b }, Box2d { y: 92., ..b }, Box2d { w: 20., ..b }] {
            assert!(cfg.camera.p2_bucket(bad, 640, 360, 0.95).is_none());
        }
    }

    // ── 颜色判据 ──────────────────────────────────────────────────────────

    #[test]
    fn near_side_blob_turns_without_releasing_and_expires() {
        use crate::commands::{take, Event};
        let mut rig = Rig::new();
        let start = Instant::now();
        rig.track.start();
        let centered = small_bucket_frame();
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&centered, start);
        }
        let side = synthetic(640, 480, PlanarFormat::I420, &[(0, 0, 592, 480)]);
        take();
        rig.step(&side, start);
        assert!(matches!(rig.track.phase(), BucketPhase::Approaching));
        let events = take();
        assert_eq!(events.len(), 2);
        let wheels: Vec<_> = events
            .iter()
            .filter_map(|e| {
                if let Event::Motor(0x10, p) = e {
                    Some(i16::from_be_bytes([p[1], p[2]]))
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(wheels.len(), 2);
        assert!(wheels[0] * wheels[1] < 0);
        rig.step(&side, start + Duration::from_secs(2));
        assert_eq!(rig.track.phase(), BucketPhase::Find);
    }
    #[test]
    fn near_frames_must_be_consecutive_and_release_follows_stop() {
        use crate::commands::{take, Event};
        let mut rig = Rig::new();
        let now = Instant::now();
        rig.track.start();
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&small_bucket_frame(), now);
        }
        let near = bucket_frame();
        rig.step(&near, now);
        rig.step(&no_bucket_frame(), now);
        for _ in 1..BUCKET_CONFIRM_CNT {
            rig.step(&near, now);
            assert_eq!(rig.track.phase(), BucketPhase::Approaching);
        }
        rig.step(&near, now);
        let BucketPhase::Braking { until, .. } = rig.track.phase() else {
            panic!()
        };
        take();
        for _ in 0..2 {
            rig.step(&no_bucket_frame(), until);
            assert!(matches!(rig.track.phase(), BucketPhase::Braking { .. }));
        }
        rig.step(&no_bucket_frame(), until);
        assert_eq!(rig.track.phase(), BucketPhase::Approaching);
        assert!(take().iter().all(|e| matches!(e, Event::Motor(0x12, _))));
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&near, until);
        }
        let BucketPhase::Braking { until, .. } = rig.track.phase() else {
            panic!()
        };
        take();
        rig.step(&near, until);
        assert!(
            matches!(take().as_slice(),[Event::Motor(0x11,left), Event::Motor(0x11,right),Event::Servo(cmd)] if left==&[0] && right==&[1] && cmd.starts_with("#002P"))
        );
    }

    #[test]
    fn converts_rgb_to_hsv_like_the_reference() {
        assert_eq!(rgb2hsv(255, 0, 0), (0, 255, 255), "纯红:H=0");
        assert_eq!(rgb2hsv(0, 255, 0), (120, 255, 255), "纯绿:H=120");
        assert_eq!(rgb2hsv(0, 0, 255), (240, 255, 255), "纯蓝:H=240");
        // 灰色:delta=0,S=0。
        assert_eq!(rgb2hsv(100, 100, 100), (0, 0, 100));
        // G<B 的红(品红一侧):靠取模 + `+360` 回绕落到 300~360。
        let (h, s, v) = rgb2hsv(200, 50, 150);
        assert!((300..360).contains(&h), "期望落在回绕段,实得 H={h}");
        assert!(s > 0 && v == 200);
    }

    /// 蓝窗边界必须是闭的，且不许把色相环上的邻居放进来。
    #[test]
    fn blue_window_boundaries_match() {
        // 窗口 [200, 260]，门槛 S≥80、V≥50。
        let blue = color_preset(config::BucketColor::Blue);
        assert!(blue.matches(blue.hue_min, 80, 50), "闭区间左端");
        assert!(blue.matches(blue.hue_max, 80, 50), "闭区间右端");
        assert!(!blue.matches(blue.hue_min - 1, 255, 255), "左端外一点");
        assert!(!blue.matches(blue.hue_max + 1, 255, 255), "右端外一点");
        assert!(!blue.matches(240, 79, 255), "S 差一点");
        assert!(!blue.matches(240, 255, 49), "V 差一点");
        // 色相环上的非蓝邻居一个都不许漏进来。青(180)是左边界最近的那个。
        for h in [0, 60, 120, 180, 190, 270, 300, 340] {
            assert!(!blue.matches(h, 255, 255), "H={h} 不该被判成桶");
        }
    }

    /// 红窗横跨 0/360 接缝，必须写成回绕形式:直窗口 `[340,20]` 会一个字都匹配不上。
    #[test]
    fn red_window_wraps_across_the_hue_seam() {
        let red = color_preset(config::BucketColor::Red);
        assert!(red.wrap);
        for h in [340, 350, 359, 0, 10, 20] {
            assert!(red.matches(h, 255, 255), "红窗该收下 H={h}");
        }
        for h in [30, 60, 120, 200, 240, 300, 330] {
            assert!(!red.matches(h, 255, 255), "红窗不该收 H={h}");
        }
    }

    /// 无论选哪个颜色，网球（黄绿 H≈55~70）都不许被判成桶 —— 否则追桶循环会把
    /// 手里夹着的那颗球当成目标。
    #[test]
    fn no_preset_takes_the_tennis_ball_for_a_bucket() {
        for color in [
            config::BucketColor::Blue,
            config::BucketColor::Red,
            config::BucketColor::Green,
        ] {
            let preset = color_preset(color);
            for h in 50..=75 {
                assert!(
                    !preset.matches(h, 255, 255),
                    "{} 把网球 H={h} 当桶了",
                    preset.name
                );
            }
        }
    }

    /// 早退只能让进算更快，不许挡住真正的目标色。
    #[test]
    fn chroma_guard_never_hides_the_target_colour() {
        let blue = color_preset(config::BucketColor::Blue);
        let (_, u, _) = rgb_to_yuv601(0, 90, 170);
        assert!(!blue.guard.excludes(u, 128), "深蓝桶被 U 早退挡掉了");
        let red = color_preset(config::BucketColor::Red);
        let (_, _, v) = rgb_to_yuv601(200, 30, 30);
        assert!(!red.guard.excludes(128, v), "红桶被 V 早退挡掉了");
        // 绿色没有单平面判据，任何色度值都不许早退。
        let green = color_preset(config::BucketColor::Green);
        assert!(!green.guard.excludes(255, 255));
    }

    /// 窗口必须盖住**真实的蓝**，不是只盖住"纯蓝"。这个约定下 R=0 时
    /// `H = 60×(4 - G/B)`，蓝里带绿就往下漂 —— 顺手把这块盯住，
    /// 免得以后有人把窗口"对称地"调回 240±20。
    #[test]
    fn hue_window_covers_realistic_blue_objects() {
        // 几种真实蓝物体在该 RGB 下的色相(见 rgb2hsv 的算法)。
        let realistic_blues = [
            ((0u8, 0u8, 255u8), 240), // 理想纯蓝
            ((0, 90, 170), 208),      // 常见深蓝塑料桶
            ((0, 60, 120), 210),      // 更暗的蓝
            ((30, 80, 200), 222),     // 标准中蓝
            ((100, 160, 220), 210),   // 浅蓝/天蓝
            ((80, 60, 200), 248),     // 偏紫的蓝
            ((20, 35, 90), 227),      // 藏青
        ];
        for ((r, g, b), expect) in realistic_blues {
            let (h, s, v) = rgb2hsv(r, g, b);
            assert_eq!(h, expect, "({r},{g},{b}) 的色相遇算计有变");
            assert!(
                color_preset(config::BucketColor::Blue).matches(h, s, v),
                "({r},{g},{b}) H={h} 应被判成蓝"
            );
        }
    }

    #[test]
    fn converts_yuv_back_to_rgb() {
        let (r, g, b) = yuv_to_rgb(76, 85, 255);
        assert!(
            r > 240 && g < 20 && b < 20,
            "纯红应还原成红,实得 {r},{g},{b}"
        );
        let (r, g, b) = yuv_to_rgb(128, 128, 128);
        assert!(
            (r as i32 - 128).abs() <= 2
                && (g as i32 - 128).abs() <= 2
                && (b as i32 - 128).abs() <= 2,
            "灰应还原成灰,实得 {r},{g},{b}"
        );
    }

    // ── 检测器 ────────────────────────────────────────────────────────────

    #[test]
    fn finds_a_blue_rect_and_reports_full_resolution_coords() {
        let frame = synthetic(640, 480, PlanarFormat::I420, &[(200, 150, 200, 160)]);
        let r = detect_bucket(&frame, W, H, PlanarFormat::I420, BUCKET_MIN_AREA_FULLRES)
            .expect("应找到蓝块");
        // 面积比与全分辨率口径一致:200*160 / (640*480)
        let expect = (200.0 * 160.0) / (640.0 * 480.0);
        assert!(
            (r.area_ratio - expect).abs() < 1e-4,
            "实得 {}",
            r.area_ratio
        );
        // 坐标必须换算回全分辨率,否则死区 15px / 半宽 320 这些常数全错。
        assert_eq!((r.x, r.w), (200, 200));
        assert_eq!((r.y, r.h), (150, 160));
        assert_eq!((r.cx, r.cy), (300, 230));
    }

    #[test]
    fn same_rect_gives_same_ratio_in_i422() {
        // 大核回退路径是 I422。采样率不同(2×1 vs 2×2),但面积比是尺度无关的,
        // 所以 0.90/0.70 这些阈值在两个格式下通用。
        let i420 = synthetic(640, 480, PlanarFormat::I420, &[(200, 150, 200, 160)]);
        let i422 = synthetic(640, 480, PlanarFormat::I422, &[(200, 150, 200, 160)]);
        let a = detect_bucket(&i420, W, H, PlanarFormat::I420, BUCKET_MIN_AREA_FULLRES).unwrap();
        let b = detect_bucket(&i422, W, H, PlanarFormat::I422, BUCKET_MIN_AREA_FULLRES).unwrap();
        assert!((a.area_ratio - b.area_ratio).abs() < 1e-4);
        assert_eq!((a.cx, a.cy), (b.cx, b.cy));
        assert_eq!((a.x, a.y, a.w, a.h), (b.x, b.y, b.w, b.h));
    }

    #[test]
    fn picks_the_largest_blob() {
        let frame = synthetic(
            640,
            480,
            PlanarFormat::I420,
            &[(0, 0, 100, 100), (400, 260, 200, 200)],
        );
        let r = detect_bucket(&frame, W, H, PlanarFormat::I420, BUCKET_MIN_AREA_FULLRES).unwrap();
        assert_eq!(r.cx, 500, "应取大的那块(400..600)");
        assert_eq!(r.w, 200);
    }

    #[test]
    fn connectivity_is_four_connected() {
        // 对角相接 → 两块;边相接 → 一块。色度采样点是 2×2 全分辨率像素,
        // 所以色度上相邻 = 全分辨率上隔 2 像素。
        let diag = synthetic(
            640,
            480,
            PlanarFormat::I420,
            &[(20, 20, 2, 2), (22, 22, 2, 2)],
        );
        let r = detect_bucket(&diag, W, H, PlanarFormat::I420, 1).unwrap();
        assert_eq!(r.area_ratio, 1.0 / (320.0 * 240.0), "只应命中一个采样点");
        // 直接打 find_boxes 看连通域个数更直接。
        let layout = ChromaLayout::for_format(PlanarFormat::I420, W, H);
        assert_eq!(
            find_boxes(
                &{
                    let mut mask = Vec::new();
                    build_color_mask(&diag, W, &layout, &mut mask);
                    mask
                },
                layout.cw,
                layout.ch,
                1
            )
            .len(),
            2
        );

        let edge = synthetic(
            640,
            480,
            PlanarFormat::I420,
            &[(20, 20, 2, 2), (22, 20, 2, 2)],
        );
        assert_eq!(
            find_boxes(
                &{
                    let mut mask = Vec::new();
                    build_color_mask(&edge, W, &layout, &mut mask);
                    mask
                },
                layout.cw,
                layout.ch,
                1
            )
            .len(),
            1
        );
    }

    #[test]
    fn min_area_scales_with_the_chroma_grid() {
        // 1000 全分辨率像素 → 250 个色度采样点。
        let small = synthetic(640, 480, PlanarFormat::I420, &[(100, 100, 30, 30)]); // 900px → 225 采样
        assert!(detect_bucket(&small, W, H, PlanarFormat::I420, BUCKET_MIN_AREA_FULLRES).is_none());
        let big = synthetic(640, 480, PlanarFormat::I420, &[(100, 100, 80, 50)]); // 4000px → 1000 采样
        assert!(detect_bucket(&big, W, H, PlanarFormat::I420, BUCKET_MIN_AREA_FULLRES).is_some());
    }

    #[test]
    fn rejects_short_and_gray_frames() {
        let short = vec![128u8; 1000];
        assert!(detect_bucket(&short, W, H, PlanarFormat::I420, 1).is_none());
        // 全灰:没有任何目标色。
        let gray = vec![128u8; 640 * 480 * 3 / 2];
        assert!(detect_bucket(&gray, W, H, PlanarFormat::I420, 1).is_none());
    }

    #[test]
    fn bucket_color_stats_reads_the_hue_off_a_full_blue_frame() {
        let blue = synthetic(640, 480, PlanarFormat::I420, &[(0, 0, 640, 480)]);
        let (h, s, v, n) =
            bucket_color_stats(&blue, W, H, PlanarFormat::I420).expect("应有有色像素");
        // 纯蓝经 YUV 往返后落在 239~240(定点往返有 ±1 的色相抖动),窗口正中。
        assert!((238..=241).contains(&h), "纯蓝 H≈240,实得 {h}");
        assert!(s >= 250 && v >= 250, "纯蓝应又饱和又亮,实得 S={s} V={v}");
        assert_eq!(n, 320 * 240, "整幅都是目标色,采样数应等于整个色度网格");
    }

    #[test]
    fn bucket_color_stats_ignores_gray() {
        // 全灰 S=0 —— 不该被当成"有色像素"报出来。
        let gray = vec![128u8; 640 * 480 * 3 / 2];
        assert!(bucket_color_stats(&gray, W, H, PlanarFormat::I420).is_none());
    }

    /// 这个才是标定场景:桶其实是橙的(H≈25),检测器看不见它(窗口是蓝 220~260),
    /// 但 `bucket_color_stats` 要能把"它其实是 25 号色"报出来 —— 这就是不开整车
    /// 也能发现"颜色搞错了 / 阈值该挪"的依据。
    #[test]
    fn bucket_color_stats_reports_a_hue_that_detection_rejects() {
        let (oy, ou, ov) = rgb_to_yuv601(255, 106, 0);
        let mut frame = vec![128u8; 640 * 480 * 3 / 2];
        let (w, h) = (640usize, 480usize);
        frame[..w * h].fill(oy);
        for i in 0..(w / 2) * (h / 2) {
            frame[w * h + i] = ou;
            frame[w * h + w * h / 4 + i] = ov;
        }

        assert!(
            detect_bucket(&frame, W, H, PlanarFormat::I420, 1).is_none(),
            "H≈25 落在蓝窗之外,检测器应该看不见"
        );
        let (h, s, v, n) =
            bucket_color_stats(&frame, W, H, PlanarFormat::I420).expect("标定应看得见");
        assert!((20..30).contains(&h), "应报出真实色相约 25,实得 H={h}");
        assert!(s >= 80 && v >= 50);
        assert_eq!(n, 320 * 240);
    }

    /// 暴力 flood fill,用来对拍并查集那份实现。
    fn brute_boxes(mask: &[u8], cw: usize, ch: usize) -> Vec<BucketBox> {
        let mut seen = vec![false; cw * ch];
        let mut out = Vec::new();
        for start in 0..cw * ch {
            if mask[start] == 0 || seen[start] {
                continue;
            }
            seen[start] = true;
            let mut stack = vec![start];
            let (mut x0, mut y0, mut x1, mut y1, mut area) =
                (cw as i32, ch as i32, -1i32, -1i32, 0i32);
            while let Some(i) = stack.pop() {
                let (x, y) = ((i % cw) as i32, (i / cw) as i32);
                area += 1;
                x0 = x0.min(x);
                y0 = y0.min(y);
                x1 = x1.max(x);
                y1 = y1.max(y);
                if x > 0 && mask[i - 1] != 0 && !seen[i - 1] {
                    seen[i - 1] = true;
                    stack.push(i - 1);
                }
                if (x as usize) + 1 < cw && mask[i + 1] != 0 && !seen[i + 1] {
                    seen[i + 1] = true;
                    stack.push(i + 1);
                }
                if y > 0 && mask[i - cw] != 0 && !seen[i - cw] {
                    seen[i - cw] = true;
                    stack.push(i - cw);
                }
                if (y as usize) + 1 < ch && mask[i + cw] != 0 && !seen[i + cw] {
                    seen[i + cw] = true;
                    stack.push(i + cw);
                }
            }
            out.push(BucketBox {
                x: x0,
                y: y0,
                w: x1 - x0 + 1,
                h: y1 - y0 + 1,
                area,
            });
        }
        out
    }

    #[test]
    fn union_find_matches_brute_force_on_random_masks() {
        // 并查集那两遍扫描是整份移植里最容易写错的地方,用随机掩膜对拍。
        let (cw, ch) = (37usize, 29usize);
        let mut seed = 0x1234_5678u32;
        for round in 0..200 {
            let mut mask = vec![0u8; cw * ch];
            for m in mask.iter_mut() {
                seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
                *m = ((seed >> 16) & 1) as u8;
            }
            let mut got = find_boxes(&mask, cw as i32, ch as i32, 1);
            let mut want = brute_boxes(&mask, cw, ch);
            got.sort_by_key(|b| (b.y, b.x, b.w, b.h, b.area));
            want.sort_by_key(|b| (b.y, b.x, b.w, b.h, b.area));
            assert_eq!(got, want, "第 {round} 轮掩膜:连通域不一致");
        }
    }

    // ── 趋近控制 ──────────────────────────────────────────────────────────

    #[test]
    fn approach_holds_a_dead_zone_and_clamps_the_bias() {
        let half = W / 2; // 320
                          // 死区内不动舵:off = cx - 320
        assert_eq!(bucket_approach_command(0.1, half, half, 1), (25, 25));
        assert_eq!(bucket_approach_command(0.1, half + 15, half, 1), (25, 25));
        // 出死区:比例转向
        assert_eq!(bucket_approach_command(0.1, half + 16, half, 1), (26, 24));
        // 偏到底:bias 夹在 ±8
        assert_eq!(bucket_approach_command(0.1, W, half, 1), (33, 17));
        assert_eq!(bucket_approach_command(0.1, 0, half, 1), (17, 33));
    }

    /// 两级趋近速度的护栏:低于"推得动整车"下限的取值被抬到下限,制动档不超过
    /// 趋近档 —— 否则制动区里车原地不动,面积不再涨,永远卡在 area_brake~area_deposit。
    #[test]
    fn approach_speeds_clamp_to_the_moving_threshold() {
        // 参考的制动档 5:抬到下限,但仍不高于趋近档。
        let mut cfg = config::BucketConfig {
            approach_speed: 25,
            brake_speed: 5,
            ..Default::default()
        };
        assert_eq!(approach_speeds(&cfg), (25, MIN_MOVING_SPEED));

        // 连趋近档都低于下限:两档一起抬到下限。
        cfg.approach_speed = 10;
        cfg.brake_speed = 22;
        assert_eq!(approach_speeds(&cfg), (MIN_MOVING_SPEED, MIN_MOVING_SPEED));

        // 制动档反而比趋近档快:压回趋近档(两级退化成一级,至少不会越靠近越快)。
        cfg.approach_speed = 30;
        cfg.brake_speed = 40;
        assert_eq!(approach_speeds(&cfg), (30, 30));

        // 默认值原样通过 —— 护栏不应悄悄改掉标定值。
        let d = config::BucketConfig::default();
        assert_eq!((d.approach_speed, d.brake_speed), approach_speeds(&d));
    }

    /// `[chassis] turn_reverse` 的极性只镜像差速修正，死区/幅值/速度档不变，
    /// 与追球/丢球搜索共用同一份接线补偿。
    #[test]
    fn approach_mirrors_only_the_bias_with_turn_polarity() {
        let half = W / 2; // 320
                          // 死区内：直行不受极性影响。
        assert_eq!(bucket_approach_command(0.1, half + 15, half, -1), (25, 25));
        // 出死区：两轮目标镜像，修正幅值不变。
        assert_eq!(bucket_approach_command(0.1, half + 16, half, -1), (24, 26));
        assert_eq!(bucket_approach_command(0.1, W, half, -1), (17, 33));
        assert_eq!(bucket_approach_command(0.1, 0, half, -1), (33, 17));
        // 制动区同样只镜像方向，不拆速度档。
        assert_eq!(
            bucket_approach_command(0.80, half + 160, half, -1),
            (14, 30)
        );
    }

    #[test]
    fn approach_creeps_once_in_the_brake_zone() {
        let half = W / 2;
        assert_eq!(bucket_approach_command(0.69, half, half, 1), (25, 25));
        assert_eq!(
            bucket_approach_command(0.70, half, half, 1),
            (22, 22),
            "进入制动区降到蠕行档"
        );
        assert_eq!(bucket_approach_command(0.90, half, half, 1), (22, 22));
        // 制动区 + 大偏差:仍是一个向前的小弧,不是原地转。
        // (参考的 spd=5 在这里会让内轮反转成 13/-3 —— 而两轮都低于能动下限,
        //  整车根本不动,正是"靠近桶就站住"的成因。)
        // bias 在 off=160 就顶到 ±8 了(20×160/320 = 10 → 夹到 8)。
        assert_eq!(bucket_approach_command(0.80, half + 100, half, 1), (28, 16));
        assert_eq!(bucket_approach_command(0.80, half + 160, half, 1), (30, 14));
        assert_eq!(
            bucket_approach_command(0.80, half + 160, half, 1),
            bucket_approach_command(0.80, W, half, 1)
        );
        // 关键不变量:制动力矩全给到偏差那一侧时,外侧轮仍在能动档以上 ——
        // 车会偏着走,但绝不死住。(内侧轮可能低于下限而拖住,那是允许的。)
        let (l, r) = bucket_approach_command(0.80, half + 160, half, 1);
        assert!(
            l.max(r) >= MIN_MOVING_SPEED,
            "两轮都低于能动下限 = 整车死住"
        );
    }

    // ── 状态机 ────────────────────────────────────────────────────────────

    fn bucket_frame() -> Vec<u8> {
        // 够大的一块目标色,面积比 ≈ 0.92 > BUCKET_AREA_DEPOSIT。
        synthetic(640, 480, PlanarFormat::I420, &[(0, 0, 620, 460)])
    }

    fn small_bucket_frame() -> Vec<u8> {
        // 面积比 ≈ 0.10,看得见但还很远。
        synthetic(640, 480, PlanarFormat::I420, &[(280, 200, 80, 80)])
    }

    fn no_bucket_frame() -> Vec<u8> {
        vec![128u8; 640 * 480 * 3 / 2]
    }

    struct Rig {
        track: BucketTrack,
        motor: Motor,
        arm: Arm,
    }

    impl Rig {
        fn new() -> Self {
            Self {
                track: BucketTrack::default(),
                motor: Motor::mock(),
                arm: Arm::mock(),
            }
        }

        fn step(&mut self, frame: &[u8], now: Instant) -> BucketOutcome {
            self.track.step(
                FrameView {
                    pixels: frame,
                    width: 640,
                    height: 480,
                    planar: PlanarFormat::I420,
                },
                &mut self.motor,
                &mut self.arm,
                now,
            )
        }
    }

    #[test]
    fn idle_until_started() {
        let mut rig = Rig::new();
        assert!(!rig.track.is_active());
        assert_eq!(
            rig.step(&bucket_frame(), Instant::now()),
            BucketOutcome::Finished
        );
        rig.track.start();
        assert!(rig.track.is_active());
        assert_eq!(rig.track.phase(), BucketPhase::Find);
    }

    #[test]
    fn find_needs_three_consecutive_sightings() {
        let mut rig = Rig::new();
        let now = Instant::now();
        rig.track.start();
        let frame = small_bucket_frame();

        rig.step(&frame, now);
        assert_eq!(rig.track.phase(), BucketPhase::Find, "1 帧不够");
        rig.step(&frame, now);
        assert_eq!(rig.track.phase(), BucketPhase::Find, "2 帧不够");
        rig.step(&frame, now);
        assert_eq!(rig.track.phase(), BucketPhase::Approaching, "第 3 帧才确认");

        // 中间丢一帧 → 计数清零,重新数 3 帧。
        let mut rig = Rig::new();
        rig.track.start();
        rig.step(&frame, now);
        rig.step(&no_bucket_frame(), now);
        assert_eq!(rig.track.confirm_count(), 0);
        rig.step(&frame, now);
        rig.step(&frame, now);
        assert_eq!(
            rig.track.phase(),
            BucketPhase::Find,
            "丢过一帧后要重新数满 3 帧"
        );
    }

    #[test]
    fn approach_holds_then_gives_up_after_the_lost_grace() {
        let mut rig = Rig::new();
        let now = Instant::now();
        rig.track.start();
        let frame = small_bucket_frame();
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&frame, now);
        }
        assert_eq!(rig.track.phase(), BucketPhase::Approaching);

        // 宽限期内:站住等,不回退。
        for _ in 0..BUCKET_LOST_FRAMES {
            rig.step(&no_bucket_frame(), now);
        }
        assert_eq!(
            rig.track.phase(),
            BucketPhase::Approaching,
            "10 帧内不该放弃"
        );
        // 第 11 帧 → 退回搜索。
        rig.step(&no_bucket_frame(), now);
        assert_eq!(rig.track.phase(), BucketPhase::Find);

        // 重新看到桶即清零丢失计数。
        let mut rig2 = Rig::new();
        rig2.track.start();
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig2.step(&frame, now);
        }
        rig2.step(&no_bucket_frame(), now);
        assert_eq!(rig2.track.lost_count(), 1);
        rig2.step(&frame, now);
        assert_eq!(rig2.track.lost_count(), 0);
    }

    #[test]
    fn deposit_sequence_advances_on_timestamps() {
        let mut rig = Rig::new();
        let now = Instant::now();
        rig.track.start();
        let frame = small_bucket_frame();
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&frame, now);
        }

        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&bucket_frame(), now);
        }
        let BucketPhase::Braking { until, .. } = rig.track.phase() else {
            panic!("期望 Braking,实得 {:?}", rig.track.phase());
        };
        assert_eq!(until - now, Duration::from_millis(BUCKET_BRAKE_MS));
        // 刹车期间不动地方。
        rig.step(&bucket_frame(), now + Duration::from_millis(1));
        assert!(matches!(rig.track.phase(), BucketPhase::Braking { .. }));

        // 刹完 → 松爪。
        let t1 = until;
        rig.step(&bucket_frame(), t1);
        let BucketPhase::DepositRelease { until: t2 } = rig.track.phase() else {
            panic!("期望 DepositRelease,实得 {:?}", rig.track.phase());
        };
        assert_eq!(t2 - t1, Duration::from_millis(BUCKET_DEPOSIT_MS));

        // 松爪等够 → 先保持举臂倒退离开桶沿，避免下爪卡住桶边。
        let _ = crate::commands::take();
        rig.step(&bucket_frame(), t2);
        let BucketPhase::Backoff { until: t3 } = rig.track.phase() else {
            panic!("期望 Backoff,实得 {:?}", rig.track.phase());
        };
        assert_eq!(t3 - t2, Duration::from_millis(BUCKET_DEPOSIT_BACKOFF_MS));
        assert!(
            !crate::commands::take()
                .iter()
                .any(|e| matches!(e, crate::commands::Event::Servo(_))),
            "arm must stay raised while backing away from the bucket rim"
        );
        // 倒退期间还没收工(控制权还在桶流程手里)。
        assert_eq!(
            rig.step(&bucket_frame(), t3 - Duration::from_millis(1)),
            BucketOutcome::Busy
        );

        // 倒退到位 → 才下放机械臂归位（DepositHome）。
        let _ = crate::commands::take();
        rig.step(&bucket_frame(), t3);
        let BucketPhase::DepositHome { until: t4 } = rig.track.phase() else {
            panic!("期望 DepositHome,实得 {:?}", rig.track.phase());
        };
        assert_eq!(t4 - t3, Duration::from_millis(BUCKET_HOME_MS));
        assert!(
            crate::commands::take()
                .iter()
                .any(|e| matches!(e, crate::commands::Event::Servo(_))),
            "arm.grab_pos() must be sent once backoff has cleared the bucket rim"
        );

        // 归位到点 → 收工,状态清干净。
        assert_eq!(rig.step(&bucket_frame(), t4), BucketOutcome::Finished);
        assert!(!rig.track.is_active());
        assert_eq!(rig.track.confirm_count(), 0);
        assert_eq!(rig.track.lost_count(), 0);
    }

    /// 倒退只是“放球尾部”的一段:`deposit_backoff_ms = 0` 时不排这一段、直接收工。
    #[test]
    fn deposit_backoff_phase_is_skipped_when_zero() {
        let now = Instant::now();
        assert_eq!(deposit_backoff_phase(0, now), None);
        assert_eq!(
            deposit_backoff_phase(300, now),
            Some(BucketPhase::Backoff {
                until: now + Duration::from_millis(300)
            })
        );
        // 缺省是真退,不是 0。
        assert!(config::BucketConfig::default().deposit_backoff_ms > 0);
    }

    #[test]
    fn deposit_runs_to_completion_after_the_bucket_leaves_view() {
        // 放球途中就算桶离开视野也必须走完,不能退回去搜索 —— 球已经在桶口了。
        let mut rig = Rig::new();
        let now = Instant::now();
        rig.track.start();
        let frame = small_bucket_frame();
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&frame, now);
        }
        for _ in 0..BUCKET_CONFIRM_CNT {
            rig.step(&bucket_frame(), now);
        }
        let BucketPhase::Braking { until, .. } = rig.track.phase() else {
            panic!("expected braking")
        };
        rig.step(&bucket_frame(), until);
        let mut t = until;
        while rig.track.is_active() {
            t += Duration::from_millis(50);
            rig.step(&no_bucket_frame(), t);
        }
        assert_eq!(rig.track.phase(), BucketPhase::Idle);
    }

    #[test]
    fn tri_state_lut_is_bit_exact_for_all_presets() {
        for color in [
            config::BucketColor::Blue,
            config::BucketColor::Red,
            config::BucketColor::Green,
        ] {
            let preset = color_preset(color);
            let lut = color_lut(color);
            let mut fast_hits = 0usize;
            let mut total = 0usize;
            // Sample every cell's corners and interior (step 3 across all 3 axes -> 85^3 = 614k points).
            for y in (0..=255u8).step_by(3) {
                for u in (0..=255u8).step_by(3) {
                    for v in (0..=255u8).step_by(3) {
                        total += 1;
                        let code = lut.lookup(y, u, v);
                        if code != 2 {
                            fast_hits += 1;
                        }
                        let got = matches_yuv_fast(y, u, v, lut, &preset);
                        let (r, g, b) = yuv_to_rgb(y, u, v);
                        let (h, s, val) = rgb2hsv(r, g, b);
                        let want = preset.matches(h, s, val);
                        assert_eq!(
                            got, want,
                            "LUT mismatch for {:?} at YUV=({y},{u},{v}) code={code}",
                            color
                        );
                    }
                }
            }
            assert!(
                fast_hits * 100 / total >= 75,
                "{:?} LUT fast-path ratio too low: {fast_hits}/{total}",
                color
            );
        }
    }

    #[test]
    fn geometric_filters_reject_high_and_sparse_distractors() {
        // High banner in top strip (y=10..50, cy=30/480 = 0.0625) + real bucket lower down.
        let frame = synthetic(
            640,
            480,
            PlanarFormat::I420,
            &[(100, 10, 400, 40), (240, 260, 120, 120)],
        );
        let mut vision = BucketVision::default();
        let mut cfg = config::BucketConfig {
            min_cy_frac: 0.25,
            ..Default::default()
        };
        let r = vision
            .detect_with_cfg(&frame, W, H, PlanarFormat::I420, 1000, None, &cfg)
            .expect("lower bucket should pass min_cy_frac");
        assert_eq!((r.x, r.y, r.w, r.h), (240, 260, 120, 120));

        // Thin hollow L-shape with low fill ratio (< 0.25) rejected by min_fill_ratio = 0.30.
        let l_shape = synthetic(
            640,
            480,
            PlanarFormat::I420,
            &[(200, 200, 100, 10), (200, 210, 10, 90)],
        );
        cfg.min_cy_frac = 0.0;
        cfg.min_fill_ratio = 0.30;
        assert!(vision
            .detect_with_cfg(&l_shape, W, H, PlanarFormat::I420, 100, None, &cfg)
            .is_none());
    }

    #[test]
    fn race_retreat_retry_keeps_arm_raised_and_restarts_only_the_backoff() {
        let cfg: config::Config = toml::from_str(include_str!("../profiles/08-p2.toml")).unwrap();
        let now = Instant::now();
        let mut track = BucketTrack {
            phase: BucketPhase::Backoff { until: now },
            exit_wheels: Some((-25, 0)),
            ..Default::default()
        };
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        let _ = crate::commands::take();
        for i in 0..4 {
            let retry = now + Duration::from_secs(i * 3);
            track.retry_exit(retry, &cfg.bucket);
            assert_eq!(track.step_timed_with_cfg(&mut motor, &mut arm, retry, &cfg.bucket, Some(35.)), BucketOutcome::Busy);
            assert!(track.is_in_backoff());
            assert!(motor.is_commanding_motion());
            motor.brake();
        }
        assert!(!crate::commands::take().iter().any(|e| matches!(e, crate::commands::Event::Servo(_))));
        assert_eq!(track.step_timed_with_cfg(&mut motor, &mut arm, now + Duration::from_secs(10), &cfg.bucket, Some(220.)), BucketOutcome::Finished);
        track.retry_exit(now + Duration::from_secs(11), &cfg.bucket);
        assert!(!track.is_active());
    }

    #[test]
    fn adaptive_deadzone_and_parallel_deposit_home_work() {
        let mut cfg = config::BucketConfig {
            adaptive_dead_zone: true,
            center_dead_zone: 15,
            search_speed: 32,
            ..Default::default()
        };
        assert_eq!(near_align_dead_zone(&cfg, 480), 34);
        assert_eq!(near_align_dead_zone(&cfg, 640), 45);
        assert_eq!(near_align_dead_zone(&cfg, 60), 15);
        assert_eq!(near_align_turn_speed(&cfg, 40, 640), MIN_MOVING_SPEED);
        assert_eq!(near_align_turn_speed(&cfg, 200, 640), 32);

        cfg.parallel_deposit_home = true;
        cfg.deposit_backoff_ms = 260;
        let now = Instant::now();
        let mut track = BucketTrack {
            phase: BucketPhase::DepositRelease { until: now },
            ..BucketTrack::default()
        };
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        let _ = crate::commands::take();
        track.step_timed_with_cfg(&mut motor, &mut arm, now, &cfg, None);
        assert!(
            matches!(track.phase(), BucketPhase::Backoff { until } if until - now == Duration::from_millis(260)),
            "DepositRelease must back off with arm raised before homing"
        );
        assert!(
            !crate::commands::take()
                .iter()
                .any(|e| matches!(e, crate::commands::Event::Servo(_))),
            "arm must not lower before backoff completes"
        );
        let outcome = track.step_timed_with_cfg(
            &mut motor,
            &mut arm,
            now + Duration::from_millis(260),
            &cfg,
            None,
        );
        assert_eq!(outcome, BucketOutcome::Finished);
        assert!(
            crate::commands::take()
                .iter()
                .any(|e| matches!(e, crate::commands::Event::Servo(_))),
            "parallel_deposit_home lowers arm and finishes right after backoff clears the rim"
        );
    }

    #[test]
    fn swar_chroma_guard_matches_scalar_for_all_byte_boundaries() {
        let add_mask = u64::from_ne_bytes([128 - 120; 8]);
        // All < 120 -> true
        assert!(swar_all_lt_limit(
            &[0, 10, 64, 118, 119, 119, 50, 119],
            0,
            add_mask
        ));
        // Any single lane at 120, 127, 128, 248, 255 -> false
        for lane in 0..8 {
            for bad in [120u8, 121, 127, 128, 200, 248, 255] {
                let mut buf = [119u8; 8];
                buf[lane] = bad;
                assert!(
                    !swar_all_lt_limit(&buf, 0, add_mask),
                    "lane={lane} bad={bad} must not skip"
                );
            }
        }
        // Check end-to-end fused detection matches mask-based detection on sparse + dense frames.
        let frame = synthetic(
            640,
            480,
            PlanarFormat::I420,
            &[(2, 4, 24, 18), (310, 220, 44, 36), (600, 440, 32, 28)],
        );
        let layout = ChromaLayout::for_format(PlanarFormat::I420, W, H);
        let mut mask = Vec::new();
        build_color_mask(&frame, W, &layout, &mut mask);
        let mut expected = find_boxes(&mask, layout.cw, layout.ch, 1);
        let mut comps = Components::default();
        detect_boxes_fused(
            &frame,
            W as usize,
            &layout,
            layout.ch,
            1,
            config::BucketColor::Blue,
            1,
            &mut comps,
        );
        expected.sort_by_key(|b| (b.y, b.x, b.w, b.h, b.area));
        comps.boxes.sort_by_key(|b| (b.y, b.x, b.w, b.h, b.area));
        assert_eq!(comps.boxes, expected);
    }

    #[test]
    fn fast_confirm_instant_brake_specular_fill_and_distance_backoff_work() {
        use crate::commands::{take, Event};
        let now = Instant::now();
        let cfg = config::BucketConfig {
            fast_confirm_area: 0.08,
            instant_brake_confirm: true,
            specular_hole_fill: true,
            deposit_backoff_ms: 500,
            deposit_backoff_dist_mm: 110.0,
            ..Default::default()
        };

        // 1. Find with fast_confirm_area -> 1 frame confirms & issues active brake (0x12).
        let mut track = BucketTrack::default();
        let (mut motor, mut arm) = (Motor::mock(), Arm::mock());
        let mut vision = BucketVision::default();
        track.start();
        let med_bucket = synthetic(640, 480, PlanarFormat::I420, &[(200, 140, 240, 200)]);
        take();
        track.step_with_vision_and_cfg(
            FrameView {
                pixels: &med_bucket,
                width: 640,
                height: 480,
                planar: PlanarFormat::I420,
            },
            &mut motor,
            &mut arm,
            now,
            &mut vision,
            &cfg,
        );
        assert_eq!(track.phase(), BucketPhase::Approaching);
        assert!(take().iter().any(|e| matches!(e, Event::Motor(0x12, _))));

        // 2. Specular hole fill: 640x480 blue frame with central 220x200 white glare hole
        // (raw area ~0.856 < 0.90, fill_ratio ~0.856 >= 0.65, bbox=1.0 -> boosted to 0.95 >= 0.90).
        let mut glare_frame = synthetic(640, 480, PlanarFormat::I420, &[(0, 0, 640, 480)]);
        for row in 140..340 {
            glare_frame[row * 640 + 210..row * 640 + 430].fill(255);
            if row % 2 == 0 {
                let crow = row / 2;
                for col in (210..430).step_by(2) {
                    let idx = crow * 320 + col / 2;
                    glare_frame[640 * 480 + idx] = 128;
                    glare_frame[640 * 480 + 320 * 240 + idx] = 128;
                }
            }
        }
        let mut no_fill_cfg = cfg;
        no_fill_cfg.specular_hole_fill = false;
        let raw = vision
            .detect_with_cfg(
                &glare_frame,
                640,
                480,
                PlanarFormat::I420,
                1000,
                None,
                &no_fill_cfg,
            )
            .unwrap();
        assert!(
            raw.area_ratio < 0.88,
            "raw area should dip under glare: {}",
            raw.area_ratio
        );
        let filled = vision
            .detect_with_cfg(&glare_frame, 640, 480, PlanarFormat::I420, 1000, None, &cfg)
            .unwrap();
        assert!(
            filled.area_ratio >= 0.94,
            "specular fill should recover close area: {}",
            filled.area_ratio
        );

        // 3. instant_brake_confirm jumps straight into Braking on 1 aligned frame.
        track.step_with_vision_and_cfg(
            FrameView {
                pixels: &glare_frame,
                width: 640,
                height: 480,
                planar: PlanarFormat::I420,
            },
            &mut motor,
            &mut arm,
            now,
            &mut vision,
            &cfg,
        );
        assert!(matches!(track.phase(), BucketPhase::Braking { .. }));

        // 4. Distance-terminated deposit backoff exits before timeout once backed_mm >= 110.
        track.phase = BucketPhase::Backoff {
            until: now + Duration::from_millis(500),
        };
        assert_eq!(
            track.step_timed_with_cfg(
                &mut motor,
                &mut arm,
                now + Duration::from_millis(50),
                &cfg,
                Some(60.0)
            ),
            BucketOutcome::Busy
        );
        // Early exit on backed_mm >= 110 transitions from Backoff -> DepositHome (arm lowers clear of rim).
        assert_eq!(
            track.step_timed_with_cfg(
                &mut motor,
                &mut arm,
                now + Duration::from_millis(100),
                &cfg,
                Some(115.0)
            ),
            BucketOutcome::Busy
        );
        assert!(matches!(track.phase(), BucketPhase::DepositHome { .. }));
        assert_eq!(
            track.step_timed_with_cfg(
                &mut motor,
                &mut arm,
                now + Duration::from_millis(100 + cfg.home_ms),
                &cfg,
                Some(115.0)
            ),
            BucketOutcome::Finished
        );
        assert_eq!(track.phase(), BucketPhase::Idle);
    }
}
