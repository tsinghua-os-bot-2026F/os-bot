# Workstream B 详细工程方案与修改路线（双类别去 P2 模型 + 远近混合追桶）

> 对应总纲：[round5_system_roadmap.md](./round5_system_roadmap.md) §2 Workstream B  
> 适用对象：`akars/` 运行时与模型训练/量化管线（SG2002 CV181x TPU + StarryOS / ChenLongOS）  
> 编写日期：2026-12-12  
> 核心目标：
> 1. **B-1（抗干扰升级）**：单模型双类别同步检测（`0 = tennis_ball`, `1 = bucket`）+ **远中 YOLO / 近端 SWAR+LUT 混合追桶**，彻底免疫线下决赛观众红/蓝衣物、横幅、反光地贴劫持；
> 2. **B-2（算力再降 2× + 实景精度拉满）**：去除占全网 **54.4% MACs** 的 `P2`（stride-4）超重检测头，基于真实赛场 200–400 张采集图微调标准 `P3/P4/P5` 轻量化 YOLOv8n，并扩充至 **100+ 张实景帧 INT8 校准**，将 `384×224` 算力从 `0.953 GMACs` 降至 **`~0.43 GMACs`**（板端 TPU 前向 `~5–7 ms`），`320×192` 降至 **`~0.30 GMACs`**（`~4–5 ms`）。

---

## 1. 全局架构与不可违反的 7 条红线

Workstream B 天然解耦为两条可**并行推进**的子线：
- **Part I（离线数据/训练/编译管线，B-2）**：采集真场数据 → 标注 → 训练去 P2 双类别 YOLOv8n → 导出 6 输出 Raw-Head ONNX → TPU-MLIR 100+ 帧 INT8 编译 → `pyruntime_cvi` 离线验收。
- **Part II（`akars` 运行时与控制改造，B-1）**：支持双类别零分配 INT8 稀疏解码、自动类别数探测、追球零开销 YOLO 桶提示、远中 YOLO + 近端 HSV 滞回混合追桶、以及 `akars capture --burst` 快速采图工具（**可先于实景模型完成开发与单测**）。

### 7 条全局红线
1. **1 类旧模型 100% 向下兼容**：加载 Round 4 的单类别 `.cvimodel`（`tennis384-raw.cvimodel` / `tennis320-raw.cvimodel`）时，即使配置了 `bucket_vision_mode = "hybrid"`，系统必须**自动、静默降级为 `HsvOnly`** 并打印一条启动日志，绝不报错、不漏检、不破坏初赛保底链路。
2. **杜绝 `--classes 1` 静音丢检**：`YoloModel` 打开 `.cvimodel` 时必须从输出张量形状自动推断模型真实类别数（`model_classes()`），防止把 2 类模型放到卡上但沿用旧启动脚本（缺省 `--classes 1`）导致所有输出头被 `cc != classes_num` 静默跳过。
3. **`Copy` 与热路径零分配不变量**：`RobotState`、`BucketTrack`、`Odometry` 保持 `Copy`；双类别后处理（`parse_yolov8_raw_heads_into`）在 `classes_num == 2` 时必须走**逐类 INT8 整数阈值快扫（`scan_raw_threshold`）**，不得退化为逐锚点浮点反量化，确保 `round4_bench` 所有热路径保持 `0 allocs/300`。
4. **同锚点球/桶互不遮蔽**：双类别解码必须对 `cls = 0`（网球）和 `cls = 1`（桶）**独立出框与分门限过滤**，避免网球贴近桶前方落在同一网格点时只输出 `argmax` 单类而把球或桶吞掉（`nms` 已按 `a.cls == b.cls` 分类抑制）。
5. **YOLO ↔ HSV 切换必须带滞回锁与超近兜底**：绝不在单一面积阈值线上来回抖动切换；进入近桶贴壁区锁定 HSV 后，不再在 `Braking` 期间白跑 YOLO；若突然贴壁导致 YOLO 丢失桶沿上下文，必须能无缝由 HSV 接管。
6. **默认安全关闭**：新增 TOML 字段均带 `#[serde(default)]` 且安全默认关闭（`bucket_vision_mode = "hsv"`）；`01-safe-baseline.toml` 保持纯 HSV 零改动语义。
7. **严禁污染稳定资产**：不修改 `../aka00-rootfs.img`、`akars/models/tennis{320,384,512}-raw.cvimodel` 或 `target/round2..4/`；新模型产物独立存放在 `target/workstream-b/model/`，验收通过后再发布至 `akars/models/`。

---

## 2. Part I：数据采集、去 P2 双类别训练与 INT8 编译管线（B-2）

### 2.1 真场数据采集配比（目标 250–400 张原分辨率 `640×360` 图）

配合 Part II 新增的 `akars capture --burst` 在比赛场地/模拟光照下采集，按以下配比覆盖所有长尾场景：

| 类别 | 建议张数 | 覆盖要点 |
|---|---|---|
| **远距/中距孤球**（0.6–2.0 m） | 60–90 | 含 1.6–2.0 m 四角小目标（验证去 P2 后 `P3` stride-8 召回） |
| **近距与贴底裁切球**（5–35 cm） | 40–60 | 球底贴画面下沿、半裁切球、爪前最佳抓位（含机械臂预降入镜！） |
| **相邻双球 / 球堆 / 墙边球** | 40–60 | 多球紧挨、贴围挡白墙/黑边、角落球 |
| **运动模糊帧** | 30–50 | 底盘高速直行与原地快转时的拖影网球与桶 |
| **真桶多视角（0.2–2.2 m）** | 60–90 | 正面、斜角、边缘半入镜、强光高光桶壁、球在桶前同框 |
| **硬负样本（零目标或强干扰）** | 40–60 | 空场地、观众红/蓝衣物、红蓝横幅、背包、鞋帽、灯光地板反光 |

板端快速采图命令示例（Part II 落地后可用）：
```bash
mkdir -p /tmp/ds
akars capture --burst 80 --interval-ms 250 /tmp/ds/arena_run1
# 导出为 /tmp/ds/arena_run1_0000.jpg ... arena_run1_0079.jpg
```

### 2.2 标注规范（YOLO 格式：`0 = tennis_ball`, `1 = bucket`）
- `0 = tennis_ball`：
  - 紧贴网球外接圆画框；底部被画面裁切时，框底贴至画面底边（保留真实宽度 `w`，供 `clip_width_ranging` 反推距离）；
  - 已经抓在爪子里的球（若在 `Lifting` 或镜头最下缘局部露出）**不标或按实车镜头确认是否可见**——如爪中持球会露出在画面底缘，**绝对不要标为 `tennis_ball`**（避免抬球途中被误认成地上的球），建议专门采 15 张“爪中持球”负样本！
- `1 = bucket`：
  - 只标**真实比赛目标桶**的外轮廓（从桶沿到桶底），**严禁**将观众衣物、横幅、反光、其它非目标颜色容器标为 `1`；
  - 当桶贴到距离镜头 `< 15 cm` 占满画面 `> 85%` 且失去桶沿结构时，允许不标（该区间由 Hybrid 状态的 HSV SWAR+LUT 接管）。
- 数据划分：**按采集批次/时间段分组切分** `train 80% / val 20%`（防止相邻帧泄露虚高验证指标），并单独抽出 `100–150` 张覆盖全部光照与距离的 `calib/` 目录专供 TPU-MLIR INT8 校准。

### 2.3 模型选型与去 P2 算力/尺寸对比

采用标准 **Ultralytics YOLOv8n（仅 `P3 / P4 / P5`，strides 8 / 16 / 32，去除 `P2` stride-4）**，输入分辨率与现有 `image_bridge.rs` 零分配缩放核 100% 复用：

| 模型规格 | FPN 层级 | 锚点数 | 估算 MACs | CV181x 128B 对齐开销 | 预估 SG2002 TPU 前向 | 推荐赛段 |
|---|---|---|---|---|---|---|
| Round 4 `tennis384-raw`（含 P2） | P2/P4/P5 | 5,628 | `0.953 GMACs` | 0 填充（384 整除 128） | `~12–15 ms` | Round 4 基线 |
| **B-2 `arena384-p345-2cls`**（主力） | **P3/P4/P5** | **1,764** | **`~0.43 GMACs`** | **0 填充** | **`~5–7 ms`** | **线下决赛 10 球 & 线上初赛主力** |
| **B-2 `arena320-p345-2cls`**（极速） | **P3/P4/P5** | **1,260** | **`~0.30 GMACs`** | `320→384` 自动对齐 | **`~4–5 ms`** | **线上初赛 1 m 单球竞速备选** |

> 远端小目标验证：`640×360` 下 1.6 m 网球约 `24×24 px`，缩至 `384×224` 为 `14.4×14.4 px`（约 `1.8×1.8` 个 P3 stride-8 网格）；2.0 m 处约 `11.5×11.5 px`（约 `1.4` 个 P3 网格），完全处于标准 YOLOv8n P3 高召回区间。

**训练配方关键点**：
- 预训练权重：`yolov8n.pt` 微调（`nc: 2`, `names: [tennis_ball, bucket]`），`epochs = 120–150`，`close_mosaic = 15`，`imgsz = 384`（矩形训练 `rect = False` + 多尺度缩放覆盖 `320×192` 和 `384×224`）；
- **色彩增强克制**：`hsv_h = 0.012`（**切勿过大**！过大的色相扰动会让网络弱化网球黄绿与目标桶色的判别力，降低抗干扰能力），`hsv_s = 0.5`，`hsv_v = 0.45`（重点抗场馆明暗与反光变化），`fliplr = 0.5`，`flipud = 0.0`，`degrees = 8.0`；
- 类别平衡：由于单帧里网球数量可能远多于桶（决赛 10 球 vs 1 桶），监控验证集两类各自的 `AP50` / `Recall`（要求 `tennis_ball Recall >= 98%` 且 `bucket Recall >= 98%`，硬负样本集 `FP = 0`）。

### 2.4 Raw-Head 6 输出 ONNX 导出脚本（`akars/scripts/workstream_b_export_raw6.py`）

新建导出脚本（沿用 `scripts/round2-model.py` 的 raw6 验证方法论）：
1. 用轻包装 `nn.Module` 包装训练好的 `Detect` 头，直接返回 6 个未经过 DFL `Softmax` / `Sigmoid` 的原始卷积输出：
   - `reg_p3`: `[1, 64, H/8,  W/8]`，`cls_p3`: `[1, 2, H/8,  W/8]`
   - `reg_p4`: `[1, 64, H/16, W/16]`，`cls_p4`: `[1, 2, H/16, W/16]`
   - `reg_p5`: `[1, 64, H/32, W/32]`，`cls_p5`: `[1, 2, H/32, W/32]`
2. 静态 shape 导出 `opset=12`（分别导出 `384×224` 与 `320×192` 两份 `.onnx`），用 `onnx.checker.check_model` 校验；
3. **强制数值一致性自检**：用 `onnxruntime` 对比完整 YOLOv8 ONNX 与 Raw-Head 6 输出解码结果，断言全部验证图两类 `max_score_delta < 1e-5` 且 `max_coord_delta < 1e-3 px`。

### 2.5 TPU-MLIR 100+ 帧 INT8 编译脚本（`akars/scripts/workstream_b_compile_models.sh`）

复用现有 `~/.cache/akars-tpu-venv` 与 `scripts/round2-mlir-env.sh`，关键改动：
1. `run_calibration.py` 的 `--dataset` 指向 `100–150` 张真实赛场多样校准集，`--input_num 120`（替代 Round 4 的 `6` 张）；
2. 保持与 `akars` `image_bridge` 严格对齐的预处理融合参数：
   ```bash
   --mean 0,0,0 \
   --scale 0.0039215686,0.0039215686,0.0039215686 \
   --keep_aspect_ratio \
   --pixel_format rgb \
   --fuse_preprocess \
   --customization_format YUV420_PLANAR \
   --quant_output \
   --chip cv181x
   ```
3. **量化精度退化兜底（混精度 qtable）**：若 `workstream_b_smoke.py` 发现纯 INT8 在某个输出头（尤其是 `cls` 或 `cv2` DFL 回归头）出现召回下降 `> 1%` 或坐标偏移 `> 3 px`，自动通过 `--quantize_table` 仅将 6 个最终输出 Conv 放回 `BF16`（`< 0.5 ms` 开销，零框架改动，因 `detector.rs` 与 `tpu.rs` 已原生零分配支持 `BF16` / `INT8` 混合输出）。

### 2.6 `pyruntime_cvi` 双类别离线验收脚本（`akars/scripts/workstream_b_smoke.py`）

升级 [round4-raw-smoke.py](file:///c:/Users/HP/Desktop/os/akars/scripts/round4-raw-smoke.py) 以支持多类别与真场验证集：
- 解码所有 `cls_arr.shape[1] in (1, 2)` 的分类头，按类别独立解码 + 分类 NMS（与 Rust `detector::parse_yolov8_raw_heads_into` 算法逐行等价）；
- 统计并断言 4 项硬指标：
  1. 验证集 `tennis_ball` 召回率 `>= 98%`，最低正样本分数 `>= 0.55`；
  2. 验证集 `bucket` 召回率 `>= 98%`，最低正样本分数 `>= 0.55`；
  3. 空场 + 红/蓝衣物/横幅硬负样本集 **`0` 误检**（两类均无 `>= 0.45` 误报）；
  4. 与 FP32 ONNX 参考框对比，正样本 `IoU >= 0.85`、中心偏差 `<= 4 px`。

---

## 3. Part II：`akars` 运行时与远近混合追桶改造路线（B-1）

> 本部分不依赖新 `.cvimodel` 即可立即编码并完成全套离线单测 + 交叉编译验证。

### 3.1 新增配置字段规格（`akars/src/config.rs` & `profiles/*.toml`）

在 `akars/src/config.rs` 新增枚举：
```rust
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub enum BucketVisionMode {
    /// 纯 HSV SWAR+LUT 追桶（现有基线，1 类模型自动使用）。
    #[default]
    Hsv,
    /// 远中距离用 YOLO cls=1（抗红蓝衣物/横幅干扰），贴近桶沿后滞回锁定 HSV SWAR+LUT 精准刹停。
    Hybrid,
}
```

在 `[bucket]`（`BucketConfig`）新增以下 `#[serde(default)]` 字段：

| 段 | 字段名 | 类型 | 默认值 (Safe-Off) | `01-safe-baseline` | `02-prelim-fast` | `03-finals-10ball` | 含义与护栏 |
|---|---|---|---|---|---|---|---|
| `[bucket]` | `vision_mode` | `BucketVisionMode` | `Hsv` | `"hsv"` | `"hybrid"` | `"hybrid"` | 追桶视觉源；1 类模型下 `hybrid` 自动安全降级为 `hsv` |
| `[bucket]` | `yolo_conf` | `f32` | `0.45` | `0.45` | `0.45` | `0.50` | YOLO `cls=1` 桶检测置信度阈值（独立于网球 `conf`） |
| `[bucket]` | `yolo_handoff_area` | `f32` | `0.55` | `0.55` | `0.55` | `0.55` | `Approaching` 阶段从 YOLO 移交并滞回锁定近端 HSV 的面积比门限（须 `< area_deposit`） |
| `[bucket]` | `yolo_color_verify` | `bool` | `false` | `false` | `false` | `true` | 是否对 YOLO `cls=1` 候选框做轻量框内目标色占比复核（防场地存在多色桶时认错桶） |
| `[bucket]` | `yolo_min_color_ratio` | `f32` | `0.12` | `0.12` | `0.12` | `0.12` | `yolo_color_verify = true` 时，框内目标色像素占比下限 |

### 3.2 按依赖顺序的逐文件修改路线（Step 1 → Step 9）

#### Step 1：`akars/src/config.rs`
1. 定义 `BucketVisionMode` 枚举（`Hsv` / `Hybrid`，默认 `Hsv`）并加入 `BucketConfig` 的上述 5 个字段及 `Default` 默认值。
2. 补写配置单测：验证新字段默认全部 safe-off、`"hsv"` / `"hybrid"` 正常解析、非法值报错，且三档 profile 保持 0 未知键。

#### Step 2：`akars/src/detector.rs`（双类别零分配 INT8 快扫 + 独立门限）
当前 [detector.rs:373-399](file:///c:/Users/HP/Desktop/os/akars/src/detector.rs#L373-L399) 在 `classes_num > 1` 时退化为逐锚点浮点循环且只输出 `best_cls` 单类。
1. **将 `parse_yolov8_raw_heads_into` 的多类分支改为逐类调用 `scan_raw_threshold`**：
   ```rust
   for c in 0..(classes_num as usize) {
       let class_offset = c * grid;
       scan_raw_threshold(cls_t.data, class_offset, grid, logit_thresh, |idx, logit| {
           let score = 1.0 / (1.0 + (-logit.clamp(-80.0, 80.0)).exp());
           if score <= confidence_threshold {
               return;
           }
           let bbox = decode_dfl_box(reg_t.data, idx, grid, cols, stride_x, stride_y);
           detections.push(Detection {
               bbox,
               cls: c as i32,
               score,
               batch_idx: 0,
           });
       });
   }
   ```
   - 效果：INT8 模式下直接做整数 `i8 > qi_thresh` 比较，**零堆分配且提速 ~5×**；同一网格上同时出现网球与桶时**两类均正常输出**。
2. **新增独立类别门限版本（可选辅助）**：`parse_yolov8_raw_heads_class_thresh_into(..., class_thresholds: &[f32], ...)`，或在 `InferenceConfig` 中使用 `conf.min(bucket_yolo_conf)` 传入解码，下游 `BallTrack` 过滤 `cls == 0 && score >= ball_conf`，桶侧过滤 `cls == 1 && score >= cfg.bucket.yolo_conf`（后者零 API 破坏，更加简洁！）。
3. **验证兼容任意 FPN 组合**：`stride_x = input_w / cols`、`stride_y = input_h / rows` 已天然同时支持旧 `P2/P4/P5`（4/16/32）与新 `P3/P4/P5`（8/16/32），补充专门的 `P3/P4/P5` 双类别 INT8 raw6 单测钉死。

#### Step 3：`akars/src/tpu.rs`（模型类别数自动探测，彻底杜绝 `--classes 1` 坑）
1. 在 `YoloModel`（`riscv64` 真实现 + 非 `riscv64` stub）新增：
   - 字段 `model_classes: Option<i32>`（在 `YoloModel::open` 中根据 `output_shapes` 自动推断）：
     - 若 `output_num == 1` 且 `shape[1] > 4` → `Some(shape[1] - 4)`；
     - 若 `output_num >= 2` → 找出所有 `shape[0] == 1 && shape[1] != 64 && shape[1] > 0` 的分类头，若其 `shape[1]` 一致（例如全部为 `1` 或全部为 `2`）→ `Some(c)`，否则 `None`。
   - 公开方法 `pub fn model_classes(&self) -> Option<i32>`。
2. 在 `get_detections_into` 中解析有效 `classes_num`：
   ```rust
   let classes_num = self.model_classes.unwrap_or(config.classes_num);
   ```
   并在 `YoloModel::open` / `summary()` 打印 `classes={:?}`：
   - 放 1 类模型 → 自动 `classes=1`；
   - 放 2 类模型 → 即使命令行没传 `--classes 2` 也自动 `classes=2`，零配置失误！

#### Step 4：`akars/src/image_bridge.rs`（可视化分色）
- 在 `draw_detections` 中为不同类别区分颜色：`cls == 0`（网球）保持绿色框、`cls == 1`（桶）画蓝色/橙色框并标注类别号，便于 `akars detect` 现场直观核验双类别模型效果。

#### Step 5：`akars/src/bucket.rs`（远中 YOLO + 近端 SWAR/LUT 滞回混合状态机）
保持 `BucketTrack: Copy`（零堆分配）：
1. **新增字段**：`near_hsv_locked: bool`（在 `Default`、`start()`、`abort()`、`finish()` 及退回 `Find` 时清零 `false`）。
2. **新增方法 `pub fn needs_yolo(&self, cfg: &config::BucketConfig, has_yolo_bucket: bool) -> bool`**：
   - 返回 `has_yolo_bucket && cfg.vision_mode == BucketVisionMode::Hybrid && matches!(self.phase, BucketPhase::Find | BucketPhase::Approaching) && !self.near_hsv_locked`；
   - 一旦锁定近端 HSV 或进入 `Braking`，主循环立即停跑 YOLO，回归 1 ms 纯 LUT 路径。
3. **新增纯转换与轻量色核工具**：
   - `pub fn select_yolo_bucket(detections: &[Detection], width: i32, height: i32, previous: Option<BucketResult>, cfg: &config::BucketConfig) -> Option<BucketResult>`：
     - 过滤 `cls == 1 && score >= cfg.yolo_conf` 且几何合法（`w > 0, h > 0`, 若配置了 `min_cy_frac` 同步过滤）；
     - 将最佳候选转为全分辨率 `BucketResult`（优先时空连续性 + 置信度 × 面积，防止远处偶发闪框跳变）。
   - `pub fn bbox_target_color_ratio(frame: FrameView<'_>, r: BucketResult, color: BucketColor) -> f32`：
     - 仅当 `cfg.yolo_color_verify == true` 时，在 YOLO 框对应的色度子网格内查 `color_lut(color)` 统计目标色占比（仅扫框内像素，开销 `< 0.15 ms`，零分配），过滤 `< cfg.yolo_min_color_ratio` 的异色误框。
4. **新增 `step_with_hybrid(...)`（保留现有 `step_with_vision_ext` 完全兼容）**：
   - 接收 `yolo_bucket: Option<BucketResult>`（仅当 `needs_yolo == true` 时由主循环传入）：
   - **`Find` 阶段**（Hybrid 模式）：只认 `yolo_bucket`（可选过 `bbox_target_color_ratio`），**绝不被背景红/蓝衣物劫持**；确认后进 `Approaching`。
   - **`Approaching` 阶段**（Hybrid 模式）：
     - 若 `!self.near_hsv_locked`：
       - 优先用 `yolo_bucket`；
       - **正向移交锁**：当 `yolo.area_ratio >= cfg.yolo_handoff_area` 时，同步跑一次 `vision.detect_with_cfg(...)`；若 HSV 也给出有效结果且 `hsv.area_ratio >= cfg.yolo_handoff_area * 0.75` 且 `|hsv.cx - yolo.cx| <= width / 4`，置 `self.near_hsv_locked = true` 并从本帧起切用 `hsv`；
       - **贴壁失锁兜底**：若 `yolo_bucket` 为 `None`，但 `self.previous` 上一帧已接近贴壁（`area_ratio >= cfg.yolo_handoff_area * 0.70`），立刻探测一次 HSV；若 HSV 看到大面积同向桶（`>= cfg.yolo_handoff_area` 且 `|hsv.cx - prev.cx| <= width / 3`），直接置 `self.near_hsv_locked = true` 接管，绝不会在贴桶前突然丢桶退回 `Find`！
     - 若 `self.near_hsv_locked == true`：
       - 全程走已验证的 HSV SWAR+LUT + `specular_hole_fill`；
       - **反向解锁滞回**：仅当 HSV 连续丢失退回 `Find` 或面积大幅回退 `< cfg.yolo_handoff_area * 0.65` 时才解锁 `self.near_hsv_locked = false`。
   - **`Braking` 阶段**：始终走 HSV SWAR+LUT + `specular_hole_fill` + Workstream A 的编码器瞬停松爪。

#### Step 6：`akars/src/robot.rs`（双类别主循环编排）
1. 启动时从 `model.model_classes()` 探测 `has_yolo_bucket = model.model_classes().is_some_and(|c| c >= 2)`，打印一行日志（如 `[tpu] dual-class model detected (classes=2) -> hybrid bucket enabled` 或 `[tpu] single-class model (classes=1) -> bucket vision falls back to HSV`）。
2. **动态调整推理门限**：当 `has_yolo_bucket && cfg.bucket.vision_mode == BucketVisionMode::Hybrid` 时，传给 `model` 的 `infer_conf = config.inference.confidence_threshold.min(cfg.bucket.yolo_conf)`；进入 `BallTrack::select_with_odom` 时显式校验 `item.score >= config.inference.confidence_threshold`（防止因降低 `infer_conf` 放进低分网球误检！）。
3. **追球分支 4（零额外算力桶方位提示）**：
   - 当 `has_yolo_bucket` 为真时，直接从当帧已算完的 `detections` 中调用 `bucket::select_yolo_bucket(...)` 更新 `recent_bucket = Some((Instant::now(), (b.cx - image_w / 2).signum()))`，并**跳过分支 4 中冗余的 HSV 扫描**（`should_hint = false`），追球期每帧都有抗干扰的真实桶方位提示。
4. **追桶分支 3（按需跑 YOLO，贴近自动关 YOLO）**：
   - 检查 `let run_yolo = robot.bucket.needs_yolo(&cfg.bucket, has_yolo_bucket);`
   - 若 `run_yolo == true`：用 `async_tpu`（同步重叠编码器轮询 + `thread::yield_now()`）运行 5–7 ms 的去 P2 模型，取出 `yolo_bucket = bucket::select_yolo_bucket(&detections, ...)`（若开启 `yolo_color_verify` 则做框内色核过滤），再调用 `robot.bucket.step_with_hybrid(..., yolo_bucket, stopped, theta)`；
   - 若 `run_yolo == false`（已锁定近端 HSV / 进入 `Braking` / 或 1 类模型降级）：保持原路径零变化，不跑 YOLO。

#### Step 7：`akars/src/main.rs`（批量采图工具 + 自检增强）
1. 为 `akars capture` 新增可选参数：
   - `--burst <N>`（默认 `1`，设为 `> 1` 时打开一次相机、预热一次后连续保存 `N` 张 `<prefix>_0000.jpg .. <prefix>_{N-1:04}.jpg`）；
   - `--interval-ms <MS>`（默认 `250`，帧间采样间隔，方便推着小车走一圈 20 秒采完 80 张不重复角度的真实赛场图）。
2. 在 `akars selfcheck` 中打印 `model.model_classes()` 与当前生效的追桶模式（`hsv` / `hybrid (active)` / `hybrid -> degraded to hsv (1-class model)`），并在双类模型下分别汇报检出的 `cls=0` 与 `cls=1` 数量。

#### Step 8：`akars/profiles/*.toml`
- `01-safe-baseline.toml`：`vision_mode = "hsv"`，其余新字段保持默认值。
- `02-prelim-fast.toml`：`vision_mode = "hybrid"`、`yolo_conf = 0.45`、`yolo_handoff_area = 0.55`、`yolo_color_verify = false`（使用 1 类模型自动降级 HSV；换上 2 类模型自动激活 Hybrid）。
- `03-finals-10ball.toml`：`vision_mode = "hybrid"`、`yolo_conf = 0.50`、`yolo_handoff_area = 0.55`、`yolo_color_verify = true`、`yolo_min_color_ratio = 0.12`（决赛开启双重防线：YOLO 辨真桶形状 + 框内颜色复核）。

#### Step 9：必须补充的单元测试与基准清单（至少 12 个）
1. `config.rs`：
   - `workstream_b_defaults_are_safe_off`（默认 `Hsv` 等全部安全默认）。
   - `bucket_vision_mode_parses_and_rejects_invalid`。
2. `detector.rs`：
   - `raw_six_head_p345_dual_class_int8_decodes_both_classes_on_same_anchor`：构造 P3/P4/P5（`48×28`, `24×14`, `12×7` at `384×224`）INT8 双类头，验证**同一锚点同时命中 `cls=0` 与 `cls=1`** 时两类框均准确输出、坐标误差 `< 1e-2 px`，且与浮点参考逐位等价。
   - `nms_suppresses_within_class_but_keeps_overlapping_ball_and_bucket`：网球在桶前方完全重叠（IoU > 0.5）时，NMS 保留球与桶两个框，互不抑制。
3. `bucket.rs`：
   - `hybrid_find_ignores_red_distractor_and_locks_only_on_yolo_bucket`：合成含大块红色干扰物（HSV 会命中）但 `yolo_bucket = None` 的帧，验证 `Hybrid` 模式下 `Find` 绝不误认，只有 `yolo_bucket = Some(...)` 才确认并进入 `Approaching`。
   - `hybrid_handoff_latches_hsv_with_hysteresis_and_stops_needing_yolo`：验证面积过 `yolo_handoff_area` 且与 HSV 空间一致时锁定 `near_hsv_locked = true`、`needs_yolo()` 变 `false`；面积在 `0.50..0.56` 抖动时不回弹；仅跌破 `0.65 × handoff` 或丢桶退回 `Find` 才解锁。
   - `hybrid_ultra_close_yolo_drop_falls_back_to_hsv_without_losing_bucket`：贴近桶壁（上帧 `area >= 0.70 × handoff`）突然 `yolo_bucket = None` 时，无缝由 HSV 接管锁定，不退回 `Find`。
   - `yolo_bbox_color_verify_rejects_wrong_color_bucket`：开启 `yolo_color_verify = true` 时，蓝桶框在红桶目标配置下被拒绝、红桶框通过。
   - `hybrid_degrades_to_hsv_when_single_class_model`：`has_yolo_bucket = false` 时 `needs_yolo()` 恒为 `false`，完整走 HSV 链路。
4. `robot.rs`：
   - `dual_class_chase_updates_bucket_hint_without_hsv_and_respects_ball_conf`：确认较低的 `yolo_conf` 不会让低分 `cls=0` 误通过 `BallTrack`，且 `cls=1` 直接刷新 `recent_bucket`。
   - `robot_state_stays_copy` 持续通过。
5. `examples/round4_bench.rs`：
   - 新增 `decode_raw6_p345_2cls_int8_384` 与 `decode_raw6_p345_2cls_int8_320` 基准项，断言 **`allocs/300 == 0`** 且 `p50 <= 3 us`。

---

## 4. 验收门槛与执行检查点

### 软件侧验收（Part II，离线即可全部完成）
```bash
cd /mnt/c/Users/HP/Desktop/os/akars
cargo +stable test --locked
cargo +stable clippy --locked --all-targets -- -D warnings
cargo +stable run --release --locked --example round4_bench
AKARS_TOOLCHAIN_DIR="$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0" \
  AKARS_OUTPUT_DIR=target/workstream-b bash ./scripts/race-cross.sh
```

### 模型侧验收（Part I，真场采图后执行）
1. **精度门**：验证集网球与真桶召回率均 `>= 98%`；观众红/蓝衣物、横幅、空场、爪中持球硬负样本集 **`0` 误检**；
2. **量化一致性门**：`pyruntime_cvi` 离线跑完验证集，`IoU >= 0.85`、框中心偏差 `<= 4 px`；
3. **板端性能门**：实车 `akars selfcheck /root/arena384-p345-2cls.cvimodel --frames 60` 实测 TPU 前向 **`P95 <= 10 ms`**（目标 `5–7 ms`），ION 内存占用 `<= 2.5 MB`，单帧端到端稳定 **28–30 fps**；
4. **整机抗干扰门**：场边放置同色大面积衣物/纸箱作为干扰，连续 5 轮追球 + 找桶 + 投桶 **0 次被干扰物劫持**，且贴桶 `Braking → DepositRelease` 零撞桶/零漏球。

---

## 5. Part II 交付前自审清单（防复发 8 条）

1. [ ] 用 1 类旧模型加载 `02-prelim-fast.toml`（`vision_mode = "hybrid"`）时，是否自动静默降级为 HSV 且无任何漏检？
2. [ ] `YoloModel::model_classes()` 是否同时覆盖单输出（`shape[1] - 4`）与 raw6 多输出（非 64 通道头 `shape[1]`），并在 `cli.classes = 1` 时自动覆盖为模型真实类别数？
3. [ ] `parse_yolov8_raw_heads_into` 在 `classes_num == 2` 时是否走 `scan_raw_threshold` 整数快扫且允许同锚点同时输出 `cls=0` 与 `cls=1`？
4. [ ] 降低推理总门限以兼容 `yolo_conf < ball_conf` 时，`BallTrack` 是否显式按 `ball_conf` 二次过滤 `cls=0`（绝不引入低分网球误检）？
5. [ ] `BucketTrack::near_hsv_locked` 是否在 `start()`、`abort()`、`finish()`、退回 `Find`、以及 `area < 0.65 * yolo_handoff_area` 时全部正确复位？
6. [ ] `BucketTrack::needs_yolo` 在 `near_hsv_locked == true` 或 `BucketPhase::Braking` 时是否返回 `false`（不白跑 YOLO）？
7. [ ] `RobotState` 与 `BucketTrack` 是否保持 `Copy`，`round4_bench` 新增双类 P3/P4/P5 基准是否 `allocs/300 == 0`？
8. [ ] `akars capture --burst` 是否只打开相机一次、预热一次并支持 Ctrl-C 安全退出？
