# 2026「AI原点杯」SG2002 + StarryOS + `akars` 全栈深度优化方案

本方案基于对工作区系统固件（[AGENT.md](file:///c:/Users/HP/Desktop/os/AGENT.md)、[DEVELOPMENT.md](file:///c:/Users/HP/Desktop/os/DEVELOPMENT.md)、[RACE-PLAN.md](file:///c:/Users/HP/Desktop/os/RACE-PLAN.md)、`starryos.uimg`、`aka-00-sg2002.dtb`）、原卡根文件系统（`aka00-rootfs.img` 中的 `/root/akars.toml`、`/root/log-crawl1.txt`、`/run/akars.log`、`/usr/bin/chenlongos-init`、原车 `/root/akars` 二进制、`tt_pid_test`、样图 `target/race-samples/*.jpg`）以及当前 `akars/`（2026-12-11 离线候选版，见 [RACE-HANDOFF.md](file:///c:/Users/HP/Desktop/os/akars/RACE-HANDOFF.md)）全部源码的逐行审阅。

> [!IMPORTANT]
> **当前候选版已完成的基础工作**（本方案不重复）：修复 `detect` 的 YUV420 离线预处理、I422 直接写入 TPU 张量、复用相机和桶检测工作区缓冲区、`BallTrack` 基础跟踪、冷启动静默与近端裁切二次确认、断帧双轮刹车、`Unknown` 夹爪回读重试、近桶原地对准。
> **本方案聚焦“进一步优化”**：瞄准**初赛（1 m 单球有效用时最短）**和**决赛（2.4 m × 2.4 m 10 球有效入桶数优先、完赛比用时）**两个核心目标，先排掉刚刚发现的 4 个隐蔽致命缺陷，再从 **OS/驱动/流水线 → TPU/视觉 → 底盘控制 → 机械臂并行 → 追桶投放 → 10 球决赛策略** 全栈系统性突破。

---

## 一、现状量化诊断：时间都去哪了？

通过分析原卡实测日志（`run/akars.log` 与 `root/log-crawl1.txt`）、原卡 `/root/akars.toml` 及当前源码，整车存在**系统帧率拍频、低速爬行、串行死等**三大瓶颈：

### 1. 每帧耗时与拍频失步（16.7–17.3 FPS）

原卡日志中反复出现如下典型节拍（每 4 帧出现一次 39 ms 采集尖峰）：

```text
frame=3  capture= 7.6  pre=5.6  fwd=30.7  post=5.1  control=3.1  -> 51.9 ms (19.3 FPS)
frame=4  capture= 7.5  pre=5.6  fwd=30.7  post=5.1  control=3.1  -> 51.9 ms (19.3 FPS)
frame=5  capture= 7.5  pre=5.6  fwd=30.7  post=5.1  control=3.1  -> 52.0 ms (19.2 FPS)
frame=6  capture=39.4  pre=5.6  fwd=30.7  post=5.2  control=3.1  -> 83.9 ms (11.9 FPS)  <-- 错过 30 FPS 帧边界，硬等一帧！
```

- UVC 摄像头以 **30 FPS（33.3 ms/帧）** 产帧，但单线程主循环串行耗时 **~52 ms**，导致 CPU 在硬件 TPU 前向（30.7 ms）期间完全空等，且每隔 3 帧就因拍频失步额外白等一整帧（+31 ms），实际仅 **~17 FPS**，感知到动作延迟高达 **60–95 ms**。
- 在 SG2002 单核 C906 上，当前 `pre`（5.6 ms）、`post`（5.1 ms）和 `control`（2.8–3.1 ms）存在大量可消除的 CPU/内存/串口浪费。

### 2. 单球全流程时间账本（初赛 1 m 单球估算）

| 阶段 | 当前耗时估算 | 主要瓶颈（代码定位） | 优化后目标 |
|---|---:|---|---:|
| 启动与首帧锁定 | 0.2–0.5 s | 串行冷启动、首帧缓冲 | ~0.1–0.2 s |
| 1 m 趋近与纠偏 | **4.0–6.0 s** | 原卡 `speed_scale=50` + `chase_speed=35/27/22` 仅输出 **19%–24% PWM**；`lane_break_px=18` 频繁触发脉冲+100 ms 静置 | **1.4–2.0 s** |
| 到位确认 + 潜在退车 | **0.4–2.0+ s** | EMA（$\alpha=0.4$）滞后导致触底裁切触发 `Backoff`；`grab_confirm_ms=200`；退车后吃陈旧帧（原卡日志曾死循环 40 s） | **0.1–0.2 s** |
| 抓前开环盲转 | **0.70 s** | `2 × (250 ms + 100 ms)` 补偿爪心偏心，既慢又不准 | **0.00 s**（视觉偏心闭环） |
| 机械臂抓取序列 | **3.70 s** | `arm.grab()` 阻塞死等 `1500 + 1000 + 1200 ms`，全轴统一 `T=1000 ms` | **0.9–1.3 s**（提速+并行） |
| 找桶 + 趋近 + 投放 | **4.0–8.0 s** | 写死永远右转（最多盲转 315°）；低速爬行；`area_brake=0.50` 过早减速；`brake 350 + release T=1000` | **1.8–2.8 s** |
| **初赛有效总用时** | **~13–20+ s** | — | **~4.5–6.5 s** |

---

## 二、上车前必须立即修复的 4 个隐蔽致命缺陷（P0）

在审阅原卡镜像与当前候选版代码时，发现了 4 个**当前未暴露但上车后会直接导致失败或参数失效的 bug**：

### 1. 原卡 `/root/akars.toml` 字段错位 + `serde` 静默忽略
- **证据**：原卡 `/root/akars.toml` 将 `grab_verify = true` 和 `grab_close_tolerance_deg = 15.0` 写在 `[grab]` 段下，并包含 `chassis.crawl_speed`、`bucket.lift_area`、`bucket.lift_turn_ms`。但在 [config.rs](file:///c:/Users/HP/Desktop/os/akars/src/config.rs#L132-L318) 中，`grab_verify` 与 `grab_close_tolerance_deg` 属于 **`[arm]` (`ArmConfig`)**。由于未校验未知键，`toml::from_str` 会**静默丢弃错段参数**，导致赛场改 `[grab].grab_verify` 或容差完全不生效。
- **额外发现**：检查原卡 11 月 10 日预编译 `/root/akars` 二进制的字符串，证实原车固件与 `race` 分支 `20822289` 存在差异——原车固件包含防卡死踢车（`crawl_speed`）和近桶侧转抬臂（`lift_area` / `lift_turn_ms`）。上车替换候选版前，必须实测机械臂在 `servo0_lift=150, servo1_lift=95` 姿态下是否能无干涉越过比赛桶沿。
- **修复方案**：
  1. 在 [config.rs](file:///c:/Users/HP/Desktop/os/akars/src/config.rs#L401-L433) 的 `config::load()` 中先解析为 `toml::Value`，与合法字段白名单比对，对任何未知/错段键输出醒目 `[config] WARN: ignored unknown key ...`（不中断启动）。
  2. 立即把测试卡 `/root/akars.toml` 中的 `grab_verify`、`grab_close_tolerance_deg` 挪回 `[arm]`。

### 2. 候选版 `BallTrack::select` 存在“高速转向自盲 8 帧”陷阱
- **代码定位**：[robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L517-L530)
  ```rust
  let selected = if let Some(last) = self.last.filter(|_| self.missed <= grace) {
      valid.filter_map(|item| {
          let dx = (item.bbox.x - last.x) / width as f32;
          let dy = (item.bbox.y - last.y) / height as f32;
          let distance = dx * dx + dy * dy;
          let overlap = crate::detector::cal_iou(last, item.bbox);
          (distance <= 0.025 || overlap > 0.1).then_some((item, overlap - distance))
      })...
  ```
- **问题分析**：$\sqrt{0.025} \times 640 \approx 101\text{ px}$。当小车快速转向或遇 1 帧 83 ms 采集卡顿时，画面中**唯一的一颗真球**横向位移完全可能超过 101 px（且小框 `overlap == 0`）。此时由于 `missed <= 8`，`select` 会连续 8 帧（近 0.5 秒）把真球过滤为 `None`，强行触发 `motor.standby()` 甚至进入盲搜！
- **同类问题**：[bucket.rs](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L236-L241) 的 `(cx - last.cx).abs() <= width / 4`（160 px）在快速转向时同样会滤掉唯一可见真桶。
- **修复方案**：
  1. 当有效检测只有 **1 个**（或处于单球初赛模式）且与前一帧尺度连续时，直接放宽门限（例如允许位移至 `0.35 * width`），绝不因门限过死把唯一真目标扔掉。
  2. 多球场景引入**角速度运动预测**：按上一帧轮速差估算球在像面上的预期偏移 $\hat{x}_t = x_{t-1} - k_\omega \cdot (L - R) \cdot \Delta t$，以预测位置为中心做关联匹配。

### 3. `EMA 滞后 + 裁切抢触发 + 陈旧帧污染` 导致的 `Backoff` 死循环
- **证据**：原卡 `root/log-crawl1.txt` 第 837–2310 行清楚记录了小车陷入长达 **42 秒**的 `squashed -> Backoff -> BackoffSettle -> backoff gave up -> squashed` 死循环：
  1. 迫近阶段 `raw_area` 迅速超过抓距并触底裁切，但 `ema`（$\alpha=0.4$）滞后 2–3 帧仍小于 `grab_area`，导致 `engaged == false`，触发 [robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L679-L689) 的 `ball_bottom_clipped && !engaged` 强行进入 `Backoff`。
  2. `backoff_pulse()` 阻塞 200 ms 后，第一帧取到的是**退车前积压在驱动中的陈旧帧**（`L840: raw=0.863`，下一帧才骤降为 `0.441`），直接把清零后的 `ema` 种子污染成 `0.863`，随后 200 ms（仅 3 帧）内 EMA 衰减不到阈值以下，被迫无限续退或放弃。
- **修复方案**：
  1. 任何阻塞式动作（`backoff_pulse`、`blind_turn_sequence`、`arm.grab`）结束后，若仍为同步取图，**丢弃 1–2 帧陈旧帧**（更好是用方向三的异步最新帧线程，按时间戳 `frame.ts > action_end` 强约束新帧）。
  2. `BackoffSettle` 静止复判改用**清零后 2–3 帧原始测量的中位数**，不再被历史 EMA 拖累。
  3. 距离估计算法升级为**抗底部裁切的水平宽度代理**（见方向四 §3），避免球刚擦到底边（如图 `grab_pos.jpg` 距底边仅 ~20 px）就误判贴脸。

### 4. `BucketPhase::Braking` 严苛复位导致的“桶口前功尽弃”
- **代码定位**：[bucket.rs](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L820-L838)。在 350 ms 刹车期间，只要任意一帧因反光/惯性点头导致 `area_ratio < area_deposit` 或 `|cx - W/2| > 15 px`，就会调用 `self.start()` **彻底清空状态并退回 `BucketPhase::Find` 原地旋转重搜**！
- **修复方案**：刹车复核加入**滞回容差**（如 `area >= area_deposit * 0.85` 且 `|off| <= dead_zone * 2`）以及 2 帧宽限；仅在连续丢失或严重偏离时回退到 `Approaching` 微调，绝不轻易重置到 `Find`。

---

## 三、方向一：OS、驱动与异构流水线优化（17 FPS → 28–30 FPS，延迟减半）

### 1. 架构升级：采集-CPU-TPU 三级流水线（核心系统优化）

观察 `starryos.uimg` 与 [cviruntime.h](file:///c:/Users/HP/Desktop/os/akars/toolchains/tpu-sdk-sg200x/include/cviruntime.h#L198-L203) 可知，SG2002 的 TPU 通过 `tpu-worker` + TDMA IRQ 异步执行，且 `libcviruntime.so` 原生支持 `CVI_NN_ForwardAsync` / `CVI_NN_ForwardWait`。当前串行循环白白浪费了 TPU 运行期间的 **30.7 ms** CPU 时间：

```mermaid
flowchart LR
    subgraph Before["当前串行流水线 (~52-84 ms/帧, ~17 FPS)"]
        A1["UVC+JPU 取帧 (8~39 ms)"] --> A2["I422->I420 预处理 (5.6 ms)"]
        A2 --> A3["TPU 阻塞前向 (30.7 ms)"]
        A3 --> A4["FP32 拷贝+后处理 (5.1 ms)"]
        A4 --> A5["控制+2x tcdrain+日志 (3.1 ms)"]
    end

    subgraph After["优化后异步流水线 (~33.3 ms/帧, 锁死 30 FPS)"]
        direction LR
        B1["采集线程: 持续拉取最新帧 (带时间戳)"] -.->|"无锁/双缓冲交换"| B2["CPU: SWAR 预处理 (<1.5 ms) + 稀疏后处理 (<0.2 ms) + 合并串口 (<0.3 ms)"]
        B2 <-->|"与 TPU 并发重叠"| B3["TPU 硬件前向 (14~24 ms, 优化模型后)"]
    end
```

- **实施分两步**：
  1. **Step A（零内核改动，立即可做）**：增加独立采集线程（Triple-Buffer + `AtomicU64` 帧序号与 `Instant` 时间戳）。主循环每次消费**最新完整帧**（若无新帧则等待条件变量）。仅此一项即可消除 39 ms 拍频尖峰，且**根治所有阻塞动作后的陈旧帧问题**。
  2. **Step B（TPU 异步重叠）**：在 `tpu.rs` 封装 `CVI_NN_ForwardAsync` / `CVI_NN_ForwardWait`（若模型支持双输入槽位或克隆句柄共享权重 `CVI_NN_CloneModel`），让 TPU 推理第 $N$ 帧时，CPU 同时准备第 $N+1$ 帧并处理第 $N-1$ 帧控制输出。*(上板需验证 StarryOS `pthread`/futex 调度延迟以及 `CVI_NN_ForwardAsync` 实测并发增益。)*

### 2. 热路径 CPU 极致压榨（每帧净省 **~11 ms** CPU 时间）

| 模块 | 当前实现与实测耗时 | 优化手段 | 预期耗时 |
|---|---|---|---:|
| **YOLO 后处理** ([tpu.rs](file:///c:/Users/HP/Desktop/os/akars/src/tpu.rs#L464-L532)) | 每帧 `src.to_vec()` 分配+拷贝 126 KB FP32 张量，扫描全部 5×6,300 元素；板上 **5.1 ms** | ① `CVI_FMT_FP32` 直接零拷贝借用 `&[f32]` 切片；② 单类特化：只顺序扫 `score` 行（25 KB，L1 友好），仅对超过 `conf` 的 0–15 个锚框读 `cx/cy/w/h`；③ 复用 `Vec<Detection>`；④ 若换 INT8/BF16 输出模型，先将阈值换算到量化域整数再扫 | **< 0.2 ms** |
| **I422→I420 预处理** ([image_bridge.rs](file:///c:/Users/HP/Desktop/os/akars/src/image_bridge.rs#L426-L465)) | 每帧重填 115 KB 黑边 + 360 次逐行 copy Y + 逐字节均值下采样 UV；板上 **5.6 ms** | ① 静态黑边仅初始化一次（验证 `CVI_NN_Forward` 不改写输入张量后）；② `src_w==dst_w` 时 Y 平面单次连续 `copy_from_slice`；③ UV 垂直下采样改用 **64 位 SWAR 无进位平均** `((a \| b) - (((a ^ b) & 0xFEFE_FEFE_FEFE_FEFE) >> 1))`（一次算 8 字节，与 `(a+b+1)/2` 逐比特等价） | **< 1.5 ms** |
| **桶色检测** ([bucket.rs](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L349-L413)) | 320×360 色度点逐点 `yuv_to_rgb` + 浮点 `rgb2hsv` 除法；x86 1.56 ms，SG2002 约 **8–12 ms** | ① I422 下纵向 2× 跳行采样（等效 320×180，面积比不变）；② 预计算紧凑 `(Y>>3, U>>2, V>>2)` 32 KB 位表 LUT（整表驻留 L1 Cache），彻底消除浮点与除法；③ 合并掩膜与行游程连通域扫描为单遍 | **< 0.5 ms** |
| **电机串口与日志** ([motor.rs](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs#L133-L171), [serial.rs](file:///c:/Users/HP/Desktop/os/akars/src/serial.rs#L30-L37)) | 左右轮分两次 `write` + 两次阻塞 `tcdrain()` + 同步 `eprintln!`；板上 **2.8–3.1 ms** | ① 左右轮合并为 16 字节单次 `write_all()`（消除双轮指令时间差导致的起步偏航），热路径去掉 `tcdrain()`；② 同值命令去重（仅变化或超 100 ms 保活才重发）；③ `Cargo.toml` 启用 `opt-level = 3, lto = "fat", codegen-units = 1, panic = "abort"`；④ 比赛模式关闭逐帧串口日志，改为内存缓冲落盘 `/run` | **< 0.3 ms** |

### 3. StarryOS 内核与驱动级专项优化（仅在独立测试卡 A/B 验证后合入）

通过分析 `starryos.uimg` 中的驱动符号（`os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs`、`sg200x_bsp::usb::class::uvc`、`sg200x_bsp::jpu::decoder`），提出 4 项高价值内核/系统改进：

1. **锁定 UVC 曝光与白平衡（强烈推荐）**：`starryos.uimg` 内部已有 `UVC: CT.AeMode` 与 `UVC: PU.WB` 控制代码，且 `root/AKA-00/config.toml` 明确指出廉价 UVC 自动曝光/AWB 会周期性抖动。新增 `ioctl` 在赛前固定**较短手动曝光**（消除高速追球时的运动模糊拖影！）和**固定白平衡**（防止红/蓝桶色相漂移！）。
2. **驱动内静默重试坏帧 + 帧序号返回**：`log-crawl1.txt` 中多次出现 `I/O error (os error 5)`，应用层被迫 `sleep(100 ms)` 并清空全部跟踪态。在 `cvi_usb_camera.rs` 内对单帧 USB/JPU 偶发错误立刻在内核丢弃并等下一帧（仅连续 3 帧失败才返回 `EIO`），避免把短暂干扰放大成 100 ms 失控。
3. **JPU 直接输出 I420 + `mmap` / ION 零拷贝**：当前 `ioctl(cmd=4)` 每次把 460 KB I422 帧从内核 DMA 缓冲 `copy_to_user` 到用户态，用户态再转 I420 写到 TPU ION 内存。若内核 JPU 改为直接输出 I420（或将 DMA 缓冲通过 `mmap` / 物理地址导出，配合 [cviruntime.h](file:///c:/Users/HP/Desktop/os/akars/toolchains/tpu-sdk-sg200x/include/cviruntime.h#L265) 的 `CVI_NN_SetTensorPhysicalAddr`），可彻底消灭 `capture` 复制与 `pre` 转换，单帧再省 **5–7 ms**。
4. **运行环境确定性**：比赛卡确认停用 `/etc/init.d/chenlongos-sync`（避免运行中途全局 `sync` 阻塞 TF 卡）、不启 SPI 屏、不启 Wi-Fi 扫描；必要时用 `sched_setscheduler(SCHED_FIFO)` 提升 `akars` 控制线程实时优先级。

---

## 四、方向二：视觉模型与感知精度优化（TPU 前向 30.7 ms → 12–18 ms）

### 1. 消除 25% 黑边算力浪费 + 截断图内 DFL 后处理

检查本地 `yolov8n_tennis_v4.cvimodel` 元数据发现两个巨大性能红利：
- **输入比例失配**：模型输入为 **640×480**，但摄像头原生模式为 **640×360（16:9）**，上下 120 行纯黑填边白白浪费 **25%** 的 TPU 算力。
- **重型后处理留在图内**：模型图内包含 `/model.22/dfl/Softmax`、`Transpose`、`Sigmoid` 和 `output0_Concat_f32`。在 CV181x/SG2002 上，大张量 Softmax/Transpose/FP32 Concat 往往占总前向时间（30.7 ms）的 **30%–45%**。

**优化方案（合规：规则明确允许修改和重新训练/编译模型）**：
1. **16:9 原生分辨率重编译**：
   - **保守档 `640×384`**：仅 24 行填边，保持 100% 原始像素分辨率，算力直降 **20%**（~24 ms）。
   - **竞赛提速档 `512×288` 或 `480×288`**：精确 16:9 零黑边，算力仅为 640×480 的 **45%–48%**。实测 `160cm.jpg` 中 1.6 m 处网球宽约 32 px，缩至 `480×288` 仍有 ~24 px，远球完全可检。
2. **图外稀疏 DFL 解码**：导出 ONNX 时截断在 3 个尺度的原始检测头（`P3/P4/P5` 的 INT8 `cls` + `reg` 张量），在 Rust 侧直接对 INT8 `cls` 做整数阈值过滤，仅对命中的 0–15 个锚点计算 16-bin DFL Softmax。结合分辨率优化，TPU 前向有望从 **30.7 ms 降至 12–16 ms**！

### 2. 赛场实景微调 + “网球 + 桶”双类别联合检测（决赛杀手锏）

- **数据微调**：采集赛场实景 200–400 张图片，重点覆盖 **1 m 正前、2.4 m 远球、运动模糊帧、底部裁切贴脸球（类似 `5cm.jpg`/`10cm.jpg`）、场地黄绿/红色干扰物**，用赛事球微调 YOLOv8n。
- **升级为 2-Class 模型（`class 0 = tennis`, `class 1 = bucket`）**：
  - 增加第 2 个类别对 YOLOv8n 推理时间几乎**零开销（< 0.2 ms）**。
  - **双重红利**：
    1. **追球阶段“免费”感知桶方位**：还没抓球之前就已记录桶在画面左侧还是右侧，抓起球后无需盲转 315°，直接朝最短角转向桶！
    2. **彻底终结纯色块误检**：用 YOLO 检桶框 + 框内主色度比例复核，完全免疫赛场红色标语、衣服、地面反光干扰；在贴近桶满屏（`area > 0.7`）YOLO 框不稳定时，无缝由高速色块覆盖率接管最后 20 cm 停车！

### 3. 抗底部裁切的稳健测距 + 轻量化色彩复核

- **抗裁切距离代理**：实拍样图 `grab_pos.jpg` 显示在 11.5 cm 抓距时球底距画底仅 ~20 px，再近 2 cm 即裁底导致 `h` 被削短、`w*h` 失真。利用刚体球几何特性：
  - 未裁底时：等效直径 $d_{\text{eff}} = \sqrt{w \cdot h}$；
  - 底部贴边但左右未出画时：**水平宽度 $w$ 依然严格满足 $w \propto 1/z$**，直接以 $d_{\text{eff}} = w$ 计算等效面积比 $a_{\text{eff}} = \frac{w^2}{W \cdot H}$！
  - 这样在贴脸临界区距离读数依然单调准确，彻底避免误触发反复退车。
- **5 µs 颜色一致性门槛**：对 YOLO 输出的网球候选框，在原 I422 帧中心 5×5 网格采样 $(U, V)$ 验证是否落入网球黄绿特征区间（排掉灰色/黄色纸箱等假阳性），从而可将 `--conf` 从 `0.5` 安全放宽至 `0.35–0.40`，大幅提升远球与运动模糊帧召回率。

---

## 五、方向三：底盘控制与运动学优化（1 m 趋近 5 s → 1.6 s，且更稳更准）

### 1. 启用 ESP32 硬件编码器闭环与里程计（`tt_pid_test` 实证可用）

检查原卡 `/root/AKA-00/tools/tt_pid_test` 二进制符号，证实本车 ESP32 底盘固件**已原生实现** `TtPidChassis::get_encoder(int&, int&)`（4680 PPR 正交编码器）和 `TtPidChassis::move_distance(dir, speed, target)`，而当前 `akars/src/motor.rs` 只用了开环 `CMD_SET_SPEED`！

- **短期立效（不改协议）**：
  - 将 `/root/akars.toml` 的 `[motor] speed_scale` 从极保守的 `50` 逐步拉升至 `75–85`，彻底释放被锁死的底盘速度（当前 1 m 爬行仅用到 ~22% PWM！）。
  - 把粗糙的三档阶梯速度（`35/27/22`）升级为**基于估距 $z = k / \sqrt{a}$ 的连续平滑速度规划**：
    $$v(z) = \mathrm{clamp}\!\left(v_{\min} + k_v \cdot (z - z_{\text{brake}}),\; v_{\min},\; v_{\max}\right)$$
    远处满速冲刺（`65–80`），距球 30–35 cm 起平滑减速，利用面积增长率 $\dot{a}$ 预测制动提前量，在 `grab_area` 甜区精准一次性刹停（`CMD_BRAKE`），**消灭“冲过头→退车→再追”**。
- **中期升级（接入编码器协议）**：
  - 核实 ESP32 `GET_STATUS` / `CMD_MOVE_DISTANCE` 协议帧并在 [motor.rs](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs) 封装：
    1. **实时 2D 里程计 $(x, y, \theta)$**：用于决赛桶位航向记忆、有界探索、精确转角；
    2. **防卡死/防打滑检测**：下发驱动但连续 300–500 ms 编码器增量为 0 时，立即递增起步助力或触发脱困，取代原车盲目的 `crawl` 高速猛踢；
    3. **电池电压无关的精准定位**：即使电量从满电降到 70%，减速距离与转向角保持一致。

### 2. 消灭 700 ms 开环盲转：偏心目标点闭环视觉伺服

- **现状缺陷**：[robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1172-L1213) 追球瞄准图像中心 $W/2 = 320$，停稳后再做 `2 × (250 + 100) = 700 ms` 开环盲转补偿夹爪相对相机的横向安装偏距 $\Delta X$。这既每球白亏 **0.7 秒**，又受地面摩擦与电量波动影响。
- **闭环替代方案**：
  - 按小孔成像原理，夹爪正前方距离 $z$ 处的球在像面中的目标横坐标随距离（面积比 $a$）单调平滑偏移：
    $$u_{\text{target}}(a) = \frac{W}{2} + u_{\text{grab\_offset}} \cdot \sqrt{\frac{a}{a_{\text{grab}}}}$$
  - 实拍 `grab_pos.jpg` 中，处于最佳夹取位置的球中心仅偏移画心约 40–50 px（完全在画面中段，无出画风险！）。直接在 `handle_detections` 中把偏差定义为 `offset = ball_cx - u_target(ema)`。
  - **效果**：当小车按距离曲线刹停在抓距时，**球已闭环精确停在夹爪中心正前方**，`grab_turn_count` 直接设为 **0**（每球净省 **0.7 s**，10 球净省 **7 s**，且抓取对准精度大幅提高！）。

### 3. 30 FPS 下的连续 PD 差速伺服（消灭“锯齿走法”）

当前 `Straight → Correcting → Settling(100ms)` 脉冲模式是针对 17 FPS 高延迟的妥协（且原卡 `lane_break_px = 18` 过严，导致频繁停顿抖动）。在方向一将控制频率提到 **28–30 FPS** 后：
- **中远距离（`area < turn_inplace_area`）**：改用**带微分阻尼的连续 PD 差速**：
  $$\Delta v = \mathrm{clamp}\!\left(K_p \cdot e_t + K_d \cdot \frac{e_t - e_{t-1}}{\Delta t},\; -\Delta v_{\max},\; +\Delta v_{\max}\right)$$
  配合适当死区（远距 ±15 px，近距按球宽比例微调），高速直奔目标球、边走边柔顺对准，彻底取消 100 ms 静置期。
- **近距离停稳确认**：将固定 `grab_confirm_ms = 200~300 ms` 改为**动态稳态确认**——连续 **2 帧**（30 FPS 下仅 **67 ms**！）满足 `|offset| <= margin`、`a_eff ∈ [grab_min, grab_max]` 且帧间位移 `|Δcx| < 6 px`、`|Δw| < 6 px`（证明车已真正刹停不滑行），立即下爪，再省 **150–230 ms**！

---

## 六、方向四：机械臂提速与“手-车并行”重叠（最大单项收益：3.7 s → ~1.1 s）

[arm.rs](file:///c:/Users/HP/Desktop/os/akars/src/arm.rs#L89-L107) 的阻塞抓取序列是初赛耗时第一大户。将阻塞 `arm.grab()` 改造为**非阻塞状态机 + 分轴独立时间 + 手车并行**：

```mermaid
sequenceDiagram
    participant Chassis as 底盘运动
    participant Arm as 机械臂 (ZP10S)
    participant Vision as 视觉/主循环 (30 FPS 不中断)

    Note over Chassis,Vision: 阶段 1: 接近与预下探重叠
    Chassis->>Chassis: 高速平滑减速逼近 u_target(a)
    Vision->>Arm: area >= 0.12 (确认不遮镜头): 预降至贴地悬停位 (T=350ms)
    Chassis->>Chassis: 预测提前刹车, 67ms 稳态确认停稳

    Note over Chassis,Vision: 阶段 2: 极速抓取 + 闭爪即验
    Arm->>Arm: 最后落位 (100ms) + 快速闭爪 (T=220ms, settle 260ms)
    Arm->>Vision: PRAD 快速初验 (~25ms)
    alt 初验 Missed (空合)
        Arm->>Arm: 直接快速张爪回 READY (省去 1.2s 抬臂!)
        Chassis->>Chassis: 短退 120ms 重抓
    else 初验 Held (已夹住)
        Note over Chassis,Vision: 阶段 3: 抬臂与转向找桶并行重叠!
        Arm->>Arm: 开始抬臂至 LIFT (T=400ms)
        Chassis-->>Chassis: 延迟 180ms 待球离地 -> 立即朝桶先验方向旋转!
        Arm->>Vision: 抬臂完成时非阻塞 PRAD 复验 (防途中掉球)
    end
```

### 具体改造要点

1. **分动作独立 `time_ms` 配置（告别全轴写死 1000 ms）**：
   - 在 `ArmConfig` 拆分为 `lower_time_ms`（建议实测起始 400 ms）、`close_time_ms`（220–300 ms，利落合爪反而比慢合更不易把圆球顶滚）、`lift_time_ms`（400–450 ms）、`release_time_ms`（**150 ms**——当前 `arm.release()` 竟然用 1000 ms 慢悠悠张爪！改成 150 ms 瞬间松手落球，初赛直接再省 0.4–0.8 s！）。
   - 对应的等待时间仅比运动时间多留 `30–60 ms` 机械余量（而非当前 `T=1000` 却 `sleep=1500` 白等 500 ms），总纯抓取机械耗时可从 **3,700 ms 压到 ~1,100–1,300 ms**。
2. **多舵机同步发包 & 非阻塞串口回读**：
   - 同一动作的 `servo0/1/2` 合并为一次串口写入（验证 ZP10S 是否支持 `{#000P...T...!#001P...T...!}` 组指令，即使拆包也只做一次写缓冲，不逐条 `tcdrain`）。
   - [serial.rs](file:///c:/Users/HP/Desktop/os/akars/src/serial.rs#L39-L55) 的 `read_byte` 改为 `poll()` + 32 字节块读（消除 2 ms 轮询睡眠抖动），缩短 `PRAD` 查询耗时。
3. **预下探（Pre-Lower）与边抬边转（Lift-While-Turning）**：
   - **合规核对**：初赛仅限制“开始时机械臂处于规定初始姿态”，任务启动后全程自主。需现场拍一帧验证悬停预降位是否遮挡摄像头底部或擦地；只要不遮镜头，即可与末段减速完全并行，把“下探”时间几乎归零。
   - **两段式 `PRAD` 校验**：闭爪后 25 ms 初验（空爪秒放弃，不白抬臂），抬臂到位后二次非阻塞复验（防抬臂途中掉球）。球离地 ~180 ms 后底盘即可启动转向找桶，把抬臂后半段与找桶旋转完全重叠！
4. **投完球“退车 + 收臂”并行（决赛提速）**：
   - 球离爪 `200 ms` 确认已落入桶内后，**同时下发 `arm.grab_pos(T=300ms)` 与底盘倒车**（合并当前串行的 `DepositHome` 和 `Backoff`），且倒车可带轻微弧度转向场地中心，直接进入下一球搜索视角。

---

## 七、方向五：找桶、趋近与投放优化

1. **有向找桶（消灭“桶在左却右转 315°”）**：
   - **优先级 1（视觉记忆）**：追球阶段若采用 2-Class YOLO（或低频顺带跑一次 0.5 ms 色块 LUT 扫描），持续记录最近看到桶的方位（左/右及相对偏角）。
   - **优先级 2（编码器航向记忆，决赛核心）**：每次成功入桶时将里程计的桶坐标更新为 `(x_b, y_b)`；下次抓完球直接按 $\Delta\theta = \mathrm{atan2}(y_b - y, x_b - x) - \theta$ 决定左转还是右转！
   - **优先级 3（配置先验，初赛保底）**：在 `[bucket]` 增加 `initial_search_dir = "left" | "right"`，按初赛公告桶位赛前配置（完全符合“可调参、任务启动后全程自主”规则）。
2. **桶目标几何过滤 + 夹爪偏心同步**：
   - 在色块连通域筛选中，除 `min_area_fullres` 外增加：质心高度约束（排除画面上方天花板/横幅干扰）、填充度 `area / (w * h) >= 0.35`（排除细碎反光）、合理长宽比 `0.3 <= w/h <= 3.0`。
   - 桶趋近与投放对准同样加入可配置的 `bucket_cx_offset_px`（补偿夹爪偏心），使球心直接悬于桶口中央而非擦桶沿弹飞。
3. **高速平稳趋近 + 宽容高效投放**：
   - 提速 `approach_speed`（如 `55–70`），采用连续距离减速替代过早切入的 `area_brake = 0.50` 慢爬（让最后 25 cm 才降速）。
   - 放宽近桶对准死区：桶口宽度远大于球，按桶宽动态设定死区 `max(20, bucket.w / 6)`，且近桶原地对准改用**比例降速**（而非全速 `search_speed` 左右打乒乓直到 2 秒超时）。
   - 缩短 `brake_ms`（从 350 ms 逐步实测压至 150–200 ms，前提是不撞桶、球不惯性前飞越过桶沿），配合快速张爪 `T=150 ms`。

---

## 八、方向六：决赛 10 球多球连续作业专项策略（2.4 m × 2.4 m）

决赛先比**有效入桶数（满分 10 球）**，满球后再比用时，因此**“零卡死 + 高把握优先 + 高效巡航”**是核心：

1. **多球智能评分选球（取代单纯 `max area`）**：
   $$\text{Score}(b) = w_1 \sqrt{a_b} - w_2 \frac{|cx_b - W/2|}{W/2} - P_{\text{edge}}(b) - P_{\text{cluster}}(b) - P_{\text{cooldown}}(b)$$
   - **优先抓正前方近球**：减少大幅原地转向耗时。
   - **近壁/双球粘连降权**：如果两球在画面中非常贴近（可能互相顶开夹爪），先抓孤立好抓的球。
   - **失败区域冷却（Cooldown）**：同一方向连续 2 次抓取 `Missed` 或退车超限放弃，将该方位冷却 15 秒，主动切换目标，避免在一颗卡死角球上耗尽全场时间。
2. **有界探索与堵转脱困**：
   - 原地转满一圈（约 360°）仍未见球 → 执行**有界换位**：转向远离桶/远离高色块障碍的方向直行 0.5 m 再扫视，解决球躲在桶后或死角的问题。
   - 若接入编码器：检测到发速度指令但轮子停转 > 0.5 s（顶墙/卡桶沿），立即自动倒退 250 ms + 转向 60° 脱困；若未接编码器，也给单次 `Chase` / `Approaching` 设超时护栏（例如超过 6 秒面积无单调增长即判定卡住并执行后退重寻）。
3. **赛场工程效率工具（训练卡专用）**：
   - **事件驱动黑匣子（Flight Recorder）**：每帧写一行紧凑 CSV 到 `/run/trace.csv`（内存盘零阻塞），仅在 `GrabStart / Missed / Backoff / Deposit / Lost` 事件时异步保存 1 张缩略 JPEG。插卡即可秒定位每次失误是“识别丢、停偏、滑球还是桶误检”。
   - **训练卡 Wi-Fi 热调参模式**：训练阶段通过 `wifi_switch` + `akars serve` 扩展配置热更新接口（改完参数秒跑下一轮，省去反复拔卡挂载 ext4），比赛冻结版卡保持完全离线自启。

---

## 九、按赛程排期的优先级实施路线图

结合截止日期（**12 月 17 日 23:59 初赛提交**，**12 月 20 日下午决赛**），严格按 **投入产出比（ROI）× 风险可控度** 分四个阶段推进，每个阶段均在测试卡做 10 轮对照 A/B，保留上一版稳定回退点：

| 阶段 | 时间窗口 | 核心改动清单 | 风险 | 预期收益 |
|---|---|---|---|---|
| **P0：止血与基线建立** | 12 月 12 日（答疑当天） | ① 修复 `/root/akars.toml` 字段错位 + 未知键告警；② 修复 `BallTrack`/`BucketVision` 单目标自盲 bug、`Backoff` 丢旧帧与 `Braking` 严苛重置；③ 核实原车 `lift_area` 物理必要性；④ 实测 1 m 基线成绩与 `grab_pos` 偏心像素 $u_{\text{grab\_offset}}$ | 极低 | 消除 40 s 退车死循环与桶口误重置，稳拿第一条初赛有效成绩 |
| **P1：纯应用层大幅提速** | 12 月 13–14 日 | ① 视觉偏心闭环取消 700 ms 盲转；② `arm.grab()` 分轴提速 + 非阻塞化 + 预下探 + 边抬边转 + `release` 150 ms；③ `tpu.rs` 后处理零拷贝稀疏扫描（省 5 ms）+ `image_bridge` SWAR/免重填（省 4 ms）+ `bucket` LUT 加速 + `motor` 合并写去 `tcdrain`；④ 独立采集线程消除 39 ms 拍频；⑤ 放开 `speed_scale` + 连续平滑减速曲线 + 连续 PD 伺服 + 有向找桶 | 低–中 | 帧率 **17 → 25–30 FPS**；初赛单球有效用时从 **~15 s 压到 ~5.5–7.5 s**；抓取/投放成功率升至 **≥ 90%** |
| **P2：模型与进阶提速** | 12 月 15–16 日（16 日晚冻结初赛版） | ① 重导出 16:9 模型（`640×384` 或 `512×288`）+ 截断图内 DFL；② 尝试 `CVI_NN_ForwardAsync` 重叠；③ 如有必要，接入 ESP32 编码器读数 + UVC 固定曝光/白平衡（独立内核测试卡 A/B，达标才合入） | 中 | TPU 前向 **30.7 → 12–18 ms**；系统锁死 **30 FPS**；初赛冲刺 **~4.5–6.0 s** 极速稳定原片 |
| **P3：决赛 10 球专项** | 12 月 18–19 日（20 日参赛） | ① 2-Class（网球+桶）微调模型或低频全帧桶方位记忆；② 编码器 2D 里程计桶位记忆 + 有向秒转；③ 多球代价评分 + 失败区冷却；④ 360° 无球有界换位探索 + 堵转脱困 + 投完边退边收臂；⑤ 3 球 → 5 球 → 10 球全场连测 | 中 | 稳冲 **10/10 有效入桶**，单球均耗时压至 **~6–8 s**（全场 10 球 ~60–80 s 级别） |

---

## 十、验证门控与回退纪律

1. **等价性单测门控**：`post` 稀疏解码、`image_bridge` SWAR 下采样、`bucket` LUT 掩膜均必须与当前实现做**逐像素/逐框零误差对拍单测**（继续保留并扩展 `cargo test --locked` 101 项测试）。
2. **单项实车验收线**：
   - 视觉与测距：1 m 正前 10/10 检出，空场 60 s 零误抓，贴脸临界区零反复退车。
   - 偏心闭环 + 快速抓取：居中与 ±15° 偏置各 10 次，抓取且抬起不掉球 **≥ 9/10**。
   - 有向追桶与投放：正前、左 90°、右 90°、背对 180° 各 5 次，有效入桶 **≥ 90%**。
3. **版本冻结与双卡策略**：永远保留原卡只读备份；12 月 16 日起维护两张测试卡——**“稳妥保底卡”**（已验证 9/10 以上有效率）和**“极限提速卡”**，按现场最终实测中位用时与最佳有效原片提交。
