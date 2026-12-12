# `akars` 第三轮深度审计与第四轮优化方案

> **审计范围**：严格限定在 `akars` 应用代码、模型编译链路与板端配置/启动集成（不动 StarryOS 内核）。  
> **审计方法**：对 Round 3 全量源码（`serial.rs` / `motor.rs` / `arm.rs` / `camera.rs` / `tpu.rs` / `detector.rs` / `image_bridge.rs` / `bucket.rs` / `odometry.rs` / `robot.rs` / `main.rs`）、SG2002 TPU SDK 头文件（`cviruntime.h`）、板端启动脚本（`/etc/init.d/chenlongos-akars`）以及 `tennis-raw.onnx` 逐层 Conv MACs 和多分辨率实拍召回率进行实测审查。

---

## 一、第三轮现状深度审计：发现 10 项真实缺陷与瓶颈

虽然 Round 3 通过了 130 项离线测试、将桶检测提速 13.8× 并将 512×288 模型 ION 内存砍掉 35%，但逐行复查暴露出 **4 项会直接导致实车故障的 P0 缺陷**、**4 项制约极限性能的 P1 瓶颈** 与 **2 项 P2 运维缺口**：

### P0 — 实车必踩的高危缺陷（必须优先修复）

> [!CAUTION]
> 以下 4 项在离线 mock 单测中不会暴露（因为 `Motor::mock()` / `Arm::mock()` 跳过真实 UART 和硬件对齐），但在真实 SG2002 + ESP32 + ZP10S 硬件上会直接导致丢指令、甩头、桶口误倒车或启动报错。

1. **P0-1：`TCIOFLUSH` 摧毁刚写入 UART TX FIFO 的电机与舵机指令**
   - **位置**：[serial.rs](file:///c:/Users/HP/Desktop/os/akars/src/serial.rs#L92-L98)、[motor.rs](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs#L124)、[arm.rs](file:///c:/Users/HP/Desktop/os/akars/src/arm.rs#L191)、[robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L602-L622)
   - **根因**：Round 3 取消了 `cmd_set_speeds()` 与 `send_angles_batch()` 的 `tcdrain()`（16B @ 115200 baud 需约 1.39 ms 走完物理线）。但在追桶阶段，`robot.rs:602` 下发 `motor.drive()` 后仅隔 ~10 µs 就在 `robot.rs:622` 调用 `motor.read_encoder()` → `port.flush()` → **`tcflush(fd, TCIOFLUSH)` 同时清空了 RX 和 TX FIFO**，直接把尚未发出的 `CMD_SET_SPEED` / `CMD_BRAKE` 截断丢弃！`arm.read_pulse()` 同理可能截断刚发的舵机包。
   - **后果**：开启 `use_encoder_odom = true` 后，追桶期间每隔一帧的转向/刹车指令会被硬件静默吃掉。

2. **P0-2：`pre_braking` 与 `turn_inplace_area` 破坏连续 PD，导致居中预刹瞬间突变为 ±30 原地甩头**
   - **位置**：[robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1423-L1473)、[02-prelim-fast.toml](file:///c:/Users/HP/Desktop/os/akars/profiles/02-prelim-fast.toml#L25-L39)
   - **根因**：
     - 在 `02-prelim-fast.toml` 中 `center_margin = 35`（近处约 39 px）而 `lane_break_px = 14`。当球已 `centered == true`（例如 `offset = 25 px`）且前瞻触发 `pre_braking = true` 时，`servo_step` 收到 `engaged = true`，直接跳过 PD 分支落入离散 `advance_steer_phase`，因 `25 > 14` **反而发起一次 ±30 PWM 的原地甩头脉冲，而不是刹车**！
     - 同样，即使未预刹，球面积一跨过 `turn_inplace_area = 0.24`，控制律也会从丝滑连续 PD 断崖式切回离散 ±30 脉冲 + 70 ms 静置，近端剧烈顿挫。

3. **P0-3：桶口静止确认误触发堵转脱困 + `Backoff` 结束未刷新 `fresh_after` + 编码器无熔断**
   - **位置**：[robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L538-L546)、[robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L621-L636)、[motor.rs](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs#L126)
   - **根因**：
     - `BucketPhase::Find` 看到桶确认期间与 `Approaching` 桶口对准确认期间都会主动下发 `motor.standby()` / `motor.brake()`，但 `robot.rs:624` 仅按阶段名判 `moving = matches!(phase, Find | Approaching)`，导致主动刹停被误判为堵转，**在桶口直接触发 250 ms 倒车 + 250 ms 甩头**！
     - 放球尾部 `BucketPhase::Backoff` 走纯定时分支结束（`robot.rs:541`）后未执行 `fresh_after = Instant::now()`，回追球首帧可能吃到倒车途中的陈旧帧。
     - `motor.read_encoder()` 超时高达 35 ms 且无连续失败熔断，若固件偶发无应答会把 30 FPS 直接腰斩至 15 FPS。

4. **P0-4：板端启动接口不一致 + `tpu.rs` 缺少步长/对齐守卫 + 死代码**
   - **位置**：[main.rs](file:///c:/Users/HP/Desktop/os/akars/src/main.rs#L95)、[main.rs](file:///c:/Users/HP/Desktop/os/akars/src/main.rs#L574)、[tpu.rs](file:///c:/Users/HP/Desktop/os/akars/src/tpu.rs#L358-L399)、[tpu.rs](file:///c:/Users/HP/Desktop/os/akars/src/tpu.rs#L605-L669)、[camera.rs](file:///c:/Users/HP/Desktop/os/akars/src/camera.rs#L116)
   - **根因**：
     - 实车 `/etc/init.d/chenlongos-akars` 启动格式是 `./akars <model> --motor /dev/ttyS1 --arm /dev/ttyS2`（无 `hunt` 子命令），而 `RACE-ROUND3.md` 写了 `akars hunt ...` 会直接报参数错误；且 `Cli::default()` 仍默认 `--motor /dev/ttyS3`（硬件实际为 `/dev/ttyS1`）。
     - `tpu.rs` 未校验 `input_tensor.aligned` 行步长与输出张量 `count == n*c*h*w`，编译非 128 对齐宽度模型（如 `320×192`）时会静默错位；`AsyncForward` 缺少 `Drop` 守卫（异常路径泄漏未等待 TPU 任务）。
     - `camera.try_set_exposure_lock()` 从未被调用。

---

### P1 — 制约极限速度与稳定性的 4 项核心瓶颈

5. **P1-1：模型 54.4% 算力仍耗在 P2(`72×128`) 高分辨率头，`512×288` 存在掉回 15 FPS 风险**
   - 我们对 `target/round2/model/tennis-raw.onnx` 进行了精确逐层 Conv MACs 剖析与 6 张实拍图多分辨率召回实测：

| 输入分辨率 | 总 Conv MACs | 相对 `640×480` | 相对 `512×288` | P2 头占比 | `60cm.jpg` | **`160cm.jpg`** | `grab_pos.jpg` | CV181x 128B 硬件对齐 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `640×480` | 3.403 GMACs | 1.00× | 2.08× | 54.4% | 0.901 | 0.840 | 0.925 | 原生对齐 |
| `512×288` (R3) | 1.633 GMACs | 0.48× | 1.00× | 54.4% | 0.886 | 0.829 | 0.940 | 原生对齐 (`512%128=0`) |
| **`384×224` (R4 稳妥档)** | **0.953 GMACs** | **0.28× (3.6× 快)** | **0.58× (1.7× 快)** | 54.4% | **0.842** | **0.803** | **0.916** | **原生对齐 (`384%128=0, 192%64=0`)** |
| **`320×192` (R4 极限档)** | **0.681 GMACs** | **0.20× (5.0× 快)** | **0.42× (2.4× 快)** | 54.4% | **0.833** | **0.803** | **0.928** | 需 384B 步长写入或 `--aligned_input=False` |

   - **核心洞察**：`tennis.onnx` 的 P2(stride 4) 头在 `320×192` 上输出 **`80×48` 网格**，横向分辨率等价于标准 `640×384` YOLOv8 的 P3(stride 8)！因此在 160 cm 远球上置信度仍高达 **0.803**，同时 MACs 骤降到 **`512×288` 的 42%（`v4` 的 20%）**，且 `640×360 → 320×180`（上下补 6 px 黑边得 `320×192`）是**精确 2:1 整数盒式降采样**（SWAR 零乘法），彻底锁定 **满帧 30.0 FPS + <15 ms 端到端延迟**！

6. **P1-2：`pre_lower` 预降机械臂实际省下 0 ms，且空合未做防复错后退**
   - [robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1380-L1389) 虽提前将臂降到 70% 位置，但进入 `GrabPhase::Turn` 后（[robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1828-L1834)）仍调用完整 `arm.lower()`（420 ms）并等待完整 `grab_settle_pre_close_ms`（480 ms），**净节省时间为 0 ms**！
   - 闭爪早检（`verify_after_close`）发现空合时仅原地张爪回追，车仍在同一死角坐标，极易连续抓空。

7. **P1-3：桶口自适应死区过大（±96 px 易掉桶外）+ 找桶首见滑行 + 双重刹车 + 高光空洞撞桶**
   - [bucket.rs](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L1095-L1101)：近桶 `w = 580` 时 `r.w / 6 = 96 px`（占全屏 15%），可能导致球落在桶沿外。
   - [bucket.rs](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L952)：`Find` 阶段首见桶用 `motor.standby()` 滑行，高速找桶（42 PWM）会滑过头丢目标。
   - [bucket.rs](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L1031-L1039)：`Approaching` 先等 `confirm_frames.max(2)` 帧刹车，随后再启 `Braking { brake_ms }`，重复刹车白浪费 70–100 ms。
   - 强光下红/蓝桶高光处掉饱和度产生空洞，仅看前景像素比 `area_ratio` 容易迟迟不到 0.90 而顶翻桶。

8. **P1-4：异步 TPU 未与帧采集/预处理流水化 + 4 处残留热路径堆分配 + 编码器尚未闭环用于制动与多球记忆**
   - `tpu.rs:568`（`Vec<Detection>`）、`tpu.rs:579`（`Vec<RawTensor>`）、`motor.rs:360`（`vec![0u8; len]`）、`arm.rs:80`（`String`）仍在热路径每帧分配堆内存。
   - `robot.rs:693` 的 `async_tpu` 只重叠了偶发的桶提示与编码器，未把**当前帧控制 + 下帧等待/预处理**与 TPU 硬件执行彻底解耦；且编码器仅做了里程计与堵转，未用于**真实车速制动曲线、定距倒车/定角微调、零等待停稳判定**；决赛多球期视野中顺带看到的其他球全部被丢弃，每次投桶后仍盲转找球。

---

### P2 — 运维与现场标定缺口

9. **P2-1**：`02-prelim-fast.toml` / `03-finals-10ball.toml` 开启了 `use_encoder_odom = true`，但尚无一键自动测出左右编码器极性（镜像安装电机常有一侧反转）和实车 `pre/fwd/post` 帧时的现场自检工具。
10. **P2-2**：`/etc/init.d/chenlongos-akars` 写死启动 `yolov8n_tennis_v4.cvimodel`，切换 `tennis384-raw.cvimodel` / `tennis320-raw.cvimodel` 缺少与配置联动的平滑机制（如 `akars.toml` 可选覆盖或 `/root/switch-mode.sh` 一键切档）。

---

## 二、第四轮（Round 4）全栈优化方案（仅针对 `akars`）

设计原则：**正确性铁律优先（先清零全部 P0 + 补全硬件级回归单测），再用算法与系统架构突破 30 FPS 满帧与单球 < 4.5 s / 10 球高稳清场上限**。

### 工作流 R4-1：P0 硬件与控制缺陷彻底清零（Correctness First）

1. **串口 TX/RX 解耦与零分配协议层**（`serial.rs` / `motor.rs` / `arm.rs` / `linux.rs`）
   - `SerialPort` 拆分 `flush_rx()`（`TCIFLUSH`）与 `flush_io()`（`TCIOFLUSH`，仅 `open()` 用）；`motor.read_encoder()` 与 `arm.read_pulse()` 严禁触碰 TX FIFO。
   - `Motor` 维护 `commanding_motion: bool`（`drive` 非零置 `true`，`brake`/`standby` 置 `false`），作为 `odom.check_stall()` 唯一真值，彻底消灭桶口误脱困。
   - `Motor::read_encoder()` 超时收紧为 **10 ms**，加入**连续 3 次失败自动退避熔断**（退避 2 s 后探测恢复），并将 `read_frame` 改为栈缓冲 `[u8; 64]`（零堆分配）。
   - `Arm::send_angles_batch` 改用栈 `[u8; 96]` 格式化，消除热路径 `String` 分配。
2. **控制律统一与状态机收口**（`robot.rs` / `bucket.rs`）
   - `pre_braking == true` 直接执行 `motor.brake()`，严禁落入 `advance_steer_phase` 甩头。
   - 当 `chassis.pd_kp > 0.0` 时，连续 PD 贯穿 `0..grab_area` 全程（近端平滑衰减最大差速，内轮保持 `≥ 1`），仅在 `engaged && !centered` 时以连续比例原地对准，消除 `turn_inplace_area` 处断崖式切回脉冲的顿挫。
   - `BucketPhase::Backoff` 结束、堵转脱困结束、盲转结束统一刷新 `fresh_after = Instant::now()`；`BallTrack::select_with_odom` 同步使用 `effective_ball_area_ratio`。
3. **CLI、TPU 对齐守卫与驱动钩子收口**（`main.rs` / `tpu.rs` / `config.rs`）
   - `Cli::default().motor` 修正为 `/dev/ttyS1`；同时兼容 `akars hunt <model>` 与 `akars <model>` 两种调用方式（防止脚本/文档误用）。
   - `[camera]` 或 `[chassis]` 新增 `lock_exposure = false`，在 `run_hunt` 打开相机后按配置调用 `camera.try_set_exposure_lock(true)`（老内核自动降级打印提示）。
   - `tpu.rs` 为 `AsyncForward` 实现 `Drop` 守卫（未 wait 时自动 `CVI_NN_ForwardWait` 防句柄泄漏）；启动时强制校验输入/输出张量 `aligned` 与行步长（支持 64/128B 对齐步长写入，禁止静默越界或错位）。

---

### 工作流 R4-2：超高速原生 6 头模型（`384×224` + `320×192`）与专用 SWAR 降采样

1. **双分辨率纯 INT8 `--quant_output` 原生 6 头模型编译与 CV181x 模拟器全量对拍**
   - **`tennis384-raw.cvimodel`**（`384×224`，0.953 GMACs，比 `512×288` 少 42% MACs，天然满足 CV181x 128B/64B 硬件对齐，零风险首选竞速模型）。
   - **`tennis320-raw.cvimodel`**（`320×192`，0.681 GMACs，比 `512×288` 少 58%、比 `v4` 少 **80% MACs**，实拍 160 cm 仍达 0.803 置信度！配合 `tpu.rs` 对齐行步长支持或 `--aligned_input=False`，直接压进 ~10 ms 级 TPU 前向）。
   - 同步验证 `pyruntime_cvi` CV181x 模拟器 6 张实拍图 + 负样本空图（确保低分辨率 INT8 零误检）。
2. **`image_bridge.rs` 专用零分配核 + Stride-Aware YUV 写入**
   - 新增 **精确 2:1 `640×360 → 320×180`（+ 6 px 黑边 → `320×192`）`u64` SWAR 降采样核**：Y 平面每 2×2 块无乘法平均，I422 U/V 平面融合 2×4 降采样至 `160×90`，支持任意目标行步长 `y_stride / uv_stride`（完美兼容 CV181x 384B 对齐！），预计 host 耗时 **< 35 µs（C906 < 0.7 ms）**，零分配。
   - 新增 **精确 5:3 `640×360 → 384×216`（+ 4 px 黑边 → `384×224`）零分配定点核**，跳过静态黑边。
3. **TPU 热路径 100% 零堆分配 + 真正流水线重叠**
   - `YoloModel` 内置复用 `det_buf: Vec<Detection>`，栈数组 `[RawTensor; 8]` 替代 `Vec<RawTensor>`，实现每帧 `allocs == 0`。
   - **真异步双阶段流水线**：在 `latest_frame && async_tpu` 下，收到帧 `N` 后预处理并立即 `CVI_NN_ForwardAsync(N)`，**在 TPU 执行帧 `N` 的 ~10–18 ms 窗口内**并行执行：① SWAR+LUT 桶方位提示（~0.3 ms）；② 非阻塞编码器读取与里程计更新（~1.5 ms）；③ `std::thread::yield_now()` 让出单核 C906 给 `capture` 线程完成帧 `N+1` 的 USB 读取，最大限度消除单核调度抖动。
   - 若板端实测重模型仍 >20 ms，预留 `CVI_NN_CloneModel` 双缓冲输入槽可选开关（共享权重零额外权重 ION）。

---

### 工作流 R4-3：编码器真闭环控制 + 机械臂动作真并行（初赛冲刺 < 4.5 s）

1. **物理真速度前瞻制动与零等待停稳（`robot.rs` + `odometry.rs`）**
   - `Odometry` 新增实时线速度 `v_mm_s` 与角速度 `omega_rad_s` 估计（带一阶低通滤波与时间窗校验）。
   - 当 `use_encoder_odom` 健康在线时：
     - **运动学精准制动距离**：$d_{\text{brake}} = \frac{v^2}{2 a_{\text{dec}}} + v \cdot \tau_{\text{lat}}$，按真实车速而非带噪框面积导数动态提前收油刹车，使冲刺上限可安全推高至 **80–90 PWM** 且停点不受电池压降/地面摩擦影响！
     - **零等待停稳下爪**：一旦 `engaged && centered` 且编码器实测 `|v| < stop_v_mm_s`（物理已停稳），**1 帧内立即触发抓取**，无需苦等 3 帧视觉稳态确认（再省 **70–100 ms**）。
     - **定距后退 / 定距离桶**：`backoff_pulse` 与 `BucketPhase::Backoff` 支持编码器距离提前结束（如退满 `90 mm` / `140 mm` 即刻刹停，保留 `ms` 作为安全超时上限），彻底消除满电退太远、低电退不够的问题。
2. **真·预降提速 + 空合智能脱离**
   - `Arm` 新增 `lower_finish()`（由 `pre_lower` 70% 位置快速落完最后 30%，默认 `pre_lower_finish_ms = 160`、`pre_lower_settle_ms = 200`），且仅在 `robot.arm_pre_lowered == true` 时启用，**真正兑现 280 ms/球 提速**！
   - 若 `verify_after_close` 或抬臂后判 `Missed`，自动执行一次短后退脉冲（~140 ms 或 60 mm）+ 重置跟踪再逼近，杜绝原地死循环空夹。
3. **机械臂姿态保护**：
   - `pre_lower` 增加最小触发面积与偏心门限，并在 `config.rs` 显式校验 `pre_lower_area < grab_area`，避免过早伸臂遮挡摄像头下沿。

---

### 工作流 R4-4：桶视觉与投桶全链路极致加速（SWAR + 抗高光 + 极速投桶）

1. **8 字节 `u64` SWAR Chroma Guard 加速**（`bucket.rs`）
   - 在 `detect_boxes_fused` 内层循环中，对 `Red (LowV 120)` / `Blue (LowU 120)` 先做 8 字节并行位运算快筛：`((word | word.wrapping_add(0x0808_0808_0808_0808)) & 0x8080_8080_8080_8080) == 0`，3 条 RISC-V 指令跳过 8 个色度点（16 像素），全帧非桶背景扫描速度再提 **3–4×**，且与逐点路径 100% 位精确。
   - `run_tennis_hunter` 启动时预热 `ColorLut`（~3 ms），消除首次找桶的冷启动毛刺。
2. **投桶精度与速度双保险**
   - 修正近桶自适应死区上限：`cfg.center_dead_zone.max((r.w / 14).min(45))`（防 ±96 px 掉出桶沿）。
   - `BucketPhase::Find` 看到桶即发 `motor.brake()`（取代 `standby()` 滑行），且当 `r.area_ratio >= 0.06`（大面积清晰桶）时 1 帧即转入 `Approaching`（再省 60–100 ms + 防滑行丢桶）。
   - 消除 `Approaching → Braking` 双重刹车等待：近桶对准首帧即入 `Braking`（`Braking` 自身已逐帧校验至到期），每球再省 **70–100 ms**。
   - **抗高光空洞覆盖率**：当 `fill_ratio >= 0.65` 且外接框占满视野（`w >= 0.90*W && h >= 0.85*H`）时，用 `area_ratio.max(bbox_ratio * 0.90)` 补偿强光反射空洞，防止顶翻桶。

---

### 工作流 R4-5：决赛 10 球空间智能（`ArenaMap` 世界坐标多球地图）

- 在 [odometry.rs](file:///c:/Users/HP/Desktop/os/akars/src/odometry.rs) 中新增零分配 `Copy` 结构体 `ArenaMap`（固定 12 槽，每个槽保存 `(x_mm, y_mm, seen_at, confidence)`，`RobotState` 依然保持 `Copy`！）：
  1. **顺手建图**：追球期间每帧将视野中**所有**通过置信度阈值的非当前目标球投影到世界坐标并刷新 `ArenaMap`（TTL 15 s，200 mm 内合并更新）。
  2. **抓完删点**：成功抓取某球后从 `ArenaMap` 移除该坐标附近记录。
  3. **投桶后秒切下一球**：放球倒车完成后，查询 `arena_map.nearest_ball_turn_hint(&odom, now)` —— 直接朝记忆中最近的一颗未抓球方向高速旋转，**无需盲转 180°–360°**，10 球决赛预计再省 **10–15 秒**！
  4. **回桶路径权重**：在多球 `acquisition_score` 中，若已记住桶位坐标 `bucket_xy`，对距离桶更近的候选球给予轻微加成（+15%），缩短「抓球 → 回桶」总往返里程。

---

### 工作流 R4-6：现场一键自检标定工具与板端一键切档

1. **新增 `akars selfcheck` 子命令**（[main.rs](file:///c:/Users/HP/Desktop/os/akars/src/main.rs)）
   - 5 秒内依次自动验证并输出可读报告：
     1. 相机分辨率 + 30 帧真实 FPS / P95 抖动；
     2. 指定 `.cvimodel` 的输入/输出格式、对齐状态 + 20 帧真实 TPU `pre/fwd/post` P50/P95 耗时；
     3. 电机串口 `CMD_INIT` + `0x22` 编码器响应（可选 `--move-cal` 架空短转 250 ms 自动探测并打印准确的 `encoder_left_sign` / `encoder_right_sign`！）；
     4. 舵机 `PRAD` 读回连通性检查；
     5. 实时桶色 HSV 均值 + LUT 检测读数。
2. **`detect` 子命令增强**：打印输入/输出张量形状与 `pre / fwd / post` 毫秒耗时，方便板端一行命令对比 `v4` / `tennis512-raw` / `tennis384-raw` / `tennis320-raw`。
3. **板端无痛切档脚本 `/root/switch-mode.sh`**：一条命令同步切换 `/root/akars.toml` 与软链接模型 `/root/active.cvimodel`（`safe` / `prelim384` / `prelim320` / `finals384` / `finals320`），不再手工改启动脚本。

---

## 三、预期性能与正确性收益汇总

| 维度 | Round 3 现状 | Round 4 目标 | 验证方式 |
|---|---|---|---|
| 硬件稳定性 | 存在 `TCIOFLUSH` 丢指令、`pre_braking` 甩头、桶口误堵转 | **4 项 P0 全部清零 + 专项单测覆盖** | 主机单测 + 板端 `selfcheck` |
| 模型算力 & 帧率 | `512×288` (1.633 GMACs，边缘逼近 33 ms 线) | `384×224` (**0.953 GMACs**) / `320×192` (**0.681 GMACs**, 5× 低于 `v4`)，**稳锁 30.0 FPS** | CV181x 模拟器 + 板端 `detect`/`selfcheck` |
| CPU 热路径开销 | 桶检 89.5 µs，热路径残留 4 处堆分配 | 桶检 SWAR 再提速至 **~25–40 µs**，全热路径 **0 堆分配**，2:1 缩放 **< 35 µs** | `round4_bench` Counting 分配器 |
| 单球初赛耗时 | `pre_lower` 未省时 + 桶口双刹 + 3 帧停稳等待 | 真预降省 ~280 ms + 编码器停稳省 ~80 ms + 桶口去重省 ~150 ms → **单球净省 ~0.6–1.0 s** | 实车 1 m 连续录像 A/B |
| 10 球决赛效率 | 投桶后盲转找下一球 | `ArenaMap` 记忆直转 + 桶近球优先 → **10 球累计省 10–15 s** | 多球仿真单测 + 场内实测 |

---

## 四、待确认决策（供您拍板后立即进入 Round 4 实施）

1. **模型组合**：是否同时编译并内置 **`tennis384-raw.cvimodel`**（0.953 GMACs，原生硬件对齐零风险）与 **`tennis320-raw.cvimodel`**（0.681 GMACs，精确 2:1 SWAR 降采样极限帧率）两份模型到 Round 4 测试卡（同时仍保留原车 `v4` 供回退）？
2. **默认启动方式**：是否同步更新 Round 4 镜像的 `/etc/init.d/chenlongos-akars`（仅改根分区启动脚本，不动内核）使其读取 `/root/active.cvimodel` 软链（默认指向安全基线 `v4`），以便板端用 `/root/switch-mode.sh` 一键在安全基线 / 初赛竞速 / 决赛 10 球之间切换？
