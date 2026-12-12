# `akars` 第二轮（Round 2）深度审计报告与第三轮（Round 3）优化方案

本报告基于对 GPT 第二轮全部改动（[RACE-ROUND2.md](file:///c:/Users/HP/Desktop/os/akars/RACE-ROUND2.md)、11 个修改的源码文件、2 个新增模块 [frame_feed.rs](file:///c:/Users/HP/Desktop/os/akars/src/frame_feed.rs) / [race_trace.rs](file:///c:/Users/HP/Desktop/os/akars/src/race_trace.rs)、[profiles/race-card.toml](file:///c:/Users/HP/Desktop/os/akars/profiles/race-card.toml)、全部 `scripts/round2-*` 脚本与 `target/round2/` 产物）的逐行复核，并额外完成了 WSL 全量测试验证（111 单元 + 1 集成测试全过）、原卡 `tt_pid_test` 反汇编核对、以及 `yolov8n_tennis_v4.cvimodel` 与 `tennis512-mixed.cvimodel` 的模型结构对比。

---

## 一、第二轮优化完成情况总评

GPT 第二轮的**工程纪律和安全性很扎实**（整卡打包校验、112 项测试全绿、默认保守回退策略、反汇编核实编码器协议），但**存在 4 处高危逻辑/性能陷阱**，且**多数提速能力默认关闭或只做了一半**，按当前默认配置装卡跑初赛，总耗时与第一轮相比几乎没有实质缩短。

### 1. 验收通过的扎实进展

| 模块 | 已落地改动 | 复核结论 |
|---|---|---|
| **整卡打包与回退** | `scripts/round2-rootfs.sh` + `scripts/round2-card.py` + `profiles/race-card.toml` | ✅ 完整产出可校验整卡镜像与 SHA-256，原卡回退清晰，[config.rs](file:///c:/Users/HP/Desktop/os/akars/src/config.rs#L427-L445) 正确识别未知/错段键并已将 `grab_verify`/`grab_close_tolerance_deg` 迁回 `[arm]`。 |
| **FP32 后处理稀疏化** | [tpu.rs](file:///c:/Users/HP/Desktop/os/akars/src/tpu.rs#L477-L483) + [detector.rs](file:///c:/Users/HP/Desktop/os/akars/src/detector.rs#L128-L146) | ✅ 零拷贝借用 `&[f32]` + 单类只扫分数行；主机基准 `7.92 → 2.52 µs`，每 300 帧减少 300 次大块堆分配。 |
| **I422→I420 1:1 快路径** | [image_bridge.rs](file:///c:/Users/HP/Desktop/os/akars/src/image_bridge.rs#L526-L531) & [L640-L657](file:///c:/Users/HP/Desktop/os/akars/src/image_bridge.rs#L640-L657) | ✅ Y 平面整段拷贝 + 8 字节 SWAR 色度平均，字节指纹与原实现完全一致。 |
| **双轮合并发送 & 编码器探针** | [motor.rs](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs#L133-L187) | ✅ 左右轮 `CMD_SET_SPEED` 合并单次 16 字节写出；反汇编原卡 `tt_pid_test` 的 `TtPidChassis::get_encoder` 证实 opcode **`0x22`（34）** 及大端 `(i32, i32)` 格式准确无误。 |
| **单目标防自盲 & 桶刹车宽限** | [robot.rs](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L694-L707) + [bucket.rs](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L241-L246) & [L853-L885](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L853-L885) | ✅ 单球/单桶大位移放宽至 `0.35W` / `0.40W`；桶口刹车容忍 2 帧抖动且退回 `Approaching` 而非直接重置 `Find`。 |
| **飞行记录器** | [race_trace.rs](file:///c:/Users/HP/Desktop/os/akars/src/race_trace.rs) | ✅ 独立写线程 + 有界 `sync_channel(128)` 限量丢行不阻塞控制主循环，状态切换自动 flush。 |

---

## 二、实锤定位的 8 个隐藏缺陷与性能陷阱（必须修正）

> [!CAUTION]
> 以下前 4 项在开启对应 Round 2 新功能或替换候选模型后会**直接触发抓取失败、性能倒退或状态误重置**，务必在第三轮最优先修复。

### 🚨 缺陷 1：`grab_turn_count = 0` 被代码强行改回 `1`，开启 `grab_offset_px` 会双重补偿抓空！
- **代码定位**：[robot.rs:1494-1505](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1494-L1505)
  ```rust
  fn blind_turn_plan(cfg: &config::Config) -> Vec<TurnStep> {
      let turns = cfg.grab.grab_turn_count.max(1);
  ```
- **影响**：[RACE-ROUND2.md](file:///c:/Users/HP/Desktop/os/akars/RACE-ROUND2.md#L23) 指导用户在标定 `grab_offset_px` 后“联动降低 `grab_turn_count` 避免重复补偿”。但此处 `.max(1)` 导致即便配置 `grab_turn_count = 0`，仍会强行执行 **1 次 250 ms 盲转 + 100 ms 静置（350 ms）**，不仅省不下时间，还会把已经闭环对准夹爪的球反手甩偏导致必空！

### 🚨 缺陷 2：候选模型 `tennis512-mixed.cvimodel` 实为 9,936 锚点（Stride-4 P2 头）+ 缩放路径 8 次/帧堆分配，上板大概率比原版更慢！
通过用 `model_tool --info` 对比原车 `yolov8n_tennis_v4.cvimodel` 与 GPT 编译的 `target/round2/model/cv181x-512x288/tennis512-mixed.cvimodel`（[mixed-info.txt:261-310](file:///c:/Users/HP/Desktop/os/akars/target/round2/model/mixed-info.txt#L261-L310)），发现两个严重陷阱：

| 指标 | 原车 `yolov8n_tennis_v4` (640×480) | GPT `tennis512-mixed` (512×288) | 根因分析 |
|---|---:|---:|---|
| 检测头步长与锚点数 | P3/P4/P5 (8/16/32) = **6,300 锚点** | **P2/P4/P5 (4/16/32)** = **9,936 锚点**（+58%！） | 官方 `tennis.onnx` 含 `72×128 = 9,216` 的 Stride-4 超密检测头！ |
| 图内后处理 | 6,300 锚点 BF16 DFL | **9,936 锚点 BF16 DFL** | [round2-compile-model.sh:22](file:///c:/Users/HP/Desktop/os/akars/scripts/round2-compile-model.sh#L22) 编译的是完整 `tennis.onnx` 而非切头后的 `tennis-raw.onnx`；Rust 侧也未实现多头 DFL 解码 |
| TPU SharedMem | **1.84 MB** | **3.84 MB**（+108%！） | 9,216 锚点的 BF16 DFL/Transpose/Softmax 中间张量暴涨 |
| CPU 预处理路径 | 1:1 零缩放快路径（0 分配） | 落入标量双线性慢路径（**8 次堆分配/帧**！） | [image_bridge.rs:466-496](file:///c:/Users/HP/Desktop/os/akars/src/image_bridge.rs#L466-L496) 与 [L541-L558](file:///c:/Users/HP/Desktop/os/akars/src/image_bridge.rs#L541-L558) 对 640×360→512×288 每帧新建 `tmp_u/tmp_v` + 3 组 `InterpolationCache`，并跑 22 万像素标量乘加（SG2002 上预计暴增至 **15–25 ms**），而 `round2_bench.rs` 只测了 640×480 未测 512×288！ |

### 🚨 缺陷 3：`frame_feed.rs` 陈旧错误毒化 + `requested` 帧龄阈值容易误杀正常帧
- **代码定位**：[frame_feed.rs:59-72, 91-99](file:///c:/Users/HP/Desktop/os/akars/src/frame_feed.rs#L59-L99)、[robot.rs:580-584](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L580-L584)
- **问题 A（陈旧错误毒化）**：`Ok(())` 分支更新了 `slot.frame` 和 `slot.event`，却**故意保留旧的 `slot.failure`**（且无时间戳）。若在 `Turn`（700 ms）或 `Backoff`（200 ms）阻塞期间第 3 帧偶发一次 USB `EIO`，即使随后 15 帧全部成功，阻塞结束首次调用 `receive(after = now)` 依然先返回这个 **500 ms 前的过时错误**，立刻误触发 `on_frame_error()` 急刹并清空状态！
- **问题 B（`requested` 帧龄误杀）**：[robot.rs:580](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L580) 检查 `stamp.requested.elapsed() > 180 ms`。因为 `requested` 是采集线程**发起阻塞 `ioctl` 前**的时间戳，一次偶发 UVC 掉包重抓（66 ms）+ 排队等待（35 ms）+ TPU 前向（35 ms）+ 桶提示扫描（10 ms）= 146–185 ms，极易在完全没有卡死时触发 180 ms 误杀，导致正在追球/抓球中途被硬清空。

### 🚨 缺陷 4：抓臂非阻塞化“空跑 TPU + 被相机故障卡死 + 桶提示时机错位”
- **代码定位**：[robot.rs:536-595](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L536-L595)、[L841-L866](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L841-L866)、[L1413-L1434](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1413-L1434)
- **问题 A**：在 `Lowering / Clamping / Lifting` 期间（3.7 s），主循环依然每帧执行**结果完全被丢弃的 YOLO TPU 推理**，既白耗电发热，又给每个机械臂阶段切换引入 **+30~60 ms** 帧量化延迟；更危险的是，如果期间相机 `EIO` 或超时，`continue` 直接跳过 `handle_detections` / `advance_grab`，机械臂会卡死在下探位无法闭爪或抬起！
- **问题 B**：`hint_interval_frames` 只在 `Lowering | Clamping | Lifting` 低头贴球时扫桶（此时机械臂/网球正挡镜头，且 `Lowering` 记的提示到 `Lifting` 结束时已超 2 秒过期），反而不在视野最开阔的 `ChaseTennis` 阶段记桶。

### ⚠️ 缺陷 5：单球初赛中 `blocked_clip` 会自锁并原地盲转踢飞唯一网球
- **代码定位**：[robot.rs:680-683](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L680-L683)、[L834-L840](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L834-L840)、[L1398](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1398)
- **问题**：2 次 `Backoff` 重试后仍裁切会置 `robot.blocked_clip = true`，随后 `select()` 过滤所有裁切/大框球。多球决赛可借此切到另一颗球；但在**单球初赛**中全场只有这一颗球——被过滤后 `selected` 恒为 `None`，`blocked_clip` 永远无法在 L894 清零，停等 8 帧后小车就在贴脸球面前**原地旋转把唯一的球踢走**！

### ⚠️ 缺陷 6：`smooth_approach` 减速曲线物理失真 + PD 死区阶跃断崖
- **代码定位**：[robot.rs:1222-1229](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1222-L1229)、[L994-L1011](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L994-L1011)
- **问题**：
  1. `smooth_approach` 对 $\sqrt{a} \propto 1/z$ 做线性插值而非对真实距离 $z \propto 1/\sqrt{a}$ 插值。在原卡 `chase_far_area=0.030 (43 cm)` 到 `grab_area=0.39 (11.5 cm)` 区间内，**高达 58% 的减速集中在最后 8.5 cm**，提速后极易冲过头！
  2. PD 转向在越过 `lane_break_px` 时直接输出全额 `kp * error`（未扣死区），形成阶跃抖动；且内轮 `(forward - turn).clamp(0, 100)` 若触 `0`，在 `map_deadzone(0, 22)` 中会从 22% 突降到 0%。

### ⚠️ 缺陷 7：`encoder-probe` 缺少前置 `CMD_INIT` 握手
- **代码定位**：[motor.rs:165-187](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs#L165-L187)
- **问题**：反汇编 `tt_pid_test` 显示 `get_encoder` 要求底盘处于初始化后状态；若新开机停用自启后直接运行 `akars encoder-probe /dev/ttyS1`，未先发 `CMD_INIT (0x01)` 可能导致 ESP32 拒答或超时。

### ⚠️ 缺陷 8：多个核心提速项仍未落地，且默认配置未启用任何提速
- **`profiles/race-card.toml` 仍是全套旧慢参**：`speed_scale=50`（仅 19–24% PWM）、3.7 s 抓臂、700 ms 盲转、1200 ms 退桶、所有新开关默认关闭。
- **桶检几乎零加速**：`round2_bench` 显示 `bucket` 仅 `1.274 → 1.232 ms`（x86），SG2002 上仍需 ~8–12 ms（未做 LUT 查表、未做 2× 跳行、未加几何抗干扰、近桶对准仍全速 `search_speed` 左右打乒乓）。
- **串口与编译优化未收口**：[motor.rs:159](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs#L159) 每帧仍阻塞 `tcdrain()` 且未去重；`brake()`/`standby()` 仍拆成 2 次写入；[arm.rs](file:///c:/Users/HP/Desktop/os/akars/src/arm.rs#L102-L104) 多舵机仍逐条 `tcdrain()`；[serial.rs:39-55](file:///c:/Users/HP/Desktop/os/akars/src/serial.rs#L39-L55) 仍为 2 ms 轮询单字节读；[Cargo.toml](file:///c:/Users/HP/Desktop/os/akars/Cargo.toml#L20-L21) 仍未配 `opt-level = 3 / codegen-units = 1 / panic = "abort"`。
- **机械臂尚未实现真正的动作并行**：仍缺预下探、闭爪即初验、边抬边转、边退边收臂，以及抗底部裁切的宽度测距。

---

## 三、第三轮（Round 3）详细优化思路与改进方案

在保留第二轮良好测试与打包框架的基础上，按 **“先修坑 → 补齐热路径与真模型提速 → 机械臂并行与闭环冲刺 → 编码器/决赛 10 球能力”** 推进 6 大工作流：

### 工作流 A：立即修复 Round 2 的 7 处逻辑缺陷（P0，0.5 天）

1. **放开 `grab_turn_count = 0`**：
   - [robot.rs:1495](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L1495)：当 `cfg.grab.grab_turn_count <= 0` 时 `blind_turn_plan` 直接返回空 `Vec`，`blind_turn_sequence` 零驱动零睡眠，补单测锁定。
2. **修复 `frame_feed.rs` 错误生命周期与帧龄判定**：
   - 将 `slot.failure` 改为 `Option<(Instant, io::Error)>`；新帧成功到达且已连续成功 $\ge 2$ 帧时清除陈旧错误；`receive(after, timeout)` 忽略早于 `after` 的历史错误。
   - 区分两个时限：`receive` 等待超限（捕获卡死，如 180 ms）与**交付后处理超时** `stamp.delivered.elapsed() > 120 ms`（防推理阻塞），避免把 UVC 正常帧周期抖动误杀成系统故障。
3. **抓臂阶段脱离 YOLO 依赖与相机故障耦合**：
   - `Lowering / Clamping / Lifting / Closing / Releasing / Homing` 阶段**不再调用 `model.infer_timed()`**，也不因相机 `EIO` 跳过 `advance_grab()`！主循环只需按 `until` 剩余时间轻量轮询（或趁机只做 0.5 ms LUT 扫桶提示），将阶段切换精度从 ±60 ms 提升到 **±5 ms**，且彻底杜绝相机断帧卡死机械臂。
   - 将 `hint_interval_frames` 桶方位采样扩展到 `ChaseTennis` 阶段（远中距每隔 $N$ 帧顺带用 LUT 扫一次桶，配合转向方向动态衰减/清零过期提示）。
4. **单球/多球分离 `blocked_clip` 恢复**：
   - `multi_ball == true`：保持当前策略（过滤贴脸球切向另一颗球）。
   - `multi_ball == false`（初赛单球）：`Backoff` 重试封顶后执行一次**加长逃逸退车**（`1.8 × grab_backoff_ms`）并清零 `blocked_clip`，严禁把全场唯一目标过滤成 `None` 原地旋转踢飞。
5. **修正 `smooth_approach` 物理减速曲线与 PD 连续性**：
   - 改用**恒减速度距离曲线**（令 $z_{\text{rel}} = \frac{1/\sqrt{a} - 1/\sqrt{a_{\text{grab}}}}{1/\sqrt{a_{\text{far}}} - 1/\sqrt{a_{\text{grab}}}} \in [0,1]$）：
     $$v = v_{\text{near}} + (v_{\text{far}} - v_{\text{near}})\cdot\sqrt{z_{\text{rel}}}$$
     配合面积变化率 $\dot{a}$ 计算一步前瞻 $a_{\text{pred}} = a + \dot{a}\cdot\tau_{\text{brake}}$，提前 1–2 帧切入 `CMD_BRAKE` 精准停在甜区，提速至 `speed_scale = 75–85` 也不冲过头。
   - PD 转向扣除死区后再算比例项：$e_{\text{eff}} = \mathrm{sign}(e)\cdot\max(0, |e| - e_{\text{dead}})$，并将内轮钳位下限设为 `1`（或差速超限时优先压低内轮不跌穿 `1`），避免 `map_deadzone(0)` 突断。
6. **增强 `encoder-probe`**：支持默认先发 `CMD_INIT (0x01)` 并打印 ESP32 状态与左右轮增量（支持 `--watch` 连续 5 Hz 刷新，方便现场手转一轮标定 PPR 与正负号）。

---

### 工作流 B：真正释放 `512×288` 模型 + CPU 热路径收口（P1，把单帧总时延压进 20 ms 锁死 30 FPS）

```mermaid
flowchart LR
    subgraph Now["当前 512x288 隐患路径 (~50+ ms, 反退化)"]
        N1["640x360 I422"] --> N2["标量双线性缩放 (8 allocs/帧, ~18ms)"]
        N2 --> N3["TPU: 完整图含 9,936 锚点 BF16 DFL (3.84MB ION)"]
        N3 --> N4["FP32 扫 9,936 分数"]
    end

    subgraph R3["Round 3 真提速路径 (~18-22 ms, 稳锁 30 FPS)"]
        R1["640x360 I422"] --> R2["零分配 5:4 定点特化核 (<2.0ms)"]
        R2 --> R3_tpu["TPU: 截断后 raw-head INT8/BF16 (无图内 DFL!)"]
        R3_tpu --> R4["Rust 稀疏 6-head DFL (仅解码 0-15 框, <0.3ms)"]
    end
```

1. **`image_bridge.rs` 补齐零分配 5:4 特化缩放核 & 静态黑边缓存**：
   - `640×360 → 512×288` 精确为 **5:4** 比例！新增专用零分配 `scale_5_to_4_i422_to_i420`：Y 平面每 5×5 块定点权重直接输出 4×4，U/V 平面同时完成垂直 2× 合并与 5:4 缩放，**零 `tmp_u/tmp_v`、零 `InterpolationCache` 分配**，预计 SG2002 耗时从 ~18 ms 压到 **< 2.0 ms**。
   - 通用非 1:1 路径将 `tmp_u/tmp_v` 与 `x_cache/y_cache` 移入 `ImagePreprocessor` 复用；1:1 垂直填边（640×360→640×480）仅在输入尺寸变化时填一次黑边，省掉每帧 115 KB 重复清零。
2. **模型真正切掉图内 DFL（并同步评估标准 P3/P4/P5 架构）**：
   - **立即可做（复用现有 `tennis.onnx` 权重）**：将 `round2-compile-model.sh` 的输入从 `tennis.onnx` 换为 `round2-model.py` 已验证误差 `< 0.00008 px` 的 **`tennis-raw.onnx`**（6 个原始卷积头输出），并在 [tpu.rs](file:///c:/Users/HP/Desktop/os/akars/src/tpu.rs) + [detector.rs](file:///c:/Users/HP/Desktop/os/akars/src/detector.rs) 实现 `output_num == 6` 的**稀疏多头 DFL 解码器**（先用 `logit(conf_thresh)` 换算成量化阈值扫 3 个 `cls` 头，只对 0–15 个命中锚点执行 16-bin DFL Softmax）。这直接砍掉 TPU 上 9,936 个锚点的整段 BF16 DFL/Softmax/Transpose 子图，SharedMem 回归 ~1.5 MB，预计 `fwd` 降幅 **35%–50%**！
   - **量化校准数据升级**：切勿只用 6 张桌面近景图校准，现场采集 60–100 张（涵盖 1 m、2.4 m 远球、空地、红桶、灯光反射）再跑 `run_calibration.py`。
   - **进阶选项（12 月 15–18 日）**：用标准 YOLOv8n（P3/P4/P5 步长 8/16/32，在 `512×288` 下仅 **3,024 锚点**，不到 `tennis.onnx` 的 1/3！）微调 **2-Class（`tennis` + `bucket`）** 模型，兼顾极速推理与桶检彻底抗干扰。
3. **`bucket.rs` 32 KB L1 查表 + 2× 跳行 + 几何抗干扰**：
   - 启动时按当前 `BucketColor` 预构建 **`(Y>>3, U>>2, V>>2)` 32×64×64 = 131,072 bit = 16 KB** 紧凑位表（完全装进 SG2002 L1 Cache！），并与原 `yuv_to_rgb + rgb2hsv` 做全空间误差边界单测。
   - I422 纵向步长取 2（320×180 网格，面积比严格不变），合并掩膜与行游程标记为单遍扫描，预期 SG2002 桶检耗时 **~10 ms → < 0.5 ms**（提升 **15–20×**）！
   - 连通域筛选增加：① `fill_ratio = area / (w * h) >= 0.35`（滤细碎反光/条带）；② `cy >= height * 0.25`（过滤上方红色横幅/观众衣服）；③ 近桶对准（[bucket.rs:1025-1029](file:///c:/Users/HP/Desktop/os/akars/src/bucket.rs#L1025-L1029)）改用按偏差比例降速 + 自适应死区 `max(cfg.center_dead_zone, r.w / 6)`，消灭近桶左右打乒乓。
4. **串口、驱动缓冲与编译选项全面收口**：
   - [motor.rs](file:///c:/Users/HP/Desktop/os/akars/src/motor.rs)：`brake()` 与 `standby()` 合并为单次 12 字节发送；热路径 `cmd_set_speeds` 去掉阻塞 `tcdrain()`，加入 **同值去重 + 80 ms 保活**（每次速度不变零串口阻塞，串口延迟再降 1.5–2.5 ms/帧）。
   - [arm.rs](file:///c:/Users/HP/Desktop/os/akars/src/arm.rs)：`lower()/lift()/grab_pos()` 将多条舵机 ASCII 指令拼接成一个缓冲区单次写入，减少多轴起步时差与 `tcdrain()` 次数。
   - [serial.rs](file:///c:/Users/HP/Desktop/os/akars/src/serial.rs#L39-L55)：`read_byte` 改为 `libc::poll` + 栈上 32 字节块读，消除每字节 2 ms 休眠轮询。
   - [Cargo.toml](file:///c:/Users/HP/Desktop/os/akars/Cargo.toml#L20-L21)：升级发布配置为 `opt-level = 3`、`lto = "fat"`、`codegen-units = 1`、`panic = "abort"`。

---

### 工作流 C：机械臂“真并行” + 抗裁切稳态抓取（初赛提速最猛一击：省 3–4 秒！）

1. **抗底部裁切水平宽度测距**：
   - 在 [robot.rs:804](file:///c:/Users/HP/Desktop/os/akars/src/robot.rs#L804) 扩展 `effective_ball_area_ratio(best, image_w, image_h)`：当球底贴边（`y2 >= image_h - 4`）但左右未贴边（`x1 > 4 && x2 < image_w - 4`）且 `w > h` 时，改用水平宽度反推等效面积 $a_{\text{eff}} = \frac{w^2}{W \cdot H}$。球在贴脸临界区测距保持单调，彻底解决“未 `engaged` 却裁底踢退”。
2. **动态稳态确认替代固定 200 ms 发呆**：
   - 新增可配置 `grab_settle_px`（如 `6 px`）：当连续 2 帧满足在抓取带内、居中且 `|cx_t - cx_{t-1}| <= 6`、`|(w_t - w_{t-1})| <= 6` 时（30 FPS 下仅 **~67 ms**），即刻确认车已刹稳下爪，省掉 130–230 ms 无效驻留。
3. **机械臂三段动作重叠（全配置开关可控，默认保守兼容）**：
   - **① 闭爪即初验（`verify_after_close = true`）**：`Clamping` 到点立刻做一次 ~20 ms `PRAD` 初验，若已空合直接开爪回追，省去整段抬臂时间！
   - **② 边抬臂边转向找桶（`lift_turn_delay_ms = 180`）**：初验 `Held` 后开始 `Lifting`；延迟 `180 ms`（球已离地无摩擦）立刻启动 `BucketPhase::Find` 朝先验方向旋转；`Lifting` 到点时非阻塞再做一次 `PRAD` 复验，若途中掉球立刻切回 `ChaseTennis`！
   - **③ 预下探（`pre_lower_area > 0`）**：中近距确认正前有球且实拍确认不遮摄像头时，在减速末段提前降臂至悬停预备位（离地 ~3 cm），刹停瞬间只需 100–150 ms 落位即闭爪。
   - **④ 投完边退边收臂（`parallel_deposit_home = true`）**：球松爪 `release_time_ms = 150 ms` 落入桶内 `200 ms` 后，同时启动倒车离开桶沿与 `arm.grab_pos()` 归位（决赛每球再省 0.3–0.5 s）。

---

### 工作流 D：接入已验证的 ESP32 编码器闭环 & 2D 里程计（为决赛 10 球奠基）

1. **周期编码器读取与 2D 差分里程计**：
   - 利用已验证的 `0x22`（`get_encoder`），每 2–3 帧（~10 Hz）低开销查询一次左右编码器计数 `(enc_l, enc_r)`，结合 `ppr=4680`、轮径 62 mm、实测轮距 $L_{\text{wheel}}$ 积分出局部里程计 $(x, y, \theta)$。
2. **四大实战应用**：
   - **精确入桶航向记忆**：每次成功投放更新桶参考点 `(x_b, y_b)`；后续任意位置抓起球，直接按 $\Delta\theta = \mathrm{atan2}(y_b - y, x_b - x) - \theta$ 决定左转或右转，且**预转到面向桶的大致角度**再视觉锁桶。
   - **堵转/卡墙自动脱困**：发驱动速度但 400 ms 内编码器增量近零 → 自动后退 250 ms + 转向 60° 脱困（决赛防死锁核心）。
   - **物理坐标系失败冷却**：将连续 2 次抓取 `Missed` 的球位置以世界坐标 `(x_ball, y_ball)` 记入 15 秒冷却表（不因车身旋转失效），优先收割全场好抓球。
   - **有界 360° 换位巡航**：搜球累计转满 $360^\circ$（由里程计 $\Delta\theta$ 精确判定！）仍无目标 → 朝远离已知桶/场地中心方向前进 0.5 m 再扫视。

---

### 工作流 E：三档渐进式赛场配置档案（消除“代码改了但车还在跑慢参”）

在 `profiles/` 下维护三份配置模板，现场按验收通过线逐档切换，任意一步退步 1 秒回退上一档：

| 档案文件 | 适用阶段 | 核心参数策略 | 预期初赛单球用时 |
|---|---|---|---:|
| `profiles/01-safe-baseline.toml` | 首次上车基线验证 | 沿用原卡安全速度与机械臂等待 + 仅启用 Round 3 全部 P0 缺陷修复 | ~13–17 s（测稳妥下限） |
| `profiles/02-prelim-fast.toml` | 初赛冲榜 | `latest_frame=true` + `speed_scale=75` + `chase_speed=65/45/28` + `smooth_approach=true` + 调好的 `pd_kp/kd` + `grab_offset_px` 配 **`grab_turn_count=0`** + 分轴快抓快放（`lower=400, close=250, lift=400, release=150`）+ 闭爪初验 + 边抬边转 + `initial_search_dir` | **~4.5–6.5 s** |
| `profiles/03-finals-10ball.toml` | 决赛 10 球 | 在 `02` 基础上适当保守收一点极速换 95%+ 稳态成功率，开启 `multi_ball=true` + 编码器里程计桶记忆 + 边退边收臂 + 堵转脱困 + 360° 有界换位 | **10/10 球 ~60–80 s** |

---

### 工作流 F：StarryOS 驱动与模型异步（按实测证据触发的进阶项）

1. **驱动层最小高价值改动（独立内核测试卡 A/B）**：
   - 暴露内核 `sg200x_bsp::usb::class::uvc` 已有的 **曝光/白平衡固定 ioctl**（消除高速追球运动模糊 + 稳定赛场桶色）。
   - `cvi_usb_camera.rs` 单帧 USB/JPU 坏包在内核静默重试 2 次再报 `EIO`，避免应用层 15–100 ms 休眠断帧。
2. **TPU 异步重叠（`CVI_NN_ForwardAsync`）**：
   - 待工作流 B 的 `raw-head` 模型上板实测 `capture / pre / fwd` 分布后，若总周期仍 > 33.3 ms，再引入 `CVI_NN_ForwardAsync` 双槽重叠，将总周期稳压在 33.3 ms（30 FPS）以内。

---

## 四、推荐的立即执行顺序

1. **立刻（今天/明天上车前，1–2 小时离线可完）**：实施 **工作流 A（修完 7 处 Round 2 缺陷）+ 工作流 B 的 `bucket` LUT、`image_bridge` 5:4 缩放核、`motor`/`arm`/`serial`/`Cargo.toml` 串口与编译收口**，补全对拍单测并重新打包测试卡。
2. **明天（12 月 12 日，答疑+首次实车）**：用 `01-safe-baseline.toml` 跑通 1 m 基线，运行 `encoder-probe` 核实编码器读数，侧面录像标定 `grab_offset_px`、桶沿净空与夹爪最优速度。
3. **12 月 13–14 日**：落地 **工作流 C（机械臂三段并行）** 与 **`tennis-raw.onnx` 真切头 `.cvimodel` + Rust 6-head 稀疏解码**，切换到 `02-prelim-fast.toml` 冲击 5 秒级初赛成绩。
4. **12 月 15–16 日**：采赛场图重校准模型、10 轮 A/B 验收冻结初赛双卡（保底卡 + 极速卡），17 日提交最佳连续原片。
5. **12 月 18–19 日**：落地 **工作流 D（编码器 2D 里程计 + 10 球冷却/巡航/脱困）**，3→5→10 球连测冻结决赛版。
