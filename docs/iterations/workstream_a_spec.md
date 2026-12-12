# Workstream A 详细工程方案与逐文件修改路线

> 对应总纲：[round5_system_roadmap.md](./round5_system_roadmap.md) §2 Workstream A  
> 适用仓库：`akars/`（Sophgo SG2002 RISC-V + StarryOS / ChenLongOS 网球抓取控制程序）  
> 编写日期：2026-12-12  
> 目标：在不破坏 Round 4 基线稳定性与零分配热路径的前提下，完整落地 **A-1（编码器速度闭环 PI + 单次反接点刹）**、**A-2（减速末段并发 `lower_finish` + `PRAD` 堵转早闭）** 与 **A-3（编码器瞬停松爪 + 桶位先验分级快转 + 运输途掉球巡检）**。

---

## 1. 任务范围与全局红线（必须全部遵守）

本次仅修改 `akars/` 下的 Rust 控制代码与 `profiles/*.toml`，**严禁**触碰 `../aka00-rootfs.img`、`target/round2..4/` 或内核/模型文件。

### 7 条不可违反的不变量

1. **`Copy` 零堆分配约束**：`akars/src/robot.rs` 的 `RobotState`、`akars/src/bucket.rs` 的 `BucketTrack`、`akars/src/odometry.rs` 的 `Odometry` 及其全部新增子结构/枚举字段**必须保持 `Copy`**，不得引入 `Vec` / `String` / `Box`。
2. **默认安全关闭（Backward-Compatible Safe-Off）**：所有新增 TOML 字段必须带 `#[serde(default)]` 且默认关闭（`0` / `0.0` / `false`），确保现有 139 个单测与 `profiles/01-safe-baseline.toml` 行为 **100% 不变**；三档 profile 中 `use_encoder_odom` 继续默认保持 `false`（待实车 `--move-cal` 标定编码器符号后手动打开）。
3. **编码器熔断语义分离**：触发串口轮询时**必须**用 `motor.encoder_poll_ready()`（允许 2 s 熔断退避到期后自动自愈）；在控制律里信任速度/距离/里程计数据时**必须**用 `motor.encoder_healthy()` + `odom.has_fresh_velocity(...)` / `odom.velocity_updated_after(...)`。
4. **阻塞动作后的时钟与帧刷新卫生**：任何阻塞底盘动作（例如反接点刹 `drive_for`、`maybe_miss_backoff`）之后，**必须**：
   - 设置 `robot.needs_fresh_capture = true`（并在主循环分支 1/2/3/4 的退出路径上消费它以更新 `fresh_after = Instant::now()`）；
   - 后续 deadline/时间戳使用重新获取的 `Instant::now()`，绝不复用阻塞前的旧 `now`。
5. **静摩擦底线**：原地转向（`forward == 0`）绝不输出 `1..=19` 的亚静摩擦非零轮速（必须钳制 `>= 20` 或 `motor.brake()`）。
6. **串口读回不阻塞主循环**：`Clamping` 高频轮询和运输途掉球巡检严禁调用默认 200 ms 超时的 `read_pulse()`，必须使用短超时（`35–40 ms`）的 `read_pulse_timeout()`；且运输途读到 `GrabVerdict::Unknown` **绝不能误判掉球中止**。
7. **代码洁净度**：`cargo +stable test --locked` 全绿、`cargo +stable clippy --locked --all-targets` 零警告/零错误、`examples/round4_bench.rs` 所有热路径保持 `0 allocs/300`。

---

## 2. 新增配置字段规格（`akars/src/config.rs` & `akars/profiles/*.toml`）

所有新增字段均加入对应 `Config` 结构体并标注 `#[serde(default = "...")]`（或在结构体 `Default` 中提供默认值），同时三档 profile 显式写出以通过 `config::tests::all_round3_profiles_parse_with_zero_unknown_keys`。

| 段 | 字段名 | 类型 | 默认值 (Safe-Off) | `01-safe-baseline` | `02-prelim-fast` | `03-finals-10ball` | 含义与硬护栏 |
|---|---|---|---|---|---|---|---|
| `[chassis]` | `vel_pi_kp` | `f32` | `0.0` | `0.0` | `0.045` | `0.045` | A-1 速度闭环比例增益（单位：轮速档 / `(mm/s)`），`<= 0.0` 关闭 |
| `[chassis]` | `vel_pi_ki` | `f32` | `0.0` | `0.0` | `0.025` | `0.025` | A-1 速度闭环积分增益（抗 3S 电池压降），积分限幅 `±15.0` |
| `[chassis]` | `target_v_far_mm_s` | `f32` | `0.0` | `0.0` | `680.0` | `650.0` | A-1 远距目标线速度（mm/s），`<= 0.0` 关闭速度环 |
| `[chassis]` | `target_v_near_mm_s` | `f32` | `0.0` | `0.0` | `180.0` | `180.0` | A-1 临近抓线目标线速度（mm/s），夹在 `80.0..=target_v_far` |
| `[chassis]` | `reverse_brake_ms` | `u64` | `0` | `0` | `45` | `45` | A-1 反接点刹脉宽（ms），`0` 关，代码硬上限 `.min(80)` |
| `[chassis]` | `reverse_brake_speed` | `i32` | `0` | `0` | `30` | `30` | A-1 反接点刹反向轮速幅值，代码硬夹 `.clamp(15, 45)` |
| `[chassis]` | `reverse_brake_min_v_mm_s` | `f32` | `280.0` | `280.0` | `280.0` | `280.0` | A-1 仅当编码器实测 `v_mm_s >= 此值` 才触发点刹 |
| `[arm]` | `brake_lower_finish_area` | `f32` | `0.0` | `0.0` | `0.34` | `0.34` | A-2 预刹车末段提前下发 `lower_finish` 的最小 `ema`（`0.0` 关） |
| `[arm]` | `clamp_early_poll_ms` | `u64` | `0` | `0` | `140` | `140` | A-2 `close()` 后多久开始轮询 `PRAD` 提前抬臂（`0` 关） |
| `[arm]` | `clamp_early_interval_ms` | `u64` | `25` | `25` | `25` | `25` | A-2 `Clamping` 期间 `PRAD` 轮询间隔（代码下限 `.max(15)`） |
| `[arm]` | `clamp_stall_delta_pulse` | `i32` | `12` | `12` | `12` | `12` | A-2 连续两次 `PRAD` 脉宽变化 `<= 此值` 判定夹爪已堵转停稳 |
| `[bucket]` | `instant_stop_release` | `bool` | `false` | `false` | `true` | `true` | A-3 `Braking` 中编码器确认物理停稳后不等满 `brake_ms` 立即松爪 |
| `[bucket]` | `min_brake_ms` | `u64` | `60` | `60` | `60` | `60` | A-3 `instant_stop_release` 的最短制动稳定下限（ms） |
| `[bucket]` | `prior_turn_deg` | `f32` | `0.0` | `0.0` | `0.0` | `0.0` | A-3 找桶先验偏转角（度，12/12 答疑后按赛场桶位填 `90..180`；`0.0` 关） |
| `[bucket]` | `prior_turn_speed` | `i32` | `0` | `0` | `55` | `55` | A-3 先验快转角速度档（代码硬夹 `search_speed..=75`） |
| `[bucket]` | `prior_decel_deg` | `f32` | `30.0` | `30.0` | `30.0` | `30.0` | A-3 距先验角剩余 `< 此值` 即提前降回 `search_speed` 精扫 |
| `[bucket]` | `transport_verify_ms` | `u64` | `0` | `0` | `450` | `450` | A-3 `Find/Approaching` 期间掉球巡检周期（ms，`0` 关） |

---

## 3. 分模块逐文件修改路线（按依赖顺序）

### Step 1：`akars/src/config.rs`

1. 分别向 `ChassisConfig`（L55–165）、`BucketConfig`（L280–365）、`ArmConfig`（L400–465）补充上表字段、`default_*` 函数及 `Default` 实现。
2. 保持 `#[serde(default)]` 风格与现有代码一致，确保旧配置文件零破坏。

---

### Step 2：`akars/src/arm.rs`（支撑 A-2 早闭与 A-3 运输巡检）

当前 `read_pulse`（L203–239）硬编码 `READ_POSITION_TIMEOUT_MS = 200`，高频轮询下若偶发丢包会阻塞主循环 200 ms。

1. **提取通用超时读回函数**：
   ```rust
   pub fn read_pulse_timeout(&mut self, servo_id: i32, timeout: Duration) -> Option<i32>
   ```
   - 保留 `if !config::get().arm.grab_verify { return None; }`、`port.flush_rx()`、`port.write_all_drain(...)`、`parse_position_reply` 全部逻辑不变；
   - 原 `pub fn read_pulse(&mut self, servo_id: i32) -> Option<i32>` 改为委托调用 `self.read_pulse_timeout(servo_id, Duration::from_millis(READ_POSITION_TIMEOUT_MS))`。
2. **新增两个内部短超时接口（`pub(crate)`）**：
   - `pub(crate) fn read_claw_pulse_fast(&mut self, timeout: Duration) -> Option<i32>`：直接调 `self.read_pulse_timeout(CLAW_SERVO_ID, timeout)`（不打冗余日志，供 `Clamping` 每 25 ms 轮询）。
   - `pub(crate) fn verify_once_fast(&mut self, timeout: Duration) -> GrabVerdict`：调 `claw_verdict_from_pulse(self.read_pulse_timeout(CLAW_SERVO_ID, timeout), &config::get().arm)`（供 `transport_verify_ms` 周期巡检，仅在 `Missed` 时打印日志，避免刷屏）。
3. **暴露 `pub(crate) fn claw_verdict_from_pulse(pulse: Option<i32>, cfg: &config::ArmConfig) -> GrabVerdict`**（目前是模块内 `fn`，改为 `pub(crate)` 供 `robot.rs` 在 `Clamping` 早闭判定中直接复用，保持单一真值来源）。

---

### Step 3：`akars/src/odometry.rs`（支撑 A-1 速度闭环与 A-3 跨 ±π 角度累加）

1. **公开角度归一化工具**：将文件内现有的 `wrap_angle(rad: f32) -> f32` 改为 `pub(crate) fn wrap_angle(rad: f32) -> f32`，供 `bucket.rs` 计算先验快转增量角时消除 `±π` 跳变。
2. **新增 `Copy` 轻量速度环结构体 `VelocityPi`**：
   ```rust
   #[derive(Clone, Copy, Debug, Default)]
   pub struct VelocityPi {
       integral: f32,
       last_time: Option<Instant>,
   }
   ```
   方法设计（采用**前馈 + 有界 PI 微调**，严禁纯积分从零起拉）：
   - `pub fn reset(&mut self)`：清零 `integral = 0.0; last_time = None;`。
   - `pub fn update(&mut self, target_v_mm_s: f32, actual_v_mm_s: f32, now: Instant, kp: f32, ki: f32, max_trim: f32) -> f32`：
     - 输入防 NaN/Inf：若 `!target_v_mm_s.is_finite() || !actual_v_mm_s.is_finite() || kp <= 0.0` 返回 `0.0`。
     - `let err = target_v_mm_s - actual_v_mm_s;`
     - `dt` 保护：仅当 `prev_time` 存在且 `(0.01..=0.20).contains(&dt)` 时才更新积分项；若 `dt > 0.20` 先 `self.integral = 0.0` 再本次只用比例项。
     - **条件抗饱和（Conditional Anti-Windup）**：先算 `p = kp * err`；若 `ki > 0.0` 且 `(p + self.integral).abs() < max_trim` 或 `err` 与 `self.integral` 异号，才累加 `self.integral = (self.integral + ki * err * dt).clamp(-15.0, 15.0)`。
     - 返回 `(p + self.integral).clamp(-max_trim, max_trim)`（`max_trim` 建议固定 `25.0`）。

---

### Step 4：`akars/src/bucket.rs`（支撑 A-3 瞬停松爪 + 先验分级快转）

1. **修改 `BucketPhase::Braking` 记录进入时刻**（L1120）：
   - `Braking { started: Instant, until: Instant }`（仍为 `Copy`）。
   - 在 L1528 进入制动时写入 `started: now, until: now + Duration::from_millis(cfg.brake_ms)`。
2. **扩展 `BucketTrack` 状态字段（保持 `Copy`）**（L1131–1140）：
   - 新增：
     ```rust
     last_find_theta: Option<f32>,
     find_turned_rad: f32,
     prior_done: bool,
     ```
   - `start()`、`abort()`、`finish()` 中全部重置上述三个字段。
   - **关键防坑**：当 `BucketPhase::Approaching` 丢失桶超过 `lost_frames` 退回 `BucketPhase::Find`（L1488）时，**必须设 `self.prior_done = true`**（桶已出现过一次，不应再按初始大角度高速盲甩）。
3. **新增扩展步进方法，保留旧签名兼容单测**：
   - 新增：
     ```rust
     pub fn step_with_vision_ext(
         &mut self,
         frame: FrameView<'_>,
         motor: &mut Motor,
         arm: &mut Arm,
         now: Instant,
         vision: &mut BucketVision,
         physically_stopped: bool,
         odom_theta_rad: Option<f32>,
     ) -> BucketOutcome
     ```
   - 保留原 `step()` 与 `step_with_vision()`，内部转发调用 `step_with_vision_ext(..., false, None)`，确保现有 `bucket.rs` 单测零改动通过。
4. **A-3.1 `Braking` 瞬停松爪逻辑**（L1368–1413）：
   ```rust
   let min_elapsed = now.saturating_duration_since(started)
       >= Duration::from_millis(cfg.min_brake_ms);
   let stop_ready = cfg.instant_stop_release && physically_stopped && min_elapsed && ready;
   let time_reached = now >= until;
   if !near || (time_reached && !ready) {
       // 保留现有 lost++ / 回退 Approaching 逻辑
   }
   self.previous = current;
   self.lost = 0;
   if !time_reached && !stop_ready {
       motor.brake();
       return BucketOutcome::Busy;
   }
   // 停稳且视觉 ready → 立即 motor.standby() + arm.release() + 进入 DepositRelease
   ```
   - **注意**：`stop_ready` 绝不能在 `!ready` 时把 `lost` 判死（只有在 `time_reached && !ready` 或 `!near` 时才计丢帧），防止还没刹停到位就提前报错退回 `Approaching`。
5. **A-3.2 `Find` 先验分级快转逻辑**（L1419–1470）：
   - 一旦在 `Find` 中看到桶 `Some(r)`：立即设 `self.prior_done = true; self.last_find_theta = None;` 并 `motor.brake()`（立刻切回精确认/慢扫）。
   - 未看到桶 `None` 时计算搜索转速 `spin_spd`：
     - 若 `!self.prior_done && cfg.prior_turn_deg > 0.0 && cfg.prior_turn_speed > cfg.search_speed` 且 `let Some(theta) = odom_theta_rad`：
       - 若 `let Some(prev) = self.last_find_theta`：`self.find_turned_rad += crate::odometry::wrap_angle(theta - prev).abs();`
       - `self.last_find_theta = Some(theta);`
       - 计算快转截止角 `fast_limit_rad = (cfg.prior_turn_deg - cfg.prior_decel_deg.max(0.0)).max(0.0).to_radians();`
       - 若 `self.find_turned_rad < fast_limit_rad`，则使用 `cfg.prior_turn_speed.clamp(cfg.search_speed.max(MIN_MOVING_SPEED), 75)`；否则置 `self.prior_done = true` 并降回 `cfg.search_speed`。
     - 若 `odom_theta_rad.is_none()`（未开编码器或熔断）：**安全退回 `cfg.search_speed`**，绝不盲目高速乱甩。

---

### Step 5：`akars/src/robot.rs`（核心状态机与控制律集成）

#### 5.1 `GrabPhase` 与 `RobotState` 新增字段（均保持 `Copy`）

1. 扩展 `GrabPhase::Clamping`（L54–56）：
   ```rust
   Clamping {
       started: Instant,
       until: Instant,
       last_poll: Option<Instant>,
       prev_pulse: Option<i32>,
       stall_hits: u8,
   },
   ```
2. 向 `RobotState`（L212–251）新增以下 `Copy` 字段并在 `Default` 中初始化：
   ```rust
   vel_pi: crate::odometry::VelocityPi,
   reverse_braked: bool,
   arm_lower_finish_at: Option<Instant>,
   last_transport_verify: Option<Instant>,
   transport_miss_streak: u8,
   ```
3. **状态复位清单（防止任何跨轮次脏状态残留）**：
   - `vel_pi.reset()`：在 `area_pre_brake`、进入 `GrabTennis`（`engaged && centered`）、`forward == 0`、`miss_count > 0`、`on_frame_error`、`start_grab`、`reset_after_bucket` 全部调用。
   - `reverse_braked = false`：在离开 `area_pre_brake` 进入正常 `servo_step` 前进（`forward > 0`）、`miss_count > 0`、`on_frame_error`、`start_grab`、`begin_backoff`、`reset_after_bucket` 全部清零。
   - `arm_lower_finish_at`：任何触发 `arm.grab_pos()` 的位置（`on_frame_error`、`miss_count > lost_grace_frames`、`fatal_clip`、以及 **`GrabPhase::Backoff` 入口**）必须检查 `if robot.arm_pre_lowered_at.take().is_some() | robot.arm_lower_finish_at.take().is_some() { arm.grab_pos(); }` —— **杜绝机械臂落到底后被倒车拖地**。
   - `last_transport_verify = None; transport_miss_streak = 0;`：在 `finish_grab`、`reset_after_bucket`、`handle_lift_verify_result` 和运输掉球中止处全部清零。

#### 5.2 A-1（1）：外环速度闭环 PI（`servo_step_with_cfg`）

1. 在 `approach_speed_with_cfg`（L1941）旁新增纯函数 `target_velocity_mm_s(area_ratio: f32, cfg: &config::Config) -> f32`：
   - 当 `area_ratio >= cfg.grab.grab_area` 返回 `0.0`；
   - 当 `area_ratio <= cfg.chassis.chase_far_area` 返回 `cfg.chassis.target_v_far_mm_s`；
   - 中间段使用与 `approach_speed_with_cfg` 完全同构的物理距离等减速插值：`v_near + (v_far - v_near) * z_rel.sqrt()`（其中 `v_near = cfg.chassis.target_v_near_mm_s.clamp(80.0, v_far)`）。
2. 新增纯函数 `closed_loop_forward_speed(...) -> i32`（便于单测直接验证）：
   - 先算前馈 `ff = approach_speed_with_cfg(area_ratio, cfg).clamp(0, 100)`；
   - 若 `ff == 0`：`vel_pi.reset(); return 0;`
   - 仅当 `cfg.chassis.use_encoder_odom && cfg.chassis.vel_pi_kp > 0.0 && cfg.chassis.target_v_far_mm_s > 0.0 && encoder_healthy && odom.has_fresh_velocity(now, Duration::from_millis(160))`：
     - `let v_tgt = target_velocity_mm_s(area_ratio, cfg);`
     - `let trim = vel_pi.update(v_tgt, odom.v_mm_s, now, cfg.chassis.vel_pi_kp, cfg.chassis.vel_pi_ki, 25.0);`
     - 返回 `(ff + trim.round() as i32).clamp(cfg.chassis.chase_speed_near.max(20), 95)`。
   - 否则 `vel_pi.reset()` 并直接返回 `ff`（无编码器或熔断时 100% 无缝退化为 Round 4 曲线）。
3. 在追球分支（L743–745）中，当 `cfg.chassis.vel_pi_kp > 0.0 || cfg.chassis.reverse_brake_ms > 0` 时，将 `poll_enc` 设为每帧轮询（只要 `use_encoder_odom && motor.encoder_poll_ready()`），降低速度反馈相位滞后。

#### 5.3 A-1（2）+ A-2（1）：反接点刹 + 预刹车末段并发 `lower_finish`

在 `handle_detections`（L1582–1587）的 `if area_pre_brake` 分支内按严格先后顺序执行：

1. `robot.steer_phase = SteerPhase::Straight; robot.last_steer_time = None; robot.vel_pi.reset();`
2. **单次反接点刹（One-Shot Reverse Pulse Brake）**：
   - 条件（全部满足才发）：
     - `!robot.reverse_braked`
     - `cfg.chassis.reverse_brake_ms > 0 && cfg.chassis.reverse_brake_speed > 0`
     - `cfg.chassis.use_encoder_odom && motor.encoder_healthy()`
     - `robot.odom.has_fresh_velocity(now, Duration::from_millis(160))`
     - `robot.odom.v_mm_s >= cfg.chassis.reverse_brake_min_v_mm_s`
   - 动作：
     ```rust
     let rev = cfg.chassis.reverse_brake_speed.clamp(15, 45);
     let dur_ms = cfg.chassis.reverse_brake_ms.min(80);
     drive_for(motor, -rev, -rev, dur_ms);
     motor.brake();
     robot.reverse_braked = true;
     robot.needs_fresh_capture = true;
     ```
   - 否则直接 `motor.brake();`（若速度已低、无编码器或本轮已点刹过，绝不二次反拉）。
3. **末段并发 `lower_finish`**（使用 `let brake_now = Instant::now();`，避免阻塞后旧 `now`）：
   - 条件（全部满足才发）：
     - `cfg.arm.brake_lower_finish_area > 0.0`
     - `cfg.grab.grab_turn_count == 0`（有盲转时严禁提前落地）
     - `robot.arm_lower_finish_at.is_none()`
     - `let Some(pre_at) = robot.arm_pre_lowered_at`
     - `brake_now.saturating_duration_since(pre_at).as_millis() as u64 >= cfg.arm.pre_lower_finish_ms.max(100) as u64`
     - `centered && !fatal_clip && robot.gate.ema >= cfg.arm.brake_lower_finish_area && robot.gate.ema < cfg.grab.grab_area_max`
   - 动作：
     ```rust
     arm.lower_finish();
     robot.arm_lower_finish_at = Some(brake_now);
     ```
4. **同步修改 `GrabPhase::Turn`（L2187–2215）**：
   - 取出 `let lower_finish_at = robot.arm_lower_finish_at.take();` 和 `let pre_lowered_at = robot.arm_pre_lowered_at.take();`。
   - 若 `!had_blind_turn` 且 `let Some(fin_at) = lower_finish_at`：
     - **不再重复发送 `arm.lower_finish()`**；
     - `let elapsed_fin = now.saturating_duration_since(fin_at).as_millis() as u64;`
     - `let remaining_fin = cfg.arm.pre_lower_settle_ms.saturating_sub(elapsed_fin);`
     - `let remaining_full = pre_lowered_at.map_or(0, |p| cfg.arm.grab_settle_pre_close_ms.saturating_sub(now.saturating_duration_since(p).as_millis() as u64));`
     - `settle_ms = remaining_fin.max(remaining_full);`（若已完全到位则 `settle_ms == 0`，下一 8 ms tick 立即进入 `arm.close()`）。
   - 否则走现有 Round 4 逻辑不变。

#### 5.4 A-2（2）：`GrabPhase::Clamping` 期间 `PRAD` 堵转早闭

1. 抽取纯函数 `eval_clamp_early_pulse(...) -> ClampPollDecision`（`Continue` / `EarlyHeld` / `EarlyMissed`），方便 100% 离线单测：
   - 输入：`pulse: Option<i32>`, `prev_pulse: &mut Option<i32>`, `stall_hits: &mut u8`, `cfg: &config::ArmConfig`。
   - 调用 `crate::arm::claw_verdict_from_pulse(pulse, cfg)`：
     - `GrabVerdict::Held { pulse: p }`：
       - 若 `prev_pulse.is_some_and(|prev| (p - prev).abs() <= cfg.clamp_stall_delta_pulse.max(1))`：`*stall_hits += 1;` 若 `*stall_hits >= 1`（连续 2 次间隔 `clamp_early_interval_ms` 读数均稳定在球体阻塞区）返回 `EarlyHeld`。
       - 否则 `*prev_pulse = Some(p); *stall_hits = 0;` 返回 `Continue`。
     - `GrabVerdict::Missed { pulse: p }`：
       - 同理检查连续 2 次稳定闭合（`|p - prev| <= delta`）：若满足且 `cfg.verify_after_close` 为真，返回 `EarlyMissed`（空抓也能提前 120 ms 快速张爪重试）。
     - `GrabVerdict::Unknown`：不改 `prev_pulse`/`stall_hits`，返回 `Continue`（串口不支持 `PRAD` 或偶发超时时自动回退到原 `until` 定时逻辑）。
2. 在 `advance_grab_with_cfg`（L2216–2246）中：
   - `Lowering` 到期进入 `Clamping` 时初始化：`let t = Instant::now(); GrabPhase::Clamping { started: t, until: t + Duration::from_millis(cfg.arm.grab_settle_close_ms), last_poll: None, prev_pulse: None, stall_hits: 0 }`。
   - 匹配 `GrabPhase::Clamping { started, until, mut last_poll, mut prev_pulse, mut stall_hits }`：
     - 若 `now < until`：仅当 `cfg.arm.grab_verify && cfg.arm.clamp_early_poll_ms > 0` 且已过 `clamp_early_poll_ms` 且距 `last_poll` >= `clamp_early_interval_ms.max(15)` 时：
       - `let pulse = arm.read_claw_pulse_fast(Duration::from_millis(40));`
       - `last_poll = Some(Instant::now());`
       - 根据 `eval_clamp_early_pulse(...)`：
         - `EarlyHeld` → 立刻 `arm.lift()` 并切入 `GrabPhase::Lifting`（无需再跑一次 `verify_after_close`）。
         - `EarlyMissed` → 执行与现有 `verify_after_close` 相同的快速张爪 + `record_grab_miss` + `maybe_miss_backoff` + `Homing` 分支。
         - `Continue` → 写回更新后的 `Clamping { started, until, last_poll, prev_pulse, stall_hits }`。
     - 若 `now >= until`：保留现有 Round 4 逻辑完全不变。

#### 5.5 A-3：追桶主循环编排（`akars/src/robot.rs` L638–734 分支 3）

按严格顺序调整分支 3 的执行流：

1. **并行抬臂检验 + 帧刷新修复**：
   ```rust
   poll_pending_lift_verify(&mut robot, &mut motor, &mut arm, now, &cfg);
   if std::mem::take(&mut robot.needs_fresh_capture) {
       recent_bucket = None;
       fresh_after = Instant::now();
   }
   if !robot.bucket.is_active() {
       prev_offset = None;
       continue;
   }
   ```
   （顺带修掉原代码 L641–645 在并行抬臂检验触发 `maybe_miss_backoff` 后未消费 `needs_fresh_capture` 的隐患。）
2. **A-3.3 运输途周期掉球巡检（`poll_transport_drop_verify`）**：
   - 仅当 `robot.pending_lift_verify.is_none()`、`cfg.arm.grab_verify`、`cfg.bucket.transport_verify_ms > 0`、且 `matches!(robot.bucket.phase(), BucketPhase::Find | BucketPhase::Approaching)` 时运行：
   - 首次进入时记录 `let last = *robot.last_transport_verify.get_or_insert(now);`（刚抬完臂不重复查）。
   - 当 `now.saturating_duration_since(last) >= Duration::from_millis(cfg.bucket.transport_verify_ms)`：
     - `robot.last_transport_verify = Some(now);`
     - `let v1 = arm.verify_once_fast(Duration::from_millis(40));`
     - `Held` → `robot.transport_miss_streak = 0`。
     - `Unknown` → **忽略，不递增计数、不中止**。
     - `Missed` → 立刻做一次 40 ms 复核 `let v2 = arm.verify_once_fast(Duration::from_millis(40));`；仅当 `v2` 也为 `Missed`（双次确认，总耗时 ~10 ms，零误报）时触发中止：
       - `robot.bucket.abort(); motor.brake(); arm.grab_pos();`
       - **不要调用 `record_grab_miss`（避免把刚掉落的球加入多球冷却黑名单）**；
       - 清零 `robot.gate`、`robot.track`、`robot.steer_phase`、`robot.last_transport_verify`、`robot.transport_miss_streak`；
       - 切入 `GrabPhase::Homing { until: Instant::now() + Duration::from_millis(cfg.grab.grab_home_ms) }`；
       - 刷新 `recent_bucket = None; fresh_after = Instant::now(); prev_offset = None; continue;`。
3. **编码器前置轮询（供 `Braking` 瞬停松爪与 `Find` 先验角）**：
   - 将原 L667–686 的编码器读取移到 `robot.bucket.step_with_vision_ext(...)` **之前**；
   - 当 `cfg.chassis.use_encoder_odom && motor.encoder_poll_ready()` 且满足 `(matches!(robot.bucket.phase(), BucketPhase::Braking { .. }) || (matches!(robot.bucket.phase(), BucketPhase::Find) && cfg.bucket.prior_turn_deg > 0.0) || robot.enc_poll_div % 2 == 0)` 时读取编码器并调用 `robot.odom.update_timed(...)`（堵转检测可保留在 `step_with_vision_ext` 之后复用同一份 `tick_sum`，避免单帧读两次串口）。
4. **计算 `physically_stopped` 与 `odom_theta_rad` 并调用 `step_with_vision_ext`**：
   ```rust
   let poll_now = Instant::now();
   let physically_stopped = match robot.bucket.phase() {
       BucketPhase::Braking { started, .. } => {
           cfg.chassis.use_encoder_odom
               && cfg.bucket.instant_stop_release
               && cfg.chassis.stop_v_mm_s > 0.0
               && motor.encoder_healthy()
               && robot.odom.velocity_updated_after(started)
               && robot.odom.is_physically_stopped(cfg.chassis.stop_v_mm_s, poll_now)
       }
       _ => false,
   };
   let odom_theta = (cfg.chassis.use_encoder_odom && motor.encoder_healthy())
       .then_some(robot.odom.theta_rad);
   ```
   将这两个值传入 `robot.bucket.step_with_vision_ext(..., physically_stopped, odom_theta)`。

---

### Step 6：三档 Profile 同步更新

- `akars/profiles/01-safe-baseline.toml`：显式补齐全部新增键，全部设为 safe-off 默认值。
- `akars/profiles/02-prelim-fast.toml` & `akars/profiles/03-finals-10ball.toml`：显式补齐全部新增键并填入第 2 节推荐值；**继续保持 `use_encoder_odom = false`** 与注释提示（待实车 `--move-cal` 标定通过后一键改 `true` 启用 A-1 速度环、反接点刹与 A-3 瞬停松爪）。

---

### Step 7：必须补充的单元测试清单（正向 + 对抗边界）

除保持原有 139 个单测全部通过外，**必须新增以下至少 14 个单测**，覆盖正向路径与对抗边界：

1. **配置校验（`config.rs`）**：
   - `workstream_a_defaults_are_safe_off`：验证所有新增字段默认值均为安全关闭态。
   - 现有 `all_round3_profiles_parse_with_zero_unknown_keys` 继续全过。
2. **A-1 速度环与反接点刹（`odometry.rs` + `robot.rs`）**：
   - `velocity_pi_boosts_on_low_battery_and_clamps_anti_windup`：持续 `actual < target` 时输出正向补偿且积分不越界 `±15.0`、总 trim 不越界 `±25.0`；`dt > 0.20s` 自动清积分。
   - `velocity_pi_degrades_to_feedforward_when_encoder_unhealthy_or_stale`：无编码器或速度样本过期（`> 160 ms`）时退回纯前馈 `approach_speed_with_cfg`。
   - `reverse_pulse_brake_fires_once_and_never_oscillates`：高速进入 `area_pre_brake` 触发一次反向脉冲 + 刹车并置 `reverse_braked = true`；下一帧仍在 `area_pre_brake` 时**绝不**再次发反向脉冲；速度低于 `reverse_brake_min_v_mm_s` 或 `use_encoder_odom = false` 时不发反向脉冲。
   - `reverse_pulse_brake_clamps_duration_and_speed`：配置极端值（`reverse_brake_ms = 500, reverse_brake_speed = 90`）被硬夹在 `<= 80 ms`、`<= 45`。
3. **A-2 并发 `lower_finish` 与 `PRAD` 早闭（`robot.rs`）**：
   - `brake_lower_finish_skips_duplicate_command_and_trims_settle`：已过 `pre_lower` 安全时间后在 `area_pre_brake` 触发 `lower_finish`，进入 `GrabPhase::Turn` 后不再重复发舵机落爪指令，且 `Lowering` 剩余等待显著缩短；同时验证若 `pre_lower` 刚发出不足安全时间则**不触发**，杜绝空中闭爪。
   - `backoff_lifts_arm_if_lower_finish_was_triggered`：若 `brake_lower_finish_area` 触发后因贴脸转入 `GrabPhase::Backoff`，必须先发 `arm.grab_pos()` 抬起机械臂再倒车。
   - `clamp_early_exit_held_on_two_stationary_pulses`：连续两次 `Held` 脉宽差 `<= delta` 立即返回 `EarlyHeld` 提前进入 `Lifting`；若爪子仍在快速移动（脉宽差 `> delta`）则继续等待；`Unknown` 不打断定时闭爪。
   - `clamp_early_exit_missed_aborts_when_verify_after_close_enabled`：连续两次闭合到位空抓且 `verify_after_close = true` 时提前返回 `EarlyMissed` 快速张爪重试。
4. **A-3 瞬停松爪、先验快转与运输巡检（`bucket.rs` + `robot.rs`）**：
   - `bucket_braking_instant_stop_respects_min_brake_ms_and_ready`：编码器 `physically_stopped = true` 且 `ready = true` 时，未满 `min_brake_ms` 不松爪，满 `min_brake_ms` 立即松爪；若 `!ready` 则绝不提前松爪。
   - `bucket_prior_fast_turn_handles_pi_wrap_and_decelerates`：模拟 `odom_theta` 跨 `+π → -π` 旋转，验证累积角度无跳变、快转在 `prior_turn_deg - prior_decel_deg` 处降速回 `search_speed`；看到桶首帧立即终止快转并刹车；从 `Approaching` 丢桶退回 `Find` 后不再触发快转；无 `odom_theta` 时安全退回 `search_speed`。
   - `transport_verify_ignores_unknown_and_aborts_on_double_missed_without_cooldown`：运输巡检收到 `Unknown` 不中止；单次 `Missed` + 复核 `Held` 不中止；连续双 `Missed` 立即 `bucket.abort()` + `arm.grab_pos()` + 进 `Homing` + `needs_fresh_capture = true`，且**不写入** `odom` 冷却黑名单。
   - 现有 `robot_state_stays_copy` 测试继续通过。

---

## 4. 本地验证与交叉编译验收命令（WSL）

修改完成后依次运行以下命令并核对完整输出：

```bash
# 1. 全量单元测试（预期 >= 153 passed, 0 failed, 0 warnings）
cd /mnt/c/Users/HP/Desktop/os/akars
cargo +stable test --locked

# 2. Clippy 全目标静态检查（预期 0 errors, 0 warnings）
cargo +stable clippy --locked --all-targets

# 3. 零分配热路径基准（确认所有 kernel 仍为 0 allocs/300）
cargo +stable run --release --locked --example round4_bench

# 4. SG2002 RISC-V 交叉编译（确认板端二进制无警告编过）
./scripts/race-cross.sh
```

---

## 5. 交付前自审清单（防复发 8 条）

在宣告完成前逐条对照 `git diff` 自审：

1. [ ] 搜索 `encoder_healthy`：是否存在任何轮询入口错用 `encoder_healthy()` 替代 `encoder_poll_ready()`？
2. [ ] 搜索 `drive_for` / `maybe_miss_backoff`：每次阻塞后是否都置位了 `robot.needs_fresh_capture = true`、是否刷新了 `Instant::now()`、且分支 1/2/3/4 是否都消费了 `needs_fresh_capture`？
3. [ ] 搜索 `Braking`：计算 `physically_stopped` 是否同时满足 `encoder_healthy() && velocity_updated_after(started) && is_physically_stopped(...)`，且编码器读取是否在 `step_with_vision_ext` 之前执行？
4. [ ] 搜索 `arm_lower_finish_at`：所有退出追球/进入 `Backoff`/丢球/帧错误路径是否都清空它并调用 `arm.grab_pos()`？
5. [ ] 搜索 `reverse_braked`：是否严格做到一次接近最多触发一次，且在重新前进或状态重置时清零？
6. [ ] 搜索 `read_pulse`：高频热路径（`Clamping` 早闭、运输途巡检）是否全部改走 40 ms 短超时接口而非 200 ms 默认接口？
7. [ ] 搜索 `transport_verify`：遇到 `Unknown` 是否绝对不中止，中止时是否确认**未调用** `record_grab_miss`？
8. [ ] 检查 `profiles/*.toml`：`use_encoder_odom` 是否保持 `false`，`01-safe-baseline.toml` 新增字段是否全为关闭态？
