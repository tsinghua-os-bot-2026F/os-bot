# Round 4 竞速交付与部署手册 (`akars`)

> 历史记录。文中的发布包、命令和路径对应当时版本。当前项目入口见[仓库主页](../../README.md)。

> 旧整卡、分区镜像和校验清单已归档到 `E:\OSBACKUP\history\akars\target\round4` 各版本目录。下文保留原构建路径。

> 2026-12-12 实车静止故障修复：请先看 [复测说明](MOTION-FIX.md)。本页原 `candidate` 目录、成绩和校验值是历史记录，复测请使用 `target/round4/motion-fix/aka00-round4-test-card.img`。上电会自动运行，务必先架空车轮、清空机械臂活动范围。

## 1. 迭代定位与核心突破

Round 4 在 Round 3（512×288 原生 6 头模型、异步 TPU、LUT 桶检测、里程计框架）的基础上，进行了**硬件总线安全修复、控制闭环重构、次 1 GMAC 极速视觉管线、零堆分配与实车一键切换运维体系**六大维度的全面升级，严格仅针对 `akars`（及 Round 4 根文件系统启动脚本），**不修改 StarryOS 内核**，不修改任何原始镜像或 Round 2 / Round 3 产线目录。

### 已解决的 10 项核心缺陷与瓶颈

| 编号 | 级别 | 问题根因 | Round 4 修复与收益 |
|---|---|---|---|
| **P0-1** | P0 | `serial::flush()` 调用 `TCIOFLUSH` 同时清空 TX/RX FIFO，编码器/舵机读回前会抹掉尚未发完的电机/舵机串口指令 | 拆分为 `flush_rx()` (`TCIFLUSH`) 与 `flush_io()` (`TCIOFLUSH`)；`motor.rs` / `arm.rs` 运行期轮询全部切换为 `flush_rx()` |
| **P0-2** | P0 | `pre_braking` 与 `engaged` 合并传参导致接近抓球前瞻制动时反而掉入原地 `±30` 脉冲转向；连续 PD 在 `area >= turn_inplace_area` 突然退回脉冲+盲静置 | `should_pre_brake()` 命中时直接 `motor.brake()` 返回；连续 PD 全程贯通直达 `grab_area`，`engaged` 对准期改用比例原地微调 |
| **P0-3** | P0 | 堵转检测用阶段猜底盘是否在动（刹车/等待确认期误触退避）；投桶倒退结束未刷新 `fresh_after` | `Motor` 内部维护 `is_commanding_motion()` 唯一真值；投桶/脱困/空合后退后统一刷新 `fresh_after` |
| **P0-4** | P0 | 近桶自适应死区 `blob_w / 6` 达 ±96 px，车头斜偏桶沿仍松爪漏桶；`Find` 用 `standby` 滑行过冲；强光高光空洞导致桶面积卡在 0.85 下方 | 死区收紧封顶至 `max(center_dead_zone, min(blob_w/14, 45))`；`Find` 改为 `motor.brake()`；新增 `specular_hole_fill`、`fast_confirm_area`、`instant_brake_confirm` |
| **P1-1** | P1 | 512×288 模型 1.633 GMACs 且无 2:1 / 5:3 快速缩放核与 CV181x 128B/64B stride 对齐支持 | 新增 `tennis384-raw.cvimodel` (0.953 GMACs, **3.6×**) 与 `tennis320-raw.cvimodel` (0.681 GMACs, **5.0×**)；新增位精确 `5:3` 与 `2:1` 缩放核及 `Yuv420Layout::cv181x_aligned` |
| **P1-2** | P1 | `pre_lower` 预降后到 `GrabPhase::Turn` 仍走全套 `arm.lower()` + `grab_settle_pre_close_ms`，未能兑现时间红利；空合原地重抓易再空 | 新增 `arm.lower_finish()` (`pre_lower_finish_ms` / `pre_lower_settle_ms`) 兑现 150–400 ms 真实加速；新增 `miss_backoff_ms` 空合后退脱离 |
| **P1-3** | P1 | 编码器只算 `(x,y,θ)` 未用实时速度与物理停稳判定；定距后退缺失；10 球决赛缺空间多球记忆 | `Odometry` 新增滤波速度 `(v_mm_s, omega_rad_s)`、运动学刹停距离 `v²/(2a)+vτ`、物理停稳零延迟抓球、定距后退 (`backoff_dist_mm` / `deposit_backoff_dist_mm`) 与 12 槽位 `Copy` `ArenaMap` + 近桶球评分加权 |
| **P1-4** | P1 | 逐帧 `Vec<Detection>` / `Vec<RawTensor>` / `String` / `Vec<u8>` 堆分配；`AsyncForward` 丢弃未 Wait 风险；单核 C906 未主动让出给采集线程 | `infer_timed_into` / `wait_forward_async_into` + 栈 `[RawTensor; 8]` + 栈串口帧/舵机命令零堆分配；`AsyncForward` `Drop` 安全护栏；TPU 运行期 `thread::yield_now()`；编码器 10 ms 超时 + 3 错 2 s 熔断；桶 8B `u64` SWAR 早退 + 启动预热 LUT |
| **P2-1** | P2 | `Cli::default().motor` 误填 `/dev/ttyS3`，无 `hunt` 子命令兼容，无赛前硬件自检 | 修正默认 `/dev/ttyS1`，兼容 `akars hunt ...` 与裸参，新增 `akars selfcheck [--move-cal]`，`detect` 输出摘要与分段耗时，`capture` 支持 `--config` |
| **P2-2** | P2 | 卡上多模型与配置切换需手工修改启动脚本，且原 `chenlongos-akars` 不支持 `stop/restart/status` | 升级 Round 4 rootfs `/etc/init.d/chenlongos-akars` 通过 `/root/active.cvimodel` 软链启动并支持 `start|stop|restart|status`；内置 `/root/switch-mode.sh` 一键切换 |

---

## 2. 全模型对比与 CV181x 模拟器实测验证

所有模型均由同一 `tennis-raw.onnx` 在 `TPU-MLIR v1.31` 编译，经 `pyruntime_cvi` (`cv181x` 芯片模拟器) 在 6 张真实赛场照片 (`5cm` / `10cm` / `15cm` / `60cm` / `160cm` / `grab_pos`) 及 4 张合成负样本 (`dark_32` / `gray_128` / `bright_235` / `blue_bucket`) 上通过严格验证：

| 模型文件 | 输入分辨率 & 布局 | 计算量 (GMACs) | ION 内存 | SharedMem | 6 张真图召回 & 最低分 | 4 张负样本误检 | 适用场景 |
|---|---|---|---|---|---|---|---|
| `yolov8n_tennis_v4.cvimodel` (原车保留) | `640×480` 融合后处理 | `3.403` (1.0×) | ~14 MB | — | 6/6 | — | 默认安全基线 (`safe`) |
| `tennis512-raw.cvimodel` | `512×288` YUV420 packed (`221,184 B`) | `1.633` (**2.1×**) | `4.15 MB` | `1.33 MB` | 6/6 (min `0.78`) | 0/4 | 远距高精度备选 |
| **`tennis384-raw.cvimodel` (主推)** | `384×224` YUV420 aligned (`129,024 B`) | **`0.953` (3.6×)** | **`3.15 MB`** | **`0.74 MB`** | **6/6 (min `0.8268`)** | **0/4** | **线上初赛 & 线下 10 球主力** |
| **`tennis320-raw.cvimodel` (极速)** | `320×192` YUV420 CV181x aligned (`110,592 B`) | **`0.681` (5.0×)** | **`2.75 MB`** | **`0.53 MB`** | **6/6 (min `0.7919`)** | **0/4** | **极限帧率初赛竞速** |

> [!NOTE]
> `320×192` 在 CV181x 硬件上强制 128B Y-stride (`384`) / 64B UV-stride (`192`) 对齐，输入张量体积为 `110,592` 字节（非紧凑 `92,160` 字节）。`akars` 的 `Yuv420Layout::cv181x_aligned` 与 `tpu.rs::open()` 自动检测对齐标志并直接写入对齐步长，已在 `pyruntime_cvi` 与 Rust 单元测试双端位精确对拍通过。

---

## 3. 主机测试与零分配微基准实测 (`round4_bench`)

- **测试套件**: `cargo +stable test --locked` — **139 / 139 全通过**（137 lib + 1 bin + 1 integration），**0 警告**；`RobotState: Copy` 约束保持；全部 3 份 profile 通过零未知键校验。
- **主机 Release 微基准** (`cargo +stable run --release --locked --example round4_bench`, 300 iters + 全局 `Counting` 分配器):

| 热路径内核 | `allocs / 300` | `p50` | `p95` | 说明 |
|---|---|---|---|---|
| `i420_640x480_cached` | **0** | `8.2 µs` | `17.3 µs` | 缓存静态黑边 + 直拷贝 |
| `i420_512x288_5to4_cached` | **0** | `142.6 µs` | `236.0 µs` | Round 3 5:4 核 |
| `i420_384x224_5to3_aligned` | **0** | **`81.0 µs`** | **`123.6 µs`** | Round 4 精确 5:3 核 (**1.76× 提速**) |
| `i420_320x192_2to1_aligned` | **0** | **`28.5 µs`** | **`47.8 µs`** | Round 4 精确 2:1 SWAR 核 (**5.0× 提速**) |
| `bucket_swar_lut_empty_i422` | **0** | **`3.0 µs`** | **`3.4 µs`** | 8B `u64` SWAR 跳过非目标背景 (**~10× 提速**) |
| `bucket_swar_lut_hit_i422` | **0** | `27.2 µs` | `33.6 µs` | LUT + RLE 融合连通域 |
| `decode_raw6_int8_512x288_9936` | **0** | `3.1 µs` | `4.5 µs` | 512×288 6 头 DFL |
| `decode_raw6_int8_384x224_5628` | **0** | **`2.3 µs`** | **`2.7 µs`** | 384×224 6 头 DFL |
| `decode_raw6_int8_320x192_4140` | **0** | **`1.9 µs`** | **`2.3 µs`** | 320×192 6 头 DFL |

---

## 4. 板端部署与比赛操作手册

修复版整卡镜像 `target/round4/motion-fix/aka00-round4-test-card.img` 默认以**同步安全基线**开机（`/root/akars.toml = 01-safe-baseline.toml`，`/root/active.cvimodel -> yolov8n_tennis_v4.cvimodel`）。

### 第一步：赛前架空自检（推荐每次上场前跑一遍，耗时 < 5 秒）
```sh
/etc/init.d/chenlongos-akars stop
# 基础硬件/帧率/模型/舵机 PRAD 自检（不转轮）
/root/akars selfcheck /root/active.cvimodel

# 【仅在架空车轮时执行】自动标定编码器左右极性（输出可直接粘贴进 akars.toml 的符号）
/root/akars selfcheck /root/tennis384-raw.cvimodel --move-cal
```

### 第二步：一键切换赛制档位与模型
```sh
/root/switch-mode.sh status               # 查看当前生效配置与模型软链
/root/switch-mode.sh safe --restart       # 切回安全基线 (01-safe-baseline + v4)
/root/switch-mode.sh prelim384 --restart  # 线上初赛主力 (02-prelim-fast + 384x224)
/root/switch-mode.sh prelim320 --restart  # 线上初赛极速 (02-prelim-fast + 320x192)
/root/switch-mode.sh finals384 --restart  # 线下决赛 10 球主力 (03-finals-10ball + 384x224)
/root/switch-mode.sh finals320 --restart  # 线下决赛 10 球极速 (03-finals-10ball + 320x192)
```
> [!TIP]
> 切入竞速档前，如果实车未确认 `grab_offset_px = 45` 或未核对编码器符号，可先按 `selfcheck --move-cal` 提示更新 `/root/akars.toml` 中的 `encoder_left_sign` / `encoder_right_sign`；若实车编码器线未接，Round 4 已内置 10 ms 超时 + 3 次失败 2 s 熔断保护，不会拖垮帧率。

### 第三步（可选提速）：标定编码器极性后开启里程计高级特性
`02-prelim-fast.toml` 与 `03-finals-10ball.toml` 默认保持 `use_encoder_odom = false`，防止实车左右编码器反相导致航向角算反。架空跑完 `selfcheck --move-cal` 拿到确认的左右符号后，直接把输出的三行（`use_encoder_odom = true` + `encoder_left_sign` / `encoder_right_sign`）写入 `/root/akars.toml` 即可解锁速度前瞻刹车、物理停稳零延迟抓球、定距后退、堵转脱困与 `ArenaMap`。

---

## 5. Round 4 产线构件校验清单 (`target/round4/candidate/SHA256SUMS`)

- 交叉编译环境：`riscv64gc-unknown-linux-musl`（Xuantie-900 V3.4.0），解释器 `/lib/ld-musl-riscv64v0p7_xthead.so.1`，动态依赖 `libcviruntime.so`, `libgcc_s.so.1`, `libc.so`，**0 警告**，`cargo clippy --all-targets` **0 错误**。
- 根文件系统检验：`e2fsck -fn` 0 错误，9 份写入文件全部经 `debugfs dump` + `cmp` 逐字节回读校验，`/root/active.cvimodel` 软链与 `0755` 权限核验通过，原始 `../aka00-rootfs.img` 与官方 `chenlongos-0.1.0.img` 均未改动。
- **二次对抗审查加固项**：修复编码器熔断恢复死锁 (`encoder_poll_ready`) 与异步 `RSP_ACK` 跳过；`pre_lower` 升级为 `Option<Instant>` 时间戳保底（含盲转后刷新 `Instant::now()`）；修复连续 PD 前瞻 `forward == 0` 低于静摩擦转矩；修复 `YoloModel::open()` 异常路径句柄清理与精确 `input_aligned` 判定；`selfcheck --move-cal` 零脉冲告警；`akars serve` 默认串口统一为 `/dev/ttyS1`。

```text
e2b2226d2cfafc5798b2cb805ba4c14253b5ff0e73c95b605bc91382c829e14d  akars
46c60263a9f837220f342d8012009979cac2be31f1aaf51ff3b2a298528037a9  akars.toml
20411c19cbff6f2cb1db656fac98dc8be8c9ad06b9f77839e9eca35885f5ba98  tennis384-raw.cvimodel
949eb35b3c24464f1118a5a3dee8c861cf5d91a12bc4eff170139fba148031c8  tennis320-raw.cvimodel
ea0e1bc93782622e840307f0056d5191842e35b7de878ace1b2700bb82795e93  tennis512-raw.cvimodel
81dbc1c2e8c109f223787835da785cdd2e6e60226e1efb1da35fd9fcdd6abc2a  switch-mode.sh
cf890574060e2eaf08fe7a25e3e1f79b3db39a16cd210477a77392c122869423  chenlongos-akars
1ed8547dbdb1c44e3f500fa7531aec88953d664e17fc92b7041bad09207de5f7  aka00-round4-p2.ext4
6af0588bb5d7c82734f374dc118d64bc1505c93dd3dc54d05bf980a7dc48f210  aka00-round4-test-card.img
```
