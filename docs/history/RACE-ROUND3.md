# 第三轮赛用程序、原生 6 头模型与测试卡 · 2026-12-12

> 历史记录。文中的发布包、命令和路径对应当时版本。当前项目入口见[仓库主页](../../README.md)。

> 旧整卡、分区镜像和校验清单已归档到 `E:\OSBACKUP\history\akars\target\round3\candidate`。下文保留原构建路径。

本轮全面审计并修复了第二轮（`RACE-ROUND2.md`）中的 **8 项代码/架构缺陷**，端到端完成了全部 **6 条优化工作流（A–F）**，产出经全量主机构建测试、CV181x 模拟器对拍、玄铁 RISC-V 交叉编译与只读 `e2fsck` + 回读校验通过的第三轮测试卡镜像与三级渐进赛用配置。

---

## 一、装卡、切换与回退

### 1. 交付产物与 SHA-256

目录：`target/round3/candidate/`

| 文件 | 大小 | SHA-256 | 说明 |
|---|---:|---|---|
| `aka00-round3-test-card.img` | 164 MiB (171,966,464 B) | `c254c66a3bee74362c3e752815a667cabc55905e142c3e51ed747d0a98769e33` | 完整 TF 卡镜像（官方 `chenlongos-0.1.0.img` 引导区 + Round 3 根分区） |
| `aka00-round3-p2.ext4` | 100 MiB | `dc7f2b007b7341f94fdda0d0db5de8c55e24d1e30c7cf2ddc1ba6ce5f7472455` | 第 2 分区 ext4 镜像（已过 `e2fsck -fn`） |
| `akars` | 2.1 MiB（R2 为 3.2 MiB） | `50e3033986b5914e01c3561fc025ab122121b9ded50e570638352cb7f45d70f1` | SG2002 RISC-V release ELF（`opt-level=3`, `lto="fat"`, `codegen-units=1`, `panic="abort"`） |
| `akars.toml` | 2.9 KiB | `f991a3629915e5b06f8c50be411446ef3710e845e1609d08f39175f3e835ac84` | 默认装卡安全基线（`profiles/01-safe-baseline.toml`） |
| `tennis512-raw.cvimodel` | 1.9 MiB | `ea0e1bc93782622e840307f0056d5191842e35b7de878ace1b2700bb82795e93` | 512×288 纯 INT8 原生 6 头模型（`--quant_output`，ION 4.15 MB） |

卡内 `/root/` 布局（原车 `/root/yolov8n_tennis_v4.cvimodel` 原样保留，支持随时一键回退）：

- `/root/akars` (`0755`)
- `/root/akars.toml` (`0644`，默认 `01-safe-baseline.toml`)
- `/root/profiles/01-safe-baseline.toml`
- `/root/profiles/02-prelim-fast.toml`
- `/root/profiles/03-finals-10ball.toml`
- `/root/tennis512-raw.cvimodel` (`0644`)
- `/root/yolov8n_tennis_v4.cvimodel`（原车模型保留）

### 2. 三级渐进配置切换（板端无需重编译）

```sh
# 1) 首次上电架空验证（默认已激活）
/root/akars encoder-probe /dev/ttyS1 --watch --samples 10
/root/akars hunt /root/yolov8n_tennis_v4.cvimodel

# 2) 验证新 512x288 原生 6 头模型（先单图对照再跑 hunt）
/root/akars detect /root/tennis512-raw.cvimodel /root/test.jpg /tmp/out_raw.jpg
/root/akars hunt /root/tennis512-raw.cvimodel

# 3) 切换线上初赛 1m 单球竞速档（注意先在车上标定 grab_offset_px；未标定时先设 grab_offset_px=0, grab_turn_count=1）
cp /root/profiles/02-prelim-fast.toml /root/akars.toml

# 4) 切换线下决赛 10 球全闭环档（编码器里程计 + 桶位记忆 + 堵转脱困 + 360°换位探索 + 失败冷却）
cp /root/profiles/03-finals-10ball.toml /root/akars.toml

# 随时回退安全基线
cp /root/profiles/01-safe-baseline.toml /root/akars.toml
```

---

## 二、第二轮 8 项缺陷修复清单

| # | 缺陷 | 修复位置与方案 |
|---|---|---|
| 1 | `blind_turn_plan` 写死 `.max(1)`，导致 `grab_turn_count = 0` 仍强行盲转 1 次 | `src/robot.rs`：`grab_turn_count <= 0` 返回空计划；`invalidates_capture` 仅在实际执行盲转或后退时失效帧缓存 |
| 2 | 512×288 仍把 9,936 anchor 的 BF16 DFL/Softmax 留在 TPU 图内（3.84 MB SharedMem）且 Rust 不支持多头解码 | `src/detector.rs` + `src/tpu.rs` + `scripts/round3-compile-raw-model.sh`：编译纯 INT8 6 头 `--quant_output` 模型，Rust 零分配稀疏解码（仅对过阈值极少数 anchor 算 16-bin DFL） |
| 3 | `frame_feed.rs` 历史单次相机错误在长时间阻塞动作后永不清零；`robot.rs` 用 `requested.elapsed() > 180ms` 误杀正常帧 | `src/frame_feed.rs`：记录错误时间戳，丢弃 `< after` 的旧错，连续 2 帧正常覆盖旧错；`src/robot.rs` 改用 `stamp.delivered.elapsed() > 120ms` |
| 4 | 机械臂定时阶段（下探/闭爪/抬臂/归位）仍每帧空跑 YOLO，且相机超时会冻结舵机推进 | `src/robot.rs` + `src/bucket.rs`：纯定时机械臂/放球尾部阶段彻底解耦 YOLO 与相机超时，8 ms 墙钟高精度推进（可选非阻塞 1 ms LUT 桶扫描） |
| 5 | 单球模式下退车次数耗尽置位 `blocked_clip=true`，把唯一网球过滤掉导致原地空转 | `src/robot.rs`：`!multi_ball` 分支执行加大脱离后退后保持 `blocked_clip=false` 重新逼近；`multi_ball` 保留换球逻辑 |
| 6 | `smooth_approach` 按 `√area` 线性插值而非物理距离 `1/√area`；PD 死区阶跃且内轮可掉至 0 触发死区刹车 | `src/robot.rs`：改用等减速度距离曲线 `v = v_near + (v_far - v_near)*√z_rel` + 面积变化率前瞻制动 `brake_lookahead_ms`；PD 扣除死区半径且前进时内轮钳制 `≥ 1` |
| 7 | `encoder-probe` 未发 `CMD_INIT(0x01)`，冷启动 ESP32 拒答；底盘编码器无实时读接口 | `src/motor.rs` + `src/main.rs`：新增 `Motor::read_encoder()`（0x22 大端 `i32×2`），`encoder-probe` 默认先发 `CMD_INIT`（支持 `--no-init` 与 `--watch`） |
| 8 | 串口每帧 `tcdrain()` 阻塞 + 2 ms `sleep` 轮询；多舵机串行写入不同步；`Cargo.toml` 缺 LTO | `Cargo.toml` + `src/linux.rs` + `src/serial.rs` + `src/motor.rs` + `src/arm.rs`：启用 `lto="fat"/codegen-units=1/panic="abort"`；串口改 `poll(POLLIN)` + 64B RX 缓冲 + 非阻塞 `write_all` + 80 ms 保活去重 + 双轮 12B 合并刹车 + 多舵机单次批量写入 |

---

## 三、六大工作流（A–F）实现总览

- **工作流 A（底层 IO 与编译）**：Fat LTO 使 SG2002 ELF 从 3.2 MB 降至 2.1 MB；`serial.rs` 使用 `poll()` 中断唤醒；`motor.rs` 双轮指令/刹车合并与 80 ms 去重；`arm.rs` 批量舵机写入与分轴定时。
- **工作流 B（视觉与原生 6 头模型）**：
  - `image_bridge.rs`：`prepare_i422_cached` 复用临时缓冲与静态黑边缓存；专用 **5:4 零分配定点数双线性核**（640×360 → 512×288），与通用核 **100% 逐字节一致**。
  - `detector.rs` + `tpu.rs`：全数据类型（FP32/BF16/INT8/UINT8/INT16）零 `Vec<f32>` 分配稀疏解码，自动按 `output_num` 分发单头与 6 头 DFL。
  - `tennis512-raw.cvimodel`：纯 INT8 骨干 + `--quant_output` 原生 INT8 6 头输出，彻底移除 TPU 图内 9,936-anchor BF16 DFL 与 FP32 反量化。
- **工作流 C（物理控制与动作并行）**：距离型等减速曲线 + 面积前瞻制动 + 平滑 PD；`clip_width_ranging` 贴底宽反推（`w²/(W*H)`）；`settle_stable_px` 动态稳态提前确认；`pre_lower_area` 逼近预降；`verify_after_close` 闭爪早检（空合免抬臂）；`lift_turn_delay_ms` 离地后边抬臂边找桶并在抬臂到期时异步补验（掉球立即中止找桶重追）。
- **工作流 D（多球闭环与里程计）**：零分配 `Copy` 2D 差分里程计 `src/odometry.rs`，实时集成 ESP32 编码器（`0x22`），实现**首次投桶后桶位记忆最短转向回找**、**堵转检测自动脱困**（`stall_timeout_ms`）、**360° 扫满有界换位探索**（`explore_sweep_ms`）与**世界坐标失败区域冷却**（`cooldown_sec`）。
- **工作流 E（L1 LUT 桶检测与投放加速）**：`src/bucket.rs` 实现 32 KB 2-bit 三态 L1 查找表（`0=外/1=内/2=边界精确回退`，经 184 万组 YUV 采样对拍 100% 逐像素一致）+ 单遍融合 RLE 并查集 + I422 纵向 2× 步进；新增 `min_fill_ratio` / `min_cy_frac` 抗干扰几何过滤、`adaptive_dead_zone` 近桶自适应死区比例对准、`parallel_deposit_home` 归位与倒车并行。
- **工作流 F（异步 TPU 与驱动挂钩）**：`tpu.rs` 绑定 `CVI_NN_ForwardAsync` / `CVI_NN_ForwardWait`，`chassis.async_tpu = true` 时在 TPU 硬件推理期间并行执行 LUT 桶提示扫描与编码器读数；`camera.rs` 预留非致命 `try_set_exposure_lock(bool)`（ioctl cmd 5）对接后续 StarryOS 驱动补丁。

---

## 四、离线验证与基准对拍

### 1. 单元测试与集成测试
- `cargo +stable test --locked`：**129 项单元测试 + 1 项集成测试 = 130/130 全部通过，零警告**（第二轮为 112 项）。

### 2. 主机 Release 基准（`round2_bench` 与 `round3_bench`，300 次迭代，零分配计数器验证）

| 路径 | Round 2 P50 | Round 3 P50 | 每 300 帧堆分配 | 提升 |
|---|---:|---:|---:|---|
| 桶色检测 `bucket` (640×360 I422) | 1,232.0 µs | **89.5 µs** | **0** | **13.8× 加速**（结果与 R2 完全一致） |
| I422 → I420 640×480 (`prepare_i422_cached`) | 11.7 µs | **10.5 µs** | **0** | 跳过静态黑边填充 |
| I422 → I420 640×360 → 512×288（5:4 专用核） | — | **146.8 µs** | **0** | 100% 位精确，零临时堆分配 |
| 单头 FP32 6,300 anchor 稀疏解码 | 2.5 µs | **2.8 µs** | **0** | 复用输出 `Vec` |
| 单头 INT8 6,300 anchor 稀疏解码 | — | **1.9 µs** | **0** | 整数阈值快筛 |
| 原生 6 头 INT8 9,936 anchor DFL 解码 | — | **3.6 µs** | **0** | 零全张量反量化 |

### 3. `512×288` 模型对比（`model_tool --info` + `pyruntime_cvi` CV181x 模拟器）

| 指标 | Round 2 `tennis512-mixed.cvimodel` | Round 3 `tennis512-raw.cvimodel` | 变化 |
|---|---:|---:|---|
| 量化模式 | 骨干 INT8 + DFL/输出 BF16 | **100% 纯 INT8（`--quant_output`）** | 彻底消除 TPU BF16/FP32 |
| 模型文件大小 | 2.2 MiB | **1.9 MiB** | -14% |
| TPU `shared_gmem_size` | 3.84 MB (3,835,296 B) | **1.33 MB (1,327,104 B)** | **-65.4%** |
| TPU `private_gmem_size` | 0 B | **0.60 MB (599,040 B)** | 相比 FP32 输出 2.40 MB **-75%** |
| 需求 ION 总内存 | 6.36 MB | **4.15 MB** | **-34.7%** |
| 6 张实拍图模拟器最高分范围 | 0.8438 – 0.9414 | **0.7668 – 0.9433**（160 cm 远球 0.8563 > 0.8438） | 全命中，框偏差 < 1.5 px |

---

## 五、StarryOS 内核 UVC 手动曝光/白平衡参考补丁（供后续内核编译选用）

当前仓库仅包含预编译 `starryos.uimg`，无 StarryOS 内核源码检出。用户在 `akars/src/camera.rs` 已内置非致命挂钩 `try_set_exposure_lock(bool)`（向 `/dev/video0` 发送 `ioctl(fd, 5, &flag)`，老内核返回 `ENOTTY`/`EINVAL` 时自动忽略）。后续如需在 StarryOS 源码（`cvi_usb_camera.rs`）中锁定曝光与白平衡以消除高速运动拖影与桶色漂移，可按以下最小接口补丁实现：

1. 在 `cvi_usb_camera.rs` 增加 `const CMD_SET_EXPOSURE_LOCK: usize = 5;`。
2. 收到 `flag = 1` 时，通过 UVC Control Interface (`SET_CUR`) 下发：
   - Camera Terminal `CT_AE_MODE_CONTROL (0x02)` = `0x01`（Manual Mode）
   - Camera Terminal `CT_EXPOSURE_TIME_ABSOLUTE_CONTROL (0x04)` = `50..80`（5–8 ms 短曝光，按场地照度微调）
   - Processing Unit `PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL (0x0B)` = `0`（关闭自动白平衡）
3. 收到 `flag = 0` 时恢复 `CT_AE_MODE_CONTROL = 0x08`（Aperture Priority Auto）与自动白平衡，并保持 `GET_YUV_FRAME (cmd 4)` 非阻塞返回最近完成帧。

---

## 六、复现命令

```bash
# 1. 全量主机测试与基准
source ~/.cargo/env
export CARGO_TARGET_DIR="$HOME/.cache/akars-race-target"
cargo +stable test --locked
cargo +stable run --release --locked --example round3_bench

# 2. 编译与验证 512x288 纯 INT8 原生 6 头模型
bash scripts/round3-compile-raw-model.sh
source "$HOME/.cache/akars-tpu-venv/bin/activate" && source scripts/round2-mlir-env.sh
python scripts/round3-raw-smoke.py target/round3/model/cv181x-512x288/tennis512-raw-int8-qout.cvimodel target/race-samples

# 3. 交叉编译 SG2002 二进制并组装验证 Round 3 TF 测试卡
export AKARS_TOOLCHAIN_DIR="$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0"
export AKARS_OUTPUT_DIR=target/round3/candidate
bash scripts/race-cross.sh
cp target/round3/model/cv181x-512x288/tennis512-raw-int8-qout.cvimodel target/round3/candidate/tennis512-raw.cvimodel
bash scripts/round3-rootfs.sh
python3 scripts/round3-card.py
```
