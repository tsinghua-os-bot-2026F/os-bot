# Workstream C 详细工作方案：StarryOS 内核与 USB 摄像头驱动优化（独立测试卡 A/B）

> 适用对象：2026「AI原点杯」清华大学机器人网球抓取大赛（SG2002 RISC-V C906 + StarryOS / ChenLongOS + Rust `akars`）  
> 归属路线：`docs/iterations/round5_system_roadmap.md` — Workstream C（C-1 + C-2）与 `RACE-PLAN.md` §5  
> 上游源码基线（均已逐行核实）：
> - StarryOS 内核：`https://github.com/chenlongos/tgoskits` 分支 `chenlong-dev`，commit `88d98bd140358a947dc5baab2d6feb69e27b8e72`
> - SG2002 BSP（UVC/DWC2/JPU）：`https://github.com/yfblock/sg200x-bsp` 分支 `oscomp`，commit `222ae7d8ec7da98bd3b393b8528ac7310b1508ae`
> - 镜像构建脚本：`https://github.com/chenlongos/chenlong` 分支 `cv1812-edu`，commit `534c9b3194fd70bf9574fdfc413c951be8c5e6bb`
> - 用户态客户端：本仓库 `akars/src/camera.rs`、`akars/src/config.rs`、`akars/src/robot.rs`、`akars/src/main.rs`  
> 编写日期：2026-12-12  
> 状态：**可执行工程规格（严格限定在独立测试 TF 卡上构建、验证与 A/B 验收，严禁污染赛用稳定卡与原厂恢复卡）**

---

## 0. 目标、源码审计实锤与七条内核改造红线

### 0.1 为什么要做 Workstream C（实测现象 + 上游源码 6 处实锤根因）

原卡实测（`/root/log-crawl1.txt`，2,116 帧）显示：相机 `ioctl(4)` 取帧耗时**中位数 `7.6 ms`、P95 高达 `33.7 ms`**（近 4.5× 抖动）。在直接审计当前赛用内核源码（`tgoskits@88d98bd` + `sg200x-bsp@222ae7d8`）后，我们定位到了 **6 个确凿的驱动层根因**（而非猜测）：

| # | 精确源码位置 | 实锤问题 | 对实时性与抓球的影响 | 对应阶段 |
|---|---|---|---|---|
| **1** | `os/StarryOS/configs/board/aka-00-sg2002.toml:6` (`log = "Info"`) + `cvi_usb_camera.rs:318-323` | **每帧热路径打印 `info!("cvi-camera: JPU decode OK ...")`**：在 115200 baud 串口（`11.5 KB/s`）上，每帧 ~75 B 日志输出理论占 `~6.5 ms`，串口 FIFO 满时直接阻塞 CPU | 平白增加 `2–6 ms/帧` 无意义抖动 | **Phase 0**（1 行立省） |
| **2** | `sg200x-bsp/src/usb/class/uvc.rs:940-963` | **显式将 `CT_AE_PRIORITY_CONTROL` 设为 `1`（动态降帧率）**，且无手动曝光入口 | UVC 1.5 规范规定 `AE_PRIORITY = 1` 允许摄像头在室内弱光下把帧率从 30 fps 降到 **15–20 fps（曝光 40–66 ms）**，引发旋转严重拖影与 50 ms+ 取帧卡顿 | **C-1** |
| **3** | `sg200x-bsp/src/usb/class/uvc.rs:843-978` + `uvc_session.rs:55-119` + `cvi_usb_camera.rs:353-376` | 内核尚未实现 `ioctl 5 (SET_EXP_FIX)`；`UvcSession` 在 `open()` 后丢弃 `entities` 与 `tune`，无法运行期调参且热拔插重连后会退回自动曝光/自动白平衡 | 无法锁定短曝光与固定色温；近/远景桶色 HSV 随背景反光漂移；`akars` 中 `lock_exposure = true` 目前静默回落 | **C-1** |
| **4** | `sg200x-bsp/src/usb/class/uvc.rs:1171-1237` | **跨帧 `LAST_EOF_FID` 相位错配导致整帧白丢**：`WaitFirstSwitch` 在 `prev == cur_fid` 时无条件丢弃该帧。只要用户态推理/机械臂动作跨越偶数个或失步帧周期，新帧首包（带 SOI `0xFF 0xD8`）若恰与 `LAST_EOF_FID` 同奇偶，**直接白扔一整帧（+33.3 ms）** | **直接制造 `P95 = 33.7 ms` 尾延迟尖峰**（50% 概率撞上同奇偶 FID 即多等 1 个整帧周期） | **C-2a** |
| **5** | `sg200x-bsp/src/jpu/decoder.rs:119-124, 146, 254-255, 459-468` | ① 每帧 `jpu_free` + `jpu_alloc` 反复重分配同一大小的 `frame_buf`，且做两次 `460–614 KB` D-Cache invalidate；② `copy_len` 恰为 256 整数倍时 BBC 缺前瞻页会挂死 JPU（`cvi_usb_camera.rs:309` 只能整实例重建）；③ `poll_decode_done` 盲等 `500_000 × 1000` spin，无硬件时钟超时上限 | 增加每帧管理与缓存开销；偶发 256 B 边界挂死会制造数百毫秒冻结与丢帧 | **C-2a** |
| **6** | `cvi_usb_camera.rs:369-373` + `pseudofs/device.rs:38` + `syscall/mm/mmap.rs:354-385` + `sg200x-bsp/src/utils/cache.rs:54-60` | 每帧 `vm_write_slice` 拷贝 `460,800 B`（640×360）或 `614,400 B`（640×480）至用户态；StarryOS 已内置 `DeviceMmap::PhysicalCached` 但仅对 `feature = "rknpu"` 开放；且 `dcache_invalidate_range` 用的是虚拟地址 `dcache.iva`（在 C906 VIPT L1 下有别名陷阱） | 可在安全前提下通过 `PhysicalCached` + `dcache.ciall`（物理全刷）消除每帧 460–614 KB 内存拷贝 | **C-2b** |

> **关于单核 C906 与后台采集线程的重要架构结论（反模式预警）**：  
> SG2002 上运行 StarryOS 的主核是**单核 RISC-V C906**，而当前 `sg200x-bsp` 的 DWC2 USB 驱动（`dwc2/ep0.rs::isoch_in_uframe`）为**纯轮询阻塞式**（等待每个 125 µs 微帧完成，未改为中断驱动 DMA）。因此在单核上**严禁**强行起一个内核忙等采集线程与主线程抢核——RR 时间片抢占会打断 125 µs Isoch 微帧接收导致 `FRMOVRN` 丢包！  
> 正确的低延迟并行方式是：**修复 `WaitFirstSwitch` 避免错帧 + 配合 `akars` 已实现的 `async_tpu = true`（主线程提交 `CVI_NN_ForwardAsync` 后，在 TPU 硬件推理的 6–12 ms 窗口内由主线程串行执行 `ioctl(4)`/`ioctl(8)` 取下一帧）**，实现 USB/JPU 与 TPU 零线程竞争的真硬件重叠！

### 0.2 分层交付目标与投入优先级

| 子阶段 | 核心内容 | 风险等级 | 预期量化收益 | 推荐窗口 |
|---|---|---|---|---|
| **Phase 0（必做）** | 摘除每帧 `info!` 串口日志 + 新增 `ioctl 7 (GET_DIAG)` 分段计时与异常计数器 | 极低 | 立省 `2–6 ms/帧`；给出真机各子段精确毫秒拆解 | 12/13 – 12/15 |
| **C-1（高优）** | `CT_AE_PRIORITY = 0` + 实现 `ioctl 5 (SET_EXP_FIX)` 与 `ioctl 6 (SET_UVC_CTRL)` 锁短曝光/增益/白平衡 + 重连自动重施 | 低 | 锁定 **30 fps 恒帧率**、消除高速旋转拖影与桶色 HSV 漂移 | 12/15 – 12/16（初赛备卡可测） |
| **C-2a（高性价比）** | 修复 UVC `WaitFirstSwitch` 同奇偶 SOI 丢整帧 bug + JPU 复用固定 `frame_buf` + 修复 256 B BBC 页边界挂死 + 收敛 JPU 轮询 | 中低 | `capture P95` 从 **`33.7 ms` 压降至 `≤ 15–18 ms`**，彻底消除 JPU 偶发超时尖峰 | 12/16 – 12/18（决赛卡主力） |
| **C-2b（中阶可选）** | 开放 `sg2002` 的 `DeviceMmap::PhysicalCached` + `CviCamera::mmap` + `ioctl 8 (CAPTURE_MMAP)` + C906 VIPT 安全 `dcache.ciall` | 中 | 消除每帧 `460–614 KB` `vm_write_slice` 拷贝（再省 `~0.5–1.5 ms/帧`） | 12/18 – 12/19（C-2a 稳后合入） |
| **C-2c（明确延期）** | 裸机新写 SG2002 硬件 VPSS 驱动直接缩放至 ION `384×224` | **极高** | 最多省 `~0.5–1.2 ms`（`akars` CPU 预处理已极快，且近端追桶仍需原分辨率 I422），赛前 ROI 极低 | **12/20 决赛前禁止立项**（见第 5 节评估） |

### 0.3 七条不可违背的内核改造红线

1. **三卡物理隔离原则**：严格保留三张卡角色——① **原厂出厂备份卡**（只读不动）、② **赛用稳定卡**（仅放经完整验证的 `akars` + 原始内核）、③ **Workstream C 独立测试卡**（本方案所有内核改动只烧录到此卡）。未通过第 6 节全部 A/B 门禁前，严禁将新 `starryos.uimg` 拷入赛用稳定卡。
2. **禁止破坏原有 `ioctl 1..4` ABI 契约**：`INIT(1)`、`GET_INFO(2)`、`GET_FRAME(3)`、`GET_YUV_FRAME(4)` 的结构体布局、返回值语义必须 100% 向后兼容；老版 `akars` 跑在新内核上、新版 `akars` 跑在老内核上，均必须零异常运行。
3. **UVC 控制永不致死原则**：任何 EP0 `SET_CUR`/`GET_CUR`/`GET_MIN`/`GET_MAX`/`GET_RES` 返回 `STALL` 或 `Timeout`，都只能记录 `warn!` 并降级跳过，**绝不可**导致 `UvcSession::open` 失败、流中断或 `ioctl(4)` 返回 `EIO`。必须兼容现场可能更换的任意两款已知摄像头（`0c45:64ab` 640×480 与 `b349:b182` 640×360）。
4. **单核 DWC2 零抢占原则**：在未将 DWC2 重写为完整中断驱动前，禁止在内核新增忙等采集线程与用户态抢核；所有 UVC/JPU 操作继续在 `CviCamera::state` 互斥锁保护下同步完成。
5. **C906 Cache 一致性零妥协原则**：
   - DWC2 的 `dcache_clean_for_dma` / `dcache_invalidate_after_dma`（`dcache.ciall`）禁止随意删除；
   - 若启用 C-2b `PhysicalCached` 用户态映射，每次 JPU 解码完成后**必须**执行物理全刷 `dcache.ciall`（或 `th.dcache.ipa`），禁止仅依赖虚拟地址 `dcache.iva`（防止 C906 VIPT 别名读出陈旧帧）。
   - `mmap` 后物理帧地址在进程存活期间必须**永久不变**（JPU 异常复位只做 `START_INIT` 软复位，严禁 `self.jpu = None` 释放/重分配被映射的物理块）。
6. **只修改明确归属的内核模块**：仅触碰 `sg200x-bsp` 的 `usb/class/{uvc.rs, uvc_session.rs}`、`jpu/{decoder.rs, mem.rs, regs.rs}`、`utils/cache.rs` 与 `tgoskits` 的 `pseudofs/dev/cvi_usb_camera.rs`、`pseudofs/device.rs`、`syscall/mm/mmap.rs`；严禁顺手重构无关子系统（ext4 / 网络 / PWM / TPU / 调度器）。
7. **先有数据、再动优化（`RACE-PLAN.md` §5.3）**：任何优化阶段必须先跑 Phase 0 的 `ioctl 7` 拿到真机分段耗时分布，再按实测最大瓶颈推进下一步；未达合入标准（3× 冷启动 + 10 分钟零卡死 + `capture P95` 降幅 ≥ 20% + 整轮抓球成功率不降）立即一键回退 `starryos.uimg.orig`。

---

## 1. Phase 0：热路径日志摘除与内核分段打点诊断（必做，约 30 分钟）

> 目的：用最小、零风险改动先拿回 `2–6 ms/帧` 的白白损耗，并在真机上把 `ioctl(4)` 拆成精确的 4 段微秒耗时，用硬数据指导 C-1 / C-2a / C-2b。

### 1.1 摘除每帧 `info!` 串口日志

- **文件**：`tgoskits/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs:318-323`
- **现状**：`aka-00-sg2002.toml` 中 `log = "Info"`，导致 `yuv_frame()` 每解完一帧都向串口输出 `info!("cvi-camera: JPU decode OK {}x{} yuv={} bytes", ...)`。
- **修改**：将 `info!` 降级为 `debug!`（或 `trace!`）。保留启动/热拔插/错误时的 `info!` 与 `warn!`。

### 1.2 新增低开销分段诊断 `CVI_CAMERA_IOCTL_GET_DIAG = 7`

- **文件**：`tgoskits/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs`
- **数据结构**（`#[repr(C)]`，前后端 ABI 严格一致，64 字节固定大小）：
  ```rust
  pub const CVI_CAMERA_IOCTL_GET_DIAG: u32 = 7;

  #[repr(C)]
  #[derive(Clone, Copy, Debug, Default)]
  pub struct CameraDiag {
      /// 累计成功交付的 YUV 帧数
      pub frames_ok: u64,
      /// 最近一帧：UVC 取帧耗时 (us)（含 WaitFirstSwitch + 组包）
      pub last_uvc_us: u32,
      /// 最近一帧：JPU 硬件解码耗时 (us)（含 stream copy + cache + poll）
      pub last_jpu_us: u32,
      /// 最近一帧：vm_write_slice 拷回用户态耗时 (us)（mmap 模式为 0）
      pub last_copy_us: u32,
      /// 累计 UVC 耗时 (us)（用于算均值）
      pub sum_uvc_us: u64,
      /// 累计 JPU 耗时 (us)
      pub sum_jpu_us: u64,
      /// 累计 copy 耗时 (us)
      pub sum_copy_us: u64,
      /// 累计无效帧重试次数（SOI/EOI 校验失败或过短）
      pub invalid_frames: u32,
      /// 累计 UVC 会话重协商/重枚举次数
      pub uvc_recoveries: u32,
      /// 累计 JPU 解码失败/复位次数
      pub jpu_resets: u32,
      /// 最近一帧：UVC WaitFirstSwitch 等待微帧数（需从 uvc.rs 透出）
      pub last_wait_uframes: u32,
      /// 当前曝光锁状态位：bit0=exp_locked, bit1=wb_locked, bit2=ae_prio_const_fps
      pub ctrl_flags: u32,
      /// 当前生效曝光值 (100us 单位, 0=未知/自动)
      pub cur_exposure_100us: u32,
  }
  ```
- **计时方式**：使用 `ax_hal::time::monotonic_time_nanos()`（单条 `rdtime` 读取，开销 < 50 ns，零分配、零日志输出）分别包裹：
  1. `t0..t1`：`self.frame()?` → `uvc_us`
  2. `t1..t2`：`jpu.decode(jpeg)` → `jpu_us`
  3. `t2..t3`：`vm_write_slice(...)` → `copy_us`
- **用户态对接**（`akars/src/camera.rs` + `akars/src/main.rs::run_selfcheck`）：
  - 新增 `UsbCamera::try_get_diag(&self) -> io::Result<Option<CameraDiag>>`（老内核返回 `EINVAL(22)/ENOTTY(25)/ENOSYS(38)/EOPNOTSUPP(95)` 时返回 `Ok(None)`）。
  - 在 `akars selfcheck` 结束时若 `Some(diag)`，打印一行：
    `[selfcheck] camera kernel diag: uvc_avg=...ms jpu_avg=...ms copy_avg=...ms invalid=... recov=... jpu_reset=... flags=0x... exp=...`

### 1.3 Phase 0 诊断解读矩阵（拿到真机数字后对号入座）

| 真机 `selfcheck` 测得数据特征 | 结论与动作 |
|---|---|
| 仅摘掉 `info!` 后 `avg` 立降 `2–5 ms` | 验证串口阻塞属实，直接锁定收益 |
| `uvc_avg > 12 ms` 或 `last_wait_uframes` 频繁在 `200–300`（25–38 ms）跳变 | 证实 `CT_AE_PRIORITY=1` 降帧 + `WaitFirstSwitch` 整帧丢弃是头号瓶颈 → 全力推进 **C-1 + C-2a** |
| `jpu_resets > 0` 或 `jpu_avg > 4 ms` | 证实 256 B BBC 挂死或重分配/轮询开销 → 推进 **C-2a JPU 修复** |
| `copy_avg > 1.5 ms` | 证实 460–614 KB `vm_write_slice` 值得消除 → 推进 **C-2b `PhysicalCached` mmap** |
| `copy_avg < 0.5 ms` | `vm_write_slice` 并非瓶颈 → **跳过 C-2b**，省下宝贵联调时间全力打磨 A/B/D |

---

## 2. Workstream C-1：UVC 锁恒定帧率、手动短曝光与锁白平衡（`ioctl 5` + `ioctl 6`）

### 2.1 UVC 1.1 / 1.5 协议关键规范核对（严防 STALL 踩坑）

已从 `sg200x-bsp/src/usb/class/uvc.rs` 验证：描述符解析 `parse_uvc_control_entities()`（`L607-684`）已经正确提取出**真实的 `vc_interface`、`camera_terminal_id`、`ct_controls`、`processing_unit_id`、`pu_controls`**（绝不写死 entity ID `1/2`）。在此基础上，必须严格遵守以下 UVC 规范细节：

| 控制项 | 所属实体 | Selector | `bmControls` 位 | 数据宽度 (`wLength`) | 合法语义与防坑规则 |
|---|---|---|---|---|---|
| **AE Mode** | Camera Terminal (`CT`) | `CT_AE_MODE_CONTROL = 0x02` | `D1 (1 << 1)` | **`1 B (u8)`** | 位掩码：`0x01`=Manual、`0x02`=Auto、`0x04`=Shutter Priority、`0x08`=Aperture Priority。**先发 `GET_RES (0x84)` 读支持位掩码**；锁曝光时优先试 `0x01`，不支持再试 `0x04`；二者均不支持则退回 `0x08`/`0x02` + `AE_PRIORITY=0` |
| **AE Priority** | Camera Terminal (`CT`) | `CT_AE_PRIORITY_CONTROL = 0x03` | `D2 (1 << 2)` | **`1 B (u8)`** | **`0` = 恒定帧率（禁止降帧率拉长曝光）**；`1` = 动态降帧率（当前 `uvc.rs:960` 的错误默认值！） |
| **Exposure Time (Absolute)** | Camera Terminal (`CT`) | `CT_EXPOSURE_TIME_ABSOLUTE_CONTROL = 0x04` | **`D3 (1 << 3)`** | **`4 B (u32 LE)`** | 单位 **`100 µs`**（`80` = `8.0 ms`，`100` = `10.0 ms`）。**必须用 `wLength = 4`（写 `u16` 会触发 STALL！）**；写入前先 `GET_MIN (0x82)` / `GET_MAX (0x83)` 钳位到设备合法范围；**必须先切 `AE_MODE` 为 Manual(`0x01`)/Shutter(`0x04`) 后再写 Exposure Time**，否则摄像头拒绝并 STALL |
| **Gain** | Processing Unit (`PU`) | `PU_GAIN_CONTROL = 0x04` | `D9 (1 << 9)` | **`2 B (u16 LE)`** | 短曝光画面变暗时适当提增益补偿亮度；写入前 `GET_MIN`/`GET_MAX` 钳位（典型室内 `6–10 ms` 曝光下，Gain 设在 `[min..max]` 的 `25%–50%` 处，避免拉满噪点） |
| **WB Temp Auto** | Processing Unit (`PU`) | `PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL = 0x0B` | `D12 (1 << 12)` | **`1 B (u8)`** | `0` = 手动锁定白平衡，`1` = 自动白平衡。**关键顺序**：若启用"自动采样当前色温并锁定"模式，必须**先在 Auto=1 下 `GET_CUR` 读出当前已收敛色温**（若失败或为 0 则用 `GET_DEF` 或 `4500K`），再写 `Auto = 0`，最后写 `WB_TEMP`！ |
| **WB Temperature** | Processing Unit (`PU`) | `PU_WHITE_BALANCE_TEMPERATURE_CONTROL = 0x0A` | `D6 (1 << 6)` | **`2 B (u16 LE)`** | 单位 Kelvin（典型 `2800–6500`）；写入前 `GET_MIN`/`GET_MAX` 钳位 |
| **Power Line Freq** | Processing Unit (`PU`) | `PU_POWER_LINE_FREQUENCY_CONTROL = 0x05` | `D10 (1 << 10)` | **`1 B (u8)`** | 中国市电 50 Hz 设为 `1`（防止日光灯频闪条纹） |

> **关键硬件差异兼容（`0c45:64ab` vs `b349:b182`）**：  
> 廉价 UVC 摄像头中，部分型号在 Manual Exposure(`0x01`) 下允许写 Exposure Time，部分只接受 Shutter Priority(`0x04`)，还有极少数只接受 `0x08`（Aperture Priority）且忽略手动曝光。按上述 **"`GET_RES` 探测 → `0x01` → `0x04` → 保底 `AE_PRIORITY = 0`"** 阶梯降级，并把实际生效结果写入 `CameraDiag.ctrl_flags` 与 `cur_exposure_100us`，可在 `akars selfcheck` 一眼看清真机摄像头到底支持到哪一级，绝不瞎猜！

### 2.2 精确逐文件修改路线（C-1）

#### 文件 1：`sg200x-bsp/src/usb/class/uvc.rs`

1. **补齐 UVC VC 请求构造器（`L112-160` 附近）**：
   - 新增 `UVC_GET_MIN = 0x82`、`UVC_GET_MAX = 0x83`、`UVC_GET_RES = 0x84`、`UVC_GET_INFO = 0x86` 的 setup packet 构造器 `uvc_req_vc(b_request, interface, entity_id, selector, w_length)`，复用同一实现避免重复代码。
2. **补齐 `u8` / `u16` / `u32` EP0 读写辅助函数（`L685-778` 附近）**：
   - `try_get_res_u8(...) -> Option<u8>`（用于探测 `CT_AE_MODE_CONTROL` 支持的位掩码）
   - `try_get_min_u16` / `try_get_max_u16`（用于 `PU_GAIN_CONTROL`、`PU_WHITE_BALANCE_TEMPERATURE_CONTROL`、`PU_BRIGHTNESS_CONTROL` 钳位）
   - `try_set_cur_u32` / `try_get_cur_u32` / `try_get_min_u32` / `try_get_max_u32` / `try_get_def_u32`（用于 4 字节 `CT_EXPOSURE_TIME_ABSOLUTE_CONTROL`）
3. **扩展 `UvcImageTuning`（`L843-856`）**（保持 `Default` 向后兼容）：
   ```rust
   #[derive(Clone, Copy, Debug, Default)]
   pub struct UvcImageTuning {
       pub brightness: Option<u16>,
       pub contrast: Option<u16>,
       pub hue: Option<u16>,
       pub saturation: Option<u16>,
       pub sharpness: Option<u16>,
       pub gamma: Option<u16>,
       pub backlight: Option<u16>,
       pub gain: Option<u16>,
       /// `Some(0)` = 快照当前收敛色温并锁定手动 WB；`Some(k)` (k>0) = 锁定指定色温 K；`None` = Auto WB。
       pub white_balance_temp_k: Option<u16>,
       /// 0=Disabled, 1=50Hz, 2=60Hz；`None` 时按 50Hz 设置。
       pub power_line_freq: Option<u8>,
       /// `Some(exp_100us)` = 请求切手动曝光(0x01)/快门优先(0x04) 并写入曝光值(单位 100us)；
       /// `None` = 自动曝光（但强制 ae_priority）。
       pub exposure_time_100us: Option<u32>,
       /// `Some(0)` = 恒定帧率(禁止室内降帧)；`Some(1)` = 允许降帧；`None` = 默认 `0`(恒定帧率！)。
       pub ae_priority: Option<u8>,
   }
   ```
4. **新增返回结构 `UvcAppliedControls` 并改造 `uvc_init_camera_controls`（`L865-978`）**：
   - 将原 `CT_AE_PRIORITY_CONTROL` 固定写 `1`（`L960`）改为读取 `tune.ae_priority.unwrap_or(0)`（**默认恒定帧率 0**！）。
   - 当 `tune.exposure_time_100us == Some(req_exp)` 时：
     1. 若 `(ent.ct_controls & (1 << 2)) != 0`，先写 `CT_AE_PRIORITY_CONTROL = 0`；
     2. 若 `(ent.ct_controls & (1 << 1)) != 0`：先读 `GET_RES` 获取支持位掩码 `res_mask`（读失败则假定 `0x0F`），依次尝试 `0x01`（Manual）与 `0x04`（Shutter Priority）；若均失败再退回 `0x08`/`0x02`；
     3. 仅当成功切入 `0x01` 或 `0x04` 且 `(ent.ct_controls & (1 << 3)) != 0` 时：读 `GET_MIN`/`GET_MAX` 将 `req_exp` 钳位至 `[min, max]`，执行 `try_set_cur_u32(..., CT_EXPOSURE_TIME_ABSOLUTE_CONTROL, clamped)`，再 `GET_CUR` 回读确认实际生效值记录到 `UvcAppliedControls`！
   - 当 `tune.white_balance_temp_k == Some(0)`（自动快照锁色温）时：
     - 先 `try_get_cur_u16(..., PU_WHITE_BALANCE_TEMPERATURE_CONTROL)` 读当前 AWB 已收敛值（若不可读或超出 `[min, max]`，退回 `GET_DEF` 或 `4500`），再关 `PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL = 0` 并写回该色温值。
   - **增益安全钳位**：`PU_GAIN_CONTROL` 写入前读 `GET_MIN`/`GET_MAX` 钳位，防止不同摄像头 Gain 刻度差异（有的是 `0..64`，有的是 `0..255`，有的是 `0..100`）引发 STALL 或过曝！
   - 取消 `#[allow(dead_code)]` on `CT_EXPOSURE_TIME_ABSOLUTE_CONTROL`。

#### 文件 2：`sg200x-bsp/src/usb/class/uvc_session.rs`

1. 在 `UvcSession` 结构体（`L55-61`）中保留控制实体和当前生效结果：
   ```rust
   pub struct UvcSession {
       dev: u32,
       ep0: u32,
       sel: uvc::UvcStreamSelection,
       entities: Option<uvc::UvcControlEntities>,
       applied_ctrl: uvc::UvcAppliedControls,
       state: SessionState,
       last_connected: bool,
   }
   ```
2. `UvcSession::open(tune)`（`L96-119`）保存 `entities` 与 `applied_ctrl`。
3. 新增运行期动态应用方法（**无需停止视频流**；若某些怪癖摄像头在流开启期 EP0 拒收，日志警告即可不致命）：
   ```rust
   pub fn apply_tuning(&mut self, tune: &UvcImageTuning) -> uvc::UvcAppliedControls {
       if let Some(ent) = &self.entities {
           self.applied_ctrl = uvc::uvc_init_camera_controls(self.dev, self.ep0, ent, tune)
               .unwrap_or_default();
       }
       self.applied_ctrl
   }
   pub fn applied_controls(&self) -> uvc::UvcAppliedControls {
       self.applied_ctrl
   }
   ```

#### 文件 3：`tgoskits/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs`

1. **新增 ioctl 编号与参数结构**：
   ```rust
   pub const CVI_CAMERA_IOCTL_SET_EXP_FIX: u32 = 5;  // 兼容已有 akars：arg = 0(自动) / 1(一键锁短曝光+锁当前WB)
   pub const CVI_CAMERA_IOCTL_SET_UVC_CTRL: u32 = 6; // 扩展结构化调参：arg = *const CameraUvcCtrl
   ```
   ```rust
   /// `ioctl 6` 精细 UVC 曝光/增益/白平衡配置（全 0 表示恢复自动 + 恒定帧率）。
   #[repr(C)]
   #[derive(Clone, Copy, Debug, Default)]
   pub struct CameraUvcCtrl {
       /// 1 = 启用手动曝光锁；0 = 自动曝光（仍保持 ae_priority=0 恒定帧率）
       pub exp_lock: u8,
       /// 1 = 锁定白平衡；0 = 自动白平衡
       pub wb_lock: u8,
       /// 0 = 恒定帧率（推荐）；1 = 允许降帧
       pub ae_priority: u8,
       /// 预留对齐（填 0）
       pub _reserved: u8,
       /// 手动曝光时间，单位 100us（如 80 = 8.0 ms）；0 表示默认 80 (8 ms)
       pub exposure_100us: u32,
       /// 手动增益值（0 = 不覆盖 / 沿用默认；非 0 则按设备 [min, max] 钳位写入）
       pub gain: u16,
       /// 固定白平衡色温 K（wb_lock=1 时：0 = 快照当前收敛色温并锁定；>0 = 写指定 K，如 4500）
       pub wb_temp_k: u16,
       /// 亮度覆盖（0 = 沿用当前 96；>0 = 写入指定值）
       pub brightness: u16,
       /// 电源防闪烁：0=沿用50Hz(1)，1=50Hz，2=60Hz，3=关闭
       pub power_line_freq: u8,
       pub _pad: u8,
   }
   ```
2. **在 `UsbCameraState` 中持久化 `tune: uvc::UvcImageTuning`**：
   - `Default` 时：`brightness: Some(96), ae_priority: Some(0), ..Default::default()`。
   - `ensure_initialized()`（`L207-211`）改为传 `&self.tune` 给 `UvcSession::open(&self.tune)`，**确保热拔插/异常重建后自动重施已锁定的曝光与白平衡**！
   - `ioctl 5 (SET_EXP_FIX)` 实现：
     - `arg == 0`：恢复 `exposure_time_100us = None`, `white_balance_temp_k = None`, `gain = None`, `ae_priority = Some(0)`；
     - `arg != 0`：设 `exposure_time_100us = Some(80)`（`8.0 ms`，比 33.3 ms 帧间隔留足 4× 余量，彻底杜绝拖影）、`white_balance_temp_k = Some(0)`（快照当前已收敛色温并锁定！）、`ae_priority = Some(0)`；
     - 若 `self.session` 已存在，立即调用 `session.apply_tuning(&self.tune)`；若尚未 `INIT`，也记录到 `self.tune` 供后续 `INIT` 生效。
     - 返回值：返回 `Ok(applied.flags as usize)`（≥ 0 表示内核支持并已执行，兼容 `akars/src/camera.rs:119` 的 `ret >= 0 => Ok(true)` 语义！）。
   - `ioctl 6 (SET_UVC_CTRL)` 实现：
     - 从用户态通过 `starry_vm::VmPtr::vm_read` 安全读入 `CameraUvcCtrl`（禁止裸指针解引用！），更新 `self.tune`，立即 `apply_tuning`，返回 `Ok(applied.flags as usize)`。

#### 文件 4：`akars/src/camera.rs` + `akars/src/config.rs` + `akars/src/robot.rs` + `akars/src/main.rs`（用户态配套，向后兼容）

- **现状**：`akars/src/camera.rs:116` 已有 `try_set_exposure_lock(&self, enabled: bool)`，且 `akars/src/config.rs:73` 已有 `[chassis] lock_exposure = false`（老内核自动忽略不报错）。
- **增量扩展（不破坏任何现有字段与测试）**：
  1. `[chassis]` 可选增加细调参数（默认全部 `0` = 走简洁 `ioctl 5` 或默认行为）：
     - `cam_exposure_100us: u32`（默认 `0` → 80 = 8 ms；赛场偏暗时可改 `100`–`120` = 10–12 ms，赛场强光可改 `50`–`60` = 5–6 ms，**现场 1 秒改 TOML 无需重编内核！**）
     - `cam_gain: u16`（默认 `0` = 沿用默认；短曝光偏暗时调高，如 `32`/`64`）
     - `cam_wb_temp_k: u16`（默认 `0` = 快照现场当前色温并锁死；需要固定色温时填 `4500`/`5000`）
  2. `UsbCamera::try_set_uvc_ctrl(&self, ctrl: &CameraUvcCtrl) -> io::Result<bool>`：
     - 若用户配了任意细调字段，优先发 `ioctl 6`；若内核返回 `EINVAL(22)/ENOTTY(25)/ENOSYS(38)/EOPNOTSUPP(95)` 自动降级为 `ioctl 5`；老内核继续优雅返回 `Ok(false)`。
  3. **现场调光最佳实践（重要！）**：
     - 上电打开相机后，先抓取 **5–8 帧 warmup** 让摄像头 AWB 在当前赛场灯光下充分收敛，再下发 `ioctl 5` / `ioctl 6`（`wb_temp_k = 0` 快照锁色温），避免刚通电第 1 帧白平衡未收敛就锁死偏色！
     - 锁曝光后务必用 `akars capture` 拍 3 张图回看亮度：若过暗，优先微调 `cam_exposure_100us`（80 → 100 → 120）+ `cam_gain`，**保持曝光 ≤ 12 ms（120）以兼顾 30 fps 满帧与无运动模糊**。

---

## 3. Workstream C-2a：UVC 错帧修复 + JPU 热路径与 256 B 挂死根治（高性价比，低风险）

> 目标：在**不引入单核多线程竞争**的前提下，根治 `capture P95 = 33.7 ms` 的主因与偶发 JPU 挂死卡顿。

### 3.1 修复 UVC `WaitFirstSwitch` 同奇偶 FID 整帧白丢 bug

- **文件**：`sg200x-bsp/src/usb/class/uvc.rs:1171-1237, 1357-1466`
- **根因回顾**：
  - 当前 `LAST_EOF_FID` 只记录了上次完成帧的 `fid`（0/1），但**没有记录上次 EOF 的硬件微帧时刻**。
  - 当用户态推理/抓球耗时跨越偶数帧或大于一个帧间隔后，摄像头恰好开始发送一帧全新的 `cur_fid == LAST_EOF_FID` 的 JPEG（首包即带合法 SOI `0xFF 0xD8`），`WaitFirstSwitch` 仍因 `prev == cur_fid` 拒收它，强迫系统干等 **33.3 ms** 直到下一次 FID 翻转！
- **精确修复方案**：
  1. 在 `uvc.rs` 增加 `static LAST_EOF_UFRAME: AtomicU32 = AtomicU32::new(u32::MAX);`（在 `reset_frame_continuity()` 中同步重置为 `u32::MAX`）。
  2. 每当 `uvc_capture_one_frame` 完成一帧返回前，记录 `LAST_EOF_UFRAME.store(dwc2_ep0::current_uframe(), Ordering::Relaxed)`。
  3. 在 `uvc_capture_one_frame` 入口计算距上次 EOF 的时间差（DWC2 `HFNUM` 为 14-bit 计数器，每 125 µs 加 1，模 `0x4000` = `2.048 s`）：
     - 若 `prev_uf == u32::MAX` 或 `uframe_delta >= 32`（即距上次 EOF 已超过 `4.0 ms`，绝不可能是上一帧末尾的残留 padding 包），允许 `WaitFirstSwitch` 开启 **`accept_same_fid_soi = true`**。
  4. 在 `process_packet` 的 `FrameState::WaitFirstSwitch` 分支中：
     ```rust
     // 条件 A：正常 FID 翻转（背靠背连续取帧走此路径）
     // 条件 B：已过 >= 4 ms 且当前包负载以 JPEG SOI (0xFF 0xD8) 开头 -> 明确是一帧新帧的起点，
     //         无须因为 FID 碰巧绕回同奇偶而白扔整整 33.3 ms！
     let starts_with_soi = payload_len >= 2 && {
         let hlen = pkt[0] as usize;
         pkt[hlen] == 0xff && pkt[hlen + 1] == 0xd8
     };
     let enter_capture = match *last_fid {
         None => starts_with_soi, // 首次抓帧也无需白扔第一帧，遇 SOI 即开始！
         Some(prev) => prev != cur_fid || (accept_same_fid_soi && starts_with_soi),
     };
     if enter_capture {
         *state = FrameState::Capturing { frame_fid: cur_fid, saw_data: false };
         let p = CapturingPacket { pkt, payload_len, eof, cur_fid, info, jpeg_len, jpeg_cap };
         return process_packet_capturing(state, p);
     }
     if last_fid.is_none() {
         *last_fid = Some(cur_fid);
     }
     ```
  5. **边界安全性分析**：
     - 若刚进入 `uvc_capture_one_frame` 时摄像头正处于某帧中间：中间包的 payload 几乎不可能以 `0xFF 0xD8` 开头（JPEG 熵编码扫描流中 `0xFF` 必须字节填充为 `0xFF 0x00`），且即使极罕见撞上 EXIF 缩略图内的 `0xFF 0xD8`，后续 `MIN_VALID_JPEG_BYTES = 4096` 与尾部 `0xFF 0xD9` 双重校验仍会拦截，**绝不输出损坏帧**。
     - 若背靠背取帧（间隔 `< 4 ms`）：`accept_same_fid_soi = false`，严格保持原 FID 翻转逻辑，不会重复咬住刚结束帧的残余包。
  6. **附带诊断透出**：将本帧 `WaitFirstSwitch` 耗费的 `wait_uframes` 存入 `AtomicU32`（`LAST_WAIT_UFRAMES`），供 Phase 0 的 `ioctl 7 (GET_DIAG)` 实时观测！

### 3.2 JPU 热路径加固：复用固定 `frame_buf` + 根治 256 B BBC 页边界挂死 + 收敛轮询

- **文件**：`sg200x-bsp/src/jpu/decoder.rs`、`sg200x-bsp/src/jpu/regs.rs`、`tgoskits/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs`
- **四项精准修改**：
  1. **固定复用 `frame_buf`（`jpu/decoder.rs:117-125`）**：
     - 在 `JpuDecoder::init()` 时直接预分配最大帧缓冲 `MAX_FRAME_BUF_SIZE = 640 * 480 * 2 = 614_400` 字节（按 16 KiB 页对齐为 `622,592 B`；加上 `STREAM_BUF_SIZE = 256 KiB = 262,144 B`，合计 `884,736 B < 1,048,576 B (JPU_DRAM_PHYSICAL_SIZE)`，完全落入现有 1 MiB 静态 DMA 池！）。
     - `decode()` 中删除每帧 `jpu_free` + `jpu_alloc`（仅在 `frame_size > self.frame_buf.size` 时返回错误），同时删除解码前多余的那次 `dcache_invalidate_range`（只保留解码完成后的 invalidate，**单帧少刷 460–614 KB cache**！），且**永久稳定了 `frame_buf` 的物理地址**，为 C-2b `mmap` 铺平道路。
  2. **根治 256 B BBC 页边界挂死（`jpu/decoder.rs:113-116, 246-256`）**：
     - `stream_buf` 容量为 `256 KiB`（实测 640×480 MJPEG 仅 `20–45 KiB`）。
     - 拷贝 `jpeg_data` 到 `stream_buf` 后，**在末尾追加写 512 字节 `0x00` 填充**（`padded_len = (copy_len + 512).min(self.stream_buf.size)`），对 `padded_len` 执行 `dcache_clean_range`，并把 `bbc_end_addr`、`bbc_wr_ptr`、`strm_pages = padded_len.div_ceil(256)` 全部按 `padded_len` 配置！
     - 原理：满足 CVITEK Coda9/JPU 硬件 BBC 预取器至少 1–2 个 256 B 页的前瞻需求，彻底消除 `copy_len % 256 == 0` 触发引擎卡死的历史顽疾（`cvi_usb_camera.rs:309` 注释所述）。
  3. **出错只做 `START_INIT` 软复位，不再销毁 `JpuDecoder`（`jpu/decoder.rs` + `cvi_usb_camera.rs:308-316`）**：
     - 给 `JpuDecoder` 增加 `pub fn soft_reset(&mut self)`：调用 `wait_sw_reset_done_at(self.mmio.jpu_base)` + `clear_pic_status_at(...)`。
     - `cvi_usb_camera.rs:308` 遇 decode 失败时调用 `jpu.soft_reset()` 而不再 `self.jpu = None`：既避免反复 `iomap` 泄漏虚拟地址空间，又**保证已 `mmap` 给用户态的 `frame_buf` 物理地址永不失效**！
  4. **收敛 `poll_decode_done` 轮询步长与硬超时（`jpu/decoder.rs:436-470`）**：
     - 内层空转从 `1000` 次 `spin_loop()` 降为 `64` 次（消除解码完成后的几十微秒过冲），同时把盲等次数上限收敛到约 `25 ms`（或通过可选时钟回调/RISC-V `rdtime` 25 MHz 计时判定 `> 25 ms` 即超时软复位），杜绝单帧异常拖死数百毫秒。

---

## 4. Workstream C-2b：零拷贝 `mmap` 帧共享（`DeviceMmap::PhysicalCached` + C906 VIPT 安全刷缓存）

> **准入前提**：仅在 Phase 0 实测 `copy_avg ≥ 0.8 ms` 且 C-1 + C-2a 已稳定通过测试卡验收后再实施。若 `copy_avg < 0.5 ms`，本节可直接跳过！

### 4.1 避开两个致命底层陷阱（StarryOS + C906 实核）

在审查 `tgoskits` 与 `sg200x-bsp` 源码时，我们发现了两个如果按常规 Linux 思维写一定会踩雷的陷阱：

1. **陷阱一：不能使用 `DeviceMmap::Physical`（UNCACHED 映射会导致性能暴跌 5×！）**
   - 核实 `os/StarryOS/kernel/src/syscall/mm/mmap.rs:354-355`：`DeviceMmap::Physical` 强制添加 `MappingFlags::UNCACHED`（T-Head MAE Non-Cacheable）。
   - 若用户态直接从 UNCACHED 内存跑 `akars` 的 letterbox 缩放与 SWAR HSV 桶扫描，C906 每次访存都绕过 L1/L2 Cache 直打 DDR，读取 460 KB 帧将从 `~0.1 ms` 恶化到 **`3–8 ms`**，得不偿失！
   - **正解**：StarryOS 已内置 `DeviceMmap::PhysicalCached`（`device.rs:38`、`mmap.rs:235, 370, 465`），它映射为正常可缓存 RAM（专供驱动显式维护 DMA Cache 的外设使用），只需把其 `#[cfg(feature = "rknpu")]` 放宽为 `#[cfg(any(feature = "rknpu", feature = "sg2002"))]`！
2. **陷阱二：C906 VIPT L1 D-Cache 虚拟别名导致 `dcache.iva(kern_va)` 无法失效用户态缓存行！**
   - 核实 `sg200x-bsp/src/utils/cache.rs:54-60`：`dcache_invalidate_range` 使用的是按**虚拟地址**失效的 `th.dcache.iva va`（`funct12 = 0x026`）。
   - T-Head C906 的 L1 D-Cache 为 32 KiB 2-way VIPT（每路 16 KiB > 4 KiB 页大小，索引位 `VA[13:12]` 超出页内偏移）。当用户态 `mmap` 虚拟地址与内核 `frame_buf` 虚拟地址的 `VA[13:12]` 颜色不同时，内核调用 `dcache.iva(kern_va)` **清不掉用户态缓存槽里的上一帧旧像素**，会导致画面撕裂或读出旧帧！
   - **正解**：JPU 解码完成并将缓冲交付给用户态 `mmap` 之前，调用 `sg200x-bsp/src/utils/cache.rs` 中**已现成实现**的 `dcache.ciall`（`0x0030000b` + `fence rw, rw`，全清 32 KiB L1 D-Cache 仅耗时 ~15 µs），彻底免疫所有虚拟地址着色别名！

### 4.2 精确逐文件修改路线（C-2b）

1. **`tgoskits/os/StarryOS/kernel/src/pseudofs/device.rs:38` 与 `syscall/mm/mmap.rs:235, 370, 465`**：
   - 将上述 4 处 `#[cfg(feature = "rknpu")]` 改为 `#[cfg(any(feature = "rknpu", feature = "sg2002"))]`。
2. **`sg200x-bsp/src/jpu/decoder.rs`**：
   - 新增 `pub fn frame_buf_virt_range(&self) -> (usize, usize)`，返回固定预分配 `frame_buf` 的 `(addr, size)`（16 KiB 对齐，必然也是 4 KiB 页对齐，总长 `622,592 B`）。
   - 新增 `pub fn decode_for_mmap(&mut self, jpeg_data: &[u8]) -> Result<DecodeResult, &'static str>`（或统一在 `decode()` 末尾支持 `full_dcache_sync: bool`）：在 `poll_decode_done` 成功后执行 `unsafe { crate::utils::cache::dcache_invalidate_after_dma(ptr, len) }`（C906 上即 `dcache.ciall` + `fence rw, rw`），保证内核与用户态所有缓存视角一致。
3. **`tgoskits/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs`**：
   - 新增 `pub const CVI_CAMERA_IOCTL_CAPTURE_MMAP: u32 = 8;` 与结果结构：
     ```rust
     #[repr(C)]
     #[derive(Clone, Copy, Debug, Default)]
     pub struct MmapFrameMeta {
         pub offset: u32,    // 当前固定 0（预留给双槽扩展）
         pub len: u32,       // 有效 YUV 字节数（如 460800 或 614400）
         pub width: u16,
         pub height: u16,
         pub format: u8,     // 2 = I422 planar (4 = I420)
         pub _pad: [u8; 3],
         pub seq: u64,       // 单调递增帧序号
     }
     ```
   - 在 `impl DeviceOps for CviCamera` 中实现 `mmap`：
     ```rust
     fn mmap(&self, offset: u64, length: u64) -> DeviceMmap {
         if offset != 0 {
             return DeviceMmap::None;
         }
         let mut st = self.state.lock();
         let Ok(jpu) = st.ensure_jpu() else {
             return DeviceMmap::None;
         };
         let (vaddr, size) = jpu.frame_buf_virt_range();
         if size == 0 || (length as usize) > size {
             return DeviceMmap::None;
         }
         let paddr = virt_to_phys(VirtAddr::from(vaddr));
         // frame_buf 源自 sg200x-bsp 静态 'static DMA_BUFFER 且永不释放，生命周期覆盖整个内核。
         DeviceMmap::PhysicalCached(PhysAddrRange::from_start_size(paddr, size), None)
     }
     ```
   - `ioctl 8 (CAPTURE_MMAP)`：执行 `frame() -> jpu.decode(jpeg)` + `dcache.ciall`，仅把 24 字节 `MmapFrameMeta` 经 `vm_write` 写入用户态，**完全消除 460–614 KB `vm_write_slice`**！
   - **安全约束**：用户态为**只读映射（`PROT_READ | MAP_SHARED`）**，且必须单线程顺序消费（读完像素完成预处理/桶检后再发下一次 `ioctl 8`）；因此**启用 `camera_mmap = true` 时强制不与 `frame_feed.rs` 后台线程混用**（主线程直接 `async_tpu` + `ioctl 8` 重叠）。
4. **`akars/src/camera.rs` + `akars/src/config.rs`**：
   - `[chassis]` 新增 `camera_mmap: bool`（默认 `false`，安全关闭；老内核即使误开 `true` 也会因 `mmap` 返回 `ENODEV` 或 `ioctl 8` 返回 `EINVAL` 自动降级回 `ioctl 4`！）。
   - `UsbCamera` 新增可选 `mmap_view: Option<(*const u8, usize)>`（`Drop` 时 `munmap`），对外提供 `with_frame_slice(...)` 或零拷贝视图接口，兼容现有 `get_frame_into`。

---

## 5. Workstream C-2c 架构评估：SG2002 硬件 VPSS 缩放（赛前明确延期决策）

为避免赛前陷入高风险、低回报的底层深坑，本节基于实核代码给出诚实的投入产出评估：

1. **驱动现状实锤**：审计 `yfblock/sg200x-bsp@222ae7d8` 的 `src/` 目录（`dma / ethernet / gpio / i2c / jpu / mp / pinmux / pwm / rstc / sdmmc / soc / usb / utils`）确认：**当前 BSP 中完全没有 VPSS 驱动**。
2. **开发与风险成本**：
   - 从零移植 CV181x 裸机 VPSS（`VIP_SYS` 时钟/复位 + `SC_TOP` + 缩放滤波系数表 + `CMDQ` + 多通道 `ION` 物理地址直连 + 中断/同步）预计需 **1,500–2,500 行寄存器级代码**；
   - 任一时钟域或 AXI DMA 步长配置失误都会导致 SG2002 总线挂死（无 panic 日志、只能断电硬重启），在距初赛（12/17）与决赛（12/20）仅数天的时间窗内风险极高。
3. **收益核对**：
   - 经过 Round 4 优化，`akars` CPU 预处理（`640×360 I422 → 384×224 I420` letterbox 直写 TPU ION 缓冲）已压缩至极低开销（桌面基准 `~0.07 ms`，C906 估算 `~0.6–1.5 ms`）；
   - 且近端追桶（`BucketVision`）在面积占比 `≥ 0.65` 时**仍需原分辨率 I422 帧**，意味着即使接入 VPSS 也必须维护双通道（Chn0 原图 + Chn1 缩图）并同步双份缓存。
4. **明确决策与准入门槛**：
   - **12/20 决赛前不立项 C-2c**，将有限算力与调试时间全部聚焦在 **Phase 0 + C-1 + C-2a（+ 视实测决定的 C-2b）** 以及高确定性收益的 Workstream A/B/D。
   - 仅当赛后复盘或未来二期迭代满足以下全部条件时再启动 C-2c：① C-1/C-2a/C-2b 全部稳定；② 真机实测 CPU 预处理耗时 `> 3.0 ms`；③ 复用 `cv181x` Linux SDK `osdrv/interdrv/v2/vpss` 最小单通道内存到内存（M2M）缩放路径对接 `/dev/ion` 物理地址。

---

## 6. 独立测试卡编译、烧录、A/B 验收与一键回退 SOP

### 6.1 源码准备与本地联编配置（WSL / Linux 主机）

```bash
# 1. 拉取完全对齐赛用基线的上游仓库（放于独立工作目录，绝不放进 os/akars 内）
mkdir -p ~/workstream-c && cd ~/workstream-c
git clone -b chenlong-dev https://github.com/chenlongos/tgoskits.git
git -C tgoskits checkout -b ws-c 88d98bd140358a947dc5baab2d6feb69e27b8e72

git clone -b oscomp https://github.com/yfblock/sg200x-bsp.git
git -C sg200x-bsp checkout -b ws-c 222ae7d8ec7da98bd3b393b8528ac7310b1508ae

# 2. 修改 tgoskits/Cargo.toml 末尾 [patch.crates-io]，将 sg200x-bsp 指向本地 sibling 目录
#    [patch.crates-io]
#    sg200x-bsp = { path = "../sg200x-bsp" }
```

### 6.2 编译 `starryos.uimg`（严格对齐 `chenlong/README.md` 官方容器链路）

```bash
# 使用官方构建容器（保证 nightly 工具链、u-boot-tools、链接脚本与赛用卡 100% 一致）
docker run --rm -it \
  -v ~/workstream-c:/work \
  -w /work/tgoskits \
  ghcr.io/rcore-os/tgoskits-container bash -lc '
    which mkimage >/dev/null || (apt-get update && apt-get install -y u-boot-tools)
    cargo starry defconfig aka-00-sg2002
    cargo starry build
    ls -lh target/riscv64gc-unknown-linux-musl/release/starryos.uimg
    mkimage -l target/riscv64gc-unknown-linux-musl/release/starryos.uimg
  '
```

> **构建核验三项**：① `mkimage -l` 必须显示合法 FIT/uImage 头且加载/入口地址与原卡 `0x80200000` 一致；② `starryos.uimg` 大小合理（与基线 ~13.3 MB 接近，不能超过 Partition 1 剩余空间）；③ 记录 `sha256sum starryos.uimg` 写入每次实验记录。

### 6.3 独立测试卡部署与一键回退（仅替换 FAT32 分区内核）

> 原卡启动命令（`boot_cmd.txt`）：`ax_boot=load mmc 0 0x82200000 starryos.uimg; load mmc 0 0x84000000 aka-00-sg2002.dtb; bootm 0x82200000 - 0x84000000`

1. **首次备份（仅测试卡 FAT32 分区 Partition 1，切勿触碰 `fip.bin`、`boot_cmd.txt`、`aka-00-sg2002.dtb`）**：
   - 将测试卡插上读卡器，备份原内核：`cp /mnt/boot/starryos.uimg /mnt/boot/starryos.uimg.orig`
2. **刷入测试内核**：
   - `cp ~/workstream-c/tgoskits/target/riscv64gc-unknown-linux-musl/release/starryos.uimg /mnt/boot/starryos.uimg && sync`
3. **一键回退（出现任何启动失败/取流卡死时，10 秒复原）**：
   - 方案 A（拔卡复原）：`cp /mnt/boot/starryos.uimg.orig /mnt/boot/starryos.uimg && sync`
   - 方案 B（串口 U-Boot 临时急救，连卡都不用拔）：重启按任意键进 U-Boot 提示符，直接加载备份内核：
     `load mmc 0 0x82200000 starryos.uimg.orig; load mmc 0 0x84000000 aka-00-sg2002.dtb; bootm 0x82200000 - 0x84000000`
   - 方案 C（比赛现场应急）：直接换回物理隔离的**赛用稳定卡**。

### 6.4 A/B 验收测试矩阵（严格对齐 `RACE-PLAN.md` §5.2–5.3）

在测试卡上，**同一台车、同一灯光、同一 `akars` 二进制与同一模型**下，对比 `starryos.uimg.orig`（基线）与新内核：

| # | 验收项 | 执行方法 | 硬性通过标准（缺一不可） |
|---|---|---|---|
| **1** | **3× 冷启动验证** | 彻底断电（拔电池/总开关关 5 s）→ 上电启动 → 进 shell → 跑 `akars selfcheck <model> --frames 60`，重复 3 次 | 3/3 次正常进系统、相机一次打开成功、无 `UvcSession::open failed` 或内核 panic |
| **2** | **10 分钟连续取流拷机** | 连续运行 `akars selfcheck` 或循环 `capture` 持续 10 分钟（~18,000 帧），同时人工缓慢晃动摄像头制造光线明暗变化与运动 | **0 次死锁/重启、0 次连续 EIO 风暴、`jpu_resets == 0`、`uvc_recoveries == 0`** |
| **3** | **热拔插与容错验证** | 若硬件允许拔插 USB 线（否则跳过硬件拔插、改为连续开关 `/dev/cvi-usb-camera0` 10 次） | 重新打开后自动恢复取流，且 `ioctl 7` 显示 `ctrl_flags` 曝光锁状态已自动重施 |
| **4** | **取帧延迟量化改善** | 对比 `selfcheck --frames 200` + 实车跑一轮的 `AKARS_TRACE` 统计 | **`capture P95` 相比基线下降 ≥ 20%**（目标从 `33.7 ms` 压到 `≤ 18 ms`），实际吞吐稳定接近 **30 fps** |
| **5** | **画质与桶色稳定性验证** | 开启 `lock_exposure = true` 后，原地快速旋转（模拟找球/找桶）下 `akars capture` 抓图 10 张，并在近/中/远距离各测一次桶色 HSV 面积 | 旋转抓拍网球边缘清晰无严重拖影；桶色 H/S/V 无漂移；无过暗或死白过曝 |
| **6** | **向后兼容性验证** | 用未开启新特性的基线配置跑满 5 轮 1 m 抓球入桶 | 有效入桶率 **≥ 基线**，单轮耗时持平或更短 |

> **合入赛用卡铁律**：只有上述 6 项**全部**在独立测试卡上连续通过，且留存了 `starryos.uimg` 的 SHA256 与对照日志后，才允许将新 `starryos.uimg` 复制到赛用稳定卡（并保留 `starryos.uimg.orig` 在同一 FAT32 分区）。

---

## 7. 交付前内核/驱动自审清单（8 条必查防坑）

在将任意一轮 Workstream C 代码刷上测试卡前，必须逐条代码自审：

1. **EP0 宽度与位掩码核对**：`CT_EXPOSURE_TIME_ABSOLUTE_CONTROL (0x04)` 是否严格用 **`4 字节 (u32 LE)`**、`bmControls` 是否查 **`1 << 3`**？`CT_AE_MODE_CONTROL (0x02)` 与 `CT_AE_PRIORITY_CONTROL (0x03)` 是否为 `1 字节 (u8)`？
2. **UVC 失败非致命核对**：所有 `try_set_cur_*` / `try_get_*` 失败（含 STALL）是否只记日志并降级，绝不中断 `UvcSession::open` 或 `ioctl 5/6`？
3. **重连状态持久化核对**：当 `cvi_usb_camera.rs:277` 触发 `session.teardown()` 重建时，`ensure_initialized()` 是否从 `self.tune` 重新应用锁定曝光/白平衡而非退回默认自动值？
4. **用户态指针安全核对**：`ioctl 6 (SET_UVC_CTRL)`、`ioctl 7 (GET_DIAG)`、`ioctl 8 (CAPTURE_MMAP)` 是否全部经 `starry_vm`（`vm_read`/`vm_write`）访问用户空间，杜绝裸指针解引用导致内核页故障？
5. **JPU 内存池边界核对**：`STREAM_BUF_SIZE (256 KiB)` + 固定 `frame_buf (622,592 B = 38 × 16 KiB)` 是否严格 `≤ JPU_DRAM_PHYSICAL_SIZE (1 MiB)`？512 B 零填充是否做 `.min(self.stream_buf.size)` 越界保护？
6. **JPU 复位不换地址核对**：启用 C-2b `mmap` 后，JPU 解码错误路径是否只做 `jpu.soft_reset()`，绝不再执行 `self.jpu = None` 释放被用户态映射的物理缓冲？
7. **C906 Cache 别名核对**：启用 C-2b `mmap` 时，是否使用了 `DeviceMmap::PhysicalCached`（非 `UNCACHED` `Physical`），且每次 JPU 解码后是否执行了物理全刷 `dcache.ciall`（而非仅虚拟地址 `dcache.iva`）？
8. **单核零抢占核对**：确认未在内核引入轮询型后台线程，DWC2 Isoch/Bulk 仍在调用者上下文顺序完成，不破坏 125 µs 微帧接收时序。
