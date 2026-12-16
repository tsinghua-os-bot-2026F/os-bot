# 路线 C：独立测试卡交接与验收

板载以太网调试使用 `bash build.sh wired`，产物在 `out/wired`。`wired-qemu` 仅用于模拟网络和根分区回归。部署和故障定位见[有线调试说明](../有线调试说明.md)。

## wired-hybrid 混合加载

板端构建在 `wired-r3` 的有线、相机和存储补丁后应用 `kernel/patches/elf-loader.patch` 与 `kernel/patches/boot-model.patch`。QEMU 构建在 `wired-qemu` 上使用相同的加载器和模型。控制程序、共享库和标定继续从文件系统加载，内核内置一份按 SHA-256 锁定的 384 模型。构建会校验补丁标记、模型正文和 FIT。`WS_C_BUILD` 应指向 Git 工作树外的专用 Linux 构建目录。产物位于 `out/wired-hybrid` 和 `out/wired-hybrid-qemu`，不会覆盖已有有线内核。

动态程序和解释器保留 `PT_LOAD` 预填充，由用户态链接器执行重定位。静态 PIE 继续由内核重定位，动态表、符号表和 RELA 分别按最多 128 条记录读取。解释器路径优先复用读入的文件头。再次执行 `akars` 时重读 ELF 头，避免同名程序热更新后复用旧头。`/proc/aka00_loader` 给出启动后的内核计时。当前固件上电读取的 FIT 会随内置模型增大，调试服务还会核对卡上模型内容，测量时要计入这些开销。

在仓库根目录运行以下命令。需要已有 WSL 构建工具、`aka00-rootfs.img` 和 P0/P1 源码。`hybrid_qemu.py` 的最后一个参数是可选对照内核，传入后会交替各启动三次。脚本默认使用 `~/workstream-c/cross/riscv64-linux-musl-gcc`，可用 `CC_RISCV` 指定交叉编译器。

```bash
bash akars/scripts/race-p0-p1.sh
bash workstream-c/build.sh wired-qemu
bash workstream-c/build.sh wired-hybrid-qemu
bash workstream-c/build.sh wired-hybrid
bash workstream-c/verify/check-r3.sh
out=workstream-c/out/wired-hybrid-qemu
python3 -IB workstream-c/verify/hybrid_qemu.py "$out/starryos.bin" aka00-rootfs.img akars/target/round6/p0-p1/akars "$out" workstream-c/out/wired-qemu/starryos.bin
python3 -IB workstream-c/verify/storage_qemu.py "$out/starryos.bin" aka00-rootfs.img "$out/storage"
```

`check-r3.sh` 在隔离目录用构建后的 R3 源码运行主机测试，包含 ELF 批量读取、相机恢复、JPU、DMA 及存储回归。请在板端内核构建完成后执行，沿用同一 `WS_C_BUILD`。

QEMU 回归只修改临时根分区副本。本机 QEMU 10.2.1 的 `thead-c906` 在原卡 libc 的 `memcpy+0x28` 遇到 `th.vsetvli` 非法指令。对照内核与混合内核在同一地址返回 132，车上程序与 P0/P1 均可复现。动态测试在副本中换用工具链 `usr/lib64/lp64d/libc.so`，两组使用同一份库。该替换不进入写卡流程。

P0/P1 真程序只执行 `map-check`。启停测试使用无设备访问的进程替身，SSH 启动分支使用标记脚本。测试覆盖 257 条静态 PIE 重定位、损坏 ELF、同名替换、待机、并发启动互斥、启动中停车、重启和模型回退。`map-check` 计时取虚拟机 `/proc/uptime` 的差值，精度为 10 毫秒，包含用户态程序与配置读取，不包含固件、模型选择、TPU 和运动。板端网络、原卡动态库和上电到首帧的物理时间需用实车确认。

## wired-r3 合并测试版

在本目录执行 `bash build.sh wired-r3`，随后用同一 `WS_C_BUILD` 运行 `bash verify/check-r3.sh`。构建从固定提交展开，依次合入 Phase 0、存储、有线补丁和 `kernel/` 的 v3-r3 组件。`out/wired-r3` 与 `out/wired` 分开保存。`kernel/` 继续提供独立的取帧实验和 SD 导出镜像。

- 相机保留 ioctl 7 的 64 字节诊断布局和微帧等待计数，加入 UVC 错帧丢弃、同 FID 帧头恢复、JPU 码流保护、限时复位和一次新帧重取。
- 保留有线网卡、单扇区 SD 轮询、超时及 DMA 分配失败回滚。SG2002 页属性切换采用 C906 物理地址缓存维护，镜像校验检查 `cipa`、`ipa` 及屏障指令。
- ext4 使用 v3-r3 的 JBD2 格式与校验算法、待提交元数据合并读取，保留本地日志区间检查和写入错误传播。
- `verify/check-r3.sh` 在临时目录适配上游测试，覆盖相机恢复、模拟 JPU 寄存器、DMA、ext4 和 `e2fsck` 回放。需要上游测试所用 Rust 工具链、GCC、Python 3、e2fsprogs 与离线 Cargo 依赖。主机测试无法验证实车链路、掉电恢复或比赛成绩。

## 离线版

> 2026-12-13 离线版使用 `bash build.sh phase0`。保留 SD 单扇区轮询、超时处理、异常写入读回和 ext4 日志修复。通过读卡器部署，步骤见[刷卡说明](../刷卡说明.md)。[STORAGE-07](STORAGE-07.md) 保存历史存储测试记录。

当前板端镜像在 `out/phase0`，构建、存储测试及模拟启动记录在 `out/phase0/verification`。QEMU 检查了待机入口和文件系统，实车启动与运动仍需单独验证。其他阶段镜像为历史基线。

> 2026-12-12 更新：下文 `out/app/akars` 与出现静止故障的卡上程序相同，保留用于复现，勿重新部署。实机复测请使用 [静止故障修复版](../akars/MOTION-FIX.md)，保留 Phase0 内核，A/B 两侧均使用同一修复版应用。

2026-12-12。**仅供独立测试卡。已完成离线开发、联编、主机回归；六项实车门槛均待测，未获准替换赛用卡。** 原厂卡、赛用卡和项目根目录的原始启动文件均不是输出目标。没有把主机模拟或历史的 33.7 ms 当作本次实测。

## 从哪里开始

1. 用专用测试卡，在同一台车上固定应用 `out/app/akars`、模型和配置，先跑原内核基线。核实没有开机自启动的第二份程序抢占相机，车轮架空，确认底盘和机械臂安全。不要同时运行 `serve`、`capture`、`hunt` 和 `selfcheck`。
2. 首次只用 **`out/phase0/starryos.uimg`**。关闭 `camera_mmap`、`latest_frame` 和 `lock_exposure`，用 `selfcheck --frames 200` 收集 UVC、JPU、copy 和等待微帧分布。没有真机数据前不要推进其他阶段。
3. 其余镜像均是隔离的离线候选，不是已验证升级。按实测瓶颈选 `out/c1/starryos.uimg`（加曝光、增益、白平衡）或 `out/c2a/starryos.uimg`（累加 FID 和 JPU 优化）。`out/c2b/starryos.uimg` 额外支持只读共享，只有 Phase 0 的 `copy_avg >= 0.8 ms` 且 C-1、C-2a 经测试卡稳定验收后才试。低于阈值不启用。C-2c 按规格延期；没有 VPSS 或内核采集线程。
4. A/B 时两侧用同一个二进制、模型、TOML、光照和场景。不同实验组分别留档。对照 mmap 时两侧都设置 `camera_mmap=true` 并关闭 `latest_frame`；老内核退回同步 ioctl 4。不能拿后台线程的队列等待时间对比直接采集耗时。

## 构建及证据

- `tgoskits` 固定 `88d98bd140358a947dc5baab2d6feb69e27b8e72`，`sg200x-bsp` 固定 `222ae7d8ec7da98bd3b393b8528ac7310b1508ae`。工作树同时包含 C-2b 相机改动和共用存储修复。内核通过 Cargo 本地路径加载同级 BSP。
- `build.sh` 用 `git archive` 在独立 Linux 目录还原源码。`phase0`、`c1`、`c2a`、`c2b` 四组阶段补丁只选一组，随后应用 `storage-<仓库>.patch`、`storage-sd.patch` 与 `storage-dtime.patch`。未导出的工作树修改不会自动进入构建。请将 `WS_C_BUILD` 指向专用构建目录。
- 本机 GHCR 官方容器两次下载中断，实际用 WSL Ubuntu、仓库锁定的 `nightly-2026-05-28`、本机玄铁 musl 工具链、Clang 21、u-boot-tools 和 dtc。未声称复现官方容器环境。目标板配置是 `riscv64gc-unknown-none-elf`，`cargo starry build` 实际生成 `riscv64gc-unknown-linux-musl/release/starryos.uimg`。玄铁应用动态解释器为 `/lib/ld-musl-riscv64v0p7_xthead.so.1`，需要 `libcviruntime.so`、`libgcc_s.so.1` 和 `libc.so`。
- 使用 `mkimage`、`dumpimage` 核对 RISC-V、加载和入口地址 `0x80200000` 及内部 SHA256。`out/SHA256SUMS` 记录 6 个镜像、应用、阶段补丁、存储补丁、有线补丁和合并测试依赖的摘要。重新构建会改变 FIT 时间戳，需单独归档新哈希。离线内核通过 `02` 写回，有线版按有线调试说明部署。
- 本机验证：应用 181 项通过（串行和默认并发均复跑过；首次并行联编时一个后台时序测试超时）；驱动模拟 4 项、A/B 日志检查 3 项通过。内核 Clippy 17/17 通过，最终版另跑 `sg2002` 定向检查和格式检查。BSP `cargo check` 通过，Clippy 仍有上游既有的两处 `abs_diff` 和两处缓存函数安全文档警告；其他依赖的未使用项警告未修改。见 `out/` 中日志。主机验证不模拟 JPU 寄存器执行、真实 USB 事务、物理缓存或启动过程。

本机 WSL 在 `workstream-c` 下运行，构建脚本不访问卡。首次在其他环境运行需先准备上述两个指定提交的源码、Rust 工具链及交叉编译器、Clang、`mkimage`、`dumpimage`、`dtc`、`flock` 和应用的 TPU SDK 子模块。

```bash
sha256sum -c out/SHA256SUMS
bash verify-fit.sh out/phase0/starryos.uimg
cargo +stable test --manifest-path verify/Cargo.toml --locked
python3 -B -m unittest discover -s verify -p test_ab.py
export AKARS_TOOLCHAIN_DIR="$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0"
bash build.sh phase0
cd ../akars
cargo +stable test --locked -- --test-threads=1
AKARS_OUTPUT_DIR=../workstream-c/out/app bash scripts/race-cross.sh
```

## 八项自审

1. **EP0**：取描述符中真实 VC 接口和实体。模式、优先级均 1 B；曝光检查 D3、4 B LE；按 `GET_RES` 试手动和快门优先，再退自动。增益和亮度按设备范围处理；白平衡先取样再关闭自动。模拟覆盖非默认实体、超过 16 位的曝光和增益钳位。
2. **控制失败**：可选 VC 请求失败只警告，返回确认生效的标志；不把 STALL/Timeout 透传给 open 或采集。流本身的枚举、协商、DMA 错误仍会报错。`ioctl 5/6` 非负只代表受理，不代表全部锁定。
3. **重连**：内核保存 `tune`、已采样的实际色温，重建会话和重协商后重施。`camera before tuning` 在应用重新调参前打印；不要以重新设置后的状态代替重连证据。切换到不同分辨率的相机时应重新打开应用。
4. **ABI 和指针**：1 至 4 原命令不变。6 通过 `VmPtr::vm_read` 读取 16 B，7 通过 `vm_write` 写入 64 B，8 写 24 B 元数据。规格的 `CameraDiag` 示例有 4 个 u64 和 9 个 u32，字段净长 68 B，按 RV64 C 布局为 72 B。为满足固定 64 B，实际顺序为 4 个 u64（累计帧数和 3 段累计耗时）、6 个 u32（3 段最近耗时和 3 个异常计数）、偏移 56/58 的两个 u16（14 位微帧差和标志）、偏移 60 的 u32 曝光。两端有编译期大小/偏移检查及字段比对。第三方工具须按实际 ABI 解析。
5. **JPU 容量**：池对齐 16 KiB，262,144 + 622,592 = 884,736 B，不超过 1 MiB。拒绝超大输入、越界扫描和过大输出。填充 `min(len+512, capacity)` 并据此 clean、设 BBC 末址、写指针和页数。覆盖 255/256/257 B 及容量边缘。25 ms 单调时钟限于解码完成轮询，不是 USB 全链路超时。
6. **地址稳定**：C-2a 起固定预分配，出错只做 START_INIT 和状态清除，不释放 decoder。C-2b 持有独占映射，限制取帧线程，防止另一条 ioctl 4 覆盖帧；`munmap` 后解除限制。用户态核对序号、偏移、格式、尺寸与边界，只消费 I422。
7. **缓存**使用 `PhysicalCached`、`PROT_READ | MAP_SHARED`，限制改权限和映射扩展。历史版本在映射交付前执行全局 `dcache.ciall`。存储补丁改为按区间维护缓存并同步，保留 DWC2 收发所需操作。开启映射必须在真机检查双分辨率、旧帧和撕裂。
8. **单核**：仍在调用者上下文和同一把相机锁下完成采集、解码、交付。应用打开 mmap 时禁用 `Latest` 后台线程，同步借用到 TPU 预处理和桶检测，下一次取帧前结束借用。Bulk 与 Isoch 的同 FID 新帧需以 SOI 开始且距上次 EOF 至少 32 微帧；保留 JPEG 长度及 SOI/EOI 检查。

## 独立卡实测与回退

确认**物理测试卡**身份、FAT32 第一分区和剩余容量，预留原内核与候选并存空间。首次在该分区备份 `starryos.uimg` 为 `starryos.uimg.orig`，不要覆盖已有备份；对照哈希后仅替换 `starryos.uimg`，同步、复核再安全卸载。禁止修改 `fip.bin`、`boot_cmd.txt` 或设备树。将 `out/app/akars` 以 `/root/akars-c` 独立路径部署到测试卡根文件系统，确认可执行。任何异常先停止试验，把同卡 `.orig` 恢复为 `starryos.uimg` 并同步，或直接换回隔离的已验证卡。U-Boot 临时启动备份见原规格 §6.3。

在现有 `[chassis]` 中设置参数，不要重复添加表头。旧配置全部兼容。C-1 锁定试验可用：

```toml
lock_exposure = true
cam_exposure_100us = 0
cam_gain = 0
cam_wb_temp_k = 0
camera_mmap = false
latest_frame = false
```

全零细调先自动预热 6 帧，再走 ioctl 5（80 即 8 ms，快照现场色温）。有任一细调值时先走 6；老内核回退 5 或原相机行为。先拍 3 张复查亮度，偏暗可试 100、120 和适量增益；建议不超过 12 ms。指定色温可试 4500。标志 bit0/1/2 对应曝光锁、白平衡锁、恒帧率，`0x7` 表示三项均确认，`exp` 单位为 100 µs。日志中的均值、异常计数是本次取样增量，`before tuning` 是设置前累计快照。

在板端 shell 逐项执行，按实际文件修改模型路径。保存完整串口日志，断电前将 `/run` 下文件导出。未准备好场地时不要启动 `hunt`。

```sh
MODEL=/root/tennis384-raw.cvimodel
/root/akars-c selfcheck "$MODEL" --frames 60
/root/akars-c selfcheck "$MODEL" --frames 200
/root/akars-c selfcheck "$MODEL" --frames 60 --soak-secs 600
/root/akars-c capture --burst 3 --out /run/light.jpg
/root/akars-c capture --burst 10 --bucket --out /run/turn.jpg
/root/akars-c capture --bucket --out /run/near.jpg
/root/akars-c capture --bucket --out /run/middle.jpg
/root/akars-c capture --bucket --out /run/far.jpg
```

六项均需人工签核，当前全部未执行：

1. 断电 5 秒后冷启动，重复 3 次，逐次正常进 shell、首次打开成功、无 panic。记录底盘 ACK 和机械臂 PRAD。
2. 连续 600 秒取流并缓慢改变光照，接近 30 fps，零卡死、重启、连续 EIO、重协商及 JPU 复位。核对串口与 `seconds`、帧数、P50/P95、超两周期帧间隔计数。
3. 允许时热拔插后确认恢复，不能拔插则在锁定后独立开关设备 10 次。对比调参前状态和锁定色温，确认重施；反复开关不等于真实 USB 重枚举。
4. 同条件在两个内核上执行 200 帧及完整实车轮，使用未占用的新日志路径，如 `AKARS_TRACE=/run/trace.csv /root/akars-c hunt "$MODEL" --motor /dev/ttyS1 --arm /dev/ttyS2`。两项 P95 均需下降至少 20%，目标 18 ms；连续阻塞取流可能受正常 33 ms 帧周期限制，不得替换基线或仅选有利样本。静止、转动、完整带球场景分别 60 秒，重复三次。
5. 核实旋转抓拍 10 张的球边缘和亮度，保存近中远三组 H/S/V 与面积，检查桶色漂移和曝光。两款相机分别留档。
6. 关闭新特性，基线和候选各跑 1 m 单球 10 轮（覆盖规格 5 轮和 `RACE-PLAN` §5 的更严要求），核对原速视频、有效入桶率不降且耗时不增。另测旧应用配新内核、新应用配旧内核。留存卡号、光照、模型/配置/应用/内核 SHA256、每轮时间和日志。

将原始日志按实验组放在 `evidence/baseline/{200.log,trace.csv}` 和 `evidence/candidate/{boot1.log,boot2.log,boot3.log,soak.log,200.log,trace.csv}`。每份 `.log` 恰好包含一次完整自检。候选 soak 应使用锁曝光配置。执行 `python3 check_ab.py evidence`；C-2b 映射组加 `--mmap`。该工具只检查可量化子集，缺记录时返回非零。它不核实物理断电、现场条件、真实入桶、版本一致性或真实卡剩余空间，**不授权合入**。
