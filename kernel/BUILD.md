# SG2002 内核构建

比赛版和网线调试版共用 `kernel/build.sh`、`patches/` 和 `src/`。独立的相机对照实验见[相机实验说明](README.md)，存储故障记录见 [STORAGE-07](STORAGE-07.md)。

## 环境和输入

以下命令均从仓库根目录在 WSL Ubuntu 下运行。准备 Git、Python 3.11 或更高版本、Rust stable 和 nightly-2026-05-28、cargo-starry、RISC-V musl 工具链、Clang、patch、flock、u-boot-tools、dtc、mtools、dosfstools 和 e2fsprogs。板端构建沿用离线 Cargo 依赖和玄铁 V3.4.0 工具链。SDK 由 `git submodule update --init --recursive` 获取。

- [prepare.py](scripts/prepare.py) 统一管理 TGOSKits 和 BSP 的固定提交、源码地址与 SHA-256。构建从校验后的上游压缩包展开，应用本仓库补丁。默认源码缓存为 `~/aka-kernel-build/.build-tools`，可用 `AKA00_SOURCE_CACHE` 指定。首次缺少缓存时需要联网获取源码。
- `WS_C_BUILD` 可指定 Git 工作树外的专用 Linux 构建目录。构建会替换其中的上游源码。原 WSL 工具目录 `~/workstream-c/tools` 和交叉编译器路径仍兼容原设置，均位于仓库外。
- [启动输入](../card-tools/boot/)保留 v0.6 固件、设备树和启动命令。[模型摘要](src/boot/model.sha256)锁定 384 模型。比赛打包和有线整分区重建还需要[原车离线底板](../race/README.md)。

## 有线版

```bash
bash akars/scripts/build-perception.sh
bash kernel/build.sh wired-feedback
python3 -IB kernel/verify/feedback_qemu.py --host
WS_C_BUILD="$HOME/.cache/aka00-wired-feedback" bash kernel/verify/check-r3.sh
```

默认的 `wired-feedback` 输出到 `kernel/out/wired-feedback/`。上面两条测试默认使用构建出的 BSP 和内核源码。若指定了其他工作目录，主机相机测试加 `--cache "$WS_C_BUILD"`，其余命令复用同一环境变量。

[20、21 和 26 写卡工具](../tools/README.md)还会校验 `vector-check`。它在 `bash race/build.sh p2` 的向量探针通过 C906FDV 模拟运行后生成。有线版内核与 AKARS 应配套更新。登录和排障见[有线调试说明](../docs/有线调试说明.md)。

## 比赛版

在 WSL 运行 `bash race/build.sh p2` 或 `bash race/build.sh p3`。构建脚本先校验根分区输入，然后编译程序、处理内核补丁和启动脚本、打包并做 QEMU 检查。比赛版的板端和模拟内核分别使用 `race` 和 `race-qemu` 目标。[构建与写卡说明](../race/README.md)列出了 Windows 入口和输出位置。

## wired-hybrid 混合加载

板端构建在 `wired-r3` 的有线、相机和存储补丁后应用 `kernel/patches/elf-loader.patch` 与 `kernel/patches/boot-model.patch`。QEMU 构建在 `wired-qemu` 上使用相同的加载器和模型。控制程序、共享库和标定继续从文件系统加载，内核内置一份按 SHA-256 锁定的 384 模型。构建会校验补丁标记、模型正文和 FIT。`WS_C_BUILD` 应指向 Git 工作树外的专用 Linux 构建目录。产物位于 `kernel/out/wired-hybrid` 和 `kernel/out/wired-hybrid-qemu`，不会覆盖已有有线内核。

动态程序和解释器保留 `PT_LOAD` 预填充，由用户态链接器执行重定位。静态 PIE 继续由内核重定位，动态表、符号表和 RELA 分别按最多 128 条记录读取。解释器路径优先复用读入的文件头。再次执行 `akars` 时重读 ELF 头，避免同名程序热更新后复用旧头。`/proc/aka00_loader` 给出启动后的内核计时。当前固件上电读取的 FIT 会随内置模型增大，调试服务还会核对卡上模型内容，测量时要计入这些开销。

在仓库根目录运行以下命令。需要已有 WSL 构建工具、指向根分区文件的 `AKA00_ROOTFS` 和 P0/P1 源码。`hybrid_qemu.py` 的最后一个参数是可选对照内核，传入后会交替各启动三次。脚本默认使用 `~/workstream-c/cross/riscv64-linux-musl-gcc`，可用 `CC_RISCV` 指定交叉编译器。

```bash
bash akars/scripts/race-p0-p1.sh
bash kernel/build.sh wired-qemu
bash kernel/build.sh wired-hybrid-qemu
bash kernel/build.sh wired-hybrid
bash kernel/verify/check-r3.sh
out=kernel/out/wired-hybrid-qemu
python3 -IB kernel/verify/hybrid_qemu.py "$out/starryos.bin" "$AKA00_ROOTFS" akars/target/round6/p0-p1/akars "$out" kernel/out/wired-qemu/starryos.bin
python3 -IB kernel/verify/storage_qemu.py "$out/starryos.bin" "$AKA00_ROOTFS" "$out/storage"
```

`check-r3.sh` 在隔离目录用构建后的 R3 源码运行主机测试，包含 ELF 批量读取、相机恢复、JPU、DMA 及存储回归。请在板端内核构建完成后执行，沿用同一 `WS_C_BUILD`。

QEMU 回归只修改临时根分区副本。本机 QEMU 10.2.1 的 `thead-c906` 在原卡 libc 的 `memcpy+0x28` 遇到 `th.vsetvli` 非法指令。对照内核与混合内核在同一地址返回 132，车上程序与 P0/P1 均可复现。动态测试在副本中换用工具链 `usr/lib64/lp64d/libc.so`，两组使用同一份库。该替换不进入写卡流程。

P0/P1 真程序只执行 `map-check`。启停测试使用无设备访问的进程替身，SSH 启动分支使用标记脚本。测试覆盖 257 条静态 PIE 重定位、损坏 ELF、同名替换、待机、并发启动互斥、启动中停车、重启和模型回退。`map-check` 计时取虚拟机 `/proc/uptime` 的差值，精度为 10 毫秒，包含用户态程序与配置读取，不包含固件、模型选择、TPU 和运动。板端网络、原卡动态库和上电到首帧的物理时间需用实车确认。

## wired-r3 合并测试版

执行 `bash kernel/build.sh wired-r3`，随后用同一 `WS_C_BUILD` 运行 `bash kernel/verify/check-r3.sh`。构建从固定提交展开，依次合入 Phase 0、存储、有线补丁和 `kernel/` 的 v3-r3 组件。`kernel/out/wired-r3` 与 `kernel/out/wired` 分开保存。`kernel/` 继续提供独立的取帧实验和 SD 导出镜像。

- 相机保留 ioctl 7 的 64 字节诊断布局和微帧等待计数，加入 UVC 错帧丢弃、同 FID 帧头恢复、JPU 码流保护、限时复位和一次新帧重取。
- 保留有线网卡、单扇区 SD 轮询、超时及 DMA 分配失败回滚。SG2002 页属性切换采用 C906 物理地址缓存维护，镜像校验检查 `cipa`、`ipa` 及屏障指令。
- ext4 使用 v3-r3 的 JBD2 格式与校验算法、待提交元数据合并读取，保留本地日志区间检查和写入错误传播。
- `verify/check-r3.sh` 在临时目录适配上游测试，覆盖相机恢复、模拟 JPU 寄存器、DMA、ext4 和 `e2fsck` 回放。需要上游测试所用 Rust 工具链、GCC、Python 3、e2fsprogs 与离线 Cargo 依赖。主机测试无法验证实车链路、掉电恢复或比赛成绩。

## 有线启动排障

v0.6 启动固件需要配套的赛用设备树。核对 boot.sd 中实际启动的 FIT。内核轮询地址 0x04070000 的 cvitek,ethernet，需要映射 GMAC、CLKGEN 和 RSTC，并使用转换后的 32 位 DMA 总线地址。

在车上查看 /proc/aka00_eth 的探测结果、链路速率、轮询计数和 DMA 状态，再检查 /proc/net/dev 中的 eth0。直连网线可从电脑端确认协商结果。模拟网卡只能检查网络栈和登录流程，PHY、缓存一致性和 DWMAC 仍需实车核实。
