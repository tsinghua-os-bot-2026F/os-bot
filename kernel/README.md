# SG2002 相机内核实验

这里维护 AKA-00 的 StarryOS 驱动、内核测试和整卡打包。r4 使用本仓库的新版 `akars`、01 基线和原车 v4 模型。根目录的启动文件和历史镜像保持不变。内核版本与应用的 Round 1–4 分开编号。

**当前候选版**　首次上板请使用 [chenlongos-jpu-v3-r4-akars-field.img](chenlongos-jpu-v3-r4-akars-field.img)，默认上电不行驶。[实地测试卡说明](validation/v3-r4-field.md)包含镜像校验、测试模式、照片和日志位置、手动停车及验证结果。[原 r4 联调记录](validation/v3-r4.md)对应较早的应用和配置。带 `hunt` 的历史整卡会开机自主运行。r4 实车取帧、推理和抓取仍待验证。

**已上板的版本**　[v3-r3](validation/v3-r3.md) [自动测试卡首轮](camera-board-test/README.md) 正式取帧 1024 次均首次成功，文件导出完整。原厂程序卡待验证。

**已归档的实车结果**　[r2 两轮](validation/v3-r2.md) 共 2048 次正式取帧均首次成功。v2 基线、DMA 复用版、UVC 帧边界版各有 1024 次实车取帧。正常帧的中位数均约 60.33 ms。8 次失败都伴随 JPU 超时，每次约 2.055 秒。详见 [实验记录和验收条件](camera-board-test/README.md)、[实车对照表](camera-board-test/results/comparison.csv) 和 [逐次超时记录](camera-board-test/results/jpu-timeouts.csv)。

## 按任务查找文件

| 任务 | 入口 |
|---|---|
| 审阅 JPU 等待策略、复位确认和 DMA 缓冲区生命周期 | [等待策略](src/jpu/wait.rs) · [BSP 补丁](patches/sg200x-bsp.patch) |
| 查看重取、分段耗时、内核日志与 FAT 写回 | [重取](src/camera/recovery.rs) · [分段统计](src/camera/profile.rs) · [日志环形缓冲区](src/kernel_log.rs) · [内核补丁](patches/tgoskits.patch) · [FAT 补丁](patches/starry-fatfs.patch) |
| 复现开发环境和构建内核 | [准备源码](scripts/prepare.py) · [编译](scripts/build.sh) · [检查 FIT](scripts/verify-camera-image.sh) |
| 复现板端采集流程 | [打包](camera-board-test/make-test-image.py) · [启动脚本](camera-board-test/camera-autotest.sh) · [取帧基准](camera-board-test/capture-bench.c) · [日志导出](camera-board-test/camera-export.c) |
| 生成新版 akars 自检卡或自动运行卡 | [r4 打包](scripts/make-r4-image.py) · [自检入口](scripts/akars-selfcheck.sh) · [产物哈希](validation/v3-r4.sha256) |
| 生成原厂应用对照卡 | [打包](scripts/make-akars-image.py) · [校验](scripts/verify-akars-image.py) |
| 定位回归或核对实车数据 | [自动化测试](tests/run.sh) · [原始数据](camera-board-test/results/) · [分析工具](camera-board-test/compare-runs.py) · [验证记录](validation/) |

## 复算已有数据

以下命令均从仓库根目录执行。分析只需 Python 3.10+ 标准库，Windows 可将 `python3` 换成 `python -X utf8`。

```bash
python3 kernel/camera-board-test/compare-runs.py
python3 -B kernel/tests/test-compare-runs.py -v
(cd kernel && sha256sum -c validation/board.sha256)
```

`validation/board.sha256` 对应七个原始目录共 49 个文件。v1 的 `RUN0001/FRAMES.CSV` 只有表头，单独保留，不计入 v2 比较。内核分段的首个 256 次窗口属于预热。`compare-runs.py` 校验 CSV、返回长度、内核窗口计数和导出状态，重建三张汇总表。`summarize-camera-profile.py` 适合单独查看完整日志，包括预热窗口。

## 从固定源码构建

建议使用 Linux 或 Debian WSL 的 Linux 文件系统。使用 Git、GNU patch、Python 3.12+、Rustup 和项目锁定的 `nightly-2026-05-28`。构建还需要主机 C/C++ 工具链、pkg-config、libudev、Clang/libclang 19、U-Boot 工具、设备树编译器和带 sysroot 的 `riscv64-linux-musl-` 交叉工具链。打包用到 mtools、e2fsprogs，QEMU 测试还需要 dosfstools 和支持 `thead-c906` 的 `qemu-system-riscv64`。

```bash
cd kernel
rustup toolchain install nightly-2026-05-28 --component rust-src,clippy,rustfmt,llvm-tools-preview --target riscv64gc-unknown-none-elf
python3 scripts/prepare.py
bash tests/run.sh host
bash tests/run.sh storage
bash scripts/build.sh sd-export-jpu-v3-r4 jpu-v3-r4
bash scripts/lint.sh
cd ..
```

准备脚本按 SHA-256 验证 [赛事 TGOSKits](https://github.com/chenlongos/tgoskits/tree/88d98bd140358a947dc5baab2d6feb69e27b8e72)、[SG200x BSP](https://github.com/yfblock/sg200x-bsp/tree/222ae7d8ec7da98bd3b393b8528ac7310b1508ae) 和 [starry-fatfs 0.4.1-preview.2](https://crates.io/crates/starry-fatfs/0.4.1-preview.2)，严格应用三份补丁并放入七个新增 Rust 模块。源码包缓存在 `kernel/.build-tools/`，可通过 `--offline --cache <目录>` 复用。已存在的源树会逐个比对改动文件，发生差异时停止并保留本地修改。

生成的 `kernel/tgoskits-*`、`kernel/vendor/`、工具链、启动文件备份和构建产物仅保留在本地。开发时请将新模块保存在 `src/`，对上游文件的改动保存在 `patches/`。切换补丁版本前，先将有本地改动的已展开源树另存，再运行准备脚本。构建脚本优先使用 `.build-tools/riscv64-linux-musl-cross/bin/` 和 `.build-tools/usr/` 中的工具，也支持系统 PATH。

| 构建参数 | 用途 | 打包参数 |
|---|---|---|
| `sd-export` | v2 基线 | `profile-baseline` |
| `sd-export-dma-reuse` | v2 DMA 缓冲区复用 | `dma-reuse` |
| `sd-export-uvc-eoi` | v2 UVC 帧边界 | `uvc-eoi` |
| `sd-export-jpu-v3` | v3 自动测试，带 BOOT 导出 | `jpu-v3` |
| `jpu-v3` | v3 独立内核，保留分段统计，关闭 BOOT 导出 | 无需打包 |
| `sd-export-jpu-v3-r2` / `jpu-v3-r2` | r2 采集与解码，分别开启或关闭 BOOT 导出 | `jpu-v3-r2` |
| `sd-export-jpu-v3-r3` / `jpu-v3-r3` | 历史对照构建，分别开启或关闭 BOOT 导出 | `jpu-v3-r3` |
| `sd-export-jpu-v3-r4` / `jpu-v3-r4` | 当前默认构建，分别用于自检与自动运行 | `jpu-v3-r4` |
| `sd-export-qemu` | virtio 测试内核，仅给 QEMU 使用 | 无需打包 |

板端内核输出到 `kernel/sg2002-camera-builds/starryos-<构建参数>.uimg`。脚本检查 RISC-V 架构、加载地址和入口地址 `0x80200000`。通用内核修复也会影响重新构建的旧变体。复用历史基线时请核对[历史哈希](validation/artifacts.sha256)和 [r2 哈希](validation/v3-r2.sha256)。需要保留已有结果时，设置 `CAMERA_OUTPUT_DIR` 为新的绝对目录，构建和打包使用同一变量。

## 生成原厂应用对照卡

比赛卡均以官方 0.1.0 发布镜像为底，保留原厂 `/root/akars`、配置、模型和启动脚本。首次上电先架空车轮并留出机械臂运动空间。打包前先按下方测试卡说明准备 `.build-tools/chenlongos-0.1.0.img`。

| 文件（均在 `kernel/`） | 内核 | 用途 |
|---|---|---|
| `chenlongos-original-0.1.0.img` | 原厂 `starryos.uimg`（`efcd2d0b…`） | 内核与程序全部为比赛原版；与官方发布镜像逐字节相同，纯基线/回退卡 |
| `chenlongos-baseline-akars.img` | v2 基线内核 `starryos-sd-export.uimg`（`504327aa…`） | 原厂程序 + 最早可用的相机内核，未开 DMA 复用 / UVC 帧边界 / JPU v3 实验开关 |
| `chenlongos-jpu-v3-akars.img` | v3 独立内核 `starryos-jpu-v3.uimg`（`e133c1d2…`） | 原厂程序跑在 v3 恢复内核上，只替换 BOOT 的 `starryos.uimg`，根分区逐字节不变 |
| `chenlongos-jpu-v3-r3-akars.img` | r3 独立内核 `starryos-jpu-v3-r3.uimg`（`fb965b11…`） | 历史对照，根分区与原厂逐字节一致，待上板 |

> 2026-12-12 的实车记录显示，原厂整卡开机后车未行驶，原厂程序配初版 v3 内核时能行驶，但捡球表现异常。现有数据不足以确定原因。详见[验证记录](validation/README.md)。

```bash
cd kernel
python3 scripts/make-akars-image.py --kernel sg2002-camera-builds/starryos-jpu-v3-r3.uimg \
  --output chenlongos-jpu-v3-r3-akars-demo.img
python3 scripts/verify-akars-image.py chenlongos-jpu-v3-r3-akars-demo.img \
  --kernel sg2002-camera-builds/starryos-jpu-v3-r3.uimg \
  --base .build-tools/chenlongos-0.1.0.img
cd ..
```

以下为历史对照卡的复现命令，使用留存的对应内核。如需保留历史镜像，请为输出指定新路径。

```bash
cd kernel
python3 scripts/make-akars-image.py --original   # -> chenlongos-original-0.1.0.img
python3 scripts/make-akars-image.py --kernel sg2002-camera-builds/starryos-sd-export.uimg \
  --output chenlongos-baseline-akars.img         # -> chenlongos-baseline-akars.img
python3 scripts/make-akars-image.py              # -> chenlongos-jpu-v3-akars.img
python3 scripts/verify-akars-image.py chenlongos-original-0.1.0.img \
  --kernel ../starryos.uimg --base .build-tools/chenlongos-0.1.0.img
python3 scripts/verify-akars-image.py chenlongos-baseline-akars.img \
  --kernel sg2002-camera-builds/starryos-sd-export.uimg \
  --base .build-tools/chenlongos-0.1.0.img
python3 scripts/verify-akars-image.py chenlongos-jpu-v3-akars.img \
  --kernel sg2002-camera-builds/starryos-jpu-v3.uimg \
  --base .build-tools/chenlongos-0.1.0.img
cd ..
```

两个脚本只用 Python 标准库，Windows 可直接用 `python -X utf8` 运行，不需要 WSL、debugfs 或 mtools。打包脚本校验底图 SHA-256、FIT 文件头、加载地址标识和原厂内核回读值。`--original` 直接复制并确认输出哈希与原版一致，默认模式改写 FAT 表（双份一致）、目录项和 FSInfo。校验脚本独立复核链长、簇归属、空闲计数、内核回读字节、根分区与官方镜像逐字节一致，以及 `/root/akars` 等原厂文件哈希。`--kernel` 可换成其它 FIT 内核（如 `starryos-sd-export-jpu-v3.uimg`），`--output` 可改输出名。整卡镜像与底图都留在 Git 之外。

## 生成无人值守测试卡

从 [ChenLongOS 0.1.0 发布页](https://github.com/chenlongos/chenlong/releases/tag/0.1.0) 获取官方底图。以下命令假设已完成上面的内核构建，且当前目录为仓库根目录。

```bash
cd kernel
curl -fL https://github.com/chenlongos/chenlong/releases/download/0.1.0/chenlongos.img -o .build-tools/chenlongos-0.1.0.img
python3 camera-board-test/make-test-image.py --autotest jpu-v3-r4
cd ..
```

上述命令生成 `kernel/camera-board-test/chenlongos-camera-autotest-v3-r4.img`。脚本检查底图 SHA-256、分区边界、启动文件与 FAT 内核回读结果，并检查 ext4。底图和整卡镜像体积较大，保留在 Git 之外。[r4 产物校验值](validation/v3-r4.sha256) 对应这次实验留存的文件，重建时 FIT 时间戳和文件系统元数据可能变化。

1. 备份需要保留的数据。用整卡写入工具把 `.img` 烧录到**备用 TF 卡**。写入会覆盖目标卡原有分区。
2. 断电插卡，连接摄像头并上电。测试会自行预热 256 次、正式取帧 1024 次、写盘并尝试关机，无需 SSH 或串口。若无法确认是否关机，通电满 5 分钟后再断电取卡。
3. 查看 BOOT 中最新的 `RUNxxxx`。确认版本为 `jpu-v3-r4`、`csv_rows=1024` 并查看 `READY.TXT`。在 Windows 上可从仓库根目录执行 `python -X utf8 kernel/camera-board-test/compare-runs.py --add E:\RUN0001`，按实际盘符和编号调整。原始卡只读，重复导入会去重。
4. 每次重刷前先归档。若出现持续复位失败或花屏，保留日志后换回基线。需要恢复比赛行为时，断电换回比赛卡。自动测试脚本会接管开机流程。

## 验证范围

```bash
cd kernel
bash scripts/build.sh sd-export-qemu
bash tests/run.sh qemu camera-board-test/chenlongos-camera-autotest-v3-r4.img jpu-v3-r4
```

QEMU 使用 virtio 内核，验证启动、模拟摄像头 CSV、两次无摄像头开机的日志和 FAT 一致性。主机测试覆盖解码等待、复位未确认、再取失败、耗时累加和数据导入。两者都不能验证 SG2002 解码器的实车表现。[验证记录](validation/) 保留本轮命令输出或节选，已移除本机绝对路径。v3 的成功率、尾部延迟和画面质量以接下来同条件实车复测为准。
