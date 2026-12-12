# SG2002 相机内核实验

这里维护 AKA-00 的 StarryOS 相机驱动改动和板端测试。`akars`、比赛模型、根目录的 `starryos.uimg` 和引导文件继续使用仓库原版。内核实验版本与应用的 Round 1–4 分开编号。

**当前结论**　v2 基线、DMA 复用版、UVC 帧边界版各有 1024 次实车取帧。正常帧的中位数均约 60.33 ms。8 次失败都伴随 JPU 超时，每次约 2.055 秒。v3 从基线单独引入异常恢复，尚未上板。详见 [实验记录和验收条件](camera-board-test/README.md)、[实车对照表](camera-board-test/results/comparison.csv) 和 [逐次超时记录](camera-board-test/results/jpu-timeouts.csv)。

## 按任务查找文件

| 任务 | 入口 |
|---|---|
| 审阅 JPU 等待策略、复位确认和 DMA 缓冲区生命周期 | [等待策略](src/jpu/wait.rs) · [BSP 补丁](patches/sg200x-bsp.patch) |
| 查看重取、分段耗时、内核日志与 FAT 写回 | [重取](src/camera/recovery.rs) · [分段统计](src/camera/profile.rs) · [日志环形缓冲区](src/kernel_log.rs) · [内核补丁](patches/tgoskits.patch) · [FAT 补丁](patches/starry-fatfs.patch) |
| 复现开发环境和构建内核 | [准备源码](scripts/prepare.py) · [编译](scripts/build.sh) · [检查 FIT](scripts/verify-camera-image.sh) |
| 复现板端采集流程 | [打包](camera-board-test/make-test-image.py) · [启动脚本](camera-board-test/camera-autotest.sh) · [取帧基准](camera-board-test/capture-bench.c) · [日志导出](camera-board-test/camera-export.c) |
| 定位回归或核对实车数据 | [自动化测试](tests/run.sh) · [原始数据](camera-board-test/results/) · [分析工具](camera-board-test/compare-runs.py) · [验证记录](validation/) |

## 复算已有数据

以下命令均从仓库根目录执行。分析只需 Python 3.10+ 标准库，Windows 可将 `python3` 换成 `python -X utf8`。

```bash
python3 kernel/camera-board-test/compare-runs.py
python3 -B kernel/tests/test-compare-runs.py -v
(cd kernel && sha256sum -c validation/board.sha256)
```

`validation/board.sha256` 对应四个原始目录共 28 个文件。v1 的 `RUN0001/FRAMES.CSV` 只有表头，单独保留，不计入 v2 比较。内核分段的首个 256 次窗口属于预热。`compare-runs.py` 校验 CSV、返回长度、内核窗口计数和导出状态，重建三张汇总表。`summarize-camera-profile.py` 适合单独查看完整日志，包括预热窗口。

## 从固定源码构建

建议使用 Linux 或 Debian WSL 的 Linux 文件系统。使用 Git、GNU patch、Python 3.12+、Rustup 和项目锁定的 `nightly-2026-05-28`。构建还需要主机 C/C++ 工具链、pkg-config、libudev、Clang/libclang 19、U-Boot 工具、设备树编译器和带 sysroot 的 `riscv64-linux-musl-` 交叉工具链。打包用到 mtools、e2fsprogs，QEMU 测试还需要 dosfstools 和支持 `thead-c906` 的 `qemu-system-riscv64`。

```bash
cd kernel
rustup toolchain install nightly-2026-05-28 --component rust-src,clippy,rustfmt,llvm-tools-preview --target riscv64gc-unknown-none-elf
python3 scripts/prepare.py
bash tests/run.sh host
bash scripts/build.sh sd-export-jpu-v3 jpu-v3
bash scripts/lint.sh
cd ..
```

准备脚本按 SHA-256 验证 [赛事 TGOSKits](https://github.com/chenlongos/tgoskits/tree/88d98bd140358a947dc5baab2d6feb69e27b8e72)、[SG200x BSP](https://github.com/yfblock/sg200x-bsp/tree/222ae7d8ec7da98bd3b393b8528ac7310b1508ae) 和 [starry-fatfs 0.4.1-preview.2](https://crates.io/crates/starry-fatfs/0.4.1-preview.2)，严格应用三份补丁并放入四个新增 Rust 模块。源码包缓存在 `kernel/.build-tools/`，可通过 `--offline --cache <目录>` 复用。已存在的源树会逐个比对改动文件，发生差异时停止并保留本地修改。

生成的 `kernel/tgoskits-*`、`kernel/vendor/`、工具链、启动文件备份和构建产物仅保留在本地。开发时请将新模块保存在 `src/`，对上游文件的改动保存在 `patches/`。切换补丁版本前，先将有本地改动的已展开源树另存，再运行准备脚本。构建脚本优先使用 `.build-tools/riscv64-linux-musl-cross/bin/` 和 `.build-tools/usr/` 中的工具，也支持系统 PATH。

| 构建参数 | 用途 | 打包参数 |
|---|---|---|
| `sd-export` | v2 基线 | `profile-baseline` |
| `sd-export-dma-reuse` | v2 DMA 缓冲区复用 | `dma-reuse` |
| `sd-export-uvc-eoi` | v2 UVC 帧边界 | `uvc-eoi` |
| `sd-export-jpu-v3` | v3 自动测试，带 BOOT 导出 | `jpu-v3` |
| `jpu-v3` | v3 独立内核，保留分段统计，关闭 BOOT 导出 | 无需打包 |
| `sd-export-qemu` | virtio 测试内核，仅给 QEMU 使用 | 无需打包 |

板端内核输出到 `kernel/sg2002-camera-builds/starryos-<构建参数>.uimg`。脚本检查 RISC-V 架构、加载地址和入口地址 `0x80200000`。v3 两种构建均未启用 DMA 复用或 UVC 帧边界实验开关。需要保留已有结果时，设置 `CAMERA_OUTPUT_DIR` 为新的绝对目录，构建和打包使用同一变量。

## 生成无人值守测试卡

从 [ChenLongOS 0.1.0 发布页](https://github.com/chenlongos/chenlong/releases/tag/0.1.0) 获取官方底图。以下命令假设已完成上面的内核构建，且当前目录为仓库根目录。

```bash
cd kernel
curl -fL https://github.com/chenlongos/chenlong/releases/download/0.1.0/chenlongos.img -o .build-tools/chenlongos-0.1.0.img
python3 camera-board-test/make-test-image.py --autotest jpu-v3
cd ..
```

默认生成 `kernel/camera-board-test/chenlongos-camera-autotest-v3.img`。脚本检查底图 SHA-256、分区边界、启动文件与 FAT 内核回读结果，并检查 ext4。底图和整卡镜像体积较大，保留在 Git 之外。[历史产物校验值](validation/artifacts.sha256) 对应这次实验留存的文件，重建时 FIT 时间戳和文件系统元数据可能变化。

1. 备份需要保留的数据。用整卡写入工具把 `.img` 烧录到**备用 TF 卡**。写入会覆盖目标卡原有分区。
2. 断电插卡，连接摄像头并上电。测试会自行预热 256 次、正式取帧 1024 次、写盘并尝试关机，无需 SSH 或串口。若无法确认是否关机，通电满 5 分钟后再断电取卡。
3. 查看 BOOT 中最新的 `RUNxxxx`。确认版本为 `jpu-v3`、`csv_rows=1024` 并查看 `READY.TXT`。在 Windows 上可从仓库根目录执行 `python -X utf8 kernel/camera-board-test/compare-runs.py --add E:\RUN0001`，按实际盘符和编号调整。原始卡只读，重复导入会去重。
4. 每次重刷前先归档。若出现持续复位失败或花屏，保留日志后换回基线。需要恢复比赛行为时，断电换回比赛卡。自动测试脚本会接管开机流程。

## 验证范围

```bash
cd kernel
bash scripts/build.sh sd-export-qemu
bash tests/run.sh qemu
```

QEMU 使用 virtio 内核，验证启动、模拟摄像头 CSV、两次无摄像头开机的日志和 FAT 一致性。主机测试覆盖解码等待、复位未确认、再取失败、耗时累加和数据导入。两者都不能验证 SG2002 解码器的实车表现。[验证记录](validation/) 保留本轮命令输出或节选，已移除本机绝对路径。v3 的成功率、尾部延迟和画面质量以接下来同条件实车复测为准。
