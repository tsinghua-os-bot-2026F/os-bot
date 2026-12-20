# AKA-00 / SG2002 开发入门

> 历史记录。文中的发布包、命令和路径对应当时版本。当前项目入口见[仓库主页](../../README.md)。

这个目录保存了 AKA-00 的 StarryOS 启动文件。它们能回答板子怎样启动。至于车上安装了哪一套控制软件，要看原 SD 卡的第二分区或板上运行的程序。

## 四个文件和启动顺序

```mermaid
flowchart TD
    fip["fip.bin · 早期固件、OpenSBI、U-Boot"] --> loader["U-Boot 执行 run sdboot"]
    loader --> kernel["starryos.uimg · StarryOS 内核"]
    loader --> dtb["aka-00-sg2002.dtb · 硬件描述"]
    kernel --> run["进入 StarryOS 内核，传入设备树"]
    dtb --> run
    run --> rootfs["按启动参数挂载 SD 卡第二分区"]
    rootfs --> app["Shell、运行库和机器人应用"]
```

- `fip.bin`（395,264 字节）负责内核启动前的初始化和引导。本地文件能识别出 FSBL 和 OpenSBI，解压其中的载荷可以读到 `U-Boot 2021.10-g3f7e45c3-dirty` 以及默认环境 `bootcmd=run sdboot`。
- `boot_cmd.txt`（116 字节）保存一条名为 `ax_boot` 的 U-Boot 环境变量。其命令与本地固件内置的 `sdboot` 相同，依次将内核文件载入 `0x82200000`、设备树载入 `0x84000000`，再用 `bootm` 启动。要确认实物采用哪个变量，可在 U-Boot 提示符执行 `printenv bootcmd sdboot ax_boot`；编辑文本本身并不能保证改变启动行为。
- `starryos.uimg`（13,259,312 字节）是 U-Boot FIT 格式，描述为 `StarryOS for AKA-00-SG2002`。它包含一个未压缩的 RISC-V 内核，执行入口为 `0x80200000`。实算内核载荷的 SHA-256 与 FIT 记录一致。
- `aka-00-sg2002.dtb`（24,704 字节）是设备树，记录处理器、内存、串口和其他外设。根节点的型号写着 `LicheeRv Nano`，兼容标识为 `cvitek,cv181x`。启动参数指定 `console=ttyS0,115200` 和 `root=/dev/mmcblk0p2`。

SG2002 指南的分区布局是第一分区 FAT 放启动文件，第二分区 ext4 放根文件系统，也就是 `/bin`、`/lib` 和板上应用所在的位置。如果这四个文件是从 Windows 可见的 SD 卡盘符拷出来的，请保留原卡，先用 Linux 的 `lsblk -f` 查看分区。要做一张空白新卡，需要同板型的整卡镜像，或自己准备分区和配套 rootfs。本地 `fip.bin` 的 SHA-1 为 `2db2aa9ee7c293503ec9b2325aa662841a0f2bcb`，其大小与上游列出的两个样本均不同。调试时优先保留已经在这块板上启动过的固件。[TGOSKits 指南 §4.3](https://rcore-os.cn/tgoskits/docs/runtime/proj4/getting-started)

## 先确认车上运行的应用

本项目当前的离线镜像使用 `akars`，上电待机。启动、停止和读写卡步骤见[刷卡说明](../刷卡说明.md)。以下识别方法适用于核对原厂镜像。

用原卡开机，通过调试串口连接（Windows 选对应 COM 口，115200、8N1、无流控）。先记录 U-Boot 和 StarryOS 的启动输出。进入板上的 shell 后执行以下只读命令。如果应用未加入 PATH，还可从进程列表或实际安装目录确认它的名字。

```sh
ps
command -v akars
command -v aka-capp
ls /dev/ttyS* /dev/cvi-usb-camera0
ls /lib/ld-musl*
```

- **看到 `akars`**，走 SG2002 + StarryOS 的 Rust 应用路线。`src/main.rs` 处理命令，`capture` 拍照，`detect` 对图片做模型推理。要改发现目标以后的行为，可以从 `run_tennis_hunter` 跟到摄像头、模型、底盘和机械臂的调用。源码中默认底盘 `/dev/ttyS3`、机械臂 `/dev/ttyS2`，按实物接线核对。[akars 应用源码](https://github.com/BattiestStone4/akars) · [程序入口](https://github.com/BattiestStone4/akars/blob/master/src/main.rs)
- **看到 `aka-capp`**，走辰龙官方应用路线。改抓取步骤从 `cpp/board/demo/*.lua` 开始，改外设配置看 `cpp/board/config.toml`，改网页看 `frontend/src/`，改硬件协议看 `cpp/csrc/src/`。官方打包命令是 `make -C cpp ota`，产物是 `cpp/dist/aka-00-server`。文档里的热点、Web API 和安装器属于这套服务。[辰龙源码](https://github.com/chenlongos/AKA-00) · [目录说明](https://chenlongos.com/AKA-00/06-development/structure.html) · [部署说明](https://chenlongos.com/AKA-00/02-quickstart.html)

## 在电脑上开始写应用

对这份 StarryOS 镜像，最短的入门练习是在开发机上跑 `akars` 的模拟设备模式。下面是 Linux shell 命令，在 Windows 上可用装好 Git、Rust 和本机 C 链接器的 WSL2 Ubuntu。浏览器访问 `http://127.0.0.1:8080`，打开控制页面即完成第一次验证。`--mock` 让控制服务使用模拟设备，真实外设留到上板验证。[akars 命令行实现](https://github.com/BattiestStone4/akars/blob/master/src/main.rs)

```bash
git clone https://github.com/BattiestStone4/akars.git
cd akars
cargo run --locked --bin akars -- serve --mock --listen 127.0.0.1:8080
```

**第一次上板验证**可以只做拍照。若板上已有 `akars`，且插好的 USB 摄像头已出现 `/dev/cvi-usb-camera0`，在板上执行以下命令。把非空的 JPEG 文件取回并打开，检查画面。这一步可以单独验证应用、摄像头驱动和实际取图。[capture 实现](https://github.com/BattiestStone4/akars/blob/master/src/main.rs)

```sh
akars capture --out /tmp/first.jpg
ls -l /tmp/first.jpg
```

**部署自己的修改**时，先在 Linux 开发机上进入 `akars` 仓库，运行 `./scripts/setup.sh` 准备工具链，再运行 `./scripts/build.sh`。要用板载 TPU 做识别，构建时改用 `AKARS_LINK_SG2002=1 ./scripts/build.sh`，并在板上准备匹配的推理运行库。目标程序位于 `target/riscv64gc-unknown-linux-musl/release/akars`。用读卡器离线部署，具体步骤见[刷卡说明](../刷卡说明.md)。[构建脚本](https://github.com/BattiestStone4/akars/blob/master/scripts/build.sh) · [TPU 链接开关](https://github.com/BattiestStone4/akars/blob/master/build.rs)

若程序文件存在且有执行权限，启动仍报 `not found`，在开发机上用 `readelf -l <程序路径>` 查看解释器，在板上与 `ls /lib/ld-musl*` 对照。`akars` 的配置指定 `/lib/ld-musl-riscv64v0p7_xthead.so.1`，部分 StarryOS rootfs 提供的名称为 `/lib/ld-musl-riscv64.so.1`。按实物 rootfs 配置交叉链接器。[akars 链接配置](https://github.com/BattiestStone4/akars/blob/master/.cargo/config.toml) · [TGOSKits 指南 §3.2](https://rcore-os.cn/tgoskits/docs/runtime/proj4/getting-started)

## 开发操作系统或驱动

需要改内核、系统调用或板级驱动时，从 `rcore-os/tgoskits` 开始。StarryOS 在 `os/StarryOS/`，板级资源在 `os/StarryOS/configs/board/`。在项目提供的 Linux 开发容器或按指南配好工具链的环境里，从源码仓库根目录执行以下命令。[TGOSKits 源码](https://github.com/rcore-os/tgoskits) · [环境和板卡构建指南](https://rcore-os.cn/tgoskits/docs/runtime/proj4/getting-started)

```bash
cargo xtask starry build --preset aka-00-sg2002
mkimage -l target/riscv64gc-unknown-none-elf/release/starryos.uimg
```

在原卡的备份卡上试新内核，使用串口确认系统能进入 shell。若目标是逐字节复现现有镜像，还需要向提供方取得当时的 StarryOS 源码提交、构建配置和配套根文件系统。本文核验了本地四个文件及上游源码，实车启动和外设运行需要在对应硬件上验证。
