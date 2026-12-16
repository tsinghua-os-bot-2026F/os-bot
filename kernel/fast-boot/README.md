# AKA-00 自动抓球启动优化（D 到 G 版）

这组增量补丁保留仓库默认构建方式。01 到 03 是 D 版：第一项可独立应用于本仓库准备的 StarryOS 内核，后两项用于已经具有 C 版预装模型、启动计时和有线服务的 R4 环境。04 到 11 把 D 版依次推进到 E、F、G 版，见文末。整卡、车端密钥、控制程序、模型和测试产物均留在本地。

## 实车结果

2026-12-15 使用同一台车，架空车轮。C 列取两次冷启动的均值，D 列为一次冷启动。前三行从板端单调时钟零点计时，最后两行为区间耗时。

| 指标 | C（秒） | D（秒） | 缩短（秒） |
| --- | ---: | ---: | ---: |
| 进入抓球程序 main | 16.841 | 10.963 | 5.878 |
| 设备就绪 | 19.149 | 13.184 | 5.965 |
| 首条非零轮速命令写出 | 21.444 | 15.253 | 6.191 |
| 开始装载程序到进入 main | 8.398 | 2.408 | 5.990 |
| 其中内核装载程序和解释器 | 6.429 | 0.627 | 5.802 |

C 两次启动分别发出转向、后退命令，D 发出转向命令。只比较转向时，首条命令从 21.598 秒提前至 15.253 秒。机械臂下降和车轮实际起转时间需要额外观察。结果包含预装和加载器两项改动，单次 D 数据不能用于归因各自的贡献。

## 独立使用加载器优化

在 Linux 的项目根目录执行，先按[内核文档](../README.md)准备依赖。在干净的源码副本执行一次。

~~~sh
set -eu
python3 kernel/scripts/prepare.py
src=kernel/tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72
git -C "$src" apply --check "$PWD/kernel/fast-boot/01-elf-loader.patch"
git -C "$src" apply "$PWD/kernel/fast-boot/01-elf-loader.patch"
bash kernel/scripts/build.sh jpu-v3-r3
~~~

带 PT_INTERP 的程序和解释器由用户态动态链接器重定位。内核保留段预填充，静态 PIE 仍走内核重定位。读取动态表使用定长切片，避免向已初始化的 Vec 追加数据。重定位和符号记录使用两个独立缓冲区，每批至多 128 条，遇到短读或越界即报错。

## 从 C 版生成 D 版

另取干净的 C 版展开源码和根文件系统副本。下面的 KERNEL 指向 C 版 kernel 目录，ROOTFS 指向解包的根文件系统。先核对控制程序与模型，避免混用不同固件的载荷。

~~~sh
set -eu
patches="$PWD/kernel/fast-boot"
src="$KERNEL/tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72"
(
    cd "$ROOTFS/root" || exit 1
    sha256sum -c <<'SUM'
637df8f5c82172bccd3ea55cade1e1b2a91476dd0ca82a08c7d336b79a63288f  akars
72d72d2586756f722a69a9e5cecc1586507153acb1c57f906c937328ae418d0d  yolov8n_tennis_v4.cvimodel
SUM
) || exit 1
git -C "$src" apply "$patches/01-elf-loader.patch" || exit 1
git -C "$src" apply "$patches/02-preload-app.patch" || exit 1
install -m 600 "$ROOTFS/root/akars" "$src/os/StarryOS/kernel/src/akars-637df8f5.bin"
install -m 600 "$ROOTFS/root/yolov8n_tennis_v4.cvimodel" "$src/os/StarryOS/kernel/src/tennis-v4-lab.cvimodel"
bash "$KERNEL/scripts/build.sh" jpu-v3-r4 || exit 1
git -C "$ROOTFS" apply "$patches/03-auto-start.patch"
~~~

更新启动分区的 starryos.uimg 时同时更新根分区中两份启动脚本，保留执行权限。D 版 FIT 增加约 2.23 MiB。内核预装成功且文件大小符合预期才选用内存程序。替换控制程序时先创建 /root/disable-ram-app，尤其注意同大小的文件无法凭大小区分。程序故障退出后不会自动再启动一个控制进程。

**自动抓球卡上电后可能立即运动。** 首次上电请架空车轮、避开机械臂。保留 /root/disable-hunt 可让系统开机待机。

## E、F、G 版

2026-12-15，在同一台车上依次验证。每一版只改前一版没有解决的一段。

- **E（04 到 06）**。冷启动时镜头前没有网球，控制程序收到第一个通过时效检查的空画面就原地转向搜索，不再等满 8 帧；选中过一次球之后这个加速不再启用，丢球后仍然等 8 帧。启动脚本改为读一次 `/proc/aka00_boot` 来核对预装文件，不再启动 `ls` 进程；服务脚本在原 shell 里执行，省去一次重新加载。
- **F（07）**。有线服务等控制程序拿到第一帧之后再启动，它的网络状态报告不再和控制程序的动态库加载撞在一起。相机一直不出帧时 40 秒后启动，控制程序退出或启动出错时立即启动。
- **G（08 到 11）**。模型打开之后、主线程还在等相机的那段时间里，用一块全零缓冲先跑一次前向。冷启动的第一次前向要 250 到 300 毫秒，原来落在第一帧上，结果超过新鲜期限被判为过期帧，制动一次才用下一帧开车；预热之后第一次真实前向约 60 毫秒。控制程序带 `AKARS_DETACH` 时自己调用 `setsid` 脱离启动它的会话，启动脚本少两次 exec。日志和 PID 文件写在内存里，卡上的副本由后台循环每 5 秒写一次。

### 实车结果

同一台车，架空车轮，镜头前没有网球。首条非零轮速命令写出的时刻，从板端单调时钟零点计时，单位秒；斜杠前后是两次冷启动。

| D | E | F |
| ---: | ---: | ---: |
| 15.253 | 13.315 / 13.395 | 13.433 / 13.498 |

G 版在 2026-12-16 实测启动 12.31 秒。F 版两次启动里，服务脚本从进入到拉起程序是 0.95 和 1.25 秒，拉起程序到内核开始 exec 是 0.50 秒，首帧到首次推理完成是 0.31 和 0.26 秒；G 版针对的正是这三段。各版完整的打点和场景记录在本地交付目录里。

H 版试过把内核节拍改为 1000 Hz、轮转时间片改为 1 毫秒，想缩短编码器读取的等待。实车启动反而变慢到约 18 秒，已经回退到 G 版。`workstream-c/patches/encoder-scheduling.patch` 是同样的设置，不要和这一组补丁一起用。

### 从 D 版生成 G 版

下面接着“从 C 版生成 D 版”的状态：`src` 是已经套用 01 到 03 的内核源码，`ROOTFS` 是已经套用 03 的根文件系统，`AKARS` 是控制程序源码。控制程序用自己的 `scripts/build.sh` 构建，`AKARS_TPU_SDK_DIR` 和 `AKARS_TOOLCHAIN_DIR` 指向 TPU SDK 和玄铁工具链。

~~~sh
set -eu
patches="$PWD/kernel/fast-boot"
src="$KERNEL/tgoskits-88d98bd140358a947dc5baab2d6feb69e27b8e72"
git -C "$AKARS" apply "$patches/04-e-fast-search.patch" || exit 1
git -C "$AKARS" apply "$patches/08-g-controller.patch" || exit 1
(
    cd "$AKARS" || exit 1
    CARGO_TARGET_DIR="$PWD/target-ctl" bash scripts/build.sh
) || exit 1
# sha256 应为 de347f529d85388b7d1dbd1c64982661c44708f6921f0f989820999442653882
install -m 600 "$AKARS/target-ctl/riscv64gc-unknown-linux-musl/release/akars" "$src/os/StarryOS/kernel/src/akars-de347f52.bin"
git -C "$src" apply "$patches/05-e-kernel-preload.patch" || exit 1
git -C "$src" apply "$patches/09-g-kernel-app-embed.patch" || exit 1
git -C "$ROOTFS" apply "$patches/06-e-boot-scripts.patch" || exit 1
git -C "$ROOTFS" apply "$patches/07-f-late-wired-init.patch" || exit 1
git -C "$ROOTFS" apply "$patches/10-g-init-hook.patch" "$patches/11-g-service-script.patch" || exit 1
bash "$KERNEL/scripts/build.sh" jpu-v3-r4 || exit 1
~~~

更新启动分区的 starryos.uimg 时同时更新根分区里的 `/usr/bin/chenlongos-init` 和 `/etc/init.d/chenlongos-akars`，保留执行权限。镜像里的 `/root/akars` 应与内核内嵌的副本是同一个文件，启动脚本靠文件大小核对。只做到 E 或 F 时，内嵌文件名和两处路径用 `0dce59af`，F 版的内核和控制程序与 E 版相同。

### 基线

- 内核补丁 05、09 依次套在已含 01 到 03 的源码上，F 版没有改内核。09 同时改了 `entry.rs` 和 `mm/loader.rs`、`syscall/task/execve.rs` 里的路径列表，漏掉后两处时启动打点不会出现。
- 根文件系统补丁 06、07、10、11 依次套在已含 03 的根文件系统上。
- 控制程序补丁 04、08 基于 2026-12-14 的 `akars` 源码快照，早于之后对 `akars` 的重构，不能直接套在当前 `main` 的 `akars` 上。镜像里的控制程序 `de347f52` 由这份快照加这两个补丁构建。要在当前的 `akars` 上得到同样的行为，需要移植两处改动：`has_seen_ball`（空场首帧立即搜索）和 TPU 预热。
- 2026-12-16 核对：04 到 11 逐个套用到前一版的文件上，结果与各版的工作区逐字节一致。
