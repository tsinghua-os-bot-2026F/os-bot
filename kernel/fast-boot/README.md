# AKA-00 自动抓球启动优化（D 版）

这组增量补丁保留仓库默认构建方式。第一项可独立应用于本仓库准备的 StarryOS 内核。后两项用于已经具有 C 版预装模型、启动计时和有线服务的 R4 环境。整卡、车端密钥、控制程序、模型和测试产物均留在本地。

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
