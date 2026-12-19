# AKA-00 直线行走最小镜像

> **排查跑偏请使用[单次直行测试版](once/README.md)**，镜像在 `delivery/aka00-straight/aka00-straight-3s.img`，前进约 3 秒后制动，轮程记录保存在 BOOT。下文的旧版会一直行驶。

产物：`straight-image/out/aka00-straight.img`（整卡镜像，171,966,464 字节）。

这个镜像只做一件事：**开机后让两个轮子以完全相同的 PWM 持续前进**。没有视觉、TPU、机械臂、网络、抓取或避障逻辑。

## 行为

启动链沿用原厂 rootfs：

```text
/usr/bin/starry-run-case-tests
  -> /etc/init.d/starry-pinmux   (pinmux_tool 把 UART1 路由到 /dev/ttyS1)
  -> /etc/init.d/starry-sync
  -> /etc/init.d/starry-akars    (改为启动 /root/straight)
```

`/root/straight` 是静态 RISC-V 程序，启动后：

1. 打开 `/dev/ttyS1`，115200 8N1；
2. 发送 `CMD_INIT`，等 ACK（最多 3 次）；
3. 发送 `CMD_CONFIG`（`ppr=4680`、`pwm_freq=20000`）；
4. 每 100 ms 给左右轮各发一帧 `CMD_SET_SPEED`，两轮 PWM 完全相同。

当前参数（写在 `straight.c` 顶部）：

| 参数 | 值 | 说明 |
|---|---:|---|
| `SPEED` | 30 | 两轮相同的目标速度（1–100） |
| `SPEED_SCALE` | 65 | 与原卡 `/root/akars.toml` 一致的 PWM 缩放 |
| `MIN_SPEED` | 20 | 死区映射下限 |
| 实际 PWM | 27 | `map_deadzone(30,20)=43`，`43*65/100=27` |
| `PPR` | 4680 | 编码器每转脉冲数 |
| `PWM_FREQ` | 20000 | PWM 频率 |

`straight` 也接受一个可选参数：`/root/straight 20` 会用速度 20 运行。想永久改速度，改 `straight.c` 的 `SPEED` 后重新运行 `build.sh`，或直接改卡上的 `/etc/init.d/starry-akars`。

## 安全

- **上电就会走。** 第一次测试必须把驱动轮架空，或把车架在稳固支架上。
- 镜像没有避障、没有停车线、没有遥控。运行时保持电源开关可随手切断。
- 不要在有台阶、桌边、人员或线缆缠绕风险的地面直接上电。
- 两轮参数相同不等于轨迹绝对笔直；地面摩擦、轮径和机械差异仍可能导致跑偏。需要纠偏时要另加编码器/IMU 闭环，这个镜像不做。

## 刷写

用 balenaEtcher、Win32DiskImager 或 Linux `dd` 把 **整卡镜像** 写到 TF 卡（不是写到某个分区）：

```bash
# Linux 示例，先确认 /dev/sdX 是 TF 卡，不要写错磁盘
sudo dd if=aka00-straight.img of=/dev/sdX bs=4M conv=fsync status=progress
```

写前核对 `aka00-straight.img.sha256`：

```text
61637dcca1f3729533cc88c8a1e629f2fca0291a71c97f2d1bbfdd2ccd594a06  aka00-straight.img
```

写完后把卡插回小车，串口（115200 8N1）登录后执行 `cat /run/straight.log`；程序打印 `pwm_left=27 pwm_right=27` 表示已按两轮同参数下发。

## 构建与校验

构建脚本在 WSL Debian 中运行（依赖 `debugfs`、`e2fsck`、RISC-V musl 交叉编译器）：

```bash
# 从仓库根目录运行
wsl -d Debian --exec bash straight-image/build.sh
wsl -d Debian --exec bash straight-image/verify.sh
```

`build.sh` 会：

- 从 `kernel/chenlongos-original-0.1.0.img` 提取 100 MiB ext4 rootfs；
- 删除原来的 `/root/akars`、`/root/akars.toml` 和 v4 模型；
- 用新的 `/etc/init.d/starry-akars` 启动 `/root/straight`；
- 把 rootfs 写回整卡镜像，保留原本的 MBR、BOOT 分区和磁盘尾部；
- 输出 SHA-256。

`verify.sh` 会检查分区边界、BOOT/尾部未变、rootfs 可读、`/root/straight` 可执行且与编译产物一致、原 `akars` 已移除。
