# 初始化后静止：修复与实车复测（2026-12-12）

> 历史记录。文中的发布包、命令和路径对应当时版本。当前项目入口见[仓库主页](../../README.md)。

> 旧整卡、分区镜像和校验清单已归档到 `E:\OSBACKUP\history\akars\target\round4\motion-fix`。下文保留原构建路径。

本文记录旧版 `motion-fix`。能行驶但球前反复进退、无球左右摆动时，使用后续的 [hunt-fix 版本及复测说明](HUNT-FIX.md)。

## 使用哪个镜像

使用 `target/round4/motion-fix/aka00-round4-test-card.img` 在独立测试卡上做整卡写入。不要把文件复制到 FAT 分区，也不要把 `aka00-round4-p2.ext4` 或上级目录的 `aka00-rootfs.img` 当整卡镜像。原卡、原始快照、旧 `candidate` 和 `workstream-c/out` 均保留。整卡写入会覆盖目标卡。

- 本次整卡 SHA-256：`786acf879b80785bdbd8267b79eaf0a263b22667480f49054d105b389a1321fd`。同目录 `SHA256SUMS` 记录各构件。重新打包时 ext4、FAT 时间戳可能改变镜像摘要。
- 内核沿用卡中 Phase0，保留设备树、引导配置和 `fip.bin`。默认模型为 `yolov8n_tennis_v4.cvimodel`。同步取帧、同步推理，关闭 mmap，保留原车电机、舵机、抓球及红桶参数。竞速档仍可单独测试异步路径。

## 原因与证据

卡上 `/run/akars.log` 和 `/root/log-crawl1.txt` 各自与原厂镜像提取件逐字节一致。原启动钩子直接运行 `/root/run.sh &`，没有把这次运行的输出重定向到文件；卡上另存的服务脚本未被调用，且脚本头指向不存在的 `/bin/ash`。旧文件里的 ACK、相机错误和运动记录不能作为本次实车数据。

实际卡上程序与 `workstream-c/out/app/akars` 哈希一致，配置启用 `async_tpu` 和 `latest_frame`。卡内 `/lib/libcviruntime.so` 的 SHA-256 为 `1f4751d347594dee59977c77c590f394be0bde185b86c9dbe3c254090c436348`。检查这一个版本的 RISC-V 代码：

- `CVI_NN_Forward` 在 `0x2d1ac` 将布尔成功转换成返回码 0。`CVI_NN_ForwardAsync` 在 `0x2d1d4` 返回 0，表示提交完成。
- 工作线程在 `0x2e30e` 直接保存 `Program::forward` 的布尔值，`Program::forwardWait` 在 `0x26560` 原样返回。这里 **1 才是成功，0 是失败**。其他运行库版本要重新确认，打包已校验该库的摘要。
- 旧程序把成功的 1 当错误，每帧都刹车并跳过目标处理，连无球计数都不增长，无法进入搜球和抓球。找桶在确认持球之后才启动。修复版只接受正确返回值，真失败仍制动。没有把错误帧当成空场，也没有提高 PWM 或跳过抓球校验。

## 已做的验证

主机测试 184 项通过。用 QEMU C906 执行卡中旧程序和新 RISC-V 发布程序，使用卡内 CVI 库的提交、工作线程和等待逻辑；模拟摄像头、张量、模型计算、串口和舵机反馈，模拟器使用工具链的非向量 libc。11 个场景及结果见 `target/round4/motion-check/replay.log`。该文件是仿真记录，不是实车日志。

旧程序在成功推理的无球回放中报 `CVI_NN_ForwardWait failed: 1`，发出 32 条单轮制动指令，未发车速。同样输入和配置换成修复版，前 8 帧停车，第 9 帧左右轮 PWM 为 `+22/-22`；同步基线也通过。模拟居中远球为 `+24/+24`；近球、持球反馈和红色画面依次触发找桶、靠近、释放、退回追球。同步或异步计算失败时均只制动。初始化无 ACK 时三次超时退出。自检覆盖异步成功、预热失败、必需的夹爪应答缺失。未测实车扭矩、识别率、用时及真实投放效果。

## 首次上电与取证

1. **通电前架空车轮、固定车身、清空机械臂活动范围，准备断电。** 新镜像自动启动。先让镜头对准无球空场，再给出居中目标，核对轮向。未确认方向、制动及夹爪反馈前不要落地。
2. 串口控制台检查服务和本次日志。先停服务并确认已停，才可独占设备做自检。若进程仍在，勿再开第二份程序。不要同时运行 `hunt`、`serve`、`capture` 或 `selfcheck`。

```sh
/etc/init.d/chenlongos-akars status
tail -n 80 /root/akars-boot.log
/etc/init.d/chenlongos-akars stop
/etc/init.d/chenlongos-akars status
```

3. 确认 `stopped`、车轮已停后运行下面的静态自检，不加 `--move-cal`。确认 `RESULT` 后执行 `sync`。若要复核竞速档，仍保持架空和服务停止，单独运行 `/root/akars selfcheck /root/tennis384-raw.cvimodel --config /root/profiles/02-prelim-fast.toml --frames 20`，检查 `async_tpu=true` 和推理结果。

```sh
/root/akars selfcheck /root/active.cvimodel --frames 20 > /root/akars-selfcheck.log 2>&1
cat /root/akars-selfcheck.log
sync
```

4. 本次启动记录在 `/root/akars-boot.log`，上次在 `/root/akars-boot.prev.log`。优先取这两个普通文件和自检日志，别只提取 `/run/akars.log` 软链。启动后约 5 秒、15 秒会请求刷盘；拔卡前仍需停服务、`sync` 并正常关机。每次启动服务都会轮换日志，故障后不要反复重启。

## 怎样定位剩余问题

- 开头没有 `[boot] motion-fix`：先查是否刷对整卡及启动钩子。服务和 `/root/run.sh` 现在均经 `/bin/sh` 启动同一控制器。
- `CMD_INIT: timeout`：底盘未确认初始化，检查底盘供电、`ttyS1`、引脚复用和接线。不要强制绕过握手。
- 有 `waiting for first frame` 没有 `first frame`：查相机取帧；有帧却没有 `first inference OK`：查模型、TPU 和错误码。`braking: frame age` 表示后台采集帧过期。
- `first drive sent` 只证明串口写入成功。若轮子未转，检查底盘供电、驱动器、接线及编码器反馈，不能凭这行断言车轮已转。
- 有追球但没有 `ball held -> searching for bucket`：查夹爪位置、`ttyS2` 的 PRAD 应答和是否空抓。已持球仍未靠近桶，再查红桶颜色、视野和光照。

## 重新构建

在 `akars` 目录的 Linux/WSL 环境中准备仓库要求的工具链、SDK、模型与 `mtools`、`e2fsprogs`。`AKARS_TOOLCHAIN_DIR` 指向已解压的玄铁工具链。使用独立输出目录，避免覆盖历史构件。

```sh
export AKARS_OUTPUT_DIR="$PWD/target/round4/motion-fix"
export AKARS_BOOT_DIR="$(dirname "$PWD")"
bash scripts/race-cross.sh
bash scripts/round4-rootfs.sh
python3 scripts/round4-card.py
(cd "$AKARS_OUTPUT_DIR" && sha256sum -c SHA256SUMS)
```
