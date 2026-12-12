# 2026「AI原点杯」清华大学机器人网球抓取大赛开发手册

本文件供接手这台 SG2002 赛用车的队员和开发助手使用。比赛条件来自 2026 年 12 月 11 日提供的赛事说明，板上配置来自本车原 TF 卡的只读副本 `aka00-rootfs.img`。本目录的 `DEVELOPMENT.md` 记录了早期通用 AKA-00 调研。涉及本届比赛的源码分支、底盘串口和部署方式时，以本文件列出的赛事版本和原卡实测为准。

## 第二轮上车入口

备用 TF 卡使用 `akars/target/round2/candidate/aka00-round2-test-card.img`。保留原卡，首次启动先架空车轮。完整操作、模型对拍、参数开关与实车验收见 [第二轮交接](akars/RACE-ROUND2.md)。第一轮回退快照在 `akars/target/round2/baseline/`。

## 比赛怎样判定成功

- **线上初赛**。在平整无明显障碍的地面、正常室内照明下使用赛事提供的球和桶。单球置于车正前方，水平距离 **1 m，从底盘最前端量到球心**。开始时车静止，机械臂处于规定初始姿态，夹爪为空。允许赛前启动系统、检查设备，每次测试只允许一次任务启动，此后全程自主。球成功进入指定桶才算有效，按有效用时由短到长排名。
- **取证与提交**。一个连续镜头交代初始距离和姿态，清晰拍到车、球、桶，从任务启动一直拍到球入桶，保留原速原片。可以多次测试，提交队伍最佳有效成绩和对应视频。北京时间 **2026-12-17 23:59** 截止，12 月 18 日公布晋级名单，12 月 20 日下午校内决赛。12 月 12 日下午的技术答疑适合确认目标桶位置、初始臂姿、启动动作、计时起止点和提交方式。依赛事页面及群公告更新记录。[OpenCamp 本届入口](https://opencamp.cn/AI-Genesis-Cup/camp/THUI/register)
- **线下决赛**。现行说明拟采用 **2.4 m × 2.4 m、10 球**的场地，优先比较有效投放数，完成全部 10 球的队伍再比较用时。附件是往届双场地示意，图中的桶位和球阵只供训练参考。最终布局、时限和轮次以赛前公告为准。
- **开发边界**。可调参、修改应用、模型、驱动或内核，允许使用 Linux、AI 辅助工具和开源资源，遵守相应许可证。硬件改动须经筹备组许可。正式任务启动后不得遥控、切换策略或通过外部操作辅助执行。

## 从哪个源码开始

以下提交为 2026-12-11 查询到的赛事分支头。复现实验时记录实际使用的提交号。原卡预编译程序的精确构建提交尚待核实。

- **网球抓取与投放**使用 Rust 应用 `chenlongos/akars` 的 `race` 分支，查询到 `20822289a4219abc180f47902d0ca7c0d5698614`。优先读 `akars.example.toml` 的参数说明和 `src/main.rs` 的命令入口。[赛事应用及 README](https://github.com/chenlongos/akars/tree/race)
- **系统构建、初始化和整卡打包**使用 `chenlongos/chenlong` 的 `cv1812-edu` 分支，查询到 `534c9b3194fd70bf9574fdfc413c951be8c5e6bb`。赛事提供 `0.1.0` 版 `chenlongos.img` 用于整卡部署和恢复。[系统源码](https://github.com/chenlongos/chenlong/tree/cv1812-edu) · [官方整卡镜像](https://github.com/chenlongos/chenlong/releases/download/0.1.0/chenlongos.img)
- **Starry 内核和驱动**使用 `chenlongos/tgoskits` 的 `chenlong-dev` 分支，查询到 `88d98bd140358a947dc5baab2d6feb69e27b8e72`。[赛事内核源码](https://github.com/chenlongos/tgoskits/tree/chenlong-dev)

## 原车启动和文件位置

1. TF 卡第 1 分区为 60 MiB FAT32，在这台 Windows 电脑上曾显示为 `F:`。目录中的 `fip.bin` 是早期启动固件，`boot_cmd.txt` 保存 U-Boot 加载命令，`starryos.uimg` 是 FIT 内核镜像，`aka-00-sg2002.dtb` 是设备树。这四个文件已与原卡逐一校验一致。设备树指定 `root=/dev/mmcblk0p2` 和 `console=ttyS0,115200`。
2. 第 2 分区为 100 MiB ext4，本目录的 `aka00-rootfs.img` 只包含这个分区。Windows 可用 7-Zip 打开它，选中文本文件按 F3 阅读。7-Zip 中提取出的副本适合查看和比对，要让修改上车需另行部署到测试卡。制作完整启动卡时使用整卡备份或官方 `chenlongos.img`。
3. 开机钩子 `/usr/bin/starry-run-case-tests` 指向 `/usr/bin/chenlongos-init`。在本车启用的脚本末尾，`/root/run.sh &` 启动 `/root/akars /root/yolov8n_tennis_v4.cvimodel --motor /dev/ttyS1 --arm /dev/ttyS2 $1`。运行参数来自 `/root/akars.toml`。虽然卡上还存有 `/root/AKA-00/aka-capp`，实际开机运行的是 `akars`。
4. `/run/akars.log` 的历史记录显示相机 `/dev/cvi-usb-camera0` 以 640×360 打开，底盘 ESP32 对初始化命令返回 ACK，随后出现过丢球向左搜索。此记录解释了开机自行移动的现象。初次上电排查时先架空车轮。需要静止调试时，在测试卡备份脚本后，注释 `/usr/bin/chenlongos-init` 最后的 `/root/run.sh &`。正式测试按赛事公布的方式启动一次任务。

## 调试连接与部署

- **接口**。本车底盘命令用 `/dev/ttyS1`，机械臂用 `/dev/ttyS2`。Windows 曾枚举的 `COM3` 是乐鑫 USB JTAG/串口，`COM4` 是 CH340，插线时板上可见 `ZLink V1.0.3`。两者都没有确认是主控登录口。主控控制台的设备树设置为 `ttyS0`，对照接线后可用 115200、8N1、无流控查看启动日志。COM 编号随电脑和插口变化。
- **网络**。原卡有 `/usr/bin/wifi_switch`，但实际启动脚本未启用热点。系统分区未发现 `sshd`、Dropbear 或 SFTP 服务端。现成的部署路径是离线读写 ext4。若开发中加网络调试，分别验证 Wi‑Fi 关联、IP 可达、登录和文件写入。比赛任务的执行应独立于调试电脑。
- **构建应用**。在 Linux 开发环境中按 `race` 分支 README 准备玄铁工具链和 SG200x TPU SDK。以下命令以新建源码目录为例，产物为 `target/riscv64gc-unknown-linux-musl/release/akars`。原卡包含链接配置指定的 `/lib/ld-musl-riscv64v0p7_xthead.so.1` 以及 TPU 运行库。[固定版本构建说明](https://github.com/chenlongos/akars/blob/20822289a4219abc180f47902d0ca7c0d5698614/README.md)

```sh
git clone --branch race https://github.com/chenlongos/akars.git
cd akars
git rev-parse HEAD
./scripts/setup.sh
./scripts/build.sh
```

- **离线部署和回退**。保留原卡与只读分区副本，在备份卡实验。Linux 下用 `lsblk -f` 按容量和文件系统确认测试卡的第 2 分区，挂载 ext4 后，备份其 `root/akars`、`root/akars.toml` 和准备修改的脚本。单纯调参只需替换 TOML。替换二进制时保留执行权限，脚本使用 LF 换行。完成后 `sync` 并卸载，断电插卡。回退时恢复同一批程序、配置和启动脚本。重新构建内核或重做整卡前另存整卡备份。

## 调参和验证

队员已确认，此前提到的几次空抓发生在无球、无桶的非实验场地。将这批观察标为空场背景，保留作负样本。抓取和投放成功率、停车误差、舵机等待时间都须用摆放赛事球和桶的新实验标定。原卡历史文件、队员亲眼观察和新拍的对照视频分别记录来源。

赛事 `race` 分支已检出到 `akars/`。原卡 v4 模型与仓库 `yolov8n_tennis_v4.cvimodel` 的 SHA-256 一致，两份原卡日志均报告 `Yuv420Planar` 输入。对这个格式做离线识别评估时，先统一图片和实车的模型输入布局。源码核对结果与实施顺序见 [优化计划](RACE-PLAN.md#8-本地源码核对与实施顺序)。

**先记录原车成绩。** 按 1 m 单球条件做若干次全程测试，用视频记录首次看到球、到达抓取距离、夹起、找到桶、球入桶的时刻。分段只用于诊断，正式用时按赛事口径。保留失败轮次，区分丢球、冲过球、夹空、运输掉球、找不到桶、投放未入桶。用成功率和有效轮次的中位用时选择稳定配置，用最佳有效原片提交。

下列均为本车 `/root/akars.toml` 中的原值，可作为回退参照。先用同一场地、光照和摆位复测，每轮只改一个相关参数或一组联动参数。

- **识别和接近**。需要区分识别失误和转向偏差时，先用 `race` 分支的 `akars capture` 留一帧，再用 `akars detect` 对同图复查。原车 `[chassis]` 的 `center_margin=35`，`chase_speed_far/mid/near` 依次为 `35/27/22`。车能稳定看见球但反复纠偏时，先看偏差和转向脉冲，再调整速度。
- **抓取**。原车 `[grab]` 的 `grab_area=0.39`、`grab_area_max=0.46`、`grab_confirm_ms=200`，原卡把 `grab_verify=true` 和 `grab_close_tolerance_deg=15.0` 写在 `[grab]`，赛事源码实际从 `[arm]` 读取这两个键。用夹爪确实能抓住球的位置对照画面中的球框，核对接近阈值。若能到位但夹空，用慢放视频分辨是车停偏、下探姿态有误，还是闭爪时球已滚动。
- **机械臂等待**。`[arm]` 的 `grab_move_time_ms=1000`、`grab_settle_pre_close_ms=1500`、`grab_settle_close_ms=1000`、`grab_settle_lift_ms=1200`。逐段观察舵机到位和球是否滑落，再尝试缩短对应等待。记录节省的整轮时间以及掉球次数。
- **投放和决赛连续运行**。`[bucket]` 的 `chase_bucket=true`、`bucket_color="red"`、`area_brake=0.5`、`area_deposit=0.9`。用赛事统一桶和现场光照复核桶色判定与停车距离。单球稳定后增加连续球数，记录每个有效入桶、重复搜索及失败后的自主恢复，再按决赛正式布局复测。

每轮记录可用一行：`轮次 | 源码提交/二进制哈希 | 配置差异 | 场地/光照 | 分段秒数 | 入桶数 | 有效总用时或失败原因 | 原视频文件名`。录像、日志和配置使用同一轮次编号，方便把最快有效视频对应回可复现的程序版本。

## 2026-12-11 离线候选版

现场从 `akars/RACE-HANDOFF.md` 开始。该文件记录程序哈希、六张原卡样图结果、独立构建的三轮基准、WSL 复现命令和五项实车验收。SG2002 候选程序在 `akars/target/race-handoff/akars`。目前 101 项主机测试通过，板端第一步是架空车轮并用测试卡运行单图 `detect`。原车实测入桶率及有效用时从现场连续录像建立。
