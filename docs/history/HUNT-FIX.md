# 追球、抓取与投桶复测（2026-12-12）

> 历史记录。文中的发布包、命令和路径对应当时版本。当前项目入口见[仓库主页](../../README.md)。

> 旧整卡、分区镜像和校验清单已归档到 `E:\OSBACKUP\history\akars\target\round4\hunt-fix`。下文的 `../card-backups` 现位于 `E:\OSBACKUP\card-backups`。

## 上车入口

2026-12-13 的离线卡上电待机。通过调试串口执行 `sh /root/run.sh` 可启动任务。下文另列的历史整卡镜像会在上电后自动运动。请先架空并固定车身，留空机械臂和车轮活动范围，准备断电。

- 用 `02-OS到卡.cmd` 选 `1` 可按本地源码和 `profiles/01-safe-baseline.toml` 构建待机版。选 `2` 则使用本地镜像和编辑副本，保留本地启动方式。写入前如有更新的实车日志，先用 `01-卡到OS.cmd` 输入 `READ` 并确认 Windows 授权。具体步骤见[刷卡说明](../刷卡说明.md)。
- 另一个入口是整卡镜像 `target/round4/hunt-fix/aka00-round4-test-card.img`，SHA-256 `971028afe182363735bd1a47bead55c630cc1dd1babeaad14446714d59dbc2ee`。整卡写入会覆盖目标卡。不要把 ext4 分区镜像当整卡，也不要把程序放进 BOOT。
- 本次验证的 RISC-V 程序 SHA-256 `c3749b3c8cad3682f2065889b7822a1f0ac08d92ada17b7f3a9cf5e8b5a7ebca`。启动首行应有 `[boot] hunt-fix`，随后有 `far=62 near=27 sweep_ms=6500 grab=0.300..0.460 aim=35 width_range=true blind_turns=0 bucket=true`。旧版是 `motion-fix`。默认保持 v4 模型、同步取帧、同步推理、原车舵机角度及电机总限幅，编码器里程计关闭。

## 日志来源和故障

本次读到的 BOOT 五个文件在 `../card-backups/20261212-210228-777/boot-live/`，与 20:52 的备份逐字节相同。本次 Windows 物理盘授权取消，不能证明卡上 ext4 此后未变。`../aka00-rootfs.img`、`../card-root` 和 `../card-logs/akars-boot.log` 由 `../card-backups/20261212-205218-078/before.img` 离线导出；同目录 `Backup.log` 记录原始校验，`local-before` 保留旧电脑文件，ext4 日志只在副本回放。`../card-backups/20261212-212816-058/` 是程序构建验证，未重新读卡。

备份中 `akars-boot.log` 共 39 行。底盘初始化和配置均收到 ACK，首次推理识别 1 个目标，稳定约 22 FPS，中间有一次相机 I/O 错误后恢复。第 38 行球底裁切时面积滑动平均值为 0.323，程序后退；第 39 行后退后面积中位数 0.314，程序返回追球。旧配置要求 0.39 才抓，裁切时不允许用球宽测距。这段记录未进入夹爪验证或找桶，不能据此判定舵机或红桶识别损坏。`root_log-crawl1.txt` 是旧资料，不能当成本次运行。

## 行为与现场判定

1. 无球先等 8 帧，再朝目标最后出现的一侧持续转动。旧策略约 30 帧即反向；新版按时间扫描，无编码器时 6.5 秒是换位计时，不等于实测转过 360°。连续无球最多两次短移，每次目标 300 ms，随后持续原地搜寻。没有避障，落地只能用空旷平地。将 `explore_drive_ms` 设为 `0` 可关闭直行换位。
2. 远处用连续差速接近，目标偏出画面中心四分之一帧宽时先转向。按球框大小平滑减速并提前制动。左右完整、形状可信的轻度裁切球用宽度补偿面积。过近首帧刹车，连续两帧才退，最多三段，仍过近时停车等有效测距。后退后重新确认目标居中。每段后退是 120 ms。
3. 近球确认后依次检查 `[grab] confirmed`、`lowering`、`closing claw`、`lifting`、`[arm]`。当前 P0/P1 使用画面 x=384 的视觉目标，`grab_offset_px=64`，不再盲转两次。有效静态框宽为 296、308、320，运行面积带为 `0.38..0.43`。用侧面录像核对落爪位置，停得过远再小幅提高面积门槛。不要通过关闭 `grab_verify` 强行找桶。
4. 已持球才找红桶。全开、空合、无有效位置应答都会回追。找桶看 `[bucket] ... -> approach`、`-> brake`、`released ball`、`backed off`。释放指令后留足 1000 ms 等待张爪，实际入桶仍须录像确认。先验证轮向和制动，再在 1 m 单球条件下试跑。
5. 本次启动日志在 `/root/akars-boot.log`，上次在 `/root/akars-boot.prev.log`。服务每 5 秒请求刷盘。拔卡前停服务并执行 `sync`，正常关机；重新读卡后优先看 `../card-logs/akars-boot.log`。

## 离线验收

`cargo +stable test --locked` 通过 189 项；`cargo +stable clippy --locked --all-targets --no-deps` 和改动的三个 Rust 文件格式检查通过。镜像通过 `e2fsck -fn`、程序及配置回读、`sha256sum -c SHA256SUMS`。同步工具只调用了本地构建阶段，生成的程序摘要相同。

`target/round4/hunt-check/` 中的 9 个 QEMU C906 场景用模拟画面、模型输出和串口，非实车录像回放。`old-loop.log` 重现旧程序后退再接近，`pick-deposit.log` 记录新程序降臂、闭爪、抬起、验证持球、靠近红桶、停稳释放及后退。居中远球双轮 PWM 从 24 到 35，不代表实测车速变化比例。另测 `recheck`、`empty-claw`、`stuck-open`、`no-feedback`、`no-ball`、`too-close`、`failed-forward`。未实测车速、抓取成功率、桶位或入桶率。
