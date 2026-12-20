# AKARS Round 6 空间记忆与自主选球、选桶

> 历史记录。文中的发布包、命令和路径对应当时版本。当前项目入口见[仓库主页](../../README.md)。

2026 年 12 月 15 日的两个候选档、标定依据、板测结果与有线复测步骤见 [单球 P0 与多球 P1](../../akars/RACE-P0-P1.md)。

## 先看运行方式

`map-check` 仅检查一个配置。`map-observe` 读取摄像头、TPU 和左右轮编码器，只发送编码器查询，不初始化电机，不创建机械臂对象，不下发运动指令。在空闲设备上执行，避免与另一个 `akars`、相机采集或串口程序抢占同一设备。

**`hunt` 会驱动车轮和机械臂。** 使用 `04-map-observe.toml` 启动 `hunt` 时，原控制器仍会行驶，地图只记录它自己的选择。要让车保持静止请使用 `map-observe`。`hunt` 沿用原来的持续运行方式，`--frames` 仅对 `map-observe` 等采样命令限制帧数。

- `01-safe-baseline.toml` 和既有比赛档案保留原参数，默认禁用新地图。
- `04-map-observe.toml` 沿用 01 的控制参数。可使用未标定的配置测试数据链路和确认检测框，距离和朝向仅供诊断。
- `05-map-smart.toml` 保留文件名，新版启用 `world_map.assist_only = true`。`map-check` 应显示 `observe_only=false calibrated=false smart_ready=false assist_ready=true`。`assist_ready` 表示可以使用地图辅助。`smart_ready` 对应独立的完整地图控制，仍需相机和轮系通过独立标定并开启抓取反馈。两项标定即使日后完成，保留 `assist_only = true` 仍只会运行辅助模式。
- 这版 `hunt` 遇到配置缺失、解析失败、未知字段或地图参数越界会拒绝启动。运行时明确传 `--config`，保留原始配置以便恢复。
- 两个档案通过 `localization.enabled` 和 `world_map.enabled` 启动独立里程计。05 保持 `chassis.use_encoder_odom = false`，以免旧速度闭环或里程触发的动作介入。

## 05 地图辅助

- 地图按轮轴中点的运动更新已见球和桶的距离、方位。空爪选最近的有效球，持球选最近的有效桶。切换需要连续 3 帧至少 20% 的优势且超过估计误差，近场锁定。没有可用记忆时由 AKARS 自行视觉搜索。
- 目标在视野外时按最短转角决定方向，一次粗转期间保持该方向。搜索速度设为 63，粗转起步低角速度时最多 150 ms 提到 85，预计剩余 30° 内降至 47。计入 110 ms 刹车提前量，剩余约 15° 或转过目标时停车等画面。停稳等候 180 ms 仍看不到，或粗转达 3.8 秒，就放弃该次记忆引导并重新选目标。地图不按估计距离前进，不执行盲移或全周扫描。
- 当前帧看见选中目标就交给 AKARS 做对中、接近和刹车。抓球沿用画面占比 0.30 至 0.46 和对中确认，运输每 450 ms 复查持球。投放沿用红桶视觉确认和 0.90 占比。地图坐标、估算桶径和占位的 `deposit_rim_mm` 都不能触发夹爪或投放。
- 定位失效时回退实时视觉，画面过期时停止追踪驱动。日志中 `assist_turn`、`assist_brake`、`assist_unseen`、`search_timeout` 分别表示粗转、停车等画面、未重见、搜索超时。`vision_only` 表示本次由视觉控制。

## 车端正式启动

2026 年 12 月 13 日部署的 `80ef6157` 使用 `scripts/round6-run.sh` 作为车端 `/root/run.sh`。当前使用 04，原视觉控制器负责行驶和抓投，地图仅记录观测与选择。请在能随时断电的场地先固定车身、架空驱动轮，留出机械臂活动空间，整理网线，另开一个 SSH 窗口准备停车。

- 执行一次 `sh /root/run.sh`。等待期间车轮和机械臂就可能动作。脚本确认本轮进程已完成第一帧控制且仍在运行后，才显示 `akars ready`。进程提前退出会打印启动日志，等待超时会请求停车。
- `sh /root/run.sh status` 可查看 `starting`、`ready` 或 `stopped`。`ready` 只确认首帧控制已经完成。实际轮速、抓取和投放需要现场观察。
- 用 `sh /root/run.sh stop` 请求停车，确认车轮实际停止。后台服务在终端断开后仍可能继续运行，异常时由现场人员断电。
- 按终端输出的 `/root/r6/logs/hunt-XXXXXX` 查找本轮 `akars.toml` 和 `startup.log`。进入控制循环后查看 `control.csv` 与 `map.csv`。完整运行日志在 `/root/akars-boot.log`，下一次启动会轮换日志。

## 决策过程

1. 以启动时两轮轴线中点为原点，车头为 +X，左侧为 +Y，左转为正。坐标用毫米，内部角度用弧度，日志角度用度。左右轮累计脉冲配合独立比例、方向、轮距和每转脉冲数更新位姿。取帧请求与返回时间的中点减 `frame_delay_ms` 是估计曝光时刻。用 96 个带时间戳的样本插值，避免用推理结束时的姿态映射旧画面。
2. `src/geometry.rs` 对图像去畸变，按分辨率缩放，融合目标实际宽度与底部地面投影。桶坐标按桶底中心计算，包含从可见近缘到中心的半径修正。相机相对轮轴的平移和偏航只施加一次。拒绝严重裁切、退化或两种测距明显矛盾的坐标。连续出现的单个无法投影目标仍可交给视觉控制。近距离沿用抓取区域、刹车、对中和投放复核。
3. `src/world_map.rs` 最多存 24 球和 8 桶。每帧按同类坐标残差、横向误差和尺度计算代价，排除超出匹配范围的组合，再用匈牙利算法做整帧一对一匹配。默认 3 帧确认，球和桶的记忆时间分别为 45 秒和 300 秒。已确认的目标突然跳变时，暂存候选位置，连续观测一致后才更新，期间暂停选择该目标。只有预计在视野内的目标才记漏检。稳定桶可小幅修正角度，两个分离且几何关系一致的桶还可修正平移。移动或歧义地标跳过修正。
4. `src/planner.rs` 在已观察、有效、未冷却的目标中重新计算距离和相对方位。默认 `nearest` 在误差范围内优先当前可见、转角较小、置信度高的目标。新目标需连续 3 帧有至少 20% 且超过估计误差的优势才切换。近场锁定不主动换目标。选球 `round_trip` 比较车到球再到最近桶的总距离。`estimated_time` 加入转向、速度、拥挤、贴墙、障碍、定位误差和失败次数代价。每取一球、每次投放后重新规划，局部估计不保证整场全局最优。
5. `src/navigation.rs` 在 05 中只对记忆目标给出粗转或停车指令。独立的完整控制模式还可进行扇区扫描和边界内短移位，05 禁用这些功能。地图无法识别人、线缆和任意障碍物。
6. `src/robot.rs` 在追球、抓取、退让、转向、运输和离桶阶段更新定位。有最新帧时可在机械臂定时动作中观测桶，默认同步取帧不在定时动作中等待相机。运输途中只在推理耗时允许且远离刹车区时额外采样球。夹爪遮挡区和明显位于桶内的球会被过滤。夹爪确认前保持 `PendingGrab`，确认后为 `Carried`，连续两次失败默认冷却 10 秒。05 在运输掉球后重新选球。执行松爪后记 `Deposited`，实际入桶数由录像核实。
7. 编码器仅接受校验通过的 `0x22`、8 字节数据帧。收到 0 或 1 字节的 ACK 时在同一个 15 ms 窗口继续等。单轮受驱动却持续无进展、计数突跳、长时间断采或累计误差超限会废弃旧目标坐标，保留正在夹持的球。定位受限时只用当前画面，失效时回退视觉控制。定位段变化后禁用使用旧边界的移位，重新建立坐标系后再启用边界。

桶顶部被轻微裁切时，只有底边和左右两侧完整、可见高度与宽度推算的预期高度相符、地面和尺寸测距一致，才允许低权重入图。这类观测不用于地标校正。严重裁切或画面内只有局部色块时，保持视觉跟踪，不能据此确定桶的全局位置。

## 构建和离线检查

以下 Linux 命令从项目的 `akars` 目录运行。交叉编译器、TPU SDK 子模块、工具链和 Cargo 缓存沿用现有项目设置。Python 标定需要 NumPy 和 OpenCV，回放需要 Python 3.10 以上和 Tk。此工作机的 WSL 环境可用 `~/.cache/akars-tpu-venv/bin/python` 执行标定和工具测试。

```sh
export CARGO_TARGET_DIR="$HOME/.cache/akars-map-r6-target"
cargo +stable build --locked --offline --bin akars
"$CARGO_TARGET_DIR/debug/akars" map-check profiles/04-map-observe.toml
"$CARGO_TARGET_DIR/debug/akars" map-check profiles/05-map-smart.toml
cargo +stable test --locked --offline
cargo +stable clippy --locked --offline --all-targets -- -D warnings
AKARS_HOST_CHECK="$CARGO_TARGET_DIR/debug/akars" ~/.cache/akars-tpu-venv/bin/python -B tests/test_map_tools.py
export AKARS_TOOLCHAIN_DIR="$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0"
bash scripts/round6-assist.sh
(cd target/round6/assist-05 && sha256sum -c SHA256SUMS)
```

`round6-assist.sh` 使用系统 Python 3.11 以上的 `tomllib` 复算五段轮距，核对本车轮系和相机参数，检查辅助配置，运行专项测试并交叉编译。输出 `target/round6/assist-05.tar.gz`，内含同版 `akars`、`05-map-smart.toml` 和 `SHA256SUMS`。本地构建不会连接小车或切换车端档位。新字段需要配套程序，勿把新 05 单独交给旧程序。

离线桶检查接受 JPEG 或 PNG，打印每个红色区域的中心、尺寸、占比和投影状态。图片经过解码与 I422 转换，最终验收应再用实际相机帧验证。`map_rejected` 表示测距没有通过入图条件。

```sh
cargo +stable run --locked --offline --example map_frames -- profiles/04-map-observe.toml target/round6/reference/K*.jpg
```

## 有线临时试验

在 Windows PowerShell 中运行。使用现有有线连接配置。每轮新建单独目录，临时目录中的内容重启后可能丢失。此流程保留启动配置、镜像和 `/root/akars` 原文件。

```powershell
Set-Location -LiteralPath 'C:\Users\HP\Desktop\os'
$cfg = 'C:\Users\HP\Desktop\os\card-tools\wired\ssh_config'
$run = 'r6-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
ssh.exe -T -F $cfg aka00-wired "if sh /etc/init.d/chenlongos-akars status || pidof akars; then exit 1; fi; umask 077; mkdir /tmp/$run"
if ($LASTEXITCODE -ne 0) { throw '车端未空闲或连接失败' }
scp.exe -F $cfg .\akars\target\round6\assist-05\akars .\akars\profiles\04-map-observe.toml .\akars\target\round6\assist-05\05-map-smart.toml "aka00-wired:/tmp/$run/"
if ($LASTEXITCODE -ne 0) { throw '传输失败' }
Get-FileHash .\akars\target\round6\assist-05\akars, .\akars\profiles\04-map-observe.toml, .\akars\target\round6\assist-05\05-map-smart.toml
ssh.exe -T -F $cfg aka00-wired "cd /tmp/$run && sha256sum akars *.toml"
```

核对三个文件哈希一致，确认没有其他相机和编码器任务后再运行。每次采样用新的文件名，避免覆盖已有结果。`AKARS_MAP_TARGET` 可选 `ball` 或 `bucket`，只影响观察程序预测哪一类目标。两种情况下都会记录两类目标。静置时可改变球和桶的摆放。需要测试运动轨迹时可在确认底盘允许无动力滚动后，由现场人员推车，保持轮子接触地面，禁止直接提起车来验证里程计。

```powershell
ssh.exe -T -F $cfg aka00-wired "cd /tmp/$run && chmod 755 akars && ./akars map-check 04-map-observe.toml && ./akars map-check 05-map-smart.toml"
if ($LASTEXITCODE -ne 0) { throw '车端程序或配置检查失败' }
foreach ($kind in 'ball', 'bucket') {
    ssh.exe -T -F $cfg aka00-wired "if sh /etc/init.d/chenlongos-akars status || pidof akars || pidof capture-bench; then exit 1; fi; cd /tmp/$run && AKARS_MAP_TARGET=$kind AKARS_MAP_TRACE=$kind.csv AKARS_MAP_SAMPLES=$kind-samples.csv ./akars map-observe /root/active.cvimodel --config 04-map-observe.toml --frames 200"
    if ($LASTEXITCODE -ne 0) { Write-Warning '采样未确认完成，先核对进程状态与现有记录'; break }
}
$dest = New-Item -ItemType Directory -Path ".\akars\target\round6\$run"
scp.exe -F $cfg "aka00-wired:/tmp/$run/*.csv" $dest.FullName
python.exe -B .\akars\scripts\map_view.py --trace "$dest\ball.csv" --summary
python.exe -B .\akars\scripts\map_view.py --trace "$dest\bucket.csv"
```

另一个窗口可执行 `python.exe -B .\akars\scripts\map_view.py --live /tmp/实际目录名/ball.csv`。地图窗口支持跟随、暂停和拖动时间轴。上方为 +X，左侧为 +Y，空心符号代表记忆目标。每次 `epoch` 变化会切断旧轨迹。网络仅供观察，控制与决策在车上执行。

- `AKARS_MAP_TRACE` 是约 90 ms 一次的异步快照，阶段变化或目标变化会触发额外记录。`frames` 为累计视觉观测数，`vision_fps` 用观测增量除以墙钟时间。`search_s` 为按旋转指令估算的搜索时长。`switches` 包含合理切换，`releases` 仅统计向桶松爪指令。`lost` 表示异步日志丢行。
- `AKARS_MAP_SAMPLES` 仅由 `map-observe` 生成，每次取帧记录原始左右计数和逐目标检测框。同帧多个目标共享 `sequence`，空场也有一行。未入图的框 `id=0`，被拒的投影坐标留空。桶分数为 HSV 观测的初始权重。原始像素不会写入这两类日志。
- `python3 -B scripts/map_view.py --samples static-samples.csv` 按帧号去重，统计对齐状态和各环节耗时的 P50、P95、最大值，单位为微秒。编码器查询失败时，未执行的推理不会算作零耗时。`capture_us` 含相机等待，`encoder_gap_us` 是两次成功采样的间隔，`age_us` 从相机返回图像起算，截止到视觉处理结束。查看旧快照仍可用 `--trace`。
- `alignment` 为 `Ok` 时可将检测框与位姿对应。`NoPose` 表示还没有里程数据，`LostPose` 表示定位质量不满足要求，`OutOfHistory` 表示无法回溯到曝光时刻，`PoseGap` 表示插值两端间隔超过 220 ms，`FutureImage` 表示时间顺序异常或向前外推超过 35 ms，`StaleImage` 表示图像返回后处理已超过 120 ms。`map-observe` 会先读取覆盖 `frame_delay_ms` 的编码器历史。智能控制在红桶检测后再次检查图像时效，画面过期会刹车并记 `stale_frame`。
- `map-observe` 遇到短暂编码器超时或坏帧会跳过当前画面，逐帧文件写 `EncoderError` 并留空计数，地图日志记 `encoder_error` 和 `Lost`。下一帧重新查询，连续三次失败或不可恢复的串口错误会退出并报错。`frame=0` 是第一次取帧前的查询。`encoder_errors` 计入这次查询，`skipped` 只统计被跳过或缺少有效定位的图像帧。`lost_pose_rows` 是快照中定位失效的行数。检查结束序号、逐帧数据和终端汇总，连接中断后先检查实际进程与文件再重试。

## 本车实测记录与静态采集

2026 年 12 月 13 日的数据在 `calibration/aka00-20261213.json`。镜头中心离地 40 mm，镜头和车头参考线均在两前轮轴线前 30 mm。镜头与理想抓球点的横向偏移均为 0 mm。照片沿用同一次相机安装，距离从镜头的地面投影起量，终点为球心或桶中心的地面投影。前向坐标加 30 mm 换算到轮轴，横向坐标保持不变。文件名的横向偏移单位为厘米。根据照片，`B60-30` 在右侧，对应轮轴坐标 `(630, -300)` mm，`B60--30` 在左侧，对应 `(630, 300)` mm。桶的例子 `K90` 对应 `(930, 0)` mm。

照片估计用于静态采集和 05 地图粗估。用 7 个能看到球的已知位置拟合 `u = cx - fx × left / forward`，其中距离以相机为原点。先取 `fy = fx`，把俯仰影响合并到有效地平线，取 `bottom_v - fy × 40 / forward` 的中位数作为 `cy`。得到约 `fx = fy = 488`、`cx = 329`、`cy = 189` 像素。这里的 `pitch_deg = 0` 是拟合约定。相机实际俯仰角与镜头畸变尚未独立测定。三张 90 cm 完整桶图给出的外观等效宽高约为 330 和 340 mm，尚未用独立位置验证。中心距离不能直接当作桶近缘距离使用。

实测网球直径为 60 mm，静态采集使用 `camera.ball_diameter_mm = 60.0`。最佳抓球位置的球心在镜头正前方约 115 mm，加上镜头相对前轮轴的 30 mm 前伸量，球心在轮轴坐标中约为 `(145, 0)` mm。记录中的 `grab_camera_forward_mm` 为镜头起量的实测值，`grab_forward_mm` 为换算结果。`Bgood.jpg` 保留作抓取姿态参考。画面上下均有裁切，已弃用据此推算的距离。

用 145 mm 核对刹车停稳时的球心位置。抓球采用球框有效面积比，`grab_area = 0.30` 用于触发判断，`grab_area_max = 0.46` 用于过近保护。调整时要结合刹车滑行、对中和落爪结果。`bucket.area_deposit = 0.90` 用于红桶投放判断，控制器还会检查对中和制动状态。`Kmin.jpg` 无可见桶沿，最佳投放距离留空。采集配置中的 `deposit_rim_mm` 仍是模板占位值。

车端 `sh /root/r6/field.sh ball` 和 `sh /root/r6/field.sh bucket` 使用 `/root/r6/04-map-observe.toml`。初始配置备份在 `/root/r6/optics-ccdff7f3/04-original.toml`，调整球径前的采集配置备份在 `/root/r6/ball60-a1761863/04-previous.toml`。只更新了车端采集副本中的相机字段，两个 `calibrated` 均为 `false`。`sh /root/run.sh` 使用的 `/root/akars.toml` 与 05 档均未改动。车端采集副本仍沿用模板轮系参数，只适合静止观测。

2026 年 12 月 14 日的 4 组手推记录见 `calibration/wheels-20261214.json` 和上级目录的 `轮系标定-20261214.md`。12 段直行确认前进方向为左 −1、右 +1。按每转 4680 脉冲估算等效轮径约 62.70 mm。第三组仅使用直行。其余 9 段转向推算的轮距未通过 8% 一致性检查，固件记录的 175 mm 尚未验证。单独生成的本地 `target/round6/field-20261214/04-map-observe.toml` 保留 160 mm 轮距占位和两个未标定标志，尚未部署。

停车并确认车轮和机械臂静止后，可在有线终端执行 `sh /root/r6/field.sh wheels`。在地面标出间距 80 cm 的 A、B 两点和 B 点处的垂线。轮轴中点从 A 朝 B 开始，按提示手推到 B、退回 A、再到 B，三段分别记录为 800、-800、800 mm。然后围绕 B 左转、右转、左转，每次 90°。每次对齐停稳按回车，轮子有阻力就停止。脚本只查询计数，自动保存 `/root/r6/logs/wheels-XXXXXX/wheels.csv`。距离和角度使用提示中的约定值，未对齐时重新采集。

## 电机转向标定

### 拔网线测量六段转角

在平坦空地放好小车，清空车身和车轮周围，确认能随时断电。建议用固定的手机俯拍，在地面画参考线，每段记录车头从本段开始到停稳的角度变化。全程不要扶车、挪车或用手拉回起始方向。初始朝向在拔掉网线、车身停稳后记录。

1. 在车端终端执行 `sh /root/r6/field.sh turns-auto`。等到显示“定时标定已启动”再拔网线。启动信息中的记录目录形如 `/root/r6/logs/turns-auto-XXXXXX`。如果 SSH 提前断开，先按可能已启动处理，保持距离，重新连接后查看状态，避免重复启动。
2. 小车先等 30 秒，按 **左、右、左、右、左、右** 依次转动。每次制动、停稳并保存计数后，重新等满 30 秒再开始下一段。PWM 仍为 `44/35/29`。实测转角随地面变化，每段以车头实际转动量为准。预留约 3 分 10 秒，全程看护。第六次停稳后结束，无后续动作。
3. **拔线仍会转动。** 终端关闭或按 `Ctrl+C` 无法停止已脱离终端的任务。在线时用 `sh /root/r6/field.sh turn-stop` 取消余下动作，现场确认车轮停转。离线需要中止或有异常时直接断电。断电后不自动续跑。单轮连续 300 ms 无有效进展、读数故障、转向超限或不对称度超过 20% 会中止整轮，不自动重试。
4. 第六段停稳后接回网线，重新登录，执行 `sh /root/r6/field.sh turn-status` 查看本轮状态和六段原始计数。确认显示“六段均已完成”后运行 `sh /root/r6/field.sh turn-fit`，按顺序在一行输入六个正数角度，用空格分隔，最后按回车。左右均填正数，允许 60 至 150 度的小数，不带度数符号。程序自动为右转加负号。若某段打滑或测不准，请保留这轮记录，另开新一轮测量。
5. `turn-fit` 只读采集结果并计算轮距，不发电机指令。默认读取最新一轮，也可用 `sh /root/r6/field.sh turn-fit turns-auto-XXXXXX` 指定终端显示过的记录编号。原始数据为 `raw.csv` 和 `motor.log`，完成时生成 `complete`。每次计算独立保存至该轮的 `fit-XXXXXX` 子目录，内含 `turns.csv`、`wheels.csv` 和 `result.txt`。重填角度不会覆盖原始数据，计算结果不会自动写入驾驶配置。

定时采集进程由 `setsid nohup` 启动，等待脚本核对进程并发出本轮启动信号，10 秒未收到则取消。启动及段间等待使用单调时钟。2026 年 12 月 14 日更新前的独立程序和脚本分别备份为 `/root/r6/turn-timed-LAHlHB/previous-akars` 和 `/root/r6/turn-timed-LAHlHB/previous-field.sh`。本机模拟串口验证了终端断开后的六段完整时序、双向 PWM、取消、重复启动拦截和角度补录。车端验证了断开 SSH 后的后台存活和未收到启动信号时的退出，未在实车上启动这组六段动作。

### 逐段在线确认

2026 年 12 月 14 日新增独立入口 `sh /root/r6/field.sh turns`。程序只驱动底盘，使用本车的左负右正编码器方向、每转 4680 脉冲和每脉冲 0.042088396126 mm 的公共比例。手推直行的 12 段记录仍可用。此操作保留车端正式配置和地图开关。

实车记录 `turns-KbEdIM` 中，两次握手成功，旧程序发出左右 PWM `-20/+20` 后 311 ms 内编码器仅增加 1 和 7 脉冲，触发无进展保护。新版 `turn-check` 显示 `PWM 44/35/29`。起步使用 44，在任一轮前进到 180 脉冲或起步满 150 ms 后的下一次控制更新切到 35。双轮平均达到 2100 脉冲降至 29，平均达到 2900 脉冲请求制动。单轮连续 300 ms 无有效进展仍会停止并报告左右增量。旧版独立程序备份在 `/root/r6/turn-update-FmaBfc/previous-akars`。

2026 年 12 月 14 日拔线实测 `turns-auto-cKHkbg` 完成六段转向。首段偏差 13.48%，已从本地拟合中排除。第 2 至 6 段有效轮距中位数为 205.6654 mm，最大偏差为 1.4323%。本地 05 采用该轮距、62.698674 mm 等效轮径、左 −1 和右 +1 编码器符号。分段结果见 `calibration/turns-20261214.json`。实车独立验证尚未完成。

首次复测先固定车身、架空两驱动轮，按下文步骤仅确认第一段 `L`，观察双轮方向和停车。停稳后在输入提示处用 `Q` 退出，架空数据不用于标定。若一侧不转、明显卡滞或仍无进展，停止重复试车，断电检查电机供电、接线、轮子和网线是否受阻。确认正常后再落地重新开始六段测量。

1. 选择平坦、空旷的场地，安排人员看护并能随时断电。整理网线，给车身转动留出余量。先用 `sh /root/run.sh status` 检查正式控制器。若在运行，执行 `sh /root/run.sh stop`，确认车轮和机械臂静止。标定期间不要启动其他控制或采集程序。
2. 可先执行 `sh /root/r6/field.sh turn-check` 检查程序和进程占用，这一步不打开串口。在交互终端执行 `sh /root/r6/field.sh turns`。记下新建的日志目录。可在地上标出参考线，用俯拍视频或量角器记录车头方向。
3. 每次从当前朝向量起。按照提示输入 `L` 或 `R` 并按回车，一秒后小车尝试向左或向右原地转动一次。顺序为左、右交替，共六段。程序按编码器行程减速和制动，每段驱动限时 2.5 秒。实际角度取决于地面与电量。保持手脚远离车轮。
4. 停稳后输入这一次实际转过的角度，左右转均填正数，允许 60 至 150 度的小数。例如向右转 83.5° 就填 `83.5`，脚本将右转记为负值。每段以转动前的车头方向为基准。打滑、网线牵扯、轴心明显移动或测不准时填 `X`，同一方向等你重新确认。等待输入时可用 `Q` 退出。
5. 若转向与提示相反或出现异常，在当前终端按回车或 `Ctrl+C` 请求停车。也可在第二终端执行 `sh /root/r6/field.sh turn-stop`，它只请求结束独立标定进程。`sh /root/run.sh stop` 只管理正式控制器。必须观察实际车轮，断连或车轮未停时立即断电。

每段采集开始和制动后的稳定计数，启动前检查进程占用。方向错误、单轮无进展、计数突跳、读数超时或行程越界时中止。程序只接受两轮不对称度不超过 20% 的转向样本。该门限只能筛除明显不对称，仍需人工检查滑移。数据保存在 `/root/r6/logs/turns-XXXXXX/`，其中 `motor.log` 记录电机通信及制动信息，`turns.csv` 记录前后计数和筛选结果，`wheels.csv` 保存有效转向的有符号实测角度与原始计数差。它仅包含转向，单独交给 `map_calibrate.py` 会缺少直行样本。若合并数据，请从 `calibration/wheels-20261214.json` 各组分别取前三段相邻计数差，避免混入手推转向。

程序按方向修正后的右轮程减左轮程，再除以带符号的实测弧度，分别求六个有效轮距。`result.txt` 保存中位数和最大相对偏差。中位数在 30 至 600 mm 内且各段偏差均不超过 8% 时输出候选值。程序不自动修改配置。请保留独立转向记录验证误差后再启用地图控制。

源码为 `scripts/round6-field.sh` 和 `examples/turn_cal.rs`。在本机 WSL 的 `akars` 目录，使用已安装的工具链构建独立程序。

```sh
export AKARS_TOOLCHAIN_DIR="$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0"
source <(tr -d '\r' < scripts/env.sh)
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$AKARS_CC"
export CARGO_TARGET_DIR="$HOME/.cache/akars-map-r6-target"
export AKARS_TPU_SDK_DIR="$PWD/toolchains/tpu-sdk-sg200x"
cargo +stable build --offline --locked --release --target "$AKARS_TARGET" --example turn_cal
install -D -m 755 "$CARGO_TARGET_DIR/$AKARS_TARGET/release/examples/turn_cal" target/round6/turn-cal/akars
```

独立程序安装在 `/root/r6/turn-cal/akars`，沿用 `akars` 进程名以便原有启动脚本识别占用。恢复时，在确认所有任务结束后用 `/root/r6/turn-stage-876cc42f/previous.sh` 恢复 `/root/r6/field.sh`，保留正式控制器和原有标定数据。部署时验证了等待输入、进程互斥检查和第二终端停止请求。`turns-ipIEeO` 为这次检查生成的空记录，未发送驱动指令。

## 采集独立标定数据

保持正式运行的镜头位置、分辨率和安装角度。所有现场距离先换算到轮轴中点坐标。按车头量出的距离需要加上车头参考线至轮轴的前向偏移。球用球心在地面上的投影，桶用桶底中心。左右偏移量与角度分开记录，地面位置 `(X,Y)` 对应极径 `hypot(X,Y)` 与方位角 `atan2(Y,X)`。

1. `wheels.csv` 的表头为 `distance_mm,angle_deg,left_ticks,right_ticks`。每段以稳定末帧减稳定首帧得到两个计数差。直行和倒退以毫米记录正负距离，原地转动以度记录左正右负角度。每类至少三次且含双向，额外保留独立测试组。记录实际每转脉冲数。拟合工具使用中位数估计左右轮比例和方向、等效轮径与轮距。
2. `ground.csv` 的表头为 `u,v,forward_mm,left_mm`。至少九个不共线地面标记，横向和纵向都要有跨度。`u,v` 是原图中的标记接地点，坐标从左上角起算。避免把桶近缘像素与桶中心坐标配对。拟合工具先去畸变，再把地面标记换算到相机水平坐标系，拟合投影矩阵。
3. `camera.json` 填写由实测得到的 `image_width`、`image_height`、`fx`、`fy`、`cx`、`cy`、`distortion`、`height_mm`、`pitch_deg`、`yaw_deg`、`forward_mm`、`left_mm`、`ball_diameter_mm`、`bucket_diameter_mm`、`bucket_height_mm`、`deposit_rim_mm`、`claw_mask`。`distortion` 顺序为 `[k1,k2,p1,p2,k3]`，`claw_mask` 为归一化 `[左,上,右,下]`。俯角向下为正，偏航向左为正。`deposit_rim_mm` 为停车时轮轴到桶近缘的水平距离。可选 `--boards 棋盘目录 --cols 9 --rows 6 --square-mm 20` 从至少 8 张不同角度棋盘 JPG 拟合内参，参数按实物内角点数和格长填写。

```sh
~/.cache/akars-tpu-venv/bin/python -B scripts/map_calibrate.py --wheels wheels.csv --ground ground.csv --camera camera.json --ppr 4680 --out target/round6/fitted
```

输出两个配置副本，不覆盖旧文件，两项标定标志仍关闭。先使用拟合后的 04 采集独立测试组，核对结果后再安排 05 场地试验。采样画面与编码器的实际延时可用匀速转动时固定地标的方向残差对齐，调整 `frame_delay_ms` 后再验证反向转动。

## 逐项验收

清单 CSV 内的路径相对于清单目录。验收脚本只读取数据，缺项或超限退出码为 1。脚本不会自动启用运动。

运动测试使用独立的、从静止开始和结束的轨迹。任一快照定位异常、日志丢行或坐标系重置均需重采。矩形需完成四次同向转角回到初始朝向，`turn_deg` 填带正负号的累计角度（约 ±360°）。直行和倒退还核对实际路径长度与偏航，原地转向核对轴心漂移。视觉样本序号应连续，决策清单的时间戳须能唯一定位一条记录。脚本仅核对数字，目标位置、实际入桶、矩形形状及遮挡情况仍由量尺和视频确认。

1. `motion.csv` 的表头为 `test,trace,forward_mm,left_mm,turn_deg`。`trace` 用每个独立动作的轨迹文件，后三项填实测净位移与累计转角。依次采集 `stationary`、`forward500`、`forward1000`、`reverse500`、`left90`、`right90`、`turn180`、`turn360`、`rectangle`。矩形每条边和每次转向要在录像中可辨。1 m 误差上限 50 mm，90° 误差上限 5°，360° 误差上限 10°，矩形回原点位置误差上限 150 mm。
2. `vision.csv` 的表头为 `kind,distance_mm,bearing_deg,samples`。球 `Ball` 和桶 `Bucket` 各测 300、500、800、1000、1500、2000 mm，每档左、中、右三个角度，共 36 个位置。每个位置单独采样，`samples` 指向逐帧文件。1 m 以内误差上限 80 mm，2 m 以内 150 mm，方位误差上限 5°。工具额外检查单个 ID、至少 5 帧和至少 80% 有效观测。近处裁切时保留拒测记录，单独验证视觉抓投，不填造坐标。
3. `tracking.csv` 的表头为 `trace,ms,label,kind,id,visible,forward_mm,left_mm,bearing_deg`。放置三球双桶，包含两个相邻球，标上独立实物编号 `label`。扫描后平移和转向，再观察全部目标。每个目标至少标三次，依次为可见、视野外预测、重新可见，`visible` 分别填 1、0、1。`id` 填该时刻地图显示的编号，世界坐标填相对起点的实测固定位置，`bearing_deg` 填相对该时刻车头的独立实测角度。工具检查编号唯一和连续、目标状态、可见性、期间是否平移和旋转，报告位置偏差。方向暂用视觉阶段的 5° 门限。另做移动或遮挡实验，确认旧位置失效且无错误地标修正。
4. `choices.csv` 的表头为 `trace,ms,kind,expected_id,margin_mm,combined_error_mm`。由尺量与录像独立标注每次决策时应选的 ID、前两名距离差和综合误差。覆盖三球同框、最近球在左侧或身后、最近桶在身后、追逐中新出现更近球、近似等距和原目标移动。每个事件只标一次，留出切换确认时间。仅统计距离差超过误差的事件，球和桶各自目标正确率至少 95%。少量样本不能证明稳定达标。
5. 实地循环按单球单桶、单球双桶、三球单桶、三球双桶、五球双桶、十球多桶进行。用相同摆位、电量范围、照明、计时方式和启动姿态交替测试基准与新版。逐轮记录实际入桶数、总耗时、总路程、空转时长、抓空、掉球、错误换目标、定位残差和完整运行帧率。用总耗时除以真实入桶数，零入桶单列。原版 01 可配 `AKARS_TRACE` 和录像，04 可辅助观察基准路径，额外采样开销需单独记录。

`choices` 可单独统计已有决策。完整验收用 `choice-cases`，在 `choices.csv` 末尾加 `case` 列，按上面第 4 项的顺序填写 `three_balls`、`left_ball`、`behind_ball`、`behind_bucket`、`new_nearer`、`tie`、`moved`。近似等距组的距离差不大于综合误差，单独记录覆盖情况。测试场景与球桶编号必须通过录像独立标注。

`cycles.csv` 的表头为 `pair,profile,balls,buckets,scored,seconds,path_mm,search_s,misses,drops,wrong_switches,map_error_mm,fps,video`。相同摆放的一组用同一 `pair`，`profile` 分别填 `baseline`、`smart`。每种布局至少两对，十球组至少两个桶。`scored` 逐球核对实际入桶。基准程序未建图时 `map_error_mm` 可留空。`video` 可填一轮对应的独立录像文件路径，工具只检查文件存在、非空和路径唯一。统计每次入桶耗时会计入零入桶轮次的耗时。通过 `cycles` 代表对照数据齐全，需结合实际得分和耗时判断是否有改进。

```sh
python3 -B scripts/map_validate.py motion motion.csv
python3 -B scripts/map_validate.py vision vision.csv
python3 -B scripts/map_validate.py tracking tracking.csv
python3 -B scripts/map_validate.py choice-cases choices.csv
python3 -B scripts/map_validate.py cycles cycles.csv
```

## 已验证范围

2026 年 12 月 13 日，RISC-V 临时程序 `b0b4d4be` 以未标定的 04 在实车执行 `map-observe`，约 22.3 秒采集 360 帧。编码器始终为 `(-17663, 17131)`，360 帧对齐有效，同一球 ID 1 在第 3 帧被选中，未换号、未重置、未丢日志。视觉观测约 16.2 帧/秒，图像交付后的处理耗时 P95 为 51.2 ms。原始数据位于本地构建目录 `target/round6/field-b0b4d4be/`，清理构建缓存前请保留所需日志。该轮未见桶，未执行运动或机械臂动作。早先一次静止采集 160 帧中有 28 帧无法使用，后续两轮没有复现，长时间稳定性待复核。

2026 年 12 月 13 日，旧程序在 `CMD_INIT` 收到带一个字节的 `0x80` 应答后退出。实车连续三次执行新版 `motortest --check-only`，均收到初始化回显 `0x01` 和配置回显 `0x02`。后两次启动各清理了 6 字节残留数据。该检查未发送行驶或机械臂指令。旧程序、旧启动脚本与握手日志保留在车端 `/root/r6/handshake-80ef6157/`，文件分别为 `akars.previous`、`run.previous`、`handshake-1.log` 至 `handshake-3.log`。

`hunt-gaCMMh` 已记录首帧就绪、四次夹爪反馈判定持球和四次松爪指令。真实入桶数需要现场确认。四段直退指令期间，地图累计路径增量仅为 1.9 至 6.5 mm，记录的朝向变化幅度却达 34 至 55°。后续实测确认旧配置中的左编码器符号有误，修正后的直退轨迹待实车复核。轮系与视觉的独立标定、运动误差、36 个视觉位置、三球双桶重识别、七种选择场景和六种布局的完整实车对照仍待完成。两项标定标志保持关闭。

## 实机控制边界与回退

在有人员看护、能随时断电、已清空场地并妥善管理网线后，先架空检查车轮方向和停车。通过定位和选目标复核后使用实测副本。启动单独的临时程序时，使用前台交互式终端，保留第二个窗口了解进程状态。以下命令会运动。自主运行期间可用前台 `Ctrl+C` 请求停车，观察轮子实际静止。临时程序由终端直接启动，系统服务状态可能仍显示 stopped。需要时从另一个窗口用 `ps` 核实该进程的命令行和 PID 后只对它发送 `kill -TERM 实际PID`。SSH 断开后不能假定已停车，异常时由现场人员切断电源。

```sh
./akars map-check ./05-map-smart.toml
AKARS_MAP_TRACE=trial01.csv ./akars hunt /root/active.cvimodel --config ./05-map-smart.toml
```

试验失败先停车并取回日志。只要按此临时流程运行，原有 `/root/akars`、`/root/akars.toml` 和启动服务均保持原状，退出临时程序即可回到原有使用方式。
