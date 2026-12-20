# AKA-00 实地调试方案

本方案针对有线 SSH、SG2002、`hunt-fix`、网球 v4 单类模型和红桶 HSV，依据 2026-12-13 的本地源码及试验记录。次数、时间预算和通过线是队内建议。先核对车上版本，参数如有差异以车上为准。

**第一场要拿到一段完整单球入桶录像，或一份能复现首个失败环节的日志和同步录像。** 保留现在能连接的系统，不换卡、不换模型、不提速。每次只运行一个占用相机或串口的程序。以下命令分步执行，尤其不要整页粘贴运行。

## 先把停车命令留在手边

窗口 A 是已经登录的车端 Shell，保持随时可输入。第一行用于请求停止由 `run.sh` 启动的后台任务。

```sh
sh /etc/init.d/chenlongos-akars stop
sh /etc/init.d/chenlongos-akars status
ps
```

`akars stopped` 对应退出码 1。另查 `ps` 并亲眼确认轮、臂、爪已停稳。服务只跟踪自己的 PID，管不到单独启动的 `motortest`、`armtest` 或另一个 `hunt`。`stop` 需要时间，`hunt` 忽略 `--frames`，投完球会倒车和继续找球。关闭 SSH、拔网线或在日志窗口按 Ctrl+C 都不能保证停车。

**失联仍在运动、线缆卷入、臂卡住、异常发热、逼近边界或停车无响应，由看护人从安全位置切断整车电源。** 不伸手挡车、拉线或取球。恢复供电前固定车身、架空驱动轮。重新登录先取旧日志。常规结束在确认停车后执行 `sync`，等返回再断电。紧急情况不要等日志。

## 为什么先测近场对准

- 旧取帧 `card-tools/local/logs/camera-wired-20261213-165842/{baseline,diag}.csv` 共 4,096 次正式取帧，10 次 `errno=5`，这 10 次均超过 1 秒，最长 4,027.440 ms。`diag.log` 的 JPU 重置计数从 5 增到 11。预热另计。
- `camera-r3-0.csv`、`camera-r3-32.csv` 共 4,096 次正式取帧，全部返回 460,800 字节且 `errno=0`。两组 P95 分别为 60.433、60.434 ms，最长 60.705、97.990 ms。合并 P95 60.433 ms，旧组 60.440 ms。这批样本没再出现秒级卡顿，常规取帧耗时基本持平。文件名不能证明运行的内核，也无法从这些 CSV 确认内部重试次数、带载稳定性或整车速度。
- `card-tools/local/logs/akars-boot.log` 有 9 行 `sweep`、2 行 `shift`，没有 `[detect] area=`，现场是否有球待确认。`akars-boot.prev.log` 有 38 行目标记录、15 行 `unsafe range`，没有 `[grab] confirmed`。第 364 行 `ema=0.383 off=-39`、第 442 行 `ema=0.360 off=-200`，两次都是 `centered=false`。日志按条件抽样，不能把这些行数当识别率。

先查真球能否被选中、偏差能否收敛、刹停点能否落在爪下。再检查持球确认和真实入桶。每次围绕最早失败的环节复测。

## 第一场 · 约 90 分钟

### 0–10 分钟　固定场地并记录版本

准备支架、一个球、红桶、卷尺、地胶带和固定手机。标起点、中线、车头参考线、每 10 cm 的刻度和桶底位置。距离从车头参考线量至球心投影。记录电量、光照方向、地面和镜头俯角。侧拍能看清轮、爪、球、桶沿和标尺，能拍 60 fps 就用 60 fps。

建议一人操作，一人看护电源及线缆。支架要稳、驱动轮完全悬空，臂的整个行程留空。直连网线从上方留余量，避开轮子和夹爪。无法兼顾运动和断电时先做静态和架空项目。落地绕圈会缠线，禁止用网线限制车的运动。

**A · 车端**。每次上电都核对一次。若已有程序运行，先安全停车和保存旧日志。

```sh
cat /proc/aka00_eth
sh /etc/init.d/chenlongos-akars status
ps
ls -l /root/active.cvimodel /dev/cvi-usb-camera0 /dev/ttyS1 /dev/ttyS2
cat /root/run.sh
sha256sum /root/akars /root/akars.toml /root/active.cvimodel
df -h /tmp /root
```

应有 `state=registered` 和非零 `link_mbps`。重复查看时 `rx/tx` 增长，错误数无持续增加。确认待机、没有其他程序占用设备、`run.sh` 调用同一服务。模型应指向球 v4。若链接不存在，核对服务的回退模型，后续测试使用相同模型的实际路径。

本地离线快照（原 `card-root`，现位于 `card-tools/local/root`）的 SHA-256 前 12 位分别是程序 `c3749b3c8cad`、配置 `bf0bcd243d45`、球 v4 `72d72d258675`。归档 FIT 的 `wired` 为 `c6a3932b680f`，`wired-r3` 为 `5001279a8227`。两版都显示 `wired12`，内核请核对实际写卡记录。无法确认就注明待核实。

**B · 电脑 PowerShell 7**。本次开场执行一次，保留窗口。断电前先下载 `/tmp` 中的结果。

```powershell
$cfg = 'C:\Users\HP\Desktop\os\card-tools\wired\ssh_config'
$out = Join-Path 'C:\Users\HP\Desktop\os\card-tools\local\logs' ('field-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
New-Item -ItemType Directory -Path $out -ErrorAction Stop | Out-Null
ssh.exe -F $cfg aka00-wired 'cat /proc/aka00_eth /proc/uptime; ls -l /root/active.cvimodel; sha256sum /root/akars /root/akars.toml /root/active.cvimodel; ps' | Tee-Object -FilePath (Join-Path $out 'start.txt')
scp.exe -F $cfg 'aka00-wired:/root/akars.toml' $out
Write-Output $out
```

如果旧日志仍需保留，先下载 `/root/akars-boot.log` 和 `/root/akars-boot.prev.log`。程序每次启动都轮换日志，只留上一份。电脑的 `card-logs` 已排除在 Git 之外。

### 10–20 分钟　架空自检和连续取帧

正前方 1 m 放球，让它进入镜头。自检会初始化底盘、读夹爪，保持架空。A 逐条运行，第一项通过再执行第二项。先不用 `--move-cal`。重测先保存旧结果，同名文件会被覆盖。

```sh
/root/akars selfcheck /root/active.cvimodel --frames 60 2>&1 | tee /tmp/check60.log
```

```sh
/root/akars selfcheck /root/active.cvimodel --frames 200 --soak-secs 60 2>&1 | tee /tmp/soak60.log
```

每次都要看到 `RESULT: ALL CORE CHECKS PASSED` 且无 `[FAIL]`。`tee` 退出成功不能代替判断。核对相机 640×360、TPU 完成、底盘 `CMD_INIT acknowledged`、夹爪 `PRAD servo2 pulse`。仅有编码器 `0x22` 不可用警告时记录并保持 `use_encoder_odom=false`。ACK 只能说明底盘有应答。

记录 `fps / p50 / p95 / gaps_over_2_periods`、`uvc_p95_us / jpu_p95_us / copy_p95_us`、`invalid / recov / jpu_reset` 和 `TPU p95`。本版 `gaps_over_2_periods` 固定阈值为 **66.666 ms**。按本车约 60 ms 的实测周期，另统计超过 **120 ms、250 ms、1 秒** 的次数。短测目标为无 I/O 错误、无恢复或重置。诊断不可用时记缺测。卡顿、重置、串口失败时暂停运动，先保存日志。

`--soak-secs` 只延长取帧阶段，TPU 随后反复处理最后一帧。一次 `ball=1` 无法说明 200 帧都认到了球。`bucket=0` 只涉及模型的桶类别，单类 v4 另用 HSV 识别红桶。

```powershell
scp.exe -F $cfg 'aka00-wired:/tmp/check60.log' 'aka00-wired:/tmp/soak60.log' $out
```

### 20–40 分钟　静止测球和桶

相机保持真实行驶时的高度和俯角。可在确认待机后落地做纯拍照，再断电架空测轮子。若在支架上，将目标所在平面等高垫起。摆好目标再撤手，不并发运行 `hunt`。

1. **有球**。正中 1 m、同一前向距离左偏和右偏各 25 cm、正中 0.5 m、预计可抓点 5 个位置，每点拍 3 张。记录命中、置信度、框中心 `cx/cy`、宽高、下沿截断情况。左、中、右 `cx` 应依次增大。视野外目标另记镜头覆盖问题。
2. **空场**。移走球，拍原背景、红桶附近、易混淆亮物背景。每种至少 1 张。出现误框先存图，暂不降低阈值。
3. **红桶**。正面、左斜、右斜、预定放球位置、侧光各拍 2 张。再测 3 个无桶对照，至少一个含红色干扰物。记录 `found/not found`、`center`、`area` 和色彩统计，核图确认色块属于桶身。真实持球后再查遮挡。

A 每个样本取独立编号，如 `B01`、`B02`。无球也用这组命令。若漏检，先看原图是否黑、糊、反光、倾斜或裁切。同一张图可另用 `--conf 0.35` 和另一个输出名做诊断，保留原始 `0.5` 结果及空场对照。先不改运行配置。

```sh
sample=B01
/root/akars capture /tmp/${sample}.jpg && /root/akars detect /root/active.cvimodel /tmp/${sample}.jpg --out /tmp/${sample}-box.jpg 2>&1 | tee /tmp/${sample}.log
```

桶样本另用 `K01`、`K02`。首次先拍一张有桶和一张移桶后的图。

```sh
sample=K01
/root/akars capture /tmp/${sample}.jpg --bucket 2>&1 | tee /tmp/${sample}.log
```

B 下载时把编号改成 A 使用的编号。桶图没有 `-box.jpg`。

```powershell
$sample = 'B01'
scp.exe -F $cfg "aka00-wired:/tmp/${sample}.jpg" "aka00-wired:/tmp/${sample}.log" $out
if ($sample.StartsWith('B')) { scp.exe -F $cfg "aka00-wired:/tmp/${sample}-box.jpg" $out }
```

**建议通过线**为正中 1 m 的 3/3 框准，左右顺序正确，球图至少 14/15、桶图至少 9/10 正确，两组空场各 0/3 误检。正中漏检或误追干扰物时先定位原因。小样本用于筛查，后续再做动态复测。

### 40–55 分钟　架空验证运动与停车

**2026-12-13 的 T01 握手异常请先按[底盘复测步骤](AKA-00-T01-底盘复测.md)排查。** 本节的 `/root/akars` 和 `/root/run.sh` 指向原版。临时复测包只存放在 `/tmp`，下电后需要重新传输。`encoder-probe` 只查询计数，预期车轮保持静止。

只有在驱动轮悬空、车体牢固、夹爪行程清空、同伴能断电且无其他控制器时才做。保持 A 在前台。下列第一项为独立程序，**服务的 stop 无法停它**。观察正常完成或在异常时直接切断整车电源。切勿用它落地测一米。

```sh
/root/akars motortest --motor /dev/ttyS1 --speed 20
```

1. 核对 `FORWARD` 两侧均驱动车身向前约 2 s，`BRAKE` 约 1 s，`BACKWARD` 约 2 s，`STOP` 停车。左右轮从两侧看转向相反属正常，按轮胎接地切线方向判断。只见阶段日志、单轮不转、制动无效或方向相反，先查动力供电、接线、传动和底盘应答。断电后再接触部件。
2. 保持架空，清空视野内的球。按下节的启动方法跑一次，第一次看到轮子转动就用 A 的 `stop` 停车，记录从发停到车轮实际静止的时间。重复到连续 3 次能停，且没有残留控制进程。SSH 不是紧急制动器，实测停车时间用于留出安全距离。
3. 再架空启动一次。现有配置默认漏检前 8 帧等待，再 `[search] sweep`，两轮反向。约 6.5 s 后 `[search] shift=1 duration_ms=300`，两轮短暂同向。看到首次换位即可停。若检测到干扰物，先查图。架空结果只说明方向和命令，转角、速度要落地观察。
4. 选做两次架空转向检查。分别在左、右摆远球，机位固定且无近处目标。看 `[detect] off` 符号和双轮方向是否会让车头朝球转。看到趋势即停。架空车身不会跟随转动，不能据此判断闭环收敛。

### 每次启动、停车和存档都照此执行

**每次重置场景前先停车，确认无独立控制器。** 为保持对照有效，每轮使用新编号。以下以 `T01` 为例，两端编号要一致。新开机后 `/tmp` 里的文件可能消失。第一轮先在支架上验证本车是否实际产生追踪文件。

**B · 电脑先开日志观察**。`tail -F` 未被当前系统支持时，启动后可改用 `tail -n 40 -f /root/akars-boot.log`。核对新 `[boot]` 首行，以免跟到旧文件。B 的 Ctrl+C 仅结束查看。

```powershell
$run = 'T01'
$trial = Join-Path $out $run
New-Item -ItemType Directory -Path $trial -ErrorAction Stop | Out-Null
ssh.exe -t -F $cfg aka00-wired 'tail -n 0 -F /root/akars-boot.log'
```

**A · 确认本轮场地安全、摄像已就绪，最后才启动**。启动会使机械臂归位，随时可能转动或前进。以下命令只启动一次。`AKARS_TRACE` 由启动脚本传给子进程，追踪器只会新建文件。若文件已存在或没有准备好则换编号，不覆盖旧证据。

```sh
run=T01
if [ ! -e "/tmp/$run.csv" ]; then AKARS_TRACE="/tmp/$run.csv" sh /root/run.sh; else echo 'change run ID'; fi
```

返回提示符后任务仍在后台运行。马上把下一行放在 A 等待执行。每轮完成一次或出现首个异常就停。不要等它自己结束。先看车轮和臂，危险时优先切电。

```sh
sh /etc/init.d/chenlongos-akars stop
```

**A · 确认停稳再核查**。`status` 的待机退出码是 1，以下分行执行。`run` 变量在重连后需重新设为本轮编号。

```sh
sh /etc/init.d/chenlongos-akars status
ps
cat /proc/aka00_eth
ls -l "/tmp/$run.csv"
tail -n 3 "/tmp/$run.csv"
sync
```

**B · 退出日志跟踪，下载并检查**。确认日志属于本轮，下载失败不要立即重启下一轮。`[trace]` 报错或无 CSV 时先取启动日志、配置和视频，核查实际程序、可写空间、同名文件及服务脚本是否传递环境变量。

```powershell
scp.exe -F $cfg 'aka00-wired:/root/akars-boot.log' 'aka00-wired:/root/akars.toml' $trial
ssh.exe -F $cfg aka00-wired 'cat /proc/aka00_eth /proc/uptime; sha256sum /root/akars /root/akars.toml /root/active.cvimodel' | Set-Content -Encoding utf8 (Join-Path $trial 'end.txt')
scp.exe -F $cfg "aka00-wired:/tmp/${run}.csv" $trial
Get-ChildItem -LiteralPath $trial | Select-Object Name,Length
```

把本轮视频放入 `$trial`，重命名为 `T01-side.mp4` 等。再开下一轮时改两端编号。先确认有新的启动行、有效追踪行，不能把未启动的测试登记为运行成功。偶发问题可开一轮 `AKARS_SERVO_LOG=1` 详细输出，放在同一条启动命令的 `AKARS_TRACE=` 前。详细日志影响负载，计时对照时双方保持相同设置。当前 PD 分支会提前返回，缺少 `[servo]` 行不能断定没有发轮速命令。

### 55–80 分钟　落地跑一个球

通过架空停车检查后，常规停车、`sync` 并断电，再放上平整空场。四周留足转弯和倒车空间。电源重新接通后，先核查待机状态、`ps` 和网口。请同伴专看线和电源。无法安全理线就停在架空阶段。

- **第一轮**。球在正前 1 m，红桶在球后 0.5–1 m，横向略偏让球和桶不重叠。只保留一个真球。侧拍从启动前开始，画面包含球、夹爪、车头和桶沿。看到朝反方向持续转、推球、重复进退两次仍不收敛、臂触地卡住、线开始绷紧或逼近边界就马上停车。本轮只观察一次任务。若场地和线缆允许，看到球入桶后观察安全退离，随即停车。当前基线倒车设为 1.2 s，之后继续搜球。
- **正中重复**。同一布置先做 3 次。首个失败点相同且能复现两次时，转入对应专项，先不切换其他场景。任一次失控立即终止。所有失败和人为中止都记入记录。
- **左右对照**。正中动作稳定后，前向仍为 1 m，仅将球横移至左 25 cm、右 25 cm，各试 2 次。观察 `off` 的绝对值是否逐渐变小，接近后是否来回摆、停车位置是否总偏同侧。再把球放回原位，仅改变桶的方位。不能同时改球、桶和参数。
- **成功判据**。靠近和下爪不推球，首次闭爪抬起后球离地，运输途中不掉，球越过桶沿且留在桶里，退离不撞桶。记录实际是否进桶和是否干净退离两个结果。`released ball` 只说明发起释放。

### 80–90 分钟　按录像复盘

记录从启动口令到首次动作的延迟。另以首次车轮运动为 `t0`，按同一段视频标出首次停稳 `t1`、首次闭爪 `t2`、确认球离地 `t3`、朝桶开始稳定接近 `t4`、桶前停稳 `t5`、球留在桶内 `t6`、退离完成 `t7`。单位用秒，视频可按帧差除以帧率。没有发生的事件留空，失败另记停止耗时。启动口令不在画面时用同伴口令或同步录屏，避免拿电脑和车端两套绝对时钟相减。

- 追球与刹停用 `t1−t0`，抓取用 `t3−t1`，找桶用 `t4−t3`，接近桶用 `t5−t4`，释放与落桶用 `t6−t5`，退离用 `t7−t6`。有重试时另记次数，整轮时间包含重试。
- 第一指标为实际入桶轮数 / 已启动轮数。另记首抓成功率、已抓起后入桶率、需干预次数。速度看成功轮 `t6−t0` 中位数和 P90，同时列出样本数及失败耗时。只跑 3 次时保留全部原始时间。
- `AKARS_TRACE` 用 `elapsed_us,sequence,state,capture_us,forward_us,age_us,area,dropped_rows`。先查 `camera_error`、`dropped_rows` 和启动日志的 `[trace]`。日志里的 `[FPS]` 不能换算成车速，实际车速用已知直线距离除以视频中的通行时间。

## 现场复盘 · 先找最早出错的一步

把录像、启动日志和 CSV 对到同一轮。时间零点各不相同，以相同事件对齐。可在电脑 B 的本轮目录依次运行以下两段。先找事件，再看各阶段的耗时分布。

```powershell
$log = Join-Path $trial 'akars-boot.log'
Select-String -LiteralPath $log -Pattern '\[(boot|hunt|camera|vision|detect|grab|arm|bucket|trace|time)\]|EIO|failed|panic|timeout' | Select-Object LineNumber,Line
```

```powershell
$rows = @(Import-Csv -LiteralPath (Join-Path $trial "$run.csv"))
if ($rows.Count -eq 0) { throw '本轮没有追踪行，请检查启动日志' }
$rows | Group-Object state | ForEach-Object {
    $stage = $_.Name
    $samples = $_.Group
    foreach ($field in 'capture_us','forward_us','age_us') {
        $values = @($samples | ForEach-Object { [double]$_.$field } | Sort-Object)
        if ($values[-1] -gt 0) {
            [pscustomobject]@{
                Phase = $stage
                Field = $field
                Count = $values.Count
                P50ms = $values[[int][Math]::Ceiling($values.Count * 0.5) - 1] / 1000
                P95ms = $values[[int][Math]::Ceiling($values.Count * 0.95) - 1] / 1000
                MaxMs = $values[-1] / 1000
            }
        }
    }
} | Format-Table -AutoSize
$rows | Where-Object { $_.state -eq 'camera_error' -or [double]$_.capture_us -gt 120000 } | Select-Object elapsed_us,sequence,state,capture_us,age_us
$rows | Measure-Object -Property dropped_rows -Maximum
```

- `elapsed_us` 为程序追踪相对时间。`age_us` 从帧交付算到打点，含这段时间内的处理。不能把 `age_us` 和 `forward_us` 相加。`dropped_rows` 表示追踪行丢失，`sequence` 跳号也可能来自取最新帧策略。先查 `camera_error`、恢复计数和录像。
- `chase` 可同时包含搜索和追球。球阶段 `area` 对应过滤后的值。桶分支把 `forward_us`、`area` 写成 0，桶的面积要看桶日志和原图。爪动作与倒车等定时阶段可能没有逐帧记录。实际位置、动作完成和耗时由视频确认。
- 若使用本地仓库源码核对，追球、姿态和阶段记录在 `akars/src/robot.rs`，桶在 `akars/src/bucket.rs`，轮速映射在 `akars/src/motor.rs`，CSV 在 `akars/src/race_trace.rs`。车上程序摘要变化时，先确认实际字段。

## 第二场 · 用 60–90 分钟解决一个能复现的问题

从下列项目中选最早失败的环节。摆位固定，先复现 3 轮。修改一个因素后复测 5 轮，保留改动前后同角度录像。涉及电机、舵机和停车逻辑的版本回到架空检查。出现异常立即停，恢复已验证的版本。

### 1　能登录，但开跑没有动作

查本轮服务 PID、`[boot]` 的模型路径、`[hunt] waiting for first frame`、`first frame`、`first inference OK` 和后续搜索行。停在等帧就单独复测相机，出帧后停在推理就对刚拍的照片跑 `detect`。有搜索指令而轮不动时，在支架上复核左右轮、串口响应和底盘供电。架空能转、落地不动，再查地面阻力、电量和低速起步。记录两边是否一致。日志里的搜索动作只能证明程序走到了该分支。

**可选的编码器专项**。仅当本车版本提供 `encoder-probe`、车轮已经架空、任务已停止且串口未被占用时，在 A 单独运行。它初始化底盘并查询左右计数。静止读数能验证回读稳定性，不能证明轮子转动时计数正确。

```sh
/root/akars encoder-probe /dev/ttyS1 --watch --samples 30 --interval 200 2>&1 | tee /tmp/encoder-idle.log
```

查 30 次是否有 `error`、左右计数是否静止且无异常跳变。如果 `0x22` 无响应，保留日志并继续用地面标尺测位移，维持 `use_encoder_odom=false`。若静态回读良好，且上述架空停车、轮向和看护检查均已通过，才考虑单独校准方向。下一条自检会以速度指令 22 让两轮前转约 250 ms，服务停车命令管不到它。仍须架空、远离转动部件并准备物理断电。

```sh
/root/akars selfcheck /root/active.cvimodel --frames 60 --move-cal 2>&1 | tee /tmp/encoder-pulse.log
```

在 B 下载两份实际产生的日志。记录 `delta L/R` 的数值和正负。程序把任侧变化不足 20 计数判为不足。若一侧不转、方向异常或计数很小，先处理硬件或协议。通过校准也只说明方向有依据。准备启用里程计时，单独用带计数日志的版本做直线和转弯验证，避免和另一个串口程序并行。直线做 3 次，卷尺量实际距离和末端横偏。左右各转约 90° 做 3 次，地面画线量实际角度。将估计距离、角度分别与实测相减，核对左右轮计数、每转脉冲数、轮径和轮距。未验证前保持基线配置。

### 2　看不见球、追错球或转错方向

给每次漏检保留原图和标框图。正中清楚仍漏检时查模型摘要、球外观和图像颜色。静止能检、移动失效时对照相同光线和距离下的模糊、反光、镜头振动、取帧长尾和 `age_us`。先确认左右摆球时图像 `cx` 顺序，再观察落地时第一下转向和后续 `|off|`。一直朝相反方向转就停，分别排查镜像、轮序和方向。只有方向正确而反复左右摆动，才考虑将当前 `pd_kp=36` 下调约 5% 做一次对照，`pd_kd=2.4` 暂时保持。

### 3　能靠近却后退、推球或偏在爪边

1. 停机固定车身，标出夹爪中心投影及可夹区域。按车头到球心的实际距离，在预估抓点的前、中、后各放一排，建议相邻 2 cm。每排放左偏 2 cm、正中、右偏 2 cm 三个位置，逐点取图，记实际厘米、`cx`、宽度、下沿是否被截。手离开活动区后再做动态验证。在表现最佳的点重复 5 次，以实际抬球确认可抓区。
2. 记录最后几帧 `area / ema / off / centered`，量停稳时球心相对爪心的横纵向误差和车头滑行距离。建议用地面标尺逐帧量出开始明显减速到停稳的位移，注明这是视频估值。`area` 可能用球宽估距，不能直接换算成固定厘米。当前 `grab_area=0.30`，滞回下沿约 `0.282`，靠近时目标横坐标约 355 px。居中后还要满足驻留或稳定条件，`grab_confirm_ms=160`，框稳定可提前触发。
3. **总偏同侧**且已经排除相机松动、车身跑偏时，用实测最佳点 `cx` 减去当前目标估计修正方向，每次只改 `grab_offset_px` 3–5 px。**居中但冲过头**时先比较近场车速和帧龄，可单独把 `brake_lookahead_ms` 从 60 试到 70，或单独降低 `chase_speed_near`。**持续没居中**时预刹可能没有触发，优先排查转向。**每次都停太远**时核准画面与物理距离，确有证据再把 `grab_area` 每次调整 0.01。
4. 严重截断或有效面积达到 `grab_area_max=0.46` 会制动，连续异常可能触发 `unsafe range` 后退。区分 `clip=true` 和面积超限。保留这项保护，先排除贴得太近、镜头俯角异常和刹车过晚。

### 4　爪动了但没抓牢，或抓起来仍不找桶

逐帧看下爪时球是否被推开、闭合是否夹中、抬起是否滑脱。分别记空爪和实抓时的舵机回读、`ball held`、`empty`、`Missed` 或 `Unknown`。确认失败时程序可能重开爪回去追球。保留 `grab_verify=true`，把“实物有球但程序报空”和“实物没球但程序报持球”分开计数。比对 5 次真实持球和 5 次空夹样本，缺样可跨轮积累。若有机械卡滞、碰地或异响，先停机处理，不继续加力。空夹时不要手伸进爪内模拟阻力。

### 5　已持球，找不到桶或投不进

先确认是否出现 `bucket_find` 或桶搜索日志。比较同桶同角度空载图和实际持球时视野，查球、爪、桶沿和反光是否遮挡红色区域。正前、左右斜放各 3 轮，再加同色干扰物。每轮单独记录发现桶、稳定接近、桶前停稳、释放、真入桶、退离六个结果。

- 本地配置为红桶 HSV，通常需连续 3 帧确认。`area_brake=0.50` 后从 46 降到 28 的接近指令，`area_deposit=0.90` 且满足对准条件才进入投放制动。先测近处还能否看全桶、面积能否达到阈值、轮子能否低速继续动。
- 桶前绕圈查 `cx` 和车身转向，停得太远或撞桶就量爪投影相对桶沿的前后距离。实际释放点总偏一侧才试 `bucket_cx_offset_px`。释放过早或反弹时核对制动 350 ms、释放等待 1,000 ms、退离 1,200 ms 与实际位置。先把每次失败归到一项，下一组只改变这一项。

## 第三场 · 把内核稳定性和整车提速分开验收

### 先给当前版本做一次耐久验证

所有项目保持相同供电、相机、模型和配置。先在架空待机状态做 3 次正常冷启动。每次停稳、取回证据、`sync` 返回后再断电。别在写入期间故意断电。

1. 从上电开始计时，记录网口亮、首次可登录、服务待机、首次自检通过四个时间点。每次都跑一次 60 帧自检，分别保存为 `boot1.log`、`boot2.log`、`boot3.log`。若某次 SSH 一直没有连上，保留网卡状态和时间，下一次接调试串口从上电抓到故障处。早期 panic 和 SD 等待未必能写入卡上日志。
2. 待机时做一次网线拔插和重连，再传回同一张照片，比对车端 `sha256sum` 和电脑 `Get-FileHash`。核对 `/proc/aka00_eth` 前后变化。只有车轮架空、未运行控制程序时才做断线试验。另做一轮保持 SSH 空闲和一轮持续看日志，比较取帧、帧龄和失联情况。正式对照统一日志负载。
3. 正常停车后获取 `/root/akars-boot.log` 的 SHA-256、大小和最后几行，记录 `sync` 返回耗时。下次正常冷启动后，在再次运行 `run.sh` 前复核该文件、配置和程序的摘要。`/tmp` 只按临时目录使用。遇到摘要变化先排除启动脚本轮换。异常 I/O、`sync` 卡住、文件消失或不正常的零长度文件都要保留现场，暂停写入。先备份原卡，再在离线副本做文件系统检查。正常启动 3 次只覆盖这 3 次，不能证明 ext4 在所有场景都可靠。
4. 选一次冷启动后做 10 分钟取帧。另安排正常运动测试累积至少 10 个单球任务，观察后半段的帧龄、耗时、掉球率、延迟和电量变化。每轮单独停车复位。取帧长测期间不再启动其他相机程序。

**A · 架空并确认待机后运行**

```sh
/root/akars selfcheck /root/active.cvimodel --frames 200 --soak-secs 600 2>&1 | tee /tmp/soak600.log
```

**B · 下载并保留原始输出**

```powershell
scp.exe -F $cfg 'aka00-wired:/tmp/soak600.log' $out
```

**建议稳定性通过线**为 3/3 冷启动能登录并待机、3/3 自检通过，10 分钟内无读帧失败、无异常断联、无秒级取帧阻塞，能观测到的无效帧、恢复和 JPU 重置增量均为 0。250 ms 以上逐次定位。记录不完整时标为未验证。若 `uvc_p95_us` 升高，先看采集等待和 USB 链路。若 `jpu_p95_us` 或重置数升高，优先留解码日志。若前两项稳定、`age_us` 变大，再分解预处理、TPU、控制与日志开销。各阶段 P95 不可直接相加。

仓库 `kernel/check_ab.py` 另有专项门槛，要求指定目录、曝光条件、原始日志以及自检和追踪两组 P95 均改善至少 20%。如要验证该专项，按 `kernel/BUILD.md` 单独采集。现有 4 份取帧 CSV 只参与取帧可靠性对照。

### 按实际耗时决定先提速哪一段

- **抓取等待长**。本地三个等待值为 1,500、1,000、1,200 ms，合计 3.7 s 是配置值。动作时间为 0 的字段会回退到 `grab_move_time_ms=1000`。从慢放录像确认下爪完成后确有富余，再单独把 `grab_settle_pre_close_ms` 从 1,500 试到 1,400。保留动作完成余量和持球验证。出现推球、夹空、抬升掉落就回退。
- **远处追球慢**。先用胶带标两条已知距离的线，以同一车身参考点通过两线的时间差算实际 m/s。前提是两条线之间已走直、有足够刹停距离。当前 `smooth_approach=true` 用远近档插值，单改中档 `44` 不会改变这段计算。`min_speed=22` 和 `speed_scale=50` 有整数取整，直行输入 62、64 均映射到 35，65 才到 36。确认刹停余量后可只试 `chase_speed_far` 62 到 65，保持近档 27。弯道左右轮还会混入转向修正。
- **搜索换位长**。空场和球刚好出视野的场景分别计时，记录车头扫过 90° 所需时间、首次发现时间、每次换位位移、绕过球却没识别的次数。只在能保证网线不绕入车轮时测试，限制旋转范围。先分清盲区与漏检，再选搜索速度或换位间隔中的一项对照。
- **持球后慢**。拆分找桶和接近桶，分别对准桶正前方、左右方位。若主要耗在搜桶，先查摆桶方位、持球遮挡及初始搜索方向。若耗在低速接近，查车轮是否能克服地面阻力。释放和退离按实物余量评估。

### 如何选出比赛候选版

1. 把当前可靠版本记作 A，B 只改一处，留原始配置和摘要。核对实际生效值。先做同场景 5 轮筛查，出现失控、冲撞、臂卡滞、服务无法停车，立即停止，恢复基线并回到架空检查。
2. 正式对照时按 A、B、B、A 循环 5 次，每种配置各 10 轮。每个小组用同一球位、桶位、光照和相近电量。若比较内核，安排分批启动，记录启动顺序与电量，保持应用和配置相同。每次更换版本先验证待机和安全停车。无法维持条件一致时把差异写入记录，分组看结果。
3. 每种配置、每种摆位分开统计。建议正中每 10 轮首抓成功至少 9 轮，实际入桶至少 9 轮，危险事件为 0。首抓成功指第一次闭爪后确实抬起并持稳。未闭爪、未起步和人工中止的已启动任务都计入分母。另算已抓起后的入桶率和干净退离次数。失败耗时单列，统计每分钟进球数时计入所有失败和重试耗时。
4. 成功轮统计 `t6−t0` 中位数和 P90，P90 取升序第 `ceil(0.9 × 样本数)` 项。首抓率和入桶率均不降、中位数缩短至少 5%、P90 不变差时，进入下一轮复验。样本少或提升接近计时误差时，保留 A 并扩大样本。首场的 3 轮只用于排查。
5. 保留两版再测左偏、右偏、侧光、不同地面和电量，每次只增加一个变化。单球稳定后按 3 球、5 球、10 球递增，记录每次首见、抓错目标、转移目标、回头找已投球、碰桶、实际留桶数和首次故障。用同一轮次总时长算每分钟实际进球数。网线限制活动范围时只做局部场景，完整模拟留到已有可靠的无拖线启动和停车方式后。最后按当场赛制计时，单独复验候选版和可回退版。

## 收工交接

每轮一个编号，电脑文件夹、日志、追踪和视频同名。选择 1 轮最顺、1 轮典型失败和 1 轮重复失败，连同以下材料交接。涉及私钥和主机身份的文件留在本机。

- 场地照片、球桶坐标、镜头角度、电池状态、光照、版本或写卡记录、`start.txt`、实际 `akars.toml`。
- `check60.log`、`soak60.log`、有条件时的 `soak600.log`、静态球的原图和框图、红桶与无桶的图及日志。
- 各轮的 `akars-boot.log`、追踪 CSV、`end.txt`、侧拍视频。失联时附最后可见事件、是否物理断电及串口输出。缺失项目明确注明。
- 每轮写一行 `场次 / 编号 / 配置 / 摆位 / 首次异常 / 首抓 / 曾持球 / 留桶 / 退离 / 重试 / 干预 / t0…t7 / 失败耗时 / 备注`。未发生的动作留空。记录启动失败时说明是服务未启动，还是启动后没有动作。

最后确认车轮和机械臂已停，核查电脑上的文件确实能打开，在车端 `sync` 返回后退出并断电。下一场从最早出现且能复现的失败环节开始。
