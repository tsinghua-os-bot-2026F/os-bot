# AKA-00 实地测试卡

2026-12-13 · [完整镜像](../chenlongos-jpu-v3-r4-akars-field.img) · [SHA-256 清单](v3-r4-field.sha256) · [测试日志](v3-r4-field.log) · [应用](../../akars/target/field/akars)

**第一次只刷 `chenlongos-jpu-v3-r4-akars-field.img` 到备用 TF 卡。** 这是包含引导区、60 MiB FAT32 和 100 MiB ext4 的 164 MiB 整卡。默认启动不发出行驶、舵机动作或编码器校准指令，会初始化底盘和读取串口。架空并固定车轮，机械臂周围留空，安排人员看护电源。旧版 `hunt.img` 上电会运动。

本卡复用本机已校验的 `sd-export-jpu-v3-r4` 内核，自动记录到 BOOT，手动操作走主控串口。**没有 SSH 服务**。要验证以太网，请保留原[有线卡](../../有线调试说明.md)。本机直连网口处于断开状态，本次没有连接小车或写物理卡。

## 第一次上电

1. 从仓库根目录运行下方 PowerShell 校验。用整卡写入工具选择上面的 `.img`，核对备用卡容量和磁盘号后写入并校验。整卡写入会覆盖目标卡。取消 Windows 对 ext4 的格式化提示，安全弹出。
2. 保持 BOOT 根目录原样。在车头正前方约 1 m 放球，红桶稍偏离中线。插卡上电。先核验程序、配置和模型，执行 60 帧全车自检。通过后至少取帧 60 秒，再做 200 次推理及串口检查。通过后拍摄同一场景 3 张照片，逐张做球检测，并记录 HSV 桶检测。
3. 导出完成后程序尝试卸载 BOOT 并关机。取帧、推理和导出分阶段运行，60 秒只代表连续采集时长。确认关机和停止写卡后再断电取卡。读回 BOOT 最新的 `FLD0001`、`FLD0002` 等目录，完整复制到电脑。每次启动新建独立目录。

```powershell
$img = '.\kernel\chenlongos-jpu-v3-r4-akars-field.img'
(Get-Item -LiteralPath $img).Length -eq 171966464
(Get-FileHash -Algorithm SHA256 -LiteralPath $img).Hash -eq '7a4cd22dff445b05114e4bdfedeb0acdefea74318a9aad54cd03bc174af6f69d'
```

| 读回内容 | 判读方法 |
|---|---|
| `START.TXT`、`READY.TXT` | 仅有 START 表示中断。标准或长测应有 `result=PASSED`，各退出码均为 0。存在 `ERROR.TXT` 或 `UNMOUNT.TXT` 时先查写卡和卸载情况。 |
| `CHECK60.LOG`、`SOAK60.LOG` 或 `SOAK600.LOG` | 核对 640×360、命令应答、夹爪 PRAD、TPU、取帧 P50/P95、UVC/JPU/复制、无效帧、恢复、重置及最长请求。成功和失败的请求均计入最大值。首尾四分之一窗口的 P95 可排查运行后变慢。 |
| `review_warnings=1` | 查超过 250 ms 的请求、无效帧和串口警告。达到 1 秒、采集出错、诊断缺失、发生 UVC 恢复或 JPU 重置均不能通过整卡自检。若编码器不可读，保持里程计关闭。 |
| `IMG0.JPG` 至 `IMG2.JPG`、`BOX0.JPG` 至 `BOX2.JPG`、`DET0.LOG` 至 `DET2.LOG`、`HSV.LOG` | 原图和球标框同号。HSV 在相机帧上执行，球复检使用导出的 JPEG。空场景允许零检测，需人工对照真值判断误检、截断和中心位置。 |
| `HASH.TXT`、`HASH.LOG`、`AKARS.TOM`、`KERNEL.LOG` | 文件摘要、板端校验结果、生效的 TOML 副本和内核快照。自检失败时保留已完成的步骤，后续显示 SKIPPED。 |

## 切换测试

在断电取卡后，按需在 **BOOT 根目录** 新建一个同名空文件。一次只保留一个标记，移走标记即恢复标准自检。目录下只识别固定文件名，不运行外部脚本。

| 文件 | 下次启动行为 |
|---|---|
| 无 | 标准自检，60 秒连续采集，通过后拍照 |
| `SOAK600.TXT` | 标准自检后把连续采集延长到 600 秒，整段压力测试进程上限 780 秒 |
| `STATIC.TXT` | 仅校验文件并拍照、检测，跳过底盘、机械臂和长测。成功导出为 `result=CAPTURED` |
| `MANUAL.TXT` | 设置 UART 引脚后待机。需要已确认可用的主控 ttyS0 控制台，115200、8N1。由操作者单独发令 |

静态测试保持相机高度和俯角。在正前 1 m、左右各偏 25 cm、正前 0.5 m 和实际抓取点各拍 3 张。正前 1 m 应全对，总计至少 14/15。拍 3 张空场查误检。红桶另测正面、左右斜放、近距和侧光，各取前两张，至少 9/10 正确。再测无桶与其他红物干扰。图片、原始日志和录像保留相同轮号。

### 手动停车与归档

**先确认停车命令可随时输入。** 只在驱动轮架空并稳固、有人员看护电源时进行首次启动。下方分步执行。停止服务仅作用于它启动的后台任务，断开终端不会停车。夹爪、轮子或线缆异常时由看护人安全切断电源。

先查看状态，确认显示 `akars stopped` 再启动一轮。`status` 在待机时返回 1。

```sh
sh /etc/init.d/chenlongos-akars status
```

单独执行这一行会启动自主运动。每轮换新编号，确保 `/tmp/T01.csv` 和 BOOT 的 `T01` 均未使用。

```sh
AKARS_TRACE=/tmp/T01.csv sh /root/run.sh
```

观察到架空轮开始转动后立即执行停车命令。核对进程和实际车轮停稳。

```sh
sh /etc/init.d/chenlongos-akars stop
sh /etc/init.d/chenlongos-akars status
```

确认已停后归档，必须在启动下一轮前保存。目录存在时拒绝覆盖。关机后临时追踪会丢失。

```sh
sh /root/save-run.sh T01
```

BOOT 的 `T01/` 下应有 `T01.CSV`、`AKARS.LOG`、`AKARS.TOM`、`HASH.TXT` 和 `READY.TXT`。使用 T01–T03 连续三次验证停车。通过后再做正中 1 m 单球 T10–T12。投放、退离后会继续找球，需人工结束单轮。用录像确认真正夹起和入桶。最后停好车，退出 BOOT 目录，显式卸载并关机。

```sh
cd /root
sh /root/save-run.sh --poweroff
```

### 分析回传数据

在电脑端将整轮目录复制到 `card-logs`。使用 Python 3.10+ 从仓库根目录运行[统计工具](../../akars/scripts/field_report.py)。CSV 首行用 `version,layout,trial,first_grab,scored,seconds`。每轮写一行，首抓成功和实际入桶各填 0 或 1，失败也填耗时。成功轮从启动计至实际入桶，失败轮计至结束，布局和版本分开统计。

```sh
python3 -B akars/scripts/field_report.py card-logs/FLD0001
python3 -B akars/scripts/field_report.py card-logs/T10/T10.CSV --trials card-logs/trials.csv
```

- 追踪保留原有前八列，另记帧交接耗时、平滑前的有效面积、球心、偏差、居中状态和双轮 PWM。空白代表没有对应数据。PWM 是控制指令，不能代替实测轮速。纯定时动作的阶段切换单独记行。程序无法从松爪指令确认球已入桶。
- 成功轮统计中位数和最近秩 P90，每分钟进球数计入失败轮耗时。近场默认用面积平滑值区间 [0.30, 0.46)，可用 `--range` 调整。少量试跑只用于定位问题。按文档建议，在首抓和入桶率均不下降、有效中位耗时改善至少 5% 且 P90 不恶化时再保留提速方案。

## 本次改动与验证范围

- GitHub `main` 与本地 HEAD 均为 `fe27bd7`，本地 r4 改动保留。卡内为 [01 基线](../../akars/profiles/01-safe-baseline.toml) 和 v4 模型。远、中、近档 62/44/27，机械臂等待 1500/1000/1200 ms。同步取帧和推理，里程计、mmap、多球、地图关闭。[旧 r4 配置](v3-r4-original.toml)已单独归档。
- 附件中的两条近场记录按独立样本验证。瞄准点 x=355，两个样本的允许偏差均为 38 px。x=316 和 x=155 分别偏左 39 和 200 px，都应原地纠偏。连续有效近场观测显示将进入中心区或发生越轴时，程序先制动一帧再复测，保持原有抓取确认。发起取帧至检查时超过 250 ms 的观测会触发制动并丢弃。同步调用阻塞期间仍需等待其返回。
- 应用回归 191 → 195 项通过，Clippy 严格检查与统计工具 4 项测试通过。内核 host、MMIO、storage、r4 测试通过。复算仓库可用的 r3 实车 1024 帧全部成功，P95 为 60.431 ms，最大 60.663 ms。附件提及的另一批 4096 帧和旧整车原始日志未在本地取得。
- 单核 QEMU 模拟 USB 忙等时，后台采集交出帧后让出 CPU，交接 P95 从 49.92–49.96 ms 降至 0.57–0.76 ms。此项仅影响 `latest_frame=true`。8 ms 定时休眠的 P95 仍约 49 ms。默认同步档的实车速度待测。
- 真实应用在 QEMU 临时副本中换用通用 musl，连续两次正确报告缺相机、TPU、底盘和机械臂，未误报通过。另用模拟程序验证标准、600 秒参数、拍照导出和三轮手动启动、停止及归档。模拟没有等待实车 600 秒，也未驱动物理车轮。两类测试均检查 FAT。缺设备测试另做 ext4 日志回放与完整扫描。交付卡保留原厂玄铁 libc。
- 后续实车记录应覆盖三次冷启动、600 秒连续采集、停车、完整单球录像和正常关机后的日志摘要复核。以太网稳定性另用有线卡测试。暂不据此调整夹爪偏移、转向增益、车速或舵机等待。

## 重建和复查

准备 [r4 开发环境](v3-r4.md)、固定 SDK `6fa0d80a`、玄铁 V3.4.0、官方 `0.1.0` 底图、r4 的 `sd-export` FIT 和 QEMU 内核。以下在 Linux 或 WSL 仓库根目录执行，输出到新目录。重建的文件系统时间戳可能变化。

```bash
export PATH="$PWD/kernel/.build-tools/riscv64-linux-musl-cross/bin:$PWD/kernel/.build-tools/usr/bin:$PWD/kernel/.build-tools/usr/sbin:$PATH"
(cd akars && cargo +stable test --locked --offline -- --test-threads=1)
python3 -B akars/scripts/test_field_report.py
out=$(mktemp -d)
(cd akars && AKARS_OUTPUT_DIR="$out" bash scripts/race-cross.sh)
python3 -B kernel/scripts/make-r4-image.py --mode field --app "$out/akars" --output-dir "$out"
img="$out/chenlongos-jpu-v3-r4-akars-field.img"
bash kernel/tests/check-akars-qemu.sh "$img"
bash kernel/tests/check-field-qemu.sh "$img"
(cd kernel && sha256sum -c validation/v3-r4-field.sha256)
```

最后一行校验本机留存的交付物。整卡与构建产物受 `.gitignore` 排除，单独克隆代码后需要重建。
