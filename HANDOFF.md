# SG2002 相机内核交接

更新于 2026-12-12。**下一步是用 v3 自动测试镜像跑实车。** 目前只有 v1 和三份 v2 板端记录。v3 完成了构建、主机测试和模拟环境导出验证，实车成功率、最长阻塞和画面质量仍待测量。2026-12-12 晚复查过一张插入的测试卡：卷内只有镜像自带的引导文件、没有任何 `RUNxxxx`，全盘也没有 v3 实车记录，说明那次检查的卡没有产生结果；接下来仍需先上板跑 v3。已有数据的补充分析见 [实验记录](kernel/camera-board-test/README.md)。

## 新会话从这里开始

> 请先读根目录 HANDOFF.md 和 kernel/camera-board-test/README.md，检查本地 Git 状态。当前工作限于本地，不推送 GitHub，不创建 Fork 或 PR。若我已插入跑完 v3 的 TF 卡，先只读识别 BOOT 和所有新 RUN 目录，核对版本，归档原始文件，再比较首次成功率、最终成功率、JPU 超时、重取恢复、P95、最大耗时和超过 250 ms 的次数。若还没有 v3 实车数据，请明确列出待测项，保留现有基线。

仓库已从 `tsinghua-os-bot-2026F/os-bot` 的 `main` 接入。原始基点为 `269db2680b8c01856c727c8aaf4f24ca6b6d2edf`，内核集成提交为 `e266868e25ef408ac7e17b7cb360869c9262a1d4`，交接文档在随后的提交中。工作分支为 `feature/sg2002-camera-v3`，本地 `main` 包含本轮变更。远端未更新。已有本地提交时不用重复导入交付补丁。

```bash
git status --short --branch
git log -2 --oneline
git diff --stat 269db26..HEAD
```

## 文件在哪里

本轮整理后，相机实验统一放在 `kernel/`。旧对话中根目录下的 `camera-board-test/`、`sg2002-camera-builds/`、`vendor/` 和 `.build-tools/` 均已移入这里。以下均为从仓库根目录出发的相对路径。

| 要做的事 | 文件或目录 |
|---|---|
| 接着跑实车 | `kernel/camera-board-test/chenlongos-camera-autotest-v3.img`，164 MiB，整卡镜像 |
| 复测基线 | `kernel/camera-board-test/chenlongos-camera-autotest-v2.img`，同样为整卡镜像 |
| 查看内核产物 | `kernel/sg2002-camera-builds/starryos-sd-export-jpu-v3.uimg` 已装入测试镜像，`starryos-jpu-v3.uimg` 用于独立集成 |
| 核对历史数据 | [四个原始目录与三张报表](kernel/camera-board-test/results/) · [原始文件校验值](kernel/validation/board.sha256) |
| 复现或改代码 | [内核构建指南](kernel/README.md) · [新增源码](kernel/src/) · [上游补丁](kernel/patches/) · [测试](kernel/tests/) |
| 查看交付范围 | [本地交付说明](docs/camera-v3-delivery.md) · [验证记录](kernel/validation/README.md) |

整卡镜像、内核二进制、完整上游源码、编译缓存及 `delivery/` 均留在 Git 之外。仅拿到 Git 补丁的同学需要另取镜像或按指南构建。旧的 `kernel/camera-board-test/sg2002-camera-v3-records.zip` 记录了整理前的目录结构，新交接以本文件为准。根目录的 `starryos.uimg`、引导文件、`akars` 与模型保持原样。

## 已知结论

三组测试均为 640×360，预热 256 次，正式 1024 次。成功请求返回 460800 字节。下表分位数只统计成功请求，最大值包括失败请求。

| 版本 | 成功 | 成功率 | 正式 JPU 超时 | P50 / P95（ms） | 最大值（ms） |
|---|---:|---:|---:|---:|---:|
| v2 基线 | 1022/1024 | 99.8047% | 2 | 60.329 / 60.437 | 2055.433 |
| v2 DMA 复用 | 1019/1024 | 99.5117% | 5 | 60.327 / 60.445 | 2055.741 |
| v2 UVC 帧边界 | 1023/1024 | 99.9023% | 1 | 60.328 / 60.437 | 2055.298 |
| v3 JPU 恢复 | 待测 | 待测 | 待测 | 待测 | 待测 |

三轮各只有一个样本批次，无法据此断言 UVC 或 DMA 能改变超时概率。8 次失败的日志都出现 `status=0x4`，合计占用 16.444 秒。v1 的 CSV 只有表头，保留日志但排除在比较之外。详见 [分析口径](kernel/camera-board-test/README.md)。

v3 从基线单独开启 JPU 异常恢复。持续观察到输入空约 16 ms 后停止本次解码，其他未完成状态使用约 64 ms 的等待上限。确认软复位完成后，仅对首次持续缺输入重取一张新 JPEG。重取失败会返回错误，复位未确认时保留 DMA 缓冲区。16 ms 是 JPU 等待策略参数，整次取帧还包含 UVC、调度、复位和拷贝。JPEG 长度与 256 字节边界的关系仍是假设。

## 下一轮实车操作

1. 先备份卡上文件。用整卡写入工具将 `chenlongos-camera-autotest-v3.img` 写入**备用卡**。写入会覆盖分区，直接复制镜像到 BOOT 不会切换测试版本。保留比赛卡。
2. 固定摄像头、场景、光照和供电，保持车静止。断电插卡再开机，无需串口或 SSH。采样限时 180 秒，写盘后尝试关机。若无法判断是否关机，通电满 5 分钟后再断电取卡。
3. 同一镜像可重复开机，每次新建一个 `RUNxxxx`。建议 v3 和 v2 基线各测至少三轮，条件允许时交替测试。**重刷前先导出所有新目录。**
4. 在 Windows 的 BOOT 分区查看 `START.TXT` 和 `READY.TXT`。v3 应显示 `variant=jpu-v3`。正常导出需要 `csv_rows=1024` 且检查退出码为 0。`COMPLETE_WITH_ERRORS` 仍可能有完整 CSV。
5. 若只有 `START.TXT`、出现 `ERROR.TXT` 或 `UNMOUNT.TXT`、日志不齐或行数异常，单独保留整个目录排查。若连 `RUNxxxx` 目录都没有，说明测试没有真正开始（写卡或启动方式问题），先按第 1 步重刷，不要当作 v3 失败。不要把不完整轮次混入正式对比，也不要清空卡上的原件。

### 从 Windows 导入

先确认盘符和实际编号。以下示例从仓库根目录运行，假设 BOOT 是 `E:`，有两轮完成的测试。脚本只读卡，写入工作区。不要把示例盘符当成固定值。

```powershell
Get-Volume | Select-Object DriveLetter,FileSystemLabel,FileSystem,Size
Get-ChildItem -LiteralPath E:\ -Directory -Filter 'RUN*'
Get-Content E:\RUN0001\START.TXT,E:\RUN0001\READY.TXT
python -X utf8 kernel/camera-board-test/compare-runs.py --add E:\RUN0001 E:\RUN0002
```

如果本机的 Windows Python 启动器不可用，Debian WSL 也能运行分析工具。先确认相应盘符已挂载，或先把整份目录按原名复制到本地。脚本会按内容去重，重刷后同名但内容不同的目录会自动加后缀。

每轮应保存 `START.TXT`、`READY.TXT`、`TEST.TXT`、`FRAMES.CSV`、`KBOOT.LOG`、`KERNEL.LOG`、`CAMERA.LOG`。导入后检查 [汇总表](kernel/camera-board-test/results/comparison.csv)、[失败记录](kernel/camera-board-test/results/failures.csv) 和 [超时事件](kernel/camera-board-test/results/jpu-timeouts.csv)。

### 判断 v3 是否有效

- 按 `KERNEL.LOG` 的 `[JPU] Timeout!` 计数。`CAMERA.LOG` 是过滤副本，不能重复计数。预热与正式样本分开报告。v3 日志的 `request - 256` 对应正式 CSV 序号，`pass=2` 表示重取。
- 对比 `first_pass_success / csv_rows` 与 `success / csv_rows`。分别列出 `jpu_timeouts`、`retries`、`recovered` 和 `failed`。同一请求可能先超时再成功，也可能连续两次超时。
- 关注所有请求的平均值、最大值、超过 100/250 ms 的次数，以及成功帧 P50/P95/P99。复查所有长请求。合并多轮时累加成功数和请求数，用原始延迟重新计算分位数。
- 建议验收目标为消除 JPU 引起的秒级阻塞、最终成功率不低于同期基线、成功 P95 增幅低于 1 ms。若完全没有触发缺输入，继续积累样本。若出现 `reset_pending=true`、持续卡顿或图像异常，保留日志并回退。
- 先按 `mod_256` 分组，再使用同阶段的 `aligned_256` 和 JPEG 总数计算超时比例。还需要用动态画面检查花屏、色彩和重复帧，CSV 只能验证长度和返回码。

### 每轮应补充的现场信息

`日期 | 镜像 SHA-256 | 运行目录 | 摄像头 | 光照/场景 | 电源 | 预热错误 | 正式成功/总数 | 首次成功 | 超时/重取/恢复 | P95/最大值 | 异常画面 | 结论`

实测结束后保留新目录，更新报表和实验记录，给新增原始文件补充校验值。仅在有实车证据后更新 v3 结论。原始数据与历史镜像校验值应保持可追溯。
