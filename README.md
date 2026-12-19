# os-bot

2026「AI原点杯」全国高校机器人网球抓取大赛（SG2002 + StarryOS / ChenLongOS + Rust `akars`）代码、内核补丁与全轮次优化文档仓库。

**首次上板**　使用 [r4 实地测试卡与操作说明](kernel/validation/v3-r4-field.md)。整卡默认上电自检、连续取帧、拍照并把结果写到 BOOT。首次测试架空车轮。旧版 `hunt` 卡上电会自主行驶并操作机械臂。

## 仓库目录结构

- `akars/` — SG2002 RISC-V 网球抓取主控 Rust 程序（工作流 A 运动/抓取控制、工作流 B 视觉/混合追桶、工作流 C 相机控制与零拷贝消费、TPU 异步推理、6 头原生 INT8 DFL 解码、selfcheck 自检）
  - `akars/profiles/` — 比赛配置档：`01-safe-baseline.toml`、`02-prelim-fast.toml`、`03-finals-10ball.toml`、`race-card.toml`
  - `akars/models/` — CV181x 模拟器全量验证通过的原生 6 头模型（`tennis384-raw.cvimodel`、`tennis320-raw.cvimodel`、`tennis512-raw.cvimodel`）及 `SHA256SUMS`
  - `akars/scripts/` — 模型训练/导出/量化/编译、模拟器验证、交叉编译、ext4 rootfs 打包、SD 卡装配与板端切换脚本
  - `akars/examples/` — 零堆分配热路径微基准（`round2_bench.rs` / `round3_bench.rs` / `round4_bench.rs`）
  - `akars/tests/` — 红桶抗干扰、工作流 B 流水线及工作流 C 相机内核契约测试
- [kernel/](kernel/README.md) — SG2002 相机 JPU 恢复实验，含固定版本源码补丁、无人值守 TF 卡测试、实车原始记录与复现命令
- `workstream-c/` — 路线 C StarryOS 内核 & `sg200x-bsp` 独立测试卡候选交付包（**待真机六项签核，未替换根目录原厂基线 `starryos.uimg`**）
  - `workstream-c/patches/` — 4 阶段（`phase0`/`c1`/`c2a`/`c2b`）各自相对固定上游提交（`tgoskits@88d98bd`、`sg200x-bsp@222ae7d`）的独立补丁
  - `workstream-c/out/` — 4 阶段 FIT 内核镜像（`phase0`/`c1`/`c2a`/`c2b`）、最新 SG2002 `out/app/akars` 及完整 `SHA256SUMS`
  - `workstream-c/verify/` — UVC/JPU 主机驱动模拟单测与 A/B 量化门槛脚本单测
  - `workstream-c/build.sh`、`verify-fit.sh`、`check_ab.py`、`README.md` — 离线构建、FIT 验签与实车验收脚本
- `docs/iterations/` — 各轮次深度审计、系统路线图与工作流 A/B/C 详细规格文档
- 根目录引导与系统基线文件 — 原厂已验证基线 `starryos.uimg`、`fip.bin`、`aka-00-sg2002.dtb`、`boot_cmd.txt`、`aka-00-sg2002.zip`

> 注：`aka00-rootfs.img`（100 MiB）超过 GitHub 单文件 100 MB 限制，已由 `.gitignore` 排除；`workstream-c/{tgoskits,sg200x-bsp}` 上游源码整仓克隆与构建缓存亦已排除，可通过固定提交配合 `workstream-c/patches/*.patch` 与 `workstream-c/build.sh` 完整复现。

## 全轮次迭代文档索引

| 阶段 | 规划与审计文档 | 交付与验证报告 |
|---|---|---|
| 系统背景 & 初始规划 | [AGENT.md](AGENT.md)、[DEVELOPMENT.md](DEVELOPMENT.md)、[RACE-PLAN.md](RACE-PLAN.md) | — |
| Round 1（初版系统分析） | [docs/iterations/round1_optimization_plan.md](docs/iterations/round1_optimization_plan.md)（同步保留根目录 [optimization_plan.md](optimization_plan.md)） | [akars/RACE-HANDOFF.md](akars/RACE-HANDOFF.md) |
| Round 2（底层提速与 512 混合模型） | — | [akars/RACE-ROUND2.md](akars/RACE-ROUND2.md) |
| Round 3（原生 6 头 DFL + 异步 TPU + 里程计框架） | [docs/iterations/round2_audit_and_round3_plan.md](docs/iterations/round2_audit_and_round3_plan.md) | [akars/RACE-ROUND3.md](akars/RACE-ROUND3.md) |
| Round 4（硬件安全修复 + 384/320 极速模型 + 二次对抗审查加固） | [docs/iterations/round3_audit_and_round4_plan.md](docs/iterations/round3_audit_and_round4_plan.md) | [akars/RACE-ROUND4.md](akars/RACE-ROUND4.md) |
| Round 5 系统路线图（Workstream A–E） | [docs/iterations/round5_system_roadmap.md](docs/iterations/round5_system_roadmap.md) | — |
| Workstream A（编码器闭环、并发落爪、瞬停投桶） | [docs/iterations/workstream_a_spec.md](docs/iterations/workstream_a_spec.md) | 集成于 `akars/` |
| Workstream B（双类别融合追桶、轻量模型训练量化流水线） | [docs/iterations/workstream_b_spec.md](docs/iterations/workstream_b_spec.md) | [akars/WORKSTREAM-B.md](akars/WORKSTREAM-B.md) |
| Workstream C（StarryOS UVC 控曝/白平衡、FID/JPU、只读 mmap） | [docs/iterations/workstream_c_spec.md](docs/iterations/workstream_c_spec.md)、[docs/iterations/sg2002_kernel_race_review.md](docs/iterations/sg2002_kernel_race_review.md) | [workstream-c/README.md](workstream-c/README.md) |
| 相机内核 v1–v3（独立于应用轮次） | [构建和上车指南](kernel/README.md) | [实验报告](kernel/camera-board-test/README.md) · [实车对照表](kernel/camera-board-test/results/comparison.csv) |

## 相机内核实验

三轮 v2 实车测试共完成 3072 次正式取帧，8 次失败各耗时约 2.055 秒。v3 针对 JPU 持续缺输入加入限时等待、复位确认和一次重取。[r3 首轮实车测试](kernel/validation/v3-r3.md) 正式取帧 1024 次均首次成功。可用备用卡运行 [无人值守测试](kernel/README.md#生成无人值守测试卡)。

`kernel/` 的 r4 提供实地测试卡、相机专项卡、akars 自检卡和自动运行卡。[Workstream C](workstream-c/README.md) 使用另一组内核和 `akars selfcheck`，从 Phase 0 开始验收。两套补丁各自基于固定上游版本，分别构建、测试和归档。根目录的 `starryos.uimg` 保留原厂版本。

**有线联调** 使用[有线调试说明](有线调试说明.md)。`wired-r3` 将线上 `1dc0c71` 的相机恢复、C906 DMA 映射和 JBD2 校验合入有线内核，保留 `akars` 的诊断接口和 SD 单块轮询。`14` 安装基于 R3 的 `wired-hybrid`，启用 ELF 加载优化和内置 384 模型，保留 SSH 和手动抓球，不自动预热。`12` 仍选原 `wired12`，`13` 连接小车。合并版实车性能待测。另见[刷卡与备份](刷卡说明.md)和[实机测试清单](实机测试说明.md)。

从仓库根目录运行以下命令即可复算已有实车数据，无需板卡或交叉工具链。

```bash
python3 kernel/camera-board-test/compare-runs.py
```

## 快速克隆与测试

```bash
git clone --recursive https://github.com/tsinghua-os-bot-2026F/os-bot.git
cd os-bot/akars
cargo test --locked
cargo run --release --locked --example round4_bench

# 校验路线 C 补丁、镜像与应用哈希
cd ../workstream-c
sha256sum -c out/SHA256SUMS
python3 -B -m unittest discover -s verify -p test_ab.py
```
