# os-bot

2026「AI原点杯」全国高校机器人网球抓取大赛（SG2002 + StarryOS / ChenLongOS + Rust `akars`）代码与全轮次优化文档仓库。

## 仓库目录结构

- `akars/` — SG2002 RISC-V 网球抓取主控 Rust 程序（视觉预处理、TPU 异步推理、6 头原生 INT8 DFL 解码、连续 PD / 编码器速度控制、机械臂并发控制、SWAR+LUT 追桶、selfcheck 自检）
  - `akars/profiles/` — 三档比赛配置：`01-safe-baseline.toml`（安全基线）、`02-prelim-fast.toml`（线上初赛 1m 单球竞速）、`03-finals-10ball.toml`（线下决赛 10 球竞速）
  - `akars/models/` — Round 3/4 编译并在 CV181x 模拟器全量验证通过的原生 6 头模型（`tennis384-raw.cvimodel`、`tennis320-raw.cvimodel`、`tennis512-raw.cvimodel`）及 `SHA256SUMS`
  - `akars/scripts/` — 模型编译、模拟器验证、交叉编译、ext4 rootfs 打包、SD 卡装配与板端一键切换脚本（`switch-mode.sh`、`round4-chenlongos-akars.init`）
  - `akars/examples/` — 零堆分配热路径微基准（`round2_bench.rs` / `round3_bench.rs` / `round4_bench.rs`）
- `docs/iterations/` — 各轮次深度审计与优化方案文档
- 根目录引导与系统文件 — `starryos.uimg`、`fip.bin`、`aka-00-sg2002.dtb`、`boot_cmd.txt`、`aka-00-sg2002.zip`

> 注：`aka00-rootfs.img`（100 MiB）与 `aka00-round4-test-card.img`（164 MB）超过 GitHub 单文件 100 MB 限制，已由 `.gitignore` 排除，可通过 `akars/scripts/round4-rootfs.sh` 与 `akars/scripts/round4-card.py` 一键复现。

## 全轮次迭代文档索引

| 阶段 | 规划与审计文档 | 交付与验证报告 |
|---|---|---|
| 系统背景 & 初始规划 | [AGENT.md](AGENT.md)、[DEVELOPMENT.md](DEVELOPMENT.md)、[RACE-PLAN.md](RACE-PLAN.md) | — |
| Round 1（初版系统分析） | [docs/iterations/round1_optimization_plan.md](docs/iterations/round1_optimization_plan.md)（同步保留根目录 [optimization_plan.md](optimization_plan.md)） | [akars/RACE-HANDOFF.md](akars/RACE-HANDOFF.md) |
| Round 2（底层提速与 512 混合模型） | — | [akars/RACE-ROUND2.md](akars/RACE-ROUND2.md) |
| Round 3（原生 6 头 DFL + 异步 TPU + 里程计框架） | [docs/iterations/round2_audit_and_round3_plan.md](docs/iterations/round2_audit_and_round3_plan.md) | [akars/RACE-ROUND3.md](akars/RACE-ROUND3.md) |
| Round 4（硬件安全修复 + 384/320 极速模型 + 二次对抗审查加固） | [docs/iterations/round3_audit_and_round4_plan.md](docs/iterations/round3_audit_and_round4_plan.md) | [akars/RACE-ROUND4.md](akars/RACE-ROUND4.md) |

## 快速克隆与测试

```bash
git clone --recursive https://github.com/tsinghua-os-bot-2026F/os-bot.git
cd os-bot/akars
cargo test --locked
cargo run --release --locked --example round4_bench
```
