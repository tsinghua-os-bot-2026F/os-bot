# AKARS Calibration & Empirical Field Data

- [轮系标定](轮系标定-20261214.md)、[T01](T01.csv)、[相机 R3 采样 0](field-data/camera-20261213/camera-r3-0.csv)与[采样 32](field-data/camera-20261213/camera-r3-32.csv)保留原始数据。
- 12 月 18 日的[模型对比](records/model-compare-20261218/模型对比.md)、[曝光与地平线](records/p0-exposure-geometry-20261218/排查结论.md)和[远球复盘](records/p0-far-20261218/P0复盘.md)归入 records。
- [六张模型校准样图](race-samples/)供模型转换和对比脚本使用。完整实车采集保存在 field-data，仓库保留测试和标定检查所需的记录。

2026 年 12 月 16 日新增[相机时差自动标定步骤](../RACE-P0-P1.md#1-固定红桶标定相机与编码器的时差)。[静止对照和板端回放](field-data/lag-check-20261216) 包含正常摆位 `FcEOop`、红桶过近且上沿裁切 `niIIbM`、无红桶 `nLBmbn` 三组各 120 帧，另有 [70 项板端回放结果](field-data/lag-check-20261216/board-083542.log)。回放使用模拟电机。手动采集目录 `akars-field-*` 只用于时差诊断。正式候选需有两轮动力转向与独立变幅复测，验证后在对应采集目录的 `before/verified.json` 保存各轮时延、误差、配置和原始数据散列。

2026 年 12 月 15 日补充 `field-data/fullcal-eHCjBd`、五组 `grabcal-*` 和 `field-data/p01-20261215` 下的板端验证记录。`grabcal-McaoEm` 是最后独立取得的 10 次静态触发记录。`c9f8607f` 的 `board/SHA256SUMS` 对应首次静态采样和路线基准，`board/SHA256SUMS.replay` 对应加入批量图片推理的包。两包的主程序和配置相同。在 `akars` 目录运行 `python3 -B scripts/check_p01.py` 可复核两档候选参数。数据用途、自动标签的局限性和待实测项见 [P0 与 P1 验证手册](../RACE-P0-P1.md)。

本目录保存 AKA-00 赛用车经核验的标定参数文件及原始实测归档。完整文字汇总与统计表见 [docs/measurements-20261214.md](../../docs/measurements-20261214.md) 与 [轮系标定-20261214.md](轮系标定-20261214.md)。

当前候选 [f7d8739d](field-data/p01-20261215/f7d8739d) 提供按实时位姿更新的路线基准、两档静态观测及 `board/replay-all.log` 的 64 项 RISC-V 离线回归结果。目录内 `board/SHA256SUMS` 对应当前临时部署包。前版 [64dcc43e](field-data/p01-20261215/64dcc43e) 保留 `lag-static` 静止对照。动态相机时差仍待实测。

## 结构说明

- `aka00-20261213.json` — 车体几何、最佳抓球位、参照图像素量测与光学/轮系汇总（引用 `docs/image-1/`）
- `wheels-20261214.json` — 4 组手推编码器原始计数、12 段直行拟合与 9 段转向诊断
- `turns-20261214.json` — 拔线自主转向 `turns-auto-cKHkbg` 第 2–6 段有效轮距拟合（`scripts/round6-assist.sh` 校验入口）
- `field-data/` — 从板端提取并归档的原始实测数据：
  - `turns-auto-cKHkbg/` — 完整 6 段自主转向原始计数、串口驱动日志与车端拟合输出
  - `map-observe-20261213/` — Round 6 静态视觉-里程计联合观测 CSV、合成检验图与当时配置快照
  - `camera-20261213/` — SG2002 USB 相机 2048 帧内核压测 CSV 与日志（基线 vs v3-r3）
  - `chassis-20261213/` — 底盘 UART 握手验证、T01 复测与板端运行日志
  - `reference-bucket/` — 不同距离红桶实拍参照图（`K60/K100/K180/Kmin`）
