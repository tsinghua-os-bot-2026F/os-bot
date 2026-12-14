# AKARS Calibration & Empirical Field Data

本目录保存 AKA-00 赛用车经核验的标定参数文件及原始实测归档。完整文字汇总与统计表见 [docs/measurements-20261214.md](../../docs/measurements-20261214.md) 与 [轮系标定-20261214.md](../../轮系标定-20261214.md)。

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
