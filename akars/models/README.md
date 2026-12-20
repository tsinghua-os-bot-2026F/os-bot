# AKARS 模型

| 输入文件 | 用途 |
| --- | --- |
| `tennis384-raw.cvimodel` | 比赛与混合加载内核内置的 384 × 224 模型 |
| `tennis320-raw.cvimodel`、`tennis512-raw.cvimodel` | 离线卡打包和模型对照 |
| `yolov8n_tennis_v4.cvimodel` | 原厂 v4 模型，离线基线和回退使用 |
| `tennis.onnx` | 导出六个检测头的网络源文件 |

在此目录执行 `sha256sum -c SHA256SUMS` 检查模型输入。内核另用 [model.sha256](../../kernel/src/boot/model.sha256) 校验内置模型。

## 重新转换

在配置好 TPU-MLIR 的 Python 环境中，从 `akars/` 目录运行。导出脚本需要 ONNX、ONNX Runtime、NumPy 和 Pillow。六张[实车样图](../calibration/race-samples/)用于核验检测头与校准量化。

```bash
python scripts/export-raw-model.py models/tennis.onnx calibration/race-samples target/models
bash scripts/compile-models.sh
bash scripts/compile-model-512.sh
```

导出的 ONNX 和编译候选保存在 `target/models/`。正式使用前要核对转换环境、[模型对比](../calibration/records/model-compare-20261218/模型对比.md)和实车效果。脚本不会自动覆盖本目录的输入文件。
