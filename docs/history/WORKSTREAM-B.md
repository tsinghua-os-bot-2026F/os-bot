# 工作流 B 的上车与验收

## 当前可用的运行时

WSL 构建的板端程序位于 `akars/target/workstream-b/akars`。01 配置始终用 HSV，02、03 配置请求混合视觉。启动日志会显示模型实际类别数和生效模式。使用上一轮的单类模型可以直接测基线。换上通过实景验收的双类模型后，远距找桶与追球提示使用类别 1。靠近桶时由同向的大面积目标色接管，刹停时检查目标色和工作流 A 的停稳条件。03 还要求 YOLO 框内目标色比例达标。

## 采集和标注

在车上为每个位置、光照或时间段建立独立批次。连拍拍到的是原分辨率 JPEG，单次启动打开一次相机并预热一次。Ctrl-C 可结束本批次。

~~~sh
mkdir -p /tmp/ds/session01
akars capture --burst 80 --interval-ms 250 /tmp/ds/session01/arena
~~~

收集 250–400 张 640×360 原图，覆盖远距小球、贴底裁切、球堆和墙边球、运动模糊、真桶多角度以及红蓝衣物等硬负样本。专门保留约 15 张爪中持球图。每个 JPEG 配同名 YOLO 文本标签，空场和持球负例使用空文本。类别 0 标地上可抓网球，类别 1 标指定比赛桶的外廓。完整比例与框选规则见工作流 B 规格的 2.1 与 2.2 节。

## 训练、导出、量化

以下命令在 WSL 的 `akars` 目录执行。数据准备依赖 Pillow。训练环境使用 PyTorch、Torchvision、Ultralytics YOLOv8、ONNX、ONNX Runtime、NumPy、Pillow。使用带 TPU-MLIR 和 pyruntime_cvi 的环境执行编译与仿真。使用实际输出的 best.pt 路径。并列训练结果会由 Ultralytics 编号。

~~~sh
out=target/workstream-b
python scripts/workstream_b_dataset.py /path/to/capture-batches "$out/dataset"
python scripts/workstream_b_train.py "$out/dataset/data.yaml" --weights yolov8n.pt --epochs 135 --device 0
python scripts/workstream_b_export_raw6.py "$out/model/train/weights/best.pt" "$out/dataset/images/val" "$out/model"
bash scripts/workstream_b_compile_models.sh "$out/dataset"
~~~

数据按批次约 80/20 切分。请对照 split.json 确认验证集含同色衣物、横幅、反光和爪中持球场景。120 张校准图仅取自训练批次。两档模型分别输出六个静态 P3/P4/P5 张量，并用验证集全部锚点与完整 FP32 网络对拍。编译脚本先评估纯 INT8。召回下降超过 1 个百分点或框中心漂移超过 3 像素时，重编最后六个卷积为 BF16 并重新验收。评测 JSON 留在各分辨率的构建目录。

## 本轮核验

173 项 Rust 测试与 3 项 Python 管线测试通过，全目标 Clippy 通过。11 项主机基准各运行 300 次均为零堆分配。双类 384 和 320 解码 P50 分别为 2.3 和 1.8 微秒。旧 384、320 单类模型分别在 CV181x 模拟器上通过 6 张原卡球图和 4 帧合成负例。测试网络的两档 ONNX 在这 6 张图上通过全部锚点对拍。384 测试网络实际编译为纯 INT8 和六个输出 BF16 两版，二者均在有标签的验收夹具上被正确拒收。

按实际前向传播中 63 层卷积的输出尺寸与卷积核计数，指定标准 YOLOv8n P3/P4/P5 双类结构在 384×224 和 320×192 下分别需要 0.849 和 0.606 GMACs。规格中 0.43 和 0.30 GMACs 的估算偏低约一倍。板端前向时延需要在真实 SG2002 上测量。

当前仍缺少按采集批次标注的真场双类图像、独立硬负样本及对应的实车验收记录。以上测试均可从 `target/workstream-b/` 中的日志复核。

## 上板门槛

要求两个类别各自召回至少 98%，匹配正例的最低分至少 0.55，硬负样本在 0.45 门限下两类误报均为 0。量化框与 FP32 匹配框 IoU 至少 0.85，按 640×360 原图计算中心偏差最多 4 像素。达标后在测试卡上运行：

~~~sh
akars selfcheck /root/arena384-p345-2cls.cvimodel --frames 60
~~~

记录 TPU 前向 P95（门槛 10 ms）、板侧 ION 占用（最多 2.5 MB）和实际运行时采集到控制的帧率（28–30 FPS）。selfcheck 的固定帧推理统计用于前向耗时，端到端帧率从 hunt 的真实相机循环测量。最后放置同色衣物和纸箱做五轮连续抓投，记录干扰物劫持、撞桶和漏球次数，各项均须为零。

## 离线复验

~~~sh
cargo +stable test --locked
cargo +stable clippy --locked --all-targets -- -D warnings
cargo +stable run --release --locked --example round4_bench
AKARS_OUTPUT_DIR=target/workstream-b AKARS_TOOLCHAIN_DIR="$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0" bash scripts/race-cross.sh
python tests/workstream_b_pipeline.py
~~~

`target/workstream-b/fixtures/` 中的网络使用测试权重，专供重现导出、六头 INT8/BF16 编译和低召回拒收实验。比赛权重使用 `target/workstream-b/model/` 下经真场数据验收的产物。
