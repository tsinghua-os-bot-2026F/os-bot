"""Fine-tune standard P3/P4/P5 YOLOv8n on a prepared arena dataset."""

import argparse
from pathlib import Path


def train(dataset, weights, epochs, device):
    from ultralytics import YOLO

    output = Path(__file__).resolve().parents[1] / "target/workstream-b/model"
    if epochs < 1:
        raise ValueError("--epochs must be positive")
    if not (120 <= epochs <= 150):
        print(f"[warn] recommended race fine-tuning range is 120..150 epochs (got {epochs})")
    model = YOLO(str(weights))
    head = model.model.model[-1]
    if list(head.stride.tolist()) != [8, 16, 32]:
        raise ValueError("standard P3/P4/P5 weights required")
    model.train(
        data=str(dataset.resolve()),
        epochs=epochs,
        imgsz=384,
        rect=False,
        multi_scale=True,
        close_mosaic=15,
        hsv_h=0.012,
        hsv_s=0.5,
        hsv_v=0.45,
        fliplr=0.5,
        flipud=0.0,
        degrees=8.0,
        device=device,
        project=str(output),
        name="train",
        seed=42,
    )
    best = Path(model.trainer.best)
    result = YOLO(str(best)).val(
        data=str(dataset), imgsz=384, device=device, project=str(output), name="val"
    )
    for category, metrics in zip(
        result.box.ap_class_index, zip(result.box.ap50, result.box.r)
    ):
        print(
            f"{result.names[int(category)]} AP50={metrics[0]:.4f} Recall={metrics[1]:.4f}"
        )
    print(best)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data_yaml", type=Path)
    parser.add_argument("--weights", default="yolov8n.pt")
    parser.add_argument("--epochs", type=int, default=135)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    train(args.data_yaml, args.weights, args.epochs, args.device)
