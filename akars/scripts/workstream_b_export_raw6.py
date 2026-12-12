"""Export a fine-tuned two-class YOLOv8n and compare all anchors on every validation frame."""

import argparse
from pathlib import Path
from types import MethodType

import numpy as np


def decode_dense(outputs, width, height):
    result = []
    nc = None
    for index, stride in enumerate((8, 16, 32)):
        regression, logits = outputs[index * 2 : index * 2 + 2]
        rows, cols = height // stride, width // stride
        if (
            regression.shape != (1, 64, rows, cols)
            or logits.ndim != 4
            or logits.shape[0] != 1
            or logits.shape[1] not in (1, 2)
            or logits.shape[2:] != (rows, cols)
            or (nc is not None and logits.shape[1] != nc)
        ):
            raise ValueError(
                f"invalid P{index + 3} raw shapes {regression.shape} {logits.shape}"
            )
        nc = logits.shape[1]
        bins = regression.reshape(4, 16, -1)
        weights = np.exp(bins - bins.max(axis=1, keepdims=True))
        left, top, right, bottom = (
            weights * np.arange(16, dtype=np.float32)[None, :, None]
        ).sum(axis=1) / weights.sum(axis=1)
        anchors = np.arange(rows * cols)
        scores = 1 / (1 + np.exp(-np.clip(logits.reshape(nc, -1), -80, 80)))
        result.append(
            np.vstack(
                (
                    (anchors % cols + 0.5 + (right - left) / 2) * stride,
                    (anchors // cols + 0.5 + (bottom - top) / 2) * stride,
                    (left + right) * stride,
                    (top + bottom) * stride,
                    scores,
                )
            )
        )
    return np.concatenate(result, axis=1)


def rgb_input(photo, width, height):
    from PIL import Image

    with Image.open(photo) as source:
        rgb = source.convert("RGB")
        scale = min(width / rgb.width, height / rgb.height)
        rw = min(width, max(2, int(round(rgb.width * scale)) & ~1))
        rh = min(height, max(2, int(round(rgb.height * scale)) & ~1))
        canvas = Image.new("RGB", (width, height))
        canvas.paste(
            rgb.resize((rw, rh), Image.Resampling.BILINEAR),
            ((width - rw) // 2, (height - rh) // 2),
        )
    return np.asarray(canvas, dtype=np.float32).transpose(2, 0, 1)[None] / 255


def export(weights, photos, out):
    import onnx
    import onnxruntime as ort
    import torch
    from ultralytics import YOLO

    paths = sorted(
        p
        for p in photos.rglob("*")
        if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg", ".png"}
    )
    if not paths:
        raise ValueError("validation images required")
    out.mkdir(parents=True, exist_ok=True)
    for width, height in ((384, 224), (320, 192)):
        tag = f"arena{width}-p345-2cls"
        net = YOLO(str(weights)).model.cpu().float().fuse().eval()
        head = net.model[-1]
        if (
            head.nc != 2
            or tuple(head.stride.tolist()) != (8, 16, 32)
            or head.reg_max != 16
        ):
            raise ValueError(
                "weights must have two classes, strides 8/16/32 and 16 DFL bins"
            )
        if [net.names[i] for i in range(2)] != ["tennis_ball", "bucket"]:
            raise ValueError(f"unexpected class order {net.names}")
        head.export, head.format, head.dynamic = True, "onnx", False
        dummy = torch.zeros(1, 3, height, width)
        full, raw = out / f"{tag}-full.onnx", out / f"{tag}.onnx"
        options = dict(input_names=["images"], opset_version=12, dynamo=False)
        with torch.no_grad():
            net(dummy)
            torch.onnx.export(
                net, dummy, str(full), output_names=["detections"], **options
            )

            def forward_raw(self, features):
                return tuple(
                    output
                    for i, feature in enumerate(features)
                    for output in (self.cv2[i](feature), self.cv3[i](feature))
                )

            head.forward = MethodType(forward_raw, head)
            names = [
                f"{name}_p{level}" for level in (3, 4, 5) for name in ("reg", "cls")
            ]
            torch.onnx.export(net, dummy, str(raw), output_names=names, **options)
        onnx.checker.check_model(str(raw))
        onnx.checker.check_model(str(full))
        sessions = [
            ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            for path in (raw, full)
        ]
        for photo in paths:
            inputs = {"images": rgb_input(photo, width, height)}
            decoded = decode_dense(sessions[0].run(None, inputs), width, height)
            reference = sessions[1].run(None, inputs)[0][0]
            delta = np.abs(decoded - reference)
            if not (delta[:4].max() < 1e-3 and delta[4:].max() < 1e-5):
                raise ValueError(
                    f"{photo}: max box/score delta {delta[:4].max()} {delta[4:].max()}"
                )
        print(f"{tag}: {len(paths)} validation images, all anchors passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("weights", "val_images", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    export(args.weights, args.val_images, args.out)
