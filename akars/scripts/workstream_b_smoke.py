"""Compare CV181x and ONNX detections to independently annotated validation images."""

import argparse
import json
import runpy
from pathlib import Path

import numpy as np
from workstream_b_dataset import labels
from workstream_b_export_raw6 import decode_dense


def iou(first, second):
    overlap = np.maximum(
        0, np.minimum(first[2:], second[2:]) - np.maximum(first[:2], second[:2])
    ).prod()
    union = np.prod(first[2:] - first[:2]) + np.prod(second[2:] - second[:2]) - overlap
    return overlap / max(union, 1e-12)


def detections(dense, width, height, img_w=640, img_h=360, conf_thresh=0.45):
    scale = min(width / img_w, height / img_h)
    rw = min(width, max(2, int(round(img_w * scale)) & ~1))
    rh = min(height, max(2, int(round(img_h * scale)) & ~1))
    pad_x = ((width - rw) // 2) & ~1
    pad_y = ((height - rh) // 2) & ~1
    scale_vec = np.array([rw / img_w, rh / img_h], dtype=np.float64)
    padding = np.array([pad_x, pad_y], dtype=np.float64)
    bounds = np.array([img_w, img_h], dtype=np.float64)
    objects = []
    for category, scores in enumerate(dense[4:]):
        kept = []
        for index in np.argsort(-scores):
            if scores[index] < conf_thresh:
                break
            center = (dense[:2, index] - padding) / scale_vec
            half = dense[2:4, index] / (2.0 * scale_vec)
            p1 = np.clip(center - half, 0.0, bounds)
            p2 = np.clip(center + half, 0.0, bounds)
            if p2[0] <= p1[0] or p2[1] <= p1[1]:
                continue
            box = np.r_[p1, p2]
            if all(iou(box, prior) <= 0.5 for prior in kept):
                kept.append(box)
                objects.append((category, float(scores[index]), box))
    return objects


def evaluate_decision(
    recall,
    onnx_recall,
    minimum,
    negative_fp,
    worst_iou,
    center_error,
    paired_counts,
    final=False,
):
    loss = onnx_recall - recall
    passed = (
        float(np.min(recall)) >= 0.98
        and float(np.min(minimum)) >= 0.55
        and negative_fp == 0
        and all(count > 0 for count in paired_counts)
        and worst_iou >= 0.85
        and center_error <= 4.0
    )
    retry = (
        float(np.max(loss)) > 0.01
        or center_error > 3.0
        or (not passed and float(np.min(onnx_recall)) >= 0.98)
    )
    if retry and not final:
        return passed, 2
    return passed, (0 if passed else 1)


def match(reference, predictions, threshold):
    used = set()
    matches = {}
    for _, prediction in sorted(enumerate(predictions), key=lambda pair: -pair[1][1]):
        cls, score, box = prediction
        candidates = [
            (iou(box, rbox), index)
            for index, (rcls, _, rbox) in enumerate(reference)
            if rcls == cls and index not in used
        ]
        if candidates:
            overlap, index = max(candidates)
            if overlap >= threshold:
                matches[index] = prediction
                used.add(index)
    return matches


def dequant(tensor):
    array = tensor.data
    if array.dtype == np.uint16:
        return (array.astype(np.uint32) << 16).view(np.float32)
    if array.dtype.kind in "iu":
        return (array.astype(np.float32) - getattr(tensor, "zero_point", 0)) * float(
            tensor.qscale
        )
    return array.astype(np.float32)


def gates(data, model_path, reference_path, report, final=False):
    import cv2
    import onnxruntime as ort
    import pyruntime_cvi

    legacy = runpy.run_path(str(Path(__file__).with_name("round4-raw-smoke.py")))
    reference = ort.InferenceSession(
        str(reference_path), providers=["CPUExecutionProvider"]
    )
    _, _, height, width = reference.get_inputs()[0].shape
    model = pyruntime_cvi.Model(str(model_path), output_all_tensors=False)
    if len(model.outputs) != 6:
        raise ValueError("six outputs required")
    cls_channels = {
        t.data.shape[1] for t in model.outputs if len(t.data.shape) == 4 and t.data.shape[1] != 64
    }
    if len(cls_channels) != 1 or next(iter(cls_channels)) not in (1, 2):
        raise ValueError(f"unsupported classification channels: {sorted(cls_channels)}")
    nc = next(iter(cls_channels))
    tensor = model.inputs[0].data
    counts = np.zeros(nc, int)
    fp_hits = np.zeros(nc, int)
    quant_hits = np.zeros(nc, int)
    paired_counts = np.zeros(nc, int)
    minimum = [1.0] * nc
    worst_iou = 1.0
    center_error = 0.0
    negative_fp = 0
    negatives = 0
    quant_only_hits = 0
    photos = sorted(
        p
        for p in (data / "images/val").rglob("*")
        if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg", ".png"}
    )
    for photo in photos:
        image = cv2.imread(str(photo))
        if image is None:
            raise ValueError(f"bad frame {photo}")
        img_h, img_w = image.shape[:2]
        if img_w < 320 or img_h < 240 or img_w % 2 != 0 or img_h % 2 != 0:
            raise ValueError(f"unsupported frame size {img_w}x{img_h}: {photo}")
        packed = legacy["letterbox_bgr_to_i420_tensor"](
            image, width, height, tensor.nbytes != width * height * 3 // 2
        )
        tensor.view(np.uint8).reshape(-1)[:] = packed
        model.forward()
        heads = {tuple(t.data.shape): dequant(t) for t in model.outputs}
        arrays = [
            heads[(1, c, height // stride, width // stride)]
            for stride in (8, 16, 32)
            for c in (64, nc)
        ]
        quant = detections(
            decode_dense(arrays, width, height), width, height, img_w, img_h
        )
        packed_contig = legacy["letterbox_bgr_to_i420_tensor"](
            image, width, height, False
        )
        rgb = cv2.cvtColor(
            packed_contig.reshape(height * 3 // 2, width), cv2.COLOR_YUV2RGB_I420
        )
        fp_input = rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255
        raw = reference.run(None, {reference.get_inputs()[0].name: fp_input})[0][0]
        fp = detections(raw, width, height, img_w, img_h)
        ground = []
        for cls, x, y, w, h in labels(
            data
            / "labels/val"
            / photo.relative_to(data / "images/val").with_suffix(".txt")
        ):
            if cls >= nc:
                continue
            ground.append(
                (
                    cls,
                    1.0,
                    np.array(
                        [
                            (x - w / 2) * img_w,
                            (y - h / 2) * img_h,
                            (x + w / 2) * img_w,
                            (y + h / 2) * img_h,
                        ]
                    ),
                )
            )
            counts[cls] += 1
        if not ground:
            negatives += 1
            negative_fp += len(quant)
        qmatch = match(ground, quant, 0.5)
        fmatch = match(ground, fp, 0.5)
        for cls, _, _ in fmatch.values():
            fp_hits[cls] += 1
        for index, (cls, score, box) in qmatch.items():
            quant_hits[cls] += 1
            minimum[cls] = min(minimum[cls], score)
            if index not in fmatch:
                quant_only_hits += 1
                continue
            paired_counts[cls] += 1
            base = fmatch[index][2]
            worst_iou = min(worst_iou, iou(box, base))
            center_error = max(
                center_error,
                float(np.linalg.norm((box[:2] + box[2:] - base[:2] - base[2:]) / 2)),
            )
    if min(counts) == 0 or negatives == 0:
        raise ValueError("validation needs all active classes and labeled empty frames")
    recall = quant_hits / counts
    onnx_recall = fp_hits / counts
    passed, code = evaluate_decision(
        recall,
        onnx_recall,
        minimum,
        negative_fp,
        worst_iou,
        center_error,
        paired_counts,
        final=final,
    )
    result = dict(
        classes=nc,
        frames=len(photos),
        objects=counts.tolist(),
        recall=recall.tolist(),
        onnx_recall=onnx_recall.tolist(),
        min_score=minimum,
        negative_frames=negatives,
        negative_fp=negative_fp,
        min_iou=worst_iou,
        max_center_px=center_error,
        paired=paired_counts.tolist(),
        quant_only_hits=quant_only_hits,
        passed=passed,
    )
    report.write_text(json.dumps(result, indent=2))
    print(report.read_text())
    return code


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("dataset", "cvimodel", "full_onnx", "report"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--final", action="store_true")
    args = parser.parse_args()
    raise SystemExit(
        gates(args.dataset, args.cvimodel, args.full_onnx, args.report, args.final)
    )
