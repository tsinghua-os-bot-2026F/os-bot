"""Validate raw-head 6-output cvimodel in pyruntime_cvi using the exact Rust DFL decode math."""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pyruntime_cvi


def decode_raw_heads(outputs, input_w=512, input_h=288, conf_thresh=0.35):
    logit_thresh = math.log(conf_thresh / (1.0 - conf_thresh))
    tensors = []
    for out in outputs:
        data = out.data
        qscale = getattr(out, 'qscale', 1.0)
        if data.dtype == np.int8:
            arr = data.astype(np.float32) * float(qscale)
        elif data.dtype == np.uint8:
            zp = getattr(out, 'zero_point', 0)
            arr = (data.astype(np.float32) - float(zp)) * float(qscale)
        elif data.dtype == np.uint16:
            # BF16 stored as uint16
            arr = (data.astype(np.uint32) << 16).view(np.float32)
        else:
            arr = data.astype(np.float32)
        tensors.append((arr, out.data.dtype, float(qscale)))

    dets = []
    for ci, (cls_arr, _, _) in enumerate(tensors):
        if cls_arr.ndim != 4 or cls_arr.shape[0] != 1 or cls_arr.shape[1] != 1:
            continue
        _, _, gh, gw = cls_arr.shape
        reg_arr = None
        for ri, (cand, _, _) in enumerate(tensors):
            if ri != ci and cand.shape == (1, 64, gh, gw):
                reg_arr = cand
                break
        if reg_arr is None:
            continue
        stride_x = input_w / gw
        stride_y = input_h / gh
        cls_flat = cls_arr.reshape(-1)
        hits = np.flatnonzero(cls_flat > logit_thresh)
        if hits.size == 0:
            continue
        reg_4x16 = reg_arr.reshape(4, 16, -1)
        bins = np.arange(16, dtype=np.float32)
        for idx in hits:
            logit = float(cls_flat[idx])
            score = 1.0 / (1.0 + math.exp(-max(-80.0, min(80.0, logit))))
            if score <= conf_thresh:
                continue
            vals = reg_4x16[:, :, idx]
            exps = np.exp(vals - vals.max(axis=1, keepdims=True))
            dist = (exps * bins[None, :]).sum(axis=1) / exps.sum(axis=1)
            gx = (idx % gw) + 0.5
            gy = (idx // gw) + 0.5
            x1 = (gx - dist[0]) * stride_x
            y1 = (gy - dist[1]) * stride_y
            x2 = (gx + dist[2]) * stride_x
            y2 = (gy + dist[3]) * stride_y
            dets.append((score, (x1 + x2) * 0.5, (y1 + y2) * 0.5, x2 - x1, y2 - y1))
    dets.sort(key=lambda item: item[0], reverse=True)
    return dets


def main():
    model_path = sys.argv[1]
    photos_dir = Path(sys.argv[2])
    model = pyruntime_cvi.Model(model_path, output_all_tensors=False)
    tensor = model.inputs[0].data
    photos = sorted(photos_dir.glob('*.jpg'))
    if not photos:
        raise ValueError('no photos')
    print('model', Path(model_path).name, 'input', tensor.shape, tensor.dtype, 'outputs', len(model.outputs), flush=True)
    for i, out in enumerate(model.outputs):
        print(f'  out[{i}] name={getattr(out, "name", "")} shape={out.data.shape} dtype={out.data.dtype} qscale={getattr(out, "qscale", None)}', flush=True)
    for path in photos:
        bgr = cv2.imread(str(path))
        resized = cv2.resize(bgr, (512, 288))
        pixels = cv2.cvtColor(resized, cv2.COLOR_BGR2YUV_I420).ravel()
        if tensor.nbytes != pixels.nbytes:
            raise ValueError(f'I420 storage mismatch {tensor.nbytes} vs {pixels.nbytes}')
        tensor.reshape(-1)[:] = pixels
        model.forward()
        dets = decode_raw_heads(model.outputs, 512, 288, conf_thresh=0.35)
        if dets:
            score, cx, cy, w, h = dets[0]
            print(f'{path.name} hits={len(dets)} score={score:.4f} xywh=[{cx:.1f}, {cy:.1f}, {w:.1f}, {h:.1f}]', flush=True)
        else:
            print(f'{path.name} hits=0', flush=True)


if __name__ == '__main__':
    main()
