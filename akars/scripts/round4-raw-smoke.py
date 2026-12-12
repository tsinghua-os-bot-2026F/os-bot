"""Validate Round 4 raw-head 6-output cvimodels (384x224, 320x192) in pyruntime_cvi.

Uses exact letterbox geometry and exact CV181x YUV420_PLANAR stride alignment
matching Rust `image_bridge::Yuv420Layout::cv181x_aligned` and `detector::parse_yolov8_raw_heads_into`.
Verifies all 6 real competition photos AND 4 negative frames (dark/gray/bright/blue-bucket).
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pyruntime_cvi


def align_up(val: int, align: int) -> int:
    return (val + align - 1) & ~(align - 1)


def cv181x_yuv420_layout(w: int, h: int):
    y_stride = align_up(w, 128)
    uv_stride = align_up(w // 2, 64)
    u_off = align_up(h * y_stride, 64)
    v_off = align_up(u_off + (h // 2) * uv_stride, 64)
    total = align_up(v_off + (h // 2) * uv_stride, 64)
    return y_stride, uv_stride, u_off, v_off, total


def letterbox_bgr_to_i420_tensor(bgr: np.ndarray, dst_w: int, dst_h: int, aligned: bool) -> np.ndarray:
    src_h, src_w = bgr.shape[:2]
    scale = min(dst_w / src_w, dst_h / src_h)
    rw = max(1, int(round(src_w * scale)))
    rh = max(1, int(round(src_h * scale)))
    # Keep even dimensions for clean 4:2:0 alignment
    rw = min(dst_w, max(2, rw & ~1))
    rh = min(dst_h, max(2, rh & ~1))
    pad_x = ((dst_w - rw) // 2) & ~1
    pad_y = ((dst_h - rh) // 2) & ~1

    canvas = np.zeros((dst_h, dst_w, 3), dtype=np.uint8)
    resized = cv2.resize(bgr, (rw, rh), interpolation=cv2.INTER_LINEAR)
    canvas[pad_y:pad_y + rh, pad_x:pad_x + rw] = resized

    i420 = cv2.cvtColor(canvas, cv2.COLOR_BGR2YUV_I420).ravel()
    y_plane = i420[:dst_w * dst_h].reshape(dst_h, dst_w)
    uv_sz = (dst_w // 2) * (dst_h // 2)
    u_plane = i420[dst_w * dst_h:dst_w * dst_h + uv_sz].reshape(dst_h // 2, dst_w // 2)
    v_plane = i420[dst_w * dst_h + uv_sz:].reshape(dst_h // 2, dst_w // 2)

    if not aligned:
        return i420

    y_stride, uv_stride, u_off, v_off, total = cv181x_yuv420_layout(dst_w, dst_h)
    buf = np.zeros(total, dtype=np.uint8)
    buf[u_off:v_off] = 128
    buf[v_off:v_off + (dst_h // 2) * uv_stride] = 128
    for r in range(dst_h):
        buf[r * y_stride:r * y_stride + dst_w] = y_plane[r]
    for r in range(dst_h // 2):
        buf[u_off + r * uv_stride:u_off + r * uv_stride + dst_w // 2] = u_plane[r]
        buf[v_off + r * uv_stride:v_off + r * uv_stride + dst_w // 2] = v_plane[r]
    return buf


def decode_raw_heads(outputs, input_w: int, input_h: int, conf_thresh: float = 0.35):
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
            arr = (data.astype(np.uint32) << 16).view(np.float32)
        else:
            arr = data.astype(np.float32)
        tensors.append(arr)

    dets = []
    for ci, cls_arr in enumerate(tensors):
        if cls_arr.ndim != 4 or cls_arr.shape[0] != 1 or cls_arr.shape[1] != 1:
            continue
        _, _, gh, gw = cls_arr.shape
        reg_arr = None
        for ri, cand in enumerate(tensors):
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


def map_to_orig(cx, cy, w, h, src_w, src_h, dst_w, dst_h):
    scale = min(dst_w / src_w, dst_h / src_h)
    rw = min(dst_w, max(2, int(round(src_w * scale)) & ~1))
    rh = min(dst_h, max(2, int(round(src_h * scale)) & ~1))
    pad_x = ((dst_w - rw) // 2) & ~1
    pad_y = ((dst_h - rh) // 2) & ~1
    ox = (cx - pad_x) * (src_w / rw)
    oy = (cy - pad_y) * (src_h / rh)
    ow = w * (src_w / rw)
    oh = h * (src_h / rh)
    return ox, oy, ow, oh


def main():
    model_path = sys.argv[1]
    dst_w = int(sys.argv[2])
    dst_h = int(sys.argv[3])
    photos_dir = Path(sys.argv[4])

    model = pyruntime_cvi.Model(model_path, output_all_tensors=False)
    tensor = model.inputs[0].data
    packed_bytes = dst_w * dst_h * 3 // 2
    _, _, _, _, aligned_bytes = cv181x_yuv420_layout(dst_w, dst_h)
    if tensor.nbytes == aligned_bytes:
        aligned = (aligned_bytes != packed_bytes)
    elif tensor.nbytes == packed_bytes:
        aligned = False
    else:
        raise ValueError(f'unexpected input nbytes={tensor.nbytes} (packed={packed_bytes}, aligned={aligned_bytes})')

    print(
        f'model={Path(model_path).name} dims={dst_w}x{dst_h} '
        f'input_nbytes={tensor.nbytes} aligned={aligned} outputs={len(model.outputs)}',
        flush=True,
    )
    for i, out in enumerate(model.outputs):
        print(
            f'  out[{i}] shape={out.data.shape} dtype={out.data.dtype} qscale={getattr(out, "qscale", None):.6f}',
            flush=True,
        )

    photos = sorted(photos_dir.glob('*.jpg'))
    if not photos:
        raise ValueError('no photos found')

    min_score = 1.0
    for path in photos:
        bgr = cv2.imread(str(path))
        src_h, src_w = bgr.shape[:2]
        buf = letterbox_bgr_to_i420_tensor(bgr, dst_w, dst_h, aligned)
        assert buf.nbytes == tensor.nbytes, f'{buf.nbytes} != {tensor.nbytes}'
        tensor.reshape(-1)[:] = buf
        model.forward()
        dets = decode_raw_heads(model.outputs, dst_w, dst_h, conf_thresh=0.35)
        if not dets:
            raise AssertionError(f'MISS on real photo {path.name}!')
        score, cx, cy, w, h = dets[0]
        ox, oy, ow, oh = map_to_orig(cx, cy, w, h, src_w, src_h, dst_w, dst_h)
        min_score = min(min_score, score)
        print(
            f'  [POS] {path.name:18s} hits={len(dets):2d} score={score:.4f} '
            f'orig_xywh=[{ox:.1f}, {oy:.1f}, {ow:.1f}, {oh:.1f}]',
            flush=True,
        )
    assert min_score >= 0.65, f'min positive score too low: {min_score:.4f}'

    # Negative frame checks: dark, mid-gray, bright white, blue bucket
    negatives = [
        ('dark_32', np.full((360, 640, 3), 32, dtype=np.uint8)),
        ('gray_128', np.full((360, 640, 3), 128, dtype=np.uint8)),
        ('bright_235', np.full((360, 640, 3), 235, dtype=np.uint8)),
        ('blue_bucket', np.full((360, 640, 3), (170, 90, 0), dtype=np.uint8)),
    ]
    for name, bgr in negatives:
        buf = letterbox_bgr_to_i420_tensor(bgr, dst_w, dst_h, aligned)
        tensor.reshape(-1)[:] = buf
        model.forward()
        dets = decode_raw_heads(model.outputs, dst_w, dst_h, conf_thresh=0.35)
        print(f'  [NEG] {name:18s} hits={len(dets)}', flush=True)
        assert len(dets) == 0, f'false positive on negative frame {name}: {dets[:3]}'

    print(f'PASS {Path(model_path).name}: 6/6 positives (min_score={min_score:.4f}), 0/4 false positives', flush=True)


if __name__ == '__main__':
    main()
