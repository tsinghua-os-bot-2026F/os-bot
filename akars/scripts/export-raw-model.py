"""Compare full YOLO outputs to sparse raw-head DFL on race-card photographs."""
import argparse
import hashlib
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
from onnx import TensorProto, helper
from PIL import Image


def session(model):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    return ort.InferenceSession(str(model), options, providers=['CPUExecutionProvider'])


def expose_heads(model, output):
    graph = onnx.load(model)
    del graph.graph.output[:]
    names = {name for node in graph.graph.node for name in node.output}
    required = []
    for level in range(3):
        for branch, channels in [(2, 64), (3, 1)]:
            name = f'/model.22/cv{branch}.{level}/cv{branch}.{level}.2/Conv_output_0'
            assert name in names, name
            required.append(name)
            graph.graph.output.append(helper.make_tensor_value_info(name, TensorProto.FLOAT, [1, channels, None, None]))
    reachable = set(required)
    selected = []
    for node in reversed(graph.graph.node):
        if reachable.intersection(node.output):
            selected.append(node)
            reachable.update(node.input)
    del graph.graph.node[:]
    graph.graph.node.extend(reversed(selected))
    onnx.checker.check_model(graph)
    onnx.save(graph, output)


def prepare(photo, width, height):
    with Image.open(photo) as source:
        rgb = source.convert('RGB')
        scale = min(width / rgb.width, height / rgb.height)
        size = (round(scale * rgb.width), round(scale * rgb.height))
        rgb = rgb.resize(size, Image.Resampling.BILINEAR)
    canvas = Image.new('RGB', (width, height))
    canvas.paste(rgb, ((width - size[0]) // 2, (height - size[1]) // 2))
    return np.asarray(canvas, dtype=np.float32).transpose(2, 0, 1)[None] / 255


def verify(heads, reference, width, height, threshold):
    offset = 0
    count = 0
    maximum = 0.0
    for regression, logits in zip(heads[::2], heads[1::2]):
        rows, columns = logits.shape[-2:]
        stride = width // columns
        assert columns * stride == width and rows * stride == height
        scores = 1 / (1 + np.exp(-np.clip(logits.ravel(), -80, 80)))
        block = reference[0, :, offset:offset + scores.size]
        np.testing.assert_allclose(scores, block[4], atol=1e-6)
        indices = np.flatnonzero(scores >= threshold)
        values = regression.reshape(4, 16, -1)[:, :, indices]
        if indices.size:
            weights = np.exp(values - values.max(axis=1, keepdims=True))
            left, top, right, bottom = (weights * np.arange(16)[None, :, None]).sum(axis=1) / weights.sum(axis=1)
            cx = (indices % columns + 0.5 + (right - left) / 2) * stride
            cy = (indices // columns + 0.5 + (bottom - top) / 2) * stride
            boxes = np.stack([cx, cy, (left + right) * stride, (top + bottom) * stride])
            error = np.max(np.abs(boxes - block[:4, indices]))
            maximum = max(maximum, float(error))
            np.testing.assert_allclose(boxes, block[:4, indices], atol=1e-3, rtol=1e-5)
        offset += scores.size
        count += indices.size
    assert offset == reference.shape[2]
    return count, maximum


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('photos', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    raw = args.output / 'tennis-raw.onnx'
    expose_heads(args.model, raw)
    complete, sparse = session(args.model), session(raw)
    photos = sorted(args.photos.glob('*.jpg'))
    if not photos:
        raise ValueError('no JPEG samples')
    print('onnx_sha256', hashlib.sha256(args.model.read_bytes()).hexdigest())
    for width, height in [(640, 480), (640, 384), (512, 288)]:
        for photo in photos:
            inputs = {complete.get_inputs()[0].name: prepare(photo, width, height)}
            reference = complete.run(None, inputs)[0]
            count, error = verify(sparse.run(None, inputs), reference, width, height, 0.35)
            print(f'{width}x{height} {photo.name} max_score={reference[0,4].max():.4f} anchors={count} max_coord_delta_px={error:.6f}', flush=True)


if __name__ == '__main__':
    main()
