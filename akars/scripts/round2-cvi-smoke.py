import sys
from pathlib import Path

import cv2
import numpy as np
import pyruntime_cvi


def main():
    model = pyruntime_cvi.Model(sys.argv[1], output_all_tensors=False)
    tensor = model.inputs[0].data
    photos = sorted(Path(sys.argv[2]).glob('*.jpg'))
    if not photos:
        raise ValueError('no photos')
    print('input', tensor.shape, tensor.dtype, flush=True)
    for path in photos:
        bgr = cv2.imread(str(path))
        resized = cv2.resize(bgr, (512, 288))
        pixels = cv2.cvtColor(resized, cv2.COLOR_BGR2YUV_I420).ravel()
        if tensor.nbytes != pixels.nbytes:
            raise ValueError(f'I420 storage mismatch {tensor.nbytes} vs {pixels.nbytes}')
        tensor.reshape(-1)[:] = pixels
        model.forward()
        output = model.outputs[0].data.reshape(5, -1)
        index = np.argmax(output[4])
        print(path.name, 'score', float(output[4, index]), 'xywh', output[:4, index].tolist(), flush=True)


if __name__ == '__main__':
    main()
