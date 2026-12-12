"""Offline model-pipeline tests. Run with the TPU-MLIR Python environment."""

import hashlib
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from workstream_b_dataset import prepare, labels
from workstream_b_export_raw6 import decode_dense
from workstream_b_smoke import detections, evaluate_decision, match


class PipelineTests(unittest.TestCase):
    def test_disjoint_batches_with_training_only_calibration(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for group in range(5):
                batch = root / "captures" / str(group)
                batch.mkdir(parents=True)
                for index in range(50):
                    photo = batch / f"{index}.jpg"
                    Image.new("RGB", (640, 360), (group * 45, index * 4, 180)).save(
                        photo, quality=100, subsampling=0
                    )
                    photo.with_suffix(".txt").write_text(
                        ["", "0 0.5 0.5 0.1 0.1", "1 0.5 0.5 0.2 0.3"][index % 3]
                    )
            dataset = root / "prepared"
            prepare(root / "captures", dataset)

            def hashes(directory):
                return {
                    hashlib.sha256(path.read_bytes()).digest()
                    for path in directory.rglob("*.jpg")
                }

            training, validation, calibration = [
                hashes(dataset / path)
                for path in ("images/train", "images/val", "calib")
            ]
            self.assertEqual(
                (len(training), len(validation), len(calibration)), (200, 50, 120)
            )
            self.assertFalse(training & validation)
            self.assertTrue(calibration <= training)
            self.assertFalse(
                {p.name for p in (dataset / "images/val").iterdir()}
                & {p.name for p in (dataset / "images/train").iterdir()}
            )

    def test_invalid_annotation(self):
        with tempfile.TemporaryDirectory() as directory:
            label = Path(directory) / "frame.txt"
            for row in ("2 0.5 0.5 0.1 0.1", "1 nan 0.2 0.2 0.2", "0 0.97 0.5 0.2 0.2"):
                label.write_text(row)
                with self.assertRaises(ValueError):
                    labels(label)

    def test_two_classes_at_one_anchor_and_one_to_one_matching(self):
        arrays = []
        for stride in (8, 16, 32):
            rows, cols = 224 // stride, 384 // stride
            scores = np.full((1, 2, rows, cols), -20, dtype=np.float32)
            if stride == 8:
                scores[:, :, 2, 3] = 4
            arrays.extend((np.zeros((1, 64, rows, cols), np.float32), scores))
        candidates = detections(decode_dense(arrays, 384, 224), 384, 224)
        self.assertEqual([item[0] for item in candidates], [0, 1])
        self.assertEqual(len(match(candidates, candidates * 2, 0.85)), 2)

    def test_single_class_decode_and_box_clamping_for_640x480(self):
        arrays = []
        for stride in (8, 16, 32):
            rows, cols = 224 // stride, 384 // stride
            scores = np.full((1, 1, rows, cols), -20, dtype=np.float32)
            reg = np.zeros((1, 64, rows, cols), dtype=np.float32)
            if stride == 8:
                scores[0, 0, 0, 0] = 5.0
                reg[0, 15, 0, 0] = 20.0  # huge left extent -> must clamp to 0
                reg[0, 16 + 15, 0, 0] = 20.0  # huge top extent -> must clamp to 0
            arrays.extend((reg, scores))
        candidates = detections(decode_dense(arrays, 384, 224), 384, 224, img_w=640, img_h=480)
        self.assertEqual(len(candidates), 1)
        cls, _, box = candidates[0]
        self.assertEqual(cls, 0)
        self.assertGreaterEqual(box[0], 0.0)
        self.assertGreaterEqual(box[1], 0.0)
        self.assertLessEqual(box[2], 640.0)
        self.assertLessEqual(box[3], 480.0)

    def test_smoke_gate_triggers_bf16_retry_and_accepts_quant_only_hit(self):
        # INT8 passes all gates even if it caught an extra GT box FP32 missed (paired > 0).
        passed, code = evaluate_decision(
            np.array([0.99, 1.0]),
            np.array([0.98, 1.0]),
            [0.60, 0.70],
            0,
            0.90,
            2.0,
            [98, 50],
            final=False,
        )
        self.assertTrue(passed)
        self.assertEqual(code, 0)
        # INT8 fails worst_iou while FP32 was healthy -> must return 2 to try BF16 heads.
        passed, code = evaluate_decision(
            np.array([0.98, 0.99]),
            np.array([0.99, 0.99]),
            [0.60, 0.65],
            0,
            0.80,
            2.5,
            [98, 50],
            final=False,
        )
        self.assertFalse(passed)
        self.assertEqual(code, 2)
        # On --final, failure returns exit code 1.
        passed, code = evaluate_decision(
            np.array([0.98, 0.99]),
            np.array([0.99, 0.99]),
            [0.60, 0.65],
            0,
            0.80,
            2.5,
            [98, 50],
            final=True,
        )
        self.assertFalse(passed)
        self.assertEqual(code, 1)


if __name__ == "__main__":
    unittest.main()
