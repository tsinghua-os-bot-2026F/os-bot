"""Exercise the guided board workflow offline, without opening a device."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

try:
    import tomllib
    import cv2
    import numpy as np
except ImportError:
    if __name__ == "__main__":
        raise
    raise unittest.SkipTest("camera calibration requires Python 3.11+, OpenCV and NumPy")

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import board_fit as fit

K = np.array([[486., 0., 321.], [0., 484., 182.], [0., 0., 1.]])
DIST = np.array([-.09, .02, .0004, -.0005, 0.])
POSES = [
    (0, 0, 400, 0, 0, 0),
    (-164, -80, 460, 0, 0, 0), (164, -80, 460, 0, 0, 0),
    (-164, 80, 460, 0, 0, 0), (164, 80, 460, 0, 0, 0),
    (0, 0, 400, 0, -25, 0), (0, 0, 400, 0, 25, 0),
    (0, 0, 435, 26, 0, 0), (0, 0, 435, -26, 0, 0),
    (-126, 0, 420, 0, 28, 0), (126, 0, 420, 0, -28, 0),
    (0, -62, 465, -25, 0, 0), (0, 62, 465, 25, 0, 0),
    (0, 0, 300, 0, 0, 0), (0, 0, 550, 0, 0, 20), (0, 0, 650, 0, 0, -20),
]


def projected(noise=0.05):
    rng = np.random.default_rng(741)
    points = []

    def add(xyz, angles):
        p = cv2.projectPoints(xyz, np.radians(angles), np.zeros(3), K, DIST)[0].reshape(-1, 2)
        points.append((p + rng.normal(0, noise, p.shape)).astype(np.float32))

    grid = fit.grid(20).astype(float)
    for u, v, z, rx, ry, rz in POSES:
        rot = cv2.Rodrigues(np.radians([rx, ry, rz]))[0]
        add((grid + [0, 50, 0]) @ rot.T + [u*z/486, v*z/484, z], [0., 0., 0.])
    for d, left in fit.PLACES:
        add(grid + [-left, -55, d+30] - [0, -40, 30], [1.2, 1.5, .75])
    return points


class CameraBoardTests(unittest.TestCase):
    def setUp(self):
        self.setup = fit.settings(100, 55)
        self.pts = projected()
        self.image = np.full((360, 640), 205, np.uint8)

    def test_scale_and_detection(self):
        self.assertAlmostEqual(fit.settings(99, 55)["square_mm"], 19.8)
        for a, b in [(92, 55), (100, 35), (100, float("nan"))]:
            with self.assertRaises(ValueError):
                fit.settings(a, b)
        self.assertIsNone(fit.detect(self.image))
        self.image.fill(255)
        for i in range(7):
            for j in range(10):
                if (i+j) % 2 == 0:
                    self.image[75+i*30:105+i*30, 170+j*30:200+j*30] = 0
        found = fit.detect(self.image)
        self.assertEqual(found.shape, (54, 2))
        np.testing.assert_allclose(found[[0, -1]], [[199.5, 104.5], [439.5, 254.5]], atol=.4)
        self.assertTrue(fit.quality(found, [found], False))

    def test_wrong_positions(self):
        lens = fit.fit_lens(self.pts[:fit.N], self.setup)
        for i in (fit.N + 2, fit.N + 6):
            self.assertTrue(fit.check_place(self.pts[i], fit.FIT[1], self.setup, lens))
        with self.assertRaises(ValueError):
            fit.fit_lens([self.pts[0]] * fit.N, self.setup)

    def test_resume_retake_validation_and_output(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp) / "标定"
            run = fit.Session(folder, self.setup)
            for i, p in enumerate(self.pts):
                if i in (7, fit.N, fit.N+len(fit.FIT)):
                    run = fit.Session(folder)
                    run.calculate()
                self.assertEqual(run.next, i)
                self.assertFalse(run.check(i, p), f"view {i+1}")
                run.capture(i, self.image, p)
            self.assertLess(run.lens["rms_px"], .12)
            self.assertAlmostEqual(run.lens["camera"]["fx"], 486, delta=4)
            self.assertAlmostEqual(run.fitted["camera"]["yaw_deg"], 1.5, delta=.5)
            self.assertAlmostEqual(run.fitted["camera"]["pitch_deg"], 1.2, delta=.5)
            self.assertEqual(run.fitted["train_rows"][1]["forward_mm"], 480)
            self.assertEqual(run.fitted["train_rows"][1]["left_mm"], 120)
            self.assertLess(max(r["error_mm"] for r in run.checks), 30.)
            first = run.result
            report = json.loads((first / "report.json").read_text(encoding="utf8"))
            self.assertTrue(report["passed"])
            self.assertEqual(len(report["validation"]), 3)
            for profile, source in self.setup["profiles"].items():
                data = tomllib.loads((first / profile).read_text(encoding="utf8"))
                expected = tomllib.loads(source)
                expected["camera"] = run.fitted["camera"]
                self.assertEqual(expected, data)
                self.assertFalse(data["camera"]["calibrated"])
                self.assertEqual((fit.ROOT / "profiles" / profile).read_text(encoding="utf-8-sig"), source)
            # An independent point reported at the wrong height must fail.
            run.capture(fit.TOTAL-1, self.image, self.pts[-1] + np.float32([0., 6.]))
            self.assertFalse(run.checks[-1]["passed"])
            self.assertFalse((run.result / "camera.json").exists())
            self.assertFalse((run.result / fit.PROFILES[0]).exists())
            self.assertTrue((first / "camera.json").exists())
            run.capture(fit.TOTAL-1, self.image, self.pts[-1])
            again = fit.Session(folder)
            again.calculate()
            self.assertEqual(again.result, run.result)
            self.assertTrue(all(r["passed"] for r in again.checks))
            self.assertEqual(len(list(folder.glob("*.png"))), fit.TOTAL+2)


if __name__ == "__main__":
    cv2.setNumThreads(3)
    unittest.main(verbosity=2)
