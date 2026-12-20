import contextlib
from decimal import Decimal
from io import StringIO
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import check_ab


class Evidence:
    def __init__(self, text):
        self.text = text

    def read_text(self, **kwargs):
        return self.text

    def open(self, **kwargs):
        return StringIO(self.text)


class Gates(unittest.TestCase):
    def test_soak(self):
        text = (
            "[selfcheck] camera kernel diag: copy_avg=0.000ms recov=0 jpu_reset=0 "
            "flags=0x7 exp=80 frames=18000 copy_p95_us=0 mmap=true\n"
            "[selfcheck] [OK] camera 18000 frames: avg=32.000ms p95=33.000ms (30.00 fps) "
            "p50=32.000ms seconds=600.000 gaps_over_2_periods=0\n"
            "[selfcheck] RESULT: ALL CORE CHECKS PASSED\n"
        )

        def run(log):
            return check_ab.selfcheck(Evidence(log), 60, candidate=True, soak=True, mapped=True)

        with contextlib.redirect_stdout(StringIO()):
            self.assertEqual(run(text), 33)
        for original, replacement in [("600.000", "599.999"), ("recov=0", "recov=1"),
                                      ("jpu_reset=0", "jpu_reset=1"), ("0x7", "0x4"),
                                      ("mmap=true", "mmap=false"), ("exp=80", "exp=0"),
                                      ("[OK]", "[FAIL]"), ("frames=18000", "frames=17999")]:
            with self.assertRaises(ValueError):
                run(text.replace(original, replacement))

    def test_trace_and_threshold(self):
        text = "state,capture_us,dropped_rows\n" + "chase,8000,0\n" * 19 + "turn,32000,0\n"
        with contextlib.redirect_stdout(StringIO()):
            self.assertEqual(check_ab.trace(Evidence(text)), 8)
            check_ab.improvement("boundary", Decimal(10), Decimal(8))
            with self.assertRaises(ValueError):
                check_ab.improvement("below", Decimal(10), Decimal("8.001"))
        for invalid in ["", text.replace("turn", "camera_error"), text.replace("32000,0", "32000,1")]:
            with self.assertRaises(ValueError):
                check_ab.trace(Evidence(invalid))

    def test_missing_file(self):
        with self.assertRaises(FileNotFoundError):
            check_ab.selfcheck(Path("missing-test-evidence.log"), 200)
