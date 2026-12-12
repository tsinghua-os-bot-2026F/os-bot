"""Exercise archive guards and v3 event correlation, without writing to the raw archive."""
import importlib.util
import shutil
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "camera-board-test"
SPEC = importlib.util.spec_from_file_location("compare", ROOT / "compare-runs.py")
compare = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(compare)


class CompareTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.src = Path(temp.name) / "RUN0001"
        compare.RESULTS = Path(temp.name) / "archive"
        compare.RESULTS.mkdir()
        shutil.copytree(ROOT / "results" / "uvc-eoi-v2-RUN0001", self.src)

    def replace(self, name, old, new):
        path = self.src / name
        body = compare.read(path)
        self.assertIn(old, body)
        path.write_text(body.replace(old, new), encoding="utf-8")

    def test_duplicate_attempt_never_published(self):
        self.replace("FRAMES.CSV", "\n622,", "\n621,")
        with self.assertRaisesRegex(ValueError, "bad sample"):
            compare.archive(self.src)
        self.assertFalse(list(compare.RESULTS.iterdir()))

    def test_idempotence_and_distinct_runs_after_reflash(self):
        first = compare.archive(self.src)
        self.assertEqual(first, compare.archive(self.src))
        self.replace("FRAMES.CSV", "\n1,60221080,", "\n1,60221081,")
        other = compare.archive(self.src)
        self.assertNotEqual(first, other)
        self.assertIn("\n1,60221080,", compare.read(first / "FRAMES.CSV"))

    def test_rejects_unmatched_logs(self):
        self.replace("CAMERA.LOG", "[JPU] Timeout!", "missing")
        with self.assertRaisesRegex(ValueError, "log mismatch"):
            compare.analyze(self.src)

    def test_recovered_timeout_belongs_to_a_success(self):
        # A temporary synthetic event is used only to test the v3 parser.
        for name in ("START.TXT", "READY.TXT"):
            self.replace(name, "uvc-eoi", "jpu-v3")
        self.replace("READY.TXT", "COMPLETE_WITH_ERRORS", "COMPLETE")
        self.replace("TEST.TXT", "1023/1024", "1024/1024")
        self.replace("FRAMES.CSV", "621,2055298480,-1,5", "621,135000000,460800,0")
        for name in ("CAMERA.LOG", "KERNEL.LOG"):
            output = []
            for line in compare.read(self.src / name).splitlines():
                if "[JPU] Timeout!" in line:
                    line += " elapsed_us=16000 jpeg_len=4096 mod_256=0 request=877 pass=1 empty=true reset_pending=false"
                if "cvi-camera profile:" in line:
                    active = int("failed=1" in line)
                    output.append(line.split("cvi-camera profile:")[0] +
                                  f"cvi-camera jpu-v3: jpeg={256+active} aligned_256=1 retries={active} recovered={active}")
                    line = line.replace("failed=1", "failed=0")
                output.append(line)
            (self.src / name).write_text("\n".join(output), encoding="utf-8")
        row, errors, events = compare.analyze(self.src)
        self.assertEqual((row["success"], row["first_pass_success"], row["jpu_timeouts"]), (1024, 1023, 1))
        self.assertEqual(errors, [])
        self.assertEqual((events[0]["attempt"], events[0]["final_errno"]), (621, 0))


if __name__ == "__main__":
    unittest.main()
