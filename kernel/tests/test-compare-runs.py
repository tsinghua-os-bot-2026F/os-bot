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

    def replace_both(self, old, new):
        # The parser cross-checks CAMERA.LOG against KERNEL.LOG, so keep both in sync.
        for name in ("CAMERA.LOG", "KERNEL.LOG"):
            self.replace(name, old, new)

    def edit_logs(self, edit):
        for name in ("CAMERA.LOG", "KERNEL.LOG"):
            path = self.src / name
            lines = edit(compare.read(path).splitlines())
            path.write_text("\n".join(lines) + "\n", encoding="utf-8")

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

    def make_v3(self):
        # A temporary synthetic event is used only to test the v3 parser: one
        # recoverable pass-1 timeout that consumes a second JPEG and succeeds.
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
        return self.src

    def test_recovered_timeout_belongs_to_a_success(self):
        self.make_v3()
        row, errors, events = compare.analyze(self.src)
        self.assertEqual((row["success"], row["first_pass_success"], row["jpu_timeouts"]), (1024, 1023, 1))
        self.assertEqual(errors, [])
        self.assertEqual((events[0]["attempt"], events[0]["final_errno"]), (621, 0))

    def test_r2_requires_matching_kernel_and_excludes_warmup_from_uvc_counts(self):
        self.make_v3()
        old = compare.archive(self.src)
        for name in ("START.TXT", "READY.TXT"):
            self.replace(name, "jpu-v3", "jpu-v3-r2")
        with self.assertRaisesRegex(ValueError, "kernel vs BOOT variant"):
            compare.archive(self.src)

        def revised(lines):
            for line in lines:
                if "cvi-camera jpu-v3:" in line:
                    count = int(line.split("jpeg=")[1].split()[0])
                    line = line.replace("jpu-v3:", "jpu-v3-r2:")
                    line += f" jpeg_bytes={count * 5000} same_fid=3 uvc_err=2"
                yield line

        self.edit_logs(revised)
        new = compare.archive(self.src)
        self.assertEqual(new.name, "jpu-v3-r2-RUN0001")
        report = compare.pooled_report([old.name, new.name])
        self.assertIn("[jpu-v3] ", report)
        self.assertIn("[jpu-v3-r2] ", report)
        self.assertIn("mean_jpeg_bytes=5000.0 same_fid_starts=12 uvc_error_packets=8", report)
        self.assertEqual(report.count("jpu_timeouts=1 retries=1 recovered=1"), 2)

        for name in ("START.TXT", "READY.TXT"):
            self.replace(name, "jpu-v3-r2", "jpu-v3-r3")
        with self.assertRaisesRegex(ValueError, "kernel vs BOOT variant"):
            compare.archive(self.src)
        self.replace_both("jpu-v3-r2:", "jpu-v3-r3:")
        fixed = compare.archive(self.src)
        self.assertEqual(fixed.name, "jpu-v3-r3-RUN0001")
        report = compare.pooled_report([new.name, fixed.name])
        self.assertIn("[jpu-v3-r3] ", report)
        for name in ("START.TXT", "READY.TXT"):
            self.replace(name, "jpu-v3-r3", "jpu-v3-r4")
        self.replace_both("jpu-v3-r3:", "jpu-v3-r4:")
        latest = compare.archive(self.src)
        self.assertEqual(latest.name, "jpu-v3-r4-RUN0001")
        self.assertIn("[jpu-v3-r4] ", compare.pooled_report([latest.name]))
        self.assertEqual(report.count("same_fid_starts=12 uvc_error_packets=8"), 2)

    def test_v3_rejects_duplicate_timeout_for_one_decode_pass(self):
        self.make_v3()

        def duplicate(lines):
            out = []
            for line in lines:
                out.append(line)
                if "[JPU] Timeout!" in line:
                    out.append(line)
            return out

        self.edit_logs(duplicate)
        with self.assertRaisesRegex(ValueError, "duplicate timeout"):
            compare.analyze(self.src)

    def test_v3_second_pass_requires_the_first_timeout(self):
        self.make_v3()
        self.replace_both("request=877 pass=1", "request=877 pass=2")
        with self.assertRaisesRegex(ValueError, "second timeout without retry"):
            compare.analyze(self.src)

    def test_v3_rejects_jpeg_count_disagreeing_with_retries(self):
        self.make_v3()
        self.replace_both("jpeg=257", "jpeg=256")
        with self.assertRaisesRegex(ValueError, "JPEG count"):
            compare.analyze(self.src)

    def test_v3_rejects_bad_jpeg_length_residue(self):
        self.make_v3()
        self.replace_both("jpeg_len=4096 mod_256=0", "jpeg_len=4095 mod_256=0")
        with self.assertRaisesRegex(ValueError, "length residue"):
            compare.analyze(self.src)

    def test_v3_rejects_unknown_timeout_flags(self):
        self.make_v3()
        self.replace_both("reset_pending=false", "reset_pending=maybe")
        with self.assertRaisesRegex(ValueError, "invalid v3 timeout flags"):
            compare.analyze(self.src)

    def test_v3_rejects_terminal_timeout_on_a_success(self):
        self.make_v3()
        self.replace_both("empty=true reset_pending=false",
                          "empty=false reset_pending=false")
        with self.assertRaisesRegex(ValueError, "terminal timeout on successful request"):
            compare.analyze(self.src)

    def test_v3_surfaces_unacknowledged_reset(self):
        self.make_v3()
        warning = ("[ 42.000000 0:28 starry_kernel::pseudofs::dev::cvi_usb_camera::recovery:35] "
                   "cvi-camera: JPU decode failed request=900 pass=1 error=ResetPending reset_pending=true")
        self.edit_logs(lambda lines: lines + [warning])
        run = compare.load_run(self.src)
        self.assertEqual(len(run.reset_warnings), 1)
        self.assertIn("request=900", run.reset_warnings[0])
        report = compare.pooled_report([compare.archive(self.src).name])
        self.assertEqual(report.count("reset_pending=true"), 1)

    def test_pool_uses_raw_success_latencies_and_separates_variants(self):
        v2 = compare.archive(self.src)
        self.make_v3()
        first = compare.archive(self.src)
        csv = self.src / "FRAMES.CSV"
        header, *samples = compare.read(csv).splitlines()
        # The second run has a very different P95. Pooling ranks the original
        # samples, so the answer is 80 ms, not the average of two percentiles.
        csv.write_text(header + "\n" + "".join(
            f"{i},80000000,460800,0\n" for i in range(1, len(samples) + 1)), encoding="utf-8")
        second = compare.archive(self.src)
        report = compare.pooled_report([first.name, v2.name, second.name])
        v3_report, v2_report = report.split("[uvc-eoi]")
        self.assertIn("first_pass_success=2046/2048 (99.9023%) success=2048/2048", v3_report)
        self.assertIn("success_p95_ms=80.000000", v3_report)
        self.assertIn("jpu_timeouts=2 retries=2 recovered=2", v3_report)
        self.assertIn("success=1023/1024", v2_report)
        self.assertNotIn("timeouts_per_jpeg", v2_report)
        self.assertNotIn(v2.name, compare.pooled_report([first.name]))
        self.assertFalse(list(compare.RESULTS.glob("*.csv")))

    def test_pool_excludes_warmup_and_counts_both_passes_of_one_failed_request(self):
        self.make_v3()
        self.replace("TEST.TXT", "1024/1024", "1023/1024")
        self.replace("READY.TXT", "result=COMPLETE", "result=COMPLETE_WITH_ERRORS")
        self.replace("FRAMES.CSV", "621,135000000,460800,0", "621,250000001,-1,5")
        self.replace("FRAMES.CSV", "1,60221080,", "1,250000000,")

        def timeouts(lines):
            event = next(line for line in lines if "[JPU] Timeout!" in line)
            first = next(i for i, line in enumerate(lines) if "cvi-camera jpu-v3:" in line)
            measured = lines.index(event)
            summary = next(i for i in range(measured, len(lines)) if "cvi-camera jpu-v3:" in lines[i])
            lines[first] = lines[summary]  # One successful recovery in warmup.
            lines[summary] = lines[summary].replace("recovered=1", "recovered=0")
            lines[summary + 1] = lines[summary + 1].replace("failed=0", "failed=1")
            lines.insert(measured + 1, event.replace("pass=1", "pass=2").replace(
                "jpeg_len=4096 mod_256=0", "jpeg_len=4097 mod_256=1"))
            lines.insert(first, event.replace("request=877", "request=1"))
            return lines

        self.edit_logs(timeouts)
        report = compare.pooled_report([compare.archive(self.src).name])
        self.assertIn("warmup_timeouts=1", report)
        self.assertIn("jpu_timeouts=2 retries=1 recovered=0", report)
        self.assertIn("aligned_256=1/4 (25.0000%) unaligned=1/1021", report)
        self.assertIn("over_250ms=1", report)
        self.assertIn("attempt=621 latency_ms=250.000001 errno=5", report)

    def test_pool_rejects_duplicate_data_and_unknown_names(self):
        first = compare.archive(self.src)
        copy = first.with_name(first.name + "-2")
        shutil.copytree(first, copy)
        with self.assertRaisesRegex(ValueError, "duplicate run"):
            compare.pooled_report([first.name, copy.name])
        with self.assertRaisesRegex(ValueError, "unknown archived run"):
            compare.pooled_report(["RUN0001"])


if __name__ == "__main__":
    unittest.main()
