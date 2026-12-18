import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


script = Path(__file__).resolve().parents[1] / "scripts/camera-distance-exposure.py"
spec = importlib.util.spec_from_file_location("camera_distance_exposure", script)
sweep = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sweep)


class ExposureSweep(unittest.TestCase):
    plan = dict(minimum_frames=30, min_rate=0.8, min_run=5, discard_frames=8,
                distances_m=[1.5, 1.75, 2], repeats=1, exposures_100us=[0, 40, 60, 80])

    def sample(self, request=40, flags=1, actual=78, frames=150, hits=141):
        # 16:02 field failure: manual mode was confirmed, but 40 came back as 78.
        rows = ["seq,skipped,ball_detected,ball_score_milli,ball_area_ppm"]
        for i in range(1, 143):
            hit = i != 89 if hits == 141 else i <= hits
            rows.append(f"{i},0,{int(hit)},739,1983")
        diag = (f"camera_delta=CameraDiag {{ frames_ok: {frames}, ctrl_flags: {flags}, "
                f"cur_exposure_100us: {actual}, invalid_frames: 0, uvc_recoveries: 0, jpu_resets: 0 }}\n"
                f"quality frames=142 ball_frames={hits} mean_y=97.5")
        return sweep.trial("test", 1.5, 1, request, "\n".join(rows).encode(), diag.encode(), self.plan)

    def test_clamp_and_checkpoint(self):
        sample = self.sample()
        self.assertTrue(sample["stable"] and sample["adjusted"])
        self.assertEqual((sample["requested"], sample["exposure"]), ("4ms", "7.8ms"))
        self.assertEqual(sample["longest_ball_run"], 88)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            sweep.save_results(folder, [sample], self.plan)
            self.assertTrue((folder / "results.csv").is_file())
            sweep.save_results(folder, [sample, self.sample(80, actual=80)], self.plan)
            summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual([r["exposure_100us"] for r in summary], [78, 80])

    def test_unconfirmed_modes_excluded(self):
        bad = [self.sample(flags=0, actual=0), self.sample(flags=3), self.sample(actual=0),
               self.sample(request=0), self.sample(frames=142)]
        self.assertTrue(all(not t["valid"] and not t["stable"] for t in bad))
        self.assertEqual(sweep.summarize_metrics(bad, self.plan), [])
        auto = self.sample(0, flags=0, actual=0, hits=1)
        self.assertTrue(auto["valid"] and not auto["stable"])
        self.assertEqual(auto["exposure"], "auto+AWB")

    def test_aliases_cannot_inflate_range_or_repeats(self):
        results = [self.sample(), self.sample(60)]
        report, = sweep.summarize_metrics(results, dict(self.plan, repeats=2))
        self.assertIsNone(report["max_stable_distance_m"])
        report, = sweep.summarize_metrics(results + [dict(results[0], distance_m=2)], self.plan)
        self.assertEqual(report["requested_100us"], [40, 60])
        self.assertEqual(report["stable_distances_m"], [1.5, 2])
        self.assertEqual(report["max_stable_distance_m"], 1.5)
        report, = sweep.summarize_metrics([self.sample(), self.sample(60, hits=1)], self.plan)
        self.assertIsNone(report["max_stable_distance_m"])


if __name__ == "__main__":
    unittest.main()
