import csv
import itertools
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import lag_calibrate as cal


def synthetic(cfg, sweep, delay, gain=1.10, period=40):
    """Generate independent fixed-bucket observations with integer pixel edges."""
    clock = np.arange(0.0, 10200.0, period)
    midpoint = clock - 9.0
    amplitude = np.array([410, 500, 460, 430, 485] * 2 if sweep == "Verify" else [480] * 10)
    amplitude[1::2] *= -1
    if sweep == "Right":
        amplitude *= -1
    nodes = [0, *amplitude, 0]

    def ticks(ts):
        pos = np.zeros_like(ts)
        for i, (a, b) in enumerate(itertools.pairwise(nodes)):
            f = np.clip((ts - 950 - i * 795) / 520, 0.0, 1.0)
            pos += (b - a) * (0.5 - 0.5 * np.cos(np.pi * f))
        return pos

    scale = math.pi * cfg["chassis"]["wheel_diameter_mm"] / cfg["motor"]["ppr"] / cfg["chassis"]["wheel_base_mm"]
    enc = ticks(clock).round().astype(int)
    turn = ticks(midpoint - delay) * 2 * scale * gain
    cam = cfg["camera"]
    depth = 1100 * np.cos(turn) - cam["forward_mm"]
    cx = cam["cx"] + cam["fx"] * 1100 * np.sin(turn) / depth
    width = cam["fx"] * cam["bucket_diameter_mm"] / depth
    lo, hi = (cx - width / 2).round(), (cx + width / 2).round()
    rows = [
        {
            "sequence": i + 1,
            "kind": "Bucket",
            "alignment": "Ok",
            "left_ticks": int(n),
            "right_ticks": int(n),
            "encoder_at_us": int(100000 + clock[i] * 1000),
            "midpoint_us": int(100000 + midpoint[i] * 1000),
            "image_width": 640,
            "image_height": 360,
            "cx": float(hi[i] + lo[i]) / 2,
            "cy": 160,
            "width": float(hi[i] - lo[i]),
            "height": 146,
        }
        for i, n in enumerate(enc)
    ]
    return rows, nodes


class DelayTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.paths = [self.root / name for name in cal.PROFILES]
        self.before = []
        for p in self.paths:
            raw = cal.revised((ROOT / "profiles" / p.name).read_bytes(), 0)
            self.before.append(raw)
            p.write_bytes(raw)
        self.cfg = cal.tomllib.loads(self.before[0].decode())

    def trials(self, delays=(18, 20, 19)):
        paths = []
        for sweep, d in zip(cal.SWEEPS, delays):
            folder = self.root / sweep
            folder.mkdir()
            paths.append(folder)
            (folder / "profile.toml").write_bytes(self.before[int(sweep == "Verify")])
            data, nodes = synthetic(self.cfg, sweep, d)
            with (folder / "samples.csv").open("w", newline="", encoding="utf8") as f:
                w = csv.DictWriter(f, fieldnames=list(data[0]))
                w.writeheader()
                w.writerows(data)
            log = [f"[lag] sweep={sweep} pwm=28 segments=11"]
            for i, n in enumerate(nodes[1:], 1):
                log.append(f"[lag] brake leg={i} ticks={n},{n}")
            log.extend(
                [
                    f"[observe] usable_frames={len(data)} skipped=0 encoder_errors=0 resets=0",
                    "[lag] stationary, BRAKE and STOP sent",
                    f"[lag] complete sweep={sweep} segments=11",
                ]
            )
            (folder / "run.log").write_text("\n".join(log) + "\n")
            (folder / "map.csv").write_text("simulated\n")
        return paths

    def test_delay_scale_and_frame_rates(self):
        for delay in (18, 45, 100, 150):
            for gain in (0.95, 1.0, 1.12):
                for period in (40, 60):
                    with self.subTest(delay=delay, gain=gain, period=period):
                        fit, _ = cal.analyze(synthetic(self.cfg, "Verify", delay, gain, period)[0], self.cfg)
                        self.assertAlmostEqual(fit["delay_ms"], delay, delta=2)
                        self.assertAlmostEqual(fit["gain"], gain, delta=0.02)

    def test_reject_bad_clocks_motion_and_alignment(self):
        rows, _ = synthetic(self.cfg, "Left", 20)
        for field, value in [
            ("midpoint_us", -100),
            ("encoder_at_us", 0),
            ("sequence", 999),
            ("alignment", "PoseGap"),
            ("left_ticks", 2048),
            ("width", 0),
            ("cx", "nan"),
        ]:
            with self.subTest(field=field):
                bad = rows.copy()
                bad[100] = dict(rows[100], **{field: value})
                with self.assertRaises(ValueError):
                    cal.analyze(bad, self.cfg)
        for delay, gain in [(0, 1.0), (170, 1.0), (25, 1.37)]:
            with self.assertRaises(ValueError):
                cal.analyze(synthetic(self.cfg, "Left", delay, gain)[0], self.cfg)
        with self.assertRaises(ValueError):
            cal.analyze([dict(r, left_ticks=0, right_ticks=0) for r in rows], self.cfg)

    def test_no_interval_over_clipped_or_missing_bucket(self):
        rows, _ = synthetic(self.cfg, "Left", 19)
        rows[79]["kind"] = "None"
        rows[108]["cx"] = 12
        _, main = cal.analyze(rows, self.cfg)
        for i in (79, 108):
            self.assertFalse(any(i - 5 <= start <= i for start in main.starts))

    def test_stationary_check(self):
        rows, _ = synthetic(self.cfg, "Left", 19)
        still = [dict(r, cx=325, left_ticks=0, right_ticks=0) for r in rows[:120]]
        self.assertEqual(cal.stationary(still, self.cfg)["frames"], 120)
        for key, value in [("cx", 450), ("cy", 70), ("width", 280), ("left_ticks", 8)]:
            with self.assertRaises(ValueError):
                cal.stationary([dict(still[0], **{key: value})] + still[1:], self.cfg)
        with self.assertRaises(ValueError):
            cal.stationary(still[:-1], self.cfg)

    def test_recorded_stationary_pass_and_rejections(self):
        field = ROOT / "calibration" / "field-data" / "lag-check-20261216"
        if not field.exists():
            self.skipTest("stationary archive not present")

        def check(tag):
            return cal.stationary(*cal.read_record(field / ("akars-field-" + tag)))

        self.assertEqual(check("FcEOop")["frames"], 120)
        with self.assertRaisesRegex(ValueError, "上沿 0 px"):
            check("niIIbM")
        with self.assertRaisesRegex(ValueError, "120 帧未检测到桶"):
            check("nLBmbn")

    def test_train_stops_on_failed_second_round(self):
        paths = self.trials((19, 70, 19))
        with self.assertRaisesRegex(ValueError, "两轮标定"):
            cal.preflight(paths[:2], self.before)
        with self.assertRaisesRegex(ValueError, "独立采样"):
            cal.pair([paths[0], paths[0]])
        with self.assertRaisesRegex(ValueError, "配置"):
            cal.preflight(paths[:1], [self.before[0] + b"\n", self.before[1]])

    @unittest.skipUnless(os.name == "posix", "needs a POSIX shell")
    def test_field_wrapper_requires_drive_and_completion(self):
        text = (ROOT / "scripts/p01-field.sh").read_text(encoding="utf8")
        for src, dest in [
            ("/root/active.cvimodel", "model"),
            ("/tmp/aka00-384-20411c19.cvimodel", "no-cache"),
            ("/etc/init.d/chenlongos-akars", "idle"),
            ("/tmp/akars-field-", "./record-"),
        ]:
            text = text.replace(src, dest)
        script = self.root / "field.sh"
        script.write_text(text, encoding="utf8")
        for file, body in {
            "model": "",
            "idle": "exit 1",
            "pidof": "exit 1",
            "sha256sum": "exit 0",
            "akars": 'test "$1" = map-check || exit 3\necho smart_ready=false assist_ready=true',
            "timeout": """
            test "$1 $2 $3 $4 $5 $6 $7 $8 $9" = "-s TERM 32 ./akars lag-turn model $PROFILE $SWEEP --drive" || exit 9
            echo simulated > called
            echo '[observe] usable_frames=240 skipped=0 encoder_errors=0 resets=0'
            if [ "$BAD" = interrupted ]; then exit 1; fi
            if [ "$BAD" != stop ]; then echo '[lag] stationary, BRAKE and STOP sent'; fi
            if [ "$BAD" != partial ]; then echo '[lag] complete sweep=Left segments=11'; fi
            """,
        }.items():
            path = self.root / file
            path.write_text("#!/bin/sh\n" + body + "\n")
            path.chmod(0o700)

        def run(sweep, *args, bad=""):
            env = dict(
                os.environ,
                PATH=f"{self.root}:" + os.environ["PATH"],
                BAD=bad,
                SWEEP=sweep,
                PROFILE=cal.PROFILES[int(sweep == "verify")],
            )
            return subprocess.run(
                ["sh", script, "lag-" + sweep, *args],
                cwd=self.root,
                env=env,
                timeout=5,
                capture_output=True,
                check=False,
            ).returncode

        for mode in ("left", "right", "verify"):
            self.assertNotEqual(run(mode), 0)
            self.assertNotEqual(run(mode, "--drive", "extra"), 0)
        self.assertFalse((self.root / "called").exists())
        for mode in ("left", "right", "verify"):
            self.assertEqual(run(mode, "--drive"), 0)
        for bad in ("partial", "stop", "interrupted"):
            self.assertNotEqual(run("left", "--drive", bad=bad), 0)

    def test_validation_and_update_only_delay_with_backup(self):
        paths = self.trials()
        self.assertNotIn("candidate_ms", cal.preflight(paths[:1], self.before))
        train = cal.preflight(paths[:2], self.before)
        report = cal.validate(paths, self.before)
        self.assertEqual(train["candidate_ms"], report["frame_delay_ms"])
        self.assertAlmostEqual(report["frame_delay_ms"], 19, delta=1)
        dest = self.root / "before"
        cal.commit(self.paths, self.before, report, dest)
        for file, old in zip(self.paths, self.before):
            self.assertEqual((dest / file.name).read_bytes(), old)
            self.assertEqual(cal.revised(file.read_bytes(), 0), old)
            self.assertEqual(
                cal.tomllib.loads(file.read_text())["localization"]["frame_delay_ms"], report["frame_delay_ms"]
            )

    def test_second_replace_failure_rolls_back_first(self):
        originals = cal.replace

        def fail_second(path, data):
            if path == self.paths[1]:
                raise OSError("test write failure")
            originals(path, data)

        with patch.object(cal, "replace", side_effect=fail_second), self.assertRaises(OSError):
            cal.commit(self.paths, self.before, {"frame_delay_ms": 19}, self.root / "before")
        self.assertEqual([p.read_bytes() for p in self.paths], self.before)

    def test_reject_mismatched_and_repeated_trials(self):
        paths = self.trials((18, 20, 72))
        with self.assertRaises(ValueError):
            cal.validate(paths, self.before)
        (paths[1] / "samples.csv").write_bytes((paths[0] / "samples.csv").read_bytes())
        with self.assertRaises(ValueError):
            cal.validate(paths, self.before)
        (paths[0] / "run.log").write_text("interrupted")
        with self.assertRaises(ValueError):
            cal.automatic(paths[0], "Left")
        self.assertEqual([p.read_bytes() for p in self.paths], self.before)

    def test_manual_replay_if_available(self):
        field = ROOT / "calibration" / "field-data"
        ids = [
            "FmakaI",
            "fAhHfC",
            "NobLBh",
            "NdPeOm",
            "fdbCfO",
            "fFjgeP",
            "fMogic",
            "NDLMLd",
            "fCNiLk",
            "fcNOnC",
            "Nlkebb",
            "FcKkci",
        ]
        expected = {"fMogic": 18, "fCNiLk": 20, "Nlkebb": 20, "FcKkci": 17}
        for key in ids:
            folder = field / ("akars-field-" + key)
            if not folder.exists():
                self.skipTest("manual field archive not present")
            data = cal.read_record(folder)
            if key in expected:
                self.assertEqual(cal.analyze(*data)[0]["delay_ms"], expected[key])
            else:
                with self.assertRaises(ValueError):
                    cal.analyze(*data)
            with self.assertRaises(ValueError):
                cal.automatic(folder, "Left")


if __name__ == "__main__":
    unittest.main()
