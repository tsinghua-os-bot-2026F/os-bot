import contextlib
import csv
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import map_calibrate
import map_validate
import map_view
import frame_delay


class MapTools(unittest.TestCase):
    @unittest.skipUnless(os.name == 'posix', 'POSIX shell required')
    def test_field_script_counts_completed_sequences_and_fails_closed(self):
        script = Path(__file__).resolve().parents[1] / 'scripts' / 'p01-field.sh'
        source = script.read_text(encoding='utf-8').replace('/root/active.cvimodel', 'model')
        source = source.replace('/etc/init.d/chenlongos-akars', 'status.sh').replace('/tmp/akars-field-', './trial-')
        field = self.root / 'p01-field.sh'
        field.write_text(source, encoding='utf-8')
        deploy = script.with_name('p01-deploy.ps1').read_text(encoding='utf-8')
        launcher = deploy.split("cat > launch.sh <<'LAUNCH'\n", 1)[1].split('\nLAUNCH\n', 1)[0]
        entry = self.root / 'launch.sh'
        entry.write_text(launcher.replace('__REMOTE__', '"$PWD"'), encoding='utf-8')
        for name in ('model', '06-p0.toml', '07-p1.toml', '08-p2.toml'):
            (self.root / name).touch()
        (self.root / 'status.sh').write_text('exit 1\n')
        def helper(name, body):
            path = self.root / name
            path.write_text('#!/bin/sh\n' + body + '\n')
            path.chmod(0o700)
        helper('akars', '''
            if [ "$1" = map-observe ]; then
                test "$*" = "map-observe model --config 08-p2.toml --frames 120" &&
                    test "$AKARS_MAP_TARGET" = bucket || exit 1
                echo "observed P2"
                exit 0
            fi
            test "$1" = map-check || exit 1
            echo smart_ready=false assist_ready=true''')
        helper('sha256sum', 'exit 0')
        (self.root / 'SHA256SUMS').write_text(
            'a' * 64 + '  akars\n' + 'b' * 64 + '  06-p0.toml\n' + 'c' * 64 + '  07-p1.toml\n'
            + 'd' * 64 + '  08-p2.toml\n'
        )
        helper('pidof', 'exit 1')
        helper('sleep', 'exit 0')
        helper('timeout', '''
            test "$3" = "$DURATION" || exit 7
            shift 3
            while [ $# -gt 1 ] && [ "$1" != --stop-after-deposits ]; do shift; done
            test "$1" = --stop-after-deposits && test "$2" = "$LIMIT" || exit 8
            echo "[hunt] deposit sequence complete count=$COUNT elapsed_ms=9000"
            if [ "$MODE" = abort ]; then echo '[hunt] retreat aborted'; fi
            if [ "$MODE" != moving ]; then echo '[hunt] BRAKE and STOP requested'; fi
            if [ "$MODE" = timeout ]; then exit 124; fi
            exit 0''')
        def run(args, limit, seconds, count, mode='complete', program=field):
            env = dict(os.environ, PATH=f'{self.root}:' + os.environ['PATH'], DURATION=str(seconds),
                       LIMIT=str(limit), COUNT=str(count), MODE=mode)
            return subprocess.run(['sh', str(program), *args], cwd=self.root, env=env, timeout=4,
                                  capture_output=True, text=True)
        cases = [(['run-p0'], 1, 30), (['run-p1', '2'], 2, 60), (['run-p1', '3'], 3, 90),
                 (['run-p1'], 10, 180), (['run-p1', '10'], 10, 180), (['run-p2', '1'], 1, 30),
                 (['run-p2', '4'], 4, 120), (['run-p2', '10'], 10, 180)]
        for args, limit, duration in cases:
            success = run(args, limit, duration, limit)
            self.assertEqual(success.returncode, 0, success)
            self.assertNotEqual(run(args, limit, duration, limit * 10).returncode, 0)
            for mode in ('abort', 'moving', 'timeout'):
                self.assertNotEqual(run(args, limit, duration, limit, mode).returncode, 0)
        for args in (['run-p0', '2'], ['run-p1', '0'], ['run-p1', '4'], ['run-p1', '2', '3'],
                     ['run-p2'], ['run-p2', '0'], ['run-p2', '11'], ['run-p2', '01'], ['run-p2', '2', '3']):
            self.assertEqual(run(args, 1, 30, 1).returncode, 2)
        logs = [path.read_text() for path in self.root.glob('trial-*/run.log')]
        self.assertEqual(len(logs), 5 * len(cases))
        self.assertEqual(sum('[field] exit_code=124' in log for log in logs), len(cases))
        for log in logs:
            self.assertIn('[field] sha256=' + 'a' * 64 + ' file=akars', log)
            self.assertIn('[hunt] deposit sequence complete', log)
            self.assertEqual(log.count('[field] exit_code='), 1)
            self.assertEqual(log.count('[field] sha256='), 2)
            if 'mode=run-p0' in log:
                self.assertIn('b' * 64 + ' file=06-p0.toml', log)
            elif 'mode=run-p2' in log:
                self.assertIn('d' * 64 + ' file=08-p2.toml', log)
            else:
                self.assertIn('c' * 64 + ' file=07-p1.toml', log)
        for args in (['p2'], ['p2', '0'], ['p2', '11'], ['p2', '2', '3']):
            self.assertEqual(run(args, 1, 30, 1, program=entry).returncode, 2)
        for args, expected in [(['3'], 'run-p1'), (['p2', '3'], 'run-p2'), (['observe-p2'], 'observed P2')]:
            result = run(args, 3, 90, 3, program=entry)
            self.assertEqual(result.returncode, 0, result)
            self.assertIn(expected, result.stdout)

    def test_delay_replay_on_measured_camera_and_encoder_clocks(self):
        calibration = Path(__file__).resolve().parents[1] / 'calibration'
        archive = calibration / 'field-data/p01-20261215'
        reference = json.loads((calibration / 'aka00-20261213.json').read_text(encoding='utf-8'))
        cfg = dict(camera=dict(reference['estimates']['camera'], image_width=640),
                   chassis=reference['wheel_check'], motor=reference['firmware'],
                   localization=dict(left_scale=1., right_scale=1.))
        for profile in ('b87d15d5/p0', 'b87d15d5/p1', 'c9f8607f/p0', 'c9f8607f/p1',
                        '64dcc43e/p0', '64dcc43e/p1'):
            source = archive / profile
            with (source / 'samples.csv').open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 120)
            with self.assertRaisesRegex(ValueError, 'moving frames'):
                frame_delay.fit(rows, cfg)
            chassis = cfg['chassis']
            scale = math.pi * chassis['wheel_diameter_mm'] / cfg['motor']['ppr'] / chassis['wheel_base_mm']

            def heading(microseconds):
                return math.radians(15) * math.sin(math.pi * microseconds / 1_000_000)

            for delay in (25, 45, 60, 100):
                simulated = []
                for row in rows:
                    turn = heading(int(row['encoder_at_us']))
                    image_turn = heading(int(row['midpoint_us']) - delay * 1000)
                    ticks = round(turn / (2 * scale))
                    center = round(cfg['camera']['cx'] + cfg['camera']['fx'] * math.tan(image_turn))
                    simulated.append(dict(row, kind='Bucket', width=160, cx=center,
                                          left_ticks=int(row['left_ticks']) + ticks,
                                          right_ticks=int(row['right_ticks']) + ticks))
                with self.subTest(profile=profile, delay=delay):
                    self.assertAlmostEqual(frame_delay.fit(simulated, cfg)[0], delay, delta=1)

    def test_repeat_delay_accounts_for_camera_offset_and_rejects_duplicates_and_disagreement(self):
        cfg = dict(camera=dict(image_width=640, fx=488, cx=329, forward_mm=30, left_mm=0,
                               bucket_diameter_mm=330), motor=dict(ppr=4680),
                   localization=dict(left_scale=1., right_scale=1.),
                   chassis=dict(wheel_diameter_mm=62.698674, wheel_base_mm=205.6654,
                                encoder_left_sign=-1, encoder_right_sign=1))
        scale = math.pi * 62.698674 / 4680 / 205.6654

        def record(path, delay):
            with path.open('w', encoding='utf-8', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow('sequence,alignment,kind,encoder_at_us,midpoint_us,left_ticks,right_ticks,image_width,width,cx'.split(','))
                for sequence in range(210):
                    instant = sequence * 48
                    ticks = round(.27 * math.sin(instant * .003) / (2 * scale))
                    turn = .27 * math.sin((instant - 20 - delay) * .003)
                    depth = 1000 * math.cos(turn) - 30
                    writer.writerow((sequence, 'Ok', 'Bucket', instant * 1000, (instant - 20) * 1000,
                                     ticks, ticks, 640, 330 * 488 / depth, 329 + 488 * 1000 * math.sin(turn) / depth))

        with tempfile.TemporaryDirectory() as directory:
            first, second = Path(directory) / 'first.csv', Path(directory) / 'second.csv'
            record(first, 45)
            record(second, 51)
            delay, results = frame_delay.measure(cfg, first, second)
            self.assertAlmostEqual(delay, 48, delta=1)
            self.assertEqual(len(results), 2)
            record(second, 45)
            with self.assertRaisesRegex(ValueError, 'separate recordings'):
                frame_delay.measure(cfg, first, second)
            record(second, 90)
            with self.assertRaisesRegex(ValueError, 'disagree'):
                frame_delay.measure(cfg, first, second)

    def test_delay_needs_bidirectional_motion_and_recovers_known_lag(self):
        cfg = dict(camera=dict(image_width=640, fx=488, cx=329), motor=dict(ppr=4680),
                   localization=dict(left_scale=1., right_scale=1.),
                   chassis=dict(wheel_diameter_mm=62.698674, wheel_base_mm=205.6654,
                                encoder_left_sign=-1, encoder_right_sign=1))
        wheels = cfg['chassis']
        scale = math.pi * wheels['wheel_diameter_mm'] / cfg['motor']['ppr'] / wheels['wheel_base_mm']
        rows = []
        for sequence in range(160):
            instant = 50 * sequence
            ticks = round(.29 * math.sin(instant * .003) / (2 * scale))
            center = 329 + 488 * math.tan(.29 * math.sin((instant - 65) * .003))
            rows.append(dict(alignment='Ok', sequence=sequence, kind='Bucket', encoder_at_us=instant * 1000,
                             midpoint_us=(instant - 20) * 1000, left_ticks=ticks, right_ticks=ticks,
                             image_width=640, width=110, cx=center))
        self.assertAlmostEqual(frame_delay.fit(rows, cfg)[0], 45, delta=2)
        with self.assertRaises(ValueError):
            frame_delay.fit([dict(row, left_ticks=0, right_ticks=0) for row in rows], cfg)
        with self.assertRaisesRegex(ValueError, 'translation'):
            frame_delay.fit([dict(row, left_ticks=row['left_ticks'] - 10 * index,
                                  right_ticks=row['right_ticks'] + 10 * index)
                             for index, row in enumerate(rows)], cfg)
        with self.assertRaisesRegex(ValueError, 'Invalid bucket'):
            frame_delay.fit([dict(row, cx='nan') for row in rows], cfg)

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.output = io.StringIO()
        redirect = contextlib.redirect_stdout(self.output)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)

    def write(self, name, rows):
        path = self.root / name
        with path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        return path

    def wheels(self):
        straight = [dict(distance_mm=distance, angle_deg=0, left_ticks=-25 * distance, right_ticks=24 * distance)
                    for distance in (-500, 500, 1000)]
        for angle in (-90, 90, 180, 360):
            arc = math.radians(angle) * 80
            straight.append(dict(distance_mm=0, angle_deg=angle, left_ticks=round(25 * arc), right_ticks=round(24 * arc)))
        return straight

    def test_wheel_directions_and_outliers(self):
        samples = self.wheels()
        result = map_calibrate.wheels(samples, 4680)
        self.assertAlmostEqual(result["chassis"]["wheel_base_mm"], 160, delta=0.05)
        self.assertEqual(result["chassis"]["encoder_left_sign"], -1)
        self.assertEqual(result["chassis"]["encoder_right_sign"], 1)
        self.assertLess(result["localization"]["left_scale"], 1)
        for value in (0, 20, 25000):
            samples[2]["left_ticks"] = value
            with self.assertRaises(ValueError):
                map_calibrate.wheels(samples, 4680)

    def test_projection_pipeline_and_safe_output(self):
        wheels = self.write("wheels.csv", self.wheels())
        camera = dict(image_width=640, image_height=360, fx=500, fy=500, cx=320, cy=180, distortion=[0] * 5,
                      height_mm=150, pitch_deg=0, yaw_deg=6, forward_mm=40, left_mm=-10, ball_diameter_mm=66,
                      bucket_diameter_mm=240, bucket_height_mm=250, deposit_rim_mm=160, claw_mask=[0.3, 0, 0.7, 1])
        camera_file = self.root / "camera.json"
        camera_file.write_text(json.dumps(camera), encoding="utf-8")
        rows = []
        angle = math.radians(6)
        for depth in (500, 800, 1100, 1600):
            for lateral in (-150, 0, 150):
                rows.append(dict(u=320-500*lateral/depth, v=180+75000/depth,
                                 forward_mm=40+depth*math.cos(angle)-lateral*math.sin(angle),
                                 left_mm=-10+depth*math.sin(angle)+lateral*math.cos(angle)))
        ground = self.write("ground.csv", rows)
        transform = map_calibrate.ground(rows, camera)
        column, pixel = 270, 255
        values = [transform[index]*column + transform[index+1]*pixel + transform[index+2] for index in (0, 3, 6)]
        self.assertAlmostEqual(values[0]/values[2], 1000., delta=0.5)
        self.assertAlmostEqual(values[1]/values[2], 100., delta=0.5)
        output = self.root / "fitted"
        with patch.object(sys, "argv", ["map_calibrate", "--wheels", str(wheels), "--ground", str(ground),
                                       "--camera", str(camera_file), "--out", str(output)]):
            map_calibrate.main()
            with self.assertRaises(FileExistsError):
                map_calibrate.main()
        fitted = list(output.glob("*.toml"))
        self.assertEqual(len(fitted), 2)
        for file in fitted:
            text = file.read_text(encoding="utf-8")
            self.assertIn("encoder_left_sign = -1", text)
            self.assertEqual(text.count("calibrated = false"), 2)
            self.assertNotIn("calibrated = true", text)
            if executable := os.environ.get("AKARS_HOST_CHECK"):
                result = subprocess.run([executable, "map-check", str(file)], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("smart_ready=false", result.stderr)

    def sample(self, stamp=0, turn=0, target=1):
        return dict(ms=stamp, phase="observe", x=0, y=0, heading=turn, quality="Good", path_mm=0, epoch=0,
                    target=target, reason="nearest", bearing=-15, fov=64, yaw=0, error_mm=10, switches=0,
                    misses=0, drops=0, releases=0, sectors=1, guidance="Legacy", lost=0, frames=stamp//50,
                    objects="1:Ball:800:30:0.91:Selected:801:2:0:40|2:Bucket:900:0:0.93:Confirmed:900:0:1:45|")

    def test_replay_stats_and_live_command(self):
        path = self.write("map.csv", [self.sample(), self.sample(100)])
        with path.open() as stream:
            data = list(map_view.records(stream))
        self.assertEqual(len(data[-1]["objects"]), 2)
        self.assertTrue(data[0]["objects"][1]["visible"])
        map_view.summary(data)
        self.assertIn("vision_fps=20.00", self.output.getvalue())
        self.assertEqual(map_view.remote_command("config", "/tmp/round6/map.csv")[-1], "tail -n +1 -F /tmp/round6/map.csv")
        for path in ("/root/map.csv", "/tmp/../map.csv", "/tmp/a b.csv", "/tmp/a.csv;date"):
            with self.assertRaises(ValueError):
                map_view.remote_command("config", path)

    def test_p01_summary_counts_each_epoch_once_and_preserves_unknowns(self):
        rows = [dict(self.sample(stamp), phase='chase', reason='assist_turn', guidance='Rotate(30)',
                     epoch=epoch, reset_cause=cause, heading_locks=5, contact_loops=2, route_solves=4)
                for stamp, epoch, cause in [(0, 0, 'Startup'), (50, 1, 'WheelStall'),
                                            (110, 1, 'WheelStall'), (180, 3, 'SampleGap')]]
        with self.write('events.csv', rows).open() as stream:
            map_view.summary(list(map_view.records(stream, strict=True)))
        result = self.output.getvalue()
        self.assertIn('search_s=0.18', result)
        self.assertIn('heading_locks=5 contact_loops=2 route_solves=4', result)
        self.assertEqual(result.count('last_cause=WheelStall'), 1)
        self.assertIn('last_cause=SampleGap skipped_epochs=1', result)
        with self.write('old.csv', [dict(self.sample(), epoch=1)]).open() as stream:
            map_view.summary(list(map_view.records(stream)))
        self.assertIn('last_cause=Unknown', self.output.getvalue())

    def test_timings_count_each_frame_once_and_exclude_unattempted_inference(self):
        raw = dict(sequence=1, alignment="Ok", capture_us=20, encoder_us=30, encoder_gap_us=51,
                   preprocess_us=5, forward_us=80, postprocess_us=2, bucket_us=6, age_us=120, kind="Ball")
        rows = [raw, dict(raw, kind="Bucket"), dict(raw, sequence=2, alignment="PoseGap", encoder_gap_us=240000),
                dict(raw, sequence=3, alignment="EncoderError", forward_us=0, encoder_gap_us=0)]
        with self.write("timings.csv", rows).open() as stream:
            map_view.sample_summary(stream)
        self.assertIn("frames=3 EncoderError=1 Ok=1 PoseGap=1", self.output.getvalue())
        self.assertIn("forward_us n=2 p50=80 p95=80 max=80", self.output.getvalue())
        rows[1]["encoder_us"] = 5
        with self.write("timings.csv", rows).open() as stream, self.assertRaises(ValueError):
            map_view.sample_summary(stream)

    def test_all_vision_poses_and_missing_frames(self):
        poses = []
        for kind in ("Ball", "Bucket"):
            for distance in (300, 500, 800, 1000, 1500, 2000):
                for angle in (-18, 0, 18):
                    name = f"{kind}-{distance}-{angle}.csv"
                    samples = [dict(sequence=index, kind=kind, id=1, range_mm=distance+20, bearing_deg=angle-2)
                               for index in range(10)]
                    self.write(name, samples)
                    poses.append(dict(kind=kind, distance_mm=distance, bearing_deg=angle, samples=name))
        manifest = self.write("vision.csv", poses)
        self.assertTrue(map_validate.vision(manifest))
        self.assertFalse(map_validate.vision(self.write("short.csv", poses[:-1])))
        samples[0]["range_mm"] = 2300
        self.write(name, samples)
        self.assertFalse(map_validate.vision(manifest))
        self.write(name, samples[:2])
        self.assertFalse(map_validate.vision(manifest))
        samples[0]["range_mm"] = distance
        self.write(name, samples[:4] + samples[5:])
        self.assertFalse(map_validate.vision(manifest))
        self.write(name, [dict(row, alignment="PoseGap") for row in samples])
        self.assertFalse(map_validate.vision(manifest))

    def test_tracking_requires_distinct_reacquired_ids_and_real_motion(self):
        annotations = []
        rows = []
        for step in range(3):
            visible = int(step != 1)
            sample = self.sample(step*500, step*20)
            sample["path_mm"] = step*100
            objects = []
            for identity in range(1, 6):
                kind = "Ball" if identity < 4 else "Bucket"
                objects.append(f"{identity}:{kind}:{800*identity}:0:0.91:Confirmed:800:{-step*20}:{visible}:40|")
                annotations.append(dict(trace="track.csv", ms=step*500, kind=kind, label=f"item{identity}",
                                        id=identity, visible=visible, forward_mm=identity*800, left_mm=0, bearing_deg=-step*20))
            sample["objects"] = "".join(objects)
            rows.append(sample)
        self.write("track.csv", rows)
        manifest = self.write("tracking.csv", annotations)
        self.assertTrue(map_validate.tracking(manifest))
        self.write("track.csv", [dict(row, path_mm=0) for row in rows])
        self.assertFalse(map_validate.tracking(manifest))
        self.write("track.csv", rows)
        annotations[-1]["id"] = 4
        self.assertFalse(map_validate.tracking(self.write("merge.csv", annotations)))
        annotations[-1]["id"] = 5
        annotations[5]["bearing_deg"] = 80
        self.assertFalse(map_validate.tracking(self.write("wrong-angle.csv", annotations)))

    def test_cycles_require_matched_repeated_pairs_and_keep_zero_scores(self):
        rows = [dict(pair=pair, profile=profile, balls=balls, buckets=buckets, scored=0 if pair == 1 else balls,
                     seconds=60, path_mm=1100, search_s=5, misses=0, drops=1, wrong_switches=0,
                     map_error_mm=35 if profile == "smart" else "", fps=17)
                for balls, buckets in ((1, 1), (1, 2), (3, 1), (3, 2), (5, 2), (10, 3))
                for pair in (1, 2) for profile in ("baseline", "smart")]
        self.assertTrue(map_validate.cycles(self.write("cycles.csv", rows)))
        self.assertIn("zero_score=1 seconds_per_score=120.00", self.output.getvalue())
        self.assertFalse(map_validate.cycles(self.write("unpaired.csv", rows[:-1])))
        self.assertFalse(map_validate.cycles(self.write("single.csv", rows[:-2])))
        with self.assertRaises(ValueError):
            map_validate.cycles(self.write("duplicate.csv", rows + rows))
        rows[-1]["scored"] = 11
        with self.assertRaises(ValueError):
            map_validate.cycles(self.write("impossible.csv", rows))

    def test_motion_unwraps_360_and_rejects_incomplete_record(self):
        tests = []
        for test, distance, angle in [("stationary", 0, 0), ("forward500", 500, 0), ("forward1000", 1000, 0),
                                      ("reverse500", -500, 0), ("left90", 0, 90), ("right90", 0, -90),
                                      ("turn180", 0, -180), ("turn360", 0, 360), ("rectangle", 0, 360)]:
            rows = []
            for step in range(9):
                sample = self.sample(step*150, (step*angle/8+180) % 360-180)
                sample["x"] = step*distance/8
                if test == "rectangle":
                    sample["x"], sample["y"] = [(0, 0), (750, 0), (750, 0), (750, 750), (750, 750),
                                                 (0, 750), (0, 750), (0, 0), (0, 0)][step]
                sample["path_mm"] = step*(3000 if test == "rectangle" else abs(distance))/8
                rows.append(sample)
            path = self.write(test+".csv", rows)
            tests.append(dict(test=test, trace=path.name, forward_mm=distance, left_mm=0, turn_deg=angle))
        manifest = self.write("motion.csv", tests)
        self.assertTrue(map_validate.motion(manifest))
        rows[3]["quality"] = "Lost"
        rows[3]["phase"] = "encoder_error"
        self.write("rectangle.csv", rows)
        self.assertFalse(map_validate.motion(manifest))
        rows[3]["quality"] = "Good"
        rows[3]["phase"] = "observe"
        self.write("rectangle.csv", rows)
        tests[-1]["turn_deg"] = 0
        self.assertFalse(map_validate.motion(self.write("open.csv", tests)))
        tests[-1]["turn_deg"] = 360
        tests[7]["turn_deg"] = 0
        self.assertFalse(map_validate.motion(self.write("wrong.csv", tests)))
        self.assertFalse(map_validate.motion(self.write("short.csv", tests[:-2])))

    def test_all_choice_cases_are_independently_required(self):
        names = ("three_balls", "left_ball", "behind_ball", "behind_bucket", "new_nearer", "tie", "moved")
        entries = []
        samples = []
        for index, name in enumerate(names):
            bucket = name == "behind_bucket"
            target = 2 if bucket else 1
            samples.append(self.sample(index*100, target=target))
            entries.append(dict(trace="targets.csv", ms=index*100, kind="Bucket" if bucket else "Ball", case=name,
                                expected_id=target, margin_mm=5 if name == "tie" else 500, combined_error_mm=35))
        self.write("targets.csv", samples)
        self.assertTrue(map_validate.choices(self.write("all.csv", entries), require_cases=True))
        self.assertFalse(map_validate.choices(self.write("part.csv", entries[:-1]), require_cases=True))
        self.write("targets.csv", [dict(row, alignment="StaleImage") for row in samples])
        self.assertFalse(map_validate.choices(self.write("stale.csv", entries), require_cases=True))

    def test_choice_scoring_excludes_ties_and_misses_fail(self):
        path = self.write("choice.csv", [self.sample(), self.sample(100, target=2), self.sample(200)])
        rows = [dict(trace=path.name, ms=0, kind="Ball", expected_id=1, margin_mm=400, combined_error_mm=70),
                dict(trace=path.name, ms=100, kind="Bucket", expected_id=2, margin_mm=390, combined_error_mm=80),
                dict(trace=path.name, ms=200, kind="Bucket", expected_id=2, margin_mm=15, combined_error_mm=90)]
        self.assertTrue(map_validate.choices(self.write("truth.csv", rows)))
        rows[-1]["margin_mm"] = 300
        self.assertFalse(map_validate.choices(self.write("truth.csv", rows)))
        with self.assertRaises(ValueError):
            map_validate.choices(self.write("truth.csv", rows + rows))
        self.write("choice.csv", [self.sample(), self.sample(), self.sample(100, target=2)])
        with self.assertRaises(ValueError):
            map_validate.choices(self.write("ambiguous.csv", rows[:2]))


if __name__ == "__main__":
    unittest.main()
