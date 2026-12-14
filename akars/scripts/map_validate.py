import argparse
import csv
import math
import statistics
from collections import defaultdict
from pathlib import Path

from map_view import records


def read_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def number(row, key):
    value = float(row[key])
    if not math.isfinite(value):
        raise ValueError(f"nonfinite {key}")
    return value


def angle_error(first, second):
    return abs((first - second + 180) % 360 - 180)


def vision(manifest):
    required = {(kind, distance, side) for kind in ("Ball", "Bucket")
                for distance in (300, 500, 800, 1000, 1500, 2000) for side in (-1, 0, 1)}
    used = set()
    passed = set()
    failed = 0
    for entry in read_rows(manifest):
        kind = entry["kind"]
        distance = number(entry, "distance_mm")
        angle = number(entry, "bearing_deg")
        side = 0 if abs(angle) < 1 else (1 if angle > 0 else -1)
        key = kind, distance, side
        path = (manifest.parent / entry["samples"]).resolve()
        if path in used or key not in required or abs(angle) > 90:
            raise ValueError(f"invalid test pose or repeated sample file {path}")
        used.add(path)
        rows = read_rows(path)
        frames = {int(row["sequence"]) for row in rows}
        if not frames or min(frames) < 0 or max(frames) - min(frames) + 1 != len(frames):
            print(f"FAIL {path.name} missing frame sequence")
            failed += 1
            continue
        measurements = [row for row in rows if row["kind"] == kind and row["range_mm"] and int(row["id"]) > 0
                        and row.get("alignment", "Ok") == "Ok"]
        by_frame = {row["sequence"] for row in measurements}
        identities = {row["id"] for row in measurements}
        if len(measurements) != len(by_frame) or len(identities) != 1 or len(by_frame) < max(5, len(frames) * 0.8):
            print(f"FAIL {path.name} missing or ambiguous target {len(by_frame)}/{len(frames)} frames")
            failed += 1
            continue
        errors = [abs(number(row, "range_mm") - distance) for row in measurements]
        bearings = [angle_error(number(row, "bearing_deg"), angle) for row in measurements]
        valid = max(errors) <= (80 if distance <= 1000 else 150) and max(bearings) <= 5
        print(f"{'PASS' if valid else 'FAIL'} {path.name} frames={len(by_frame)}/{len(frames)} "
              f"max_range_error_mm={max(errors):.1f} max_bearing_error_deg={max(bearings):.2f}")
        if valid:
            passed.add(key)
        else:
            failed += 1
    print(f"vision poses={len(passed)}/36 failed={failed} missing={sorted(required - passed)}")
    return passed == required and failed == 0


def motion(manifest):
    required = {"stationary", "forward500", "forward1000", "reverse500", "left90", "right90",
                "turn180", "turn360", "rectangle"}
    passed = set()
    failed = 0
    used = set()
    for entry in read_rows(manifest):
        test = entry["test"]
        path = (manifest.parent / entry["trace"]).resolve()
        if test not in required or path in used:
            raise ValueError(f"invalid test or repeated trace {path}")
        used.add(path)
        with path.open(encoding="utf-8-sig", newline="") as stream:
            data = list(records(stream, strict=True))
        if len(data) < 3:
            raise ValueError(f"short trace {path}")
        first, last = data[0], data[-1]
        forward, left = last["x"] - first["x"], last["y"] - first["y"]
        turn = sum((after["heading"] - before["heading"] + 180) % 360 - 180
                   for before, after in zip(data, data[1:]))
        actual_x, actual_y, actual_turn = (number(entry, field) for field in ("forward_mm", "left_mm", "turn_deg"))
        error = math.hypot(forward - actual_x, left - actual_y)
        angular = abs(turn - actual_turn)
        path_mm = last["path_mm"] - first["path_mm"]
        valid = all(healthy(row) for row in data)
        valid &= last["ms"] > first["ms"] and all(
            after["ms"] >= before["ms"] and after["path_mm"] >= before["path_mm"]
            for before, after in zip(data, data[1:]))
        if test == "stationary":
            valid &= path_mm <= 5 and abs(turn) <= 1 and math.hypot(actual_x, actual_y) <= 5
            valid &= abs(actual_turn) <= 1 and error <= 5
        elif test == "rectangle":
            spans = [max(row[axis] for row in data) - min(row[axis] for row in data) for axis in ("x", "y")]
            valid &= path_mm >= 1000 and min(spans) > 0 and abs(abs(actual_turn) - 360) <= 10 and angular <= 10
            valid &= math.hypot(forward, left) <= 150 and math.hypot(actual_x, actual_y) <= 150 and error <= 150
        elif test in ("forward500", "forward1000", "reverse500"):
            nominal = {"forward500": 500, "forward1000": 1000, "reverse500": -500}[test]
            valid &= abs(nominal - actual_x) <= 50 and abs(actual_y) <= 50 and error <= 50
            valid &= abs(actual_turn) <= 5 and angular <= 5 and abs(path_mm - abs(actual_x)) <= 50
        else:
            nominal = {"left90": 90, "right90": -90, "turn180": 180, "turn360": 360}[test]
            expected = abs(actual_turn) if test.startswith("turn") else actual_turn
            tolerance = 5 if abs(nominal) == 90 else 10
            valid &= abs(expected - nominal) <= tolerance and angular <= tolerance
            valid &= math.hypot(actual_x, actual_y) <= 50 and error <= 50
        print(f"{'PASS' if valid else 'FAIL'} {test} displacement_error_mm={error:.1f} turn_error_deg={angular:.1f} "
              f"path_mm={last['path_mm']:.1f} resets={last['epoch']}")
        if valid:
            passed.add(test)
        else:
            failed += 1
    print(f"motion cases={len(passed)}/9 failed={failed} missing={sorted(required - passed)}")
    return passed == required and failed == 0


def healthy(row):
    return (row["epoch"] == 0 and row["lost"] == 0 and row["quality"] == "Good"
            and row["phase"] not in ("encoder_error", "stale_frame") and row.get("alignment", "Ok") == "Ok")


def snapshot(traces, manifest, entry):
    path = (manifest.parent / entry["trace"]).resolve()
    if path not in traces:
        with path.open(encoding="utf-8-sig", newline="") as stream:
            traces[path] = {}
            for row in records(stream, strict=True):
                stamp = row["ms"]
                traces[path][stamp] = None if stamp in traces[path] else row
    stamp = int(entry["ms"])
    sample = traces[path].get(stamp)
    if sample is None:
        raise ValueError(f"unknown or ambiguous timestamp {stamp} in {path}")
    return path, sample


def choices(manifest, require_cases=False):
    results = defaultdict(list)
    used = set()
    traces = {}
    cases = {"three_balls": "Ball", "left_ball": "Ball", "behind_ball": "Ball", "behind_bucket": "Bucket",
             "new_nearer": "Ball", "tie": "Ball", "moved": None}
    covered = set()
    for entry in read_rows(manifest):
        path, sample = snapshot(traces, manifest, entry)
        stamp = sample["ms"]
        if (path, stamp) in used:
            raise ValueError("repeated decision")
        used.add((path, stamp))
        kind = entry["kind"]
        expected = int(entry["expected_id"])
        margin, error = number(entry, "margin_mm"), number(entry, "combined_error_mm")
        if error < 0 or margin < 0 or expected <= 0 or kind not in ("Ball", "Bucket"):
            raise ValueError("invalid choice annotation")
        if require_cases:
            case = entry["case"]
            if case not in cases or cases[case] not in (None, kind):
                raise ValueError("invalid choice case")
            if healthy(sample) and ((margin <= error) == (case == "tie")):
                covered.add(case)
        if margin <= error:
            continue
        present = any(obj["kind"] == kind and obj["identity"] == expected and obj["state"] in
                      ("Confirmed", "Selected", "Approaching") for obj in sample["objects"])
        results[kind].append(sample["target"] == expected and present and healthy(sample))
    valid = True
    for kind in ("Ball", "Bucket"):
        tests = results[kind]
        rate = statistics.mean(tests) if tests else 0
        print(f"{kind} correct={sum(tests)}/{len(tests)} rate={rate:.1%}")
        valid &= rate >= 0.95
    if require_cases:
        print(f"choice cases={len(covered)}/7 missing={sorted(cases.keys() - covered)}")
        valid &= covered == cases.keys()
    return valid


def tracking(manifest):
    traces = {}
    tracks = defaultdict(list)
    identities = {}
    valid = True
    for entry in read_rows(manifest):
        path, row = snapshot(traces, manifest, entry)
        label = entry["label"].strip()
        kind = entry["kind"]
        identity = int(entry["id"])
        visible = int(entry["visible"])
        if not label or kind not in ("Ball", "Bucket") or identity <= 0 or visible not in (0, 1):
            raise ValueError("invalid tracking annotation")
        if identities.setdefault((path, identity), (kind, label)) != (kind, label):
            print(f"FAIL {path.name} id={identity} assigned to multiple objects")
            valid = False
        key = path, kind, label
        truth = number(entry, "forward_mm"), number(entry, "left_mm")
        item = next((obj for obj in row["objects"] if obj["identity"] == identity and obj["kind"] == kind), None)
        if not item or not healthy(row) or item["visible"] != bool(visible) or item["state"] not in (
                "Confirmed", "Selected", "Approaching"):
            print(f"FAIL {path.name} ms={row['ms']} {label} missing, unstable or wrong visibility")
            valid = False
            continue
        position_error = math.hypot(item["forward"] - truth[0], item["left"] - truth[1])
        bearing_error = angle_error(item["bearing"], number(entry, "bearing_deg"))
        tracks[key].append((row["ms"], identity, truth, visible, position_error, bearing_error))
    if not traces:
        return False
    for path, samples in traces.items():
        complete = defaultdict(int)
        data = [row for row in samples.values() if row]
        valid &= all(not row["epoch"] and not row["lost"] for row in data)
        for (source, kind, label), observations in tracks.items():
            if path != source:
                continue
            observations.sort()
            stamps, ids, positions, visibility, errors, bearings = zip(*observations)
            if len(set(stamps)) != len(stamps):
                raise ValueError("repeated tracking annotation")
            initial = samples[stamps[0]]
            span = [row for row in data if stamps[0] < row["ms"] <= stamps[-1]]
            moved = any(row["path_mm"] > initial["path_mm"] for row in span)
            turned = any(angle_error(row["heading"], initial["heading"]) > 0 for row in span)
            good = (moved and turned and len(set(ids)) == 1 and len(set(positions)) == 1 and visibility[0] and visibility[-1]
                    and 0 in visibility and max(bearings) <= 5)
            complete[kind] += int(good)
            print(f"{'PASS' if good else 'FAIL'} {path.name} {kind} {label} ids={sorted(set(ids))} "
                  f"max_position_error_mm={max(errors):.1f} max_bearing_error_deg={max(bearings):.2f}")
            valid &= bool(good)
        print(f"{path.name} reacquired={complete['Ball']} balls {complete['Bucket']} buckets")
        valid &= complete["Ball"] >= 3 and complete["Bucket"] >= 2
    return valid


def cycles(manifest):
    layouts = {(1, 1), (1, 2), (3, 1), (3, 2), (5, 2), (10, 2)}
    pairs = defaultdict(dict)
    videos = set()
    metrics = ("scored", "seconds", "path_mm", "search_s", "misses", "drops", "wrong_switches", "map_error_mm", "fps")
    for entry in read_rows(manifest):
        balls, buckets = int(entry["balls"]), int(entry["buckets"])
        profile = entry["profile"]
        pair = entry["pair"].strip()
        layout = (balls, 2 if balls == 10 and buckets >= 2 else buckets)
        if layout not in layouts or not pair or profile not in ("baseline", "smart"):
            raise ValueError("invalid trial layout, pair or profile")
        group = pairs[balls, buckets, pair]
        if profile in group:
            raise ValueError(f"repeated trial {pair} {profile}")
        if entry.get("video"):
            video = (manifest.parent / entry["video"]).resolve()
            if video in videos or not video.is_file() or not video.stat().st_size:
                raise ValueError(f"missing or repeated video {video}")
            videos.add(video)
        values = {field: number(entry, field) for field in metrics if field != "map_error_mm" or
                  profile == "smart" or entry[field]}
        if (min(values.values()) < 0 or values["scored"] > balls or values["seconds"] <= 0 or values["fps"] <= 0
                or values["search_s"] > values["seconds"] or any(not values[field].is_integer()
                   for field in ("scored", "misses", "drops", "wrong_switches"))):
            raise ValueError("invalid trial measurements")
        group[profile] = values
    comparisons = defaultdict(list)
    for (balls, buckets, pair), group in pairs.items():
        if len(group) != 2:
            print(f"FAIL incomplete pair {balls}/{buckets} {pair}")
            return False
        comparisons[balls, buckets].append(group)
    complete = set()
    for (balls, buckets), groups in sorted(comparisons.items()):
        if len(groups) >= 2:
            complete.add((balls, 2 if balls == 10 else buckets))
        for profile in ("baseline", "smart"):
            trials = [group[profile] for group in groups]
            total = sum(trial["scored"] for trial in trials)
            seconds = sum(trial["seconds"] for trial in trials)
            mean_time = f"{seconds/total:.2f}" if total else "n/a"
            empty = sum(trial["scored"] == 0 for trial in trials)
            averages = [f"avg_{field}={statistics.mean(trial[field] for trial in trials):.2f}" for field in metrics
                        if all(field in trial for trial in trials)]
            print(f"{balls}/{buckets} {profile} trials={len(trials)} zero_score={empty} seconds_per_score={mean_time}",
                  *averages)
    print(f"paired layouts={len(complete)}/6 missing={sorted(layouts - complete)}")
    return complete == layouts


def main():
    parser = argparse.ArgumentParser(description="Check independent field measurements, without enabling motion")
    checks = {"motion": motion, "vision": vision, "tracking": tracking, "choices": choices,
              "choice-cases": lambda manifest: choices(manifest, require_cases=True), "cycles": cycles}
    parser.add_argument("test", choices=checks)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    if not checks[args.test](args.manifest):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
