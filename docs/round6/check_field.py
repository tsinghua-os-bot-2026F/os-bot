"""Offline checks for AKA-00 turn-cal and short-range map-observe logs. No board access."""
import argparse
import csv
import math
import statistics
import sys
from pathlib import Path


MM_PER_TICK = 0.042088396126
# Distances measured on the ground from the camera. Left is positive.
POSES = {
    "B01": (400, 0), "B02": (600, 0), "B03": (800, 0),
    "B04": (600, 150), "B05": (600, -150),
    "B06": (800, 200), "B07": (800, -200),
    "K01": (800, 0), "K02": (800, 150), "K03": (800, -150),
}
EDGE = {"B08": (600, 300), "B09": (600, -300)}
METRE = {
    f"{kind}{start + i:02}": (1000 * math.cos(math.radians(angle)) - 30,
                             1000 * math.sin(math.radians(angle)))
    for kind, start in (("B", 10), ("K", 4))
    for i, angle in enumerate((15, 0, -15))
}


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f, strict=True))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def tick_delta(row, side):
    diff = int(row["end_" + side]) - int(row["start_" + side])
    return (diff + 2**31) % 2**32 - 2**31


def turns(folder, fixed_base=None):
    attempts = rows(folder / "turns.csv")
    accepted = [r for r in attempts if r["status"] == "accepted"]
    wheels = rows(folder / "wheels.csv")
    require(len(accepted) == len(wheels) == 6, "need 6 accepted turns in both CSV files")
    bases, errors = [], []
    for step, (r, w) in enumerate(zip(accepted, wheels), 1):
        sign = 1 if step % 2 else -1
        direction = "L" if sign == 1 else "R"
        angle = float(w["angle_deg"])
        left, right = int(w["left_ticks"]), int(w["right_ticks"])
        require(int(r["step"]) == step and r["direction"] == direction and
                60 <= angle * sign <= 150 and angle == float(r["angle_deg"]) and
                float(w["distance_mm"]) == 0 and min(left * sign, right * sign) > 0 and
                (left, right) == (tick_delta(r, "left"), tick_delta(r, "right")),
                f"step {step} direction, angle or ticks inconsistent")
        imbalance = 200 * abs(abs(left) - abs(right)) / (abs(left) + abs(right))
        require(imbalance <= 20, f"step {step} imbalance > 20%")
        travel = (right + left) * MM_PER_TICK
        base = travel / math.radians(angle)
        require(abs(base - float(r["base_mm"])) < 0.0001, f"step {step} base mismatch")
        bases.append(base)
        line = f"{step} {direction} measured={angle:+.2f}deg base={base:.2f}mm"
        if fixed_base is not None:
            error = math.degrees(travel / fixed_base) - angle
            errors.append(abs(error))
            line += f" error_with_A={error:+.2f}deg"
        print(line)
    median = statistics.median(bases)
    spread = max(abs(b / median - 1) for b in bases)
    print(f"median={median:.3f}mm max_deviation={spread:.2%} rejected={len(attempts)-6}")
    summary = dict(line.split("=", 1) for line in
                   (folder / "result.txt").read_text(encoding="utf-8-sig").splitlines() if line)
    require(30 <= median <= 600 and spread <= 0.08 and summary["consistent"] == "true",
            "inconsistent turn set, do not use the wheel base")
    candidate = float(summary["candidate_wheel_base_mm"])
    require(float(summary["mm_per_tick"]) == MM_PER_TICK and abs(candidate - median) < 0.0001,
            "result.txt disagrees with CSV data")
    if errors:
        require(max(errors) <= 5, "held-out turn error > 5 deg")
    return candidate


def vision(folder, name, forward, left):
    distance = math.hypot(forward + 30, left)
    angle = math.degrees(math.atan2(left, forward + 30))
    kind = "Ball" if name.startswith("B") else "Bucket"
    samples = rows(folder / "samples.csv")
    frames = [int(r["sequence"]) for r in samples]
    require(set(frames) == set(range(1, 151)) and frames == sorted(frames),
            "expected ordered sequence 1..150")
    trace = rows(folder / "map.csv")
    require(trace and all(int(r["epoch"]) == int(r["lost"]) == 0 for r in trace),
            "missing map snapshots, reset or dropped rows")
    ids, seen = set(), set()
    ranges, bearings = [], []
    for row in samples:
        require(row["alignment"] != "EncoderError", "encoder error")
        if row["kind"] != kind or row["alignment"] != "Ok" or not row["range_mm"]:
            continue
        identity = int(row["id"])
        if identity <= 0:
            continue
        seq = int(row["sequence"])
        require(seq not in seen, f"multiple mapped {kind} targets at frame {seq}")
        seen.add(seq)
        ids.add(identity)
        measured, bearing = float(row["range_mm"]), float(row["bearing_deg"])
        require(math.isfinite(measured) and -180 <= bearing <= 180, f"invalid projection at {seq}")
        ranges.append(measured - distance)
        bearings.append((bearing - angle + 180) % 360 - 180)
    require(seen, "no valid target, check detection, clipping, ID and alignment")
    worst_r, worst_b = max(map(abs, ranges)), max(map(abs, bearings))
    print(f"{name} valid={len(seen)}/150 ids={sorted(ids)} "
          f"median_bias={statistics.median(ranges):+.1f}mm/{statistics.median(bearings):+.2f}deg "
          f"max_abs={worst_r:.2f}mm/{worst_b:.3f}deg")
    require(len(seen) >= 120 and len(ids) == 1 and worst_r <= 80 and worst_b <= 5,
            "need >=120 frames, one ID, max errors <=80mm and <=5deg")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="test", required=True)
    turn = sub.add_parser("turns", help="recompute A and optionally test a separate B")
    turn.add_argument("first", type=Path)
    turn.add_argument("--verify", type=Path)
    static = sub.add_parser("vision", help="check ten poses or only the named poses")
    static.add_argument("root", type=Path)
    static.add_argument("points", nargs="*", help="optional B08 B09 for edges, B10..B12 K04..K06 at 1 m")
    args = parser.parse_args()
    if args.test == "turns":
        base = turns(args.first)
        print(f"A candidate={base:.4f}mm (fit only)")
        if args.verify:
            require((args.first / "turns.csv").read_bytes() != (args.verify / "turns.csv").read_bytes(),
                    "use a new run for B")
            turns(args.verify, base)
            print("PASS held-out angles only, 90/360 degree stopping tests still required")
        return 0
    points = args.points or list(POSES)
    table = {**POSES, **EDGE, **METRE}
    require(len(points) == len(set(points)) and set(points) <= table.keys(),
            "use unique point names B01..B12 or K01..K06")
    passed = 0
    for name in points:
        try:
            vision(args.root / name, name, *table[name])
            passed += 1
        except (OSError, csv.Error, KeyError, TypeError, ValueError) as exc:
            print(f"FAIL {name} {exc}")
    print(f"static poses passed={passed}/{len(points)} (selected positions only)")
    return int(passed != len(points))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, csv.Error, KeyError, TypeError, ValueError) as error:
        sys.exit(f"FAIL {error}")
