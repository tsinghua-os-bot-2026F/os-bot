"""Check the quantitative camera gates. Never promote a kernel or write to a card."""

import argparse
import csv
from decimal import Decimal
from pathlib import Path
import re


def require(condition, message):
    if not condition:
        raise ValueError(message)


def selfcheck(path, frames, *, candidate=False, soak=False, mapped=False):
    text = path.read_text(encoding="utf-8", errors="replace")
    require(text.count("RESULT: ALL CORE CHECKS PASSED") == 1, f"{path}: incomplete selfcheck")
    require(not re.search(r"\[FAIL\]|kernel panic|UvcSession::open failed|camera frame error", text, re.I),
            f"{path}: camera or kernel failure")
    stats = re.findall(r"\[OK\] camera (\d+) frames: avg=[\d.]+ms p95=([\d.]+)ms "
                       r"\(([\d.]+) fps\) p50=[\d.]+ms seconds=([\d.]+) ", text)
    require(len(stats) == 1, f"{path}: missing or ambiguous sample")
    count, p95, fps, duration = map(Decimal, stats[0])
    require(count >= frames and p95 > 0 and fps > 0, f"{path}: insufficient samples")
    if soak:
        require(duration >= 600, f"{path}: less than 600 s")
    if candidate:
        lines = re.findall(r"camera kernel diag: ([^\r\n]+)", text)
        require(len(lines) == 1, f"{path}: expected one kernel diagnostic")
        diag = dict(re.findall(r"(\w+)=(\S+)", lines[0]))
        require(int(diag["frames"]) == count, f"{path}: diagnostics do not match captured frames")
        require(diag["recov"] == diag["jpu_reset"] == "0", f"{path}: recovery or reset")
        require(diag["mmap"] == str(mapped).lower(), f"{path}: capture path mismatch")
        if mapped:
            require(diag["copy_avg"] == "0.000ms" and diag["copy_p95_us"] == "0",
                    f"{path}: mmap copy time is nonzero")
        if soak:
            require(int(diag["flags"], 0) & 7 == 7 and int(diag["exp"]) > 0,
                    f"{path}: constant FPS, AE or WB not confirmed")
    print(f"{path}: {count} frames, {fps} fps, P95={p95} ms, {duration} s")
    return p95


def trace(path):
    samples = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            require(row["state"] != "camera_error" and int(row["dropped_rows"]) == 0,
                    f"{path}: capture error or missing trace rows")
            capture = int(row["capture_us"])
            require(capture >= 0, f"{path}: negative capture time")
            samples.append(capture)
    require(samples, f"{path}: empty trace")
    samples.sort()
    p95 = Decimal(samples[(95 * len(samples) + 99) // 100 - 1]) / 1000
    print(f"{path}: {len(samples)} rows, P95={p95} ms")
    return p95


def improvement(label, baseline, candidate):
    require(baseline > 0, f"{label}: invalid baseline")
    percent = 100 * (baseline - candidate) / baseline
    print(f"{label}: improvement={percent:.2f}%")
    require(percent >= 20, f"{label}: below 20%")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--mmap", action="store_true", help="require the C-2b mapping path")
    args = parser.parse_args()
    baseline = args.directory / "baseline"
    candidate = args.directory / "candidate"
    try:
        for index in range(1, 4):
            selfcheck(candidate / f"boot{index}.log", 60, candidate=True, mapped=args.mmap)
        selfcheck(candidate / "soak.log", 60, candidate=True, soak=True, mapped=args.mmap)
        improvement("selfcheck", selfcheck(baseline / "200.log", 200),
                    selfcheck(candidate / "200.log", 200, candidate=True, mapped=args.mmap))
        improvement("AKARS_TRACE", trace(baseline / "trace.csv"), trace(candidate / "trace.csv"))
    except (OSError, KeyError, ValueError, ArithmeticError, TypeError, csv.Error) as error:
        parser.exit(1, f"BLOCKED: {error}\n")
    print("Quantitative checks only. Review cold boots, FPS, reconnect, images, run videos, "
          "timings, hardware feedback and hashes manually. No release authorization.")


if __name__ == "__main__":
    main()
