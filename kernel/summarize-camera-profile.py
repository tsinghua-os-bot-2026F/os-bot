"""Summarize SG2002 camera profile histograms from a Starry serial log."""

import argparse
import ast
import re
from pathlib import Path


PROFILE = re.compile(
    r"cvi-camera profile: requests=(\d+) failed=(\d+) "
    r"upper_us=(\[[\d, ]+\]) stages=\[([A-Za-z, ]+)\] counts=(\[.*\])"
)


def percentile(counts, upper_us, percent):
    total = sum(counts)
    if total == 0:
        return "—"
    rank = (total * percent + 99) // 100
    cumulative = 0
    for index, count in enumerate(counts):
        cumulative += count
        if cumulative >= rank:
            if index == len(upper_us):
                return f">{upper_us[-1]}"
            return f"≤{upper_us[index]}"


def summarize(lines):
    requests = failures = windows = 0
    combined = {}
    limits = None
    for number, line in enumerate(lines, start=1):
        match = PROFILE.search(line)
        if match is None:
            continue
        window_requests, window_failures = map(int, match.group(1, 2))
        upper_us = ast.literal_eval(match[3])
        stages = match[4].split(", ")
        histograms = ast.literal_eval(match[5])
        if (
            window_failures > window_requests
            or len(histograms) != len(stages)
            or any(len(row) != len(upper_us) + 1 for row in histograms)
        ):
            raise ValueError(f"Inconsistent profile at line {number}")
        if limits is None:
            limits = upper_us
            combined = {stage: [0] * (len(limits) + 1) for stage in stages}
        elif limits != upper_us or list(combined) != stages:
            raise ValueError(f"Profile layout changed at line {number}")
        for stage, counts in zip(stages, histograms):
            combined[stage] = [a + b for a, b in zip(combined[stage], counts)]
        requests += window_requests
        failures += window_failures
        windows += 1

    if windows == 0:
        raise ValueError("No complete camera profile windows in the log")
    print(f"windows={windows} requests={requests} failed={failures}")
    print(f"{'stage':<12} {'samples':>8} {'p50 µs':>12} {'p95 µs':>12} {'p99 µs':>12}")
    for stage, counts in combined.items():
        p50, p95, p99 = (percentile(counts, limits, p) for p in (50, 95, 99))
        print(f"{stage:<12} {sum(counts):>8} {p50:>12} {p95:>12} {p99:>12}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    args = parser.parse_args()
    try:
        with args.log.open(encoding="utf-8", errors="replace") as log:
            summarize(log)
    except (ValueError, SyntaxError, OSError) as error:
        parser.exit(1, f"{error}\n")
