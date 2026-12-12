"""Report per-run fetch latency, failures and the longest failure burst."""

import argparse
import csv
from collections import Counter
from pathlib import Path


def percentile(values, percent):
    if not values:
        return "—"
    index = (len(values) * percent + 99) // 100 - 1
    return f"{values[index] / 1_000_000:.3f}"


def summarize(path):
    latencies = []
    successful = []
    errors = Counter()
    burst = longest_burst = 0
    with path.open(encoding="utf-8-sig", newline="") as source:
        for attempt, row in enumerate(csv.DictReader(source), start=1):
            if int(row["attempt"]) != attempt:
                raise ValueError(f"{path}: missing or duplicated attempt {attempt}")
            latency = int(row["latency_ns"])
            error = int(row["errno"])
            if latency < 0 or error < 0:
                raise ValueError(f"{path}: invalid sample at attempt {attempt}")
            latencies.append(latency)
            if error:
                errors[error] += 1
                burst += 1
                longest_burst = max(longest_burst, burst)
            else:
                successful.append(latency)
                burst = 0
    if not latencies:
        raise ValueError(f"{path}: no captured attempts")

    print(f"{path}  success={len(successful)}/{len(latencies)}"
          f"  longest_failure_burst={longest_burst}  errno={dict(errors)}")
    for label, values in (("all", latencies), ("success", successful)):
        ordered = sorted(values)
        summary = "  ".join(f"p{p}={percentile(ordered, p)}" for p in (50, 95, 99, 100))
        print(f"  {label:7} {summary}  ms")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, nargs="+")
    args = parser.parse_args()
    try:
        for path in args.csv:
            summarize(path)
    except (KeyError, OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
