"""Validate and archive 256+1024 board runs, rebuild CSVs or pool selected runs read-only."""
import argparse
import ast
import csv
import hashlib
import re
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import NamedTuple

RESULTS = Path(__file__).resolve().parent / "results"
FILES = ("START.TXT", "READY.TXT", "TEST.TXT", "FRAMES.CSV", "KBOOT.LOG", "KERNEL.LOG", "CAMERA.LOG")
EXTENDED_PROFILE = {"jpu-v3-r2", "jpu-v3-r3", "jpu-v3-r4"}
V3_VARIANTS = {"jpu-v3"} | EXTENDED_PROFILE
PREFIX = {"profile-baseline": "baseline-v2", "dma-reuse": "dma-reuse-v2",
          "uvc-eoi": "uvc-eoi-v2", **{v: v for v in V3_VARIANTS}}
PROFILE = re.compile(r"cvi-camera profile: requests=(\d+) failed=(\d+) upper_us=(\[.*?\]) "
                     r"stages=\[(.*?)\] counts=(\[\[.*\]\])")
RECOVERY = re.compile(r"cvi-camera (jpu-v3(?:-r[234])?): jpeg=(\d+) aligned_256=(\d+) retries=(\d+) "
                      r"recovered=(\d+)(?: jpeg_bytes=(\d+) same_fid=(\d+) uvc_err=(\d+))?$")
TIMEOUT = re.compile(r"\[JPU\] Timeout! status=(0x[0-9a-fA-F]+), polls=(\d+)(.*)$")
EVENT_KEYS = ("run", "phase", "window", "attempt", "match", "pass", "status", "polls",
              "elapsed_us", "jpeg_len", "mod_256", "empty", "reset_pending", "log_seconds",
              "request_ms", "final_errno")


def check(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return path.read_text(encoding="utf-8-sig", errors="replace")


def fields(path):
    return dict(line.split("=", 1) for line in read(path).splitlines() if "=" in line)


def millis(ns):
    return f"{ns / 1_000_000:.6f}"


def percentile(sorted_ns, p):
    return millis(sorted_ns[(len(sorted_ns) * p + 99) // 100 - 1]) if sorted_ns else ""


def latency_stats(frames):
    latencies = [row[1] for row in frames]
    ok = sorted(row[1] for row in frames if not row[3])
    return dict(success_p50_ms=percentile(ok, 50), success_p95_ms=percentile(ok, 95),
                success_p99_ms=percentile(ok, 99), success_max_ms=percentile(ok, 100),
                all_mean_ms=millis(sum(latencies) / len(latencies)), all_max_ms=millis(max(latencies)),
                over_100ms=sum(t > 100_000_000 for t in latencies),
                over_250ms=sum(t > 250_000_000 for t in latencies))


class BoardRun(NamedTuple):
    summary: dict
    failures: list[dict]
    events: list[dict]
    frames: list[tuple[int, ...]]
    reset_warnings: list[str]
    jpeg_bytes: int
    same_fid: int
    uvc_err: int


def load_run(path):
    for name in FILES:
        check((path / name).stat().st_size > 0, f"empty {name}")
    check(not any((path / name).exists() for name in ("ERROR.TXT", "UNMOUNT.TXT")),
          "write or unmount failure")
    start, end = fields(path / "START.TXT"), fields(path / "READY.TXT")
    variant = start["variant"]
    is_v3 = variant in V3_VARIANTS
    check(variant in PREFIX and (end.get("variant") == variant or
          (variant == "profile-baseline" and "variant" not in end)), "variant mismatch")
    check((start["attempts"], start["warmup"], start["timeout_seconds"]) == ("1024", "256", "180"),
          "incompatible sampling protocol")
    check(end["csv_rows"] == "1024" and all(end[k] == "0" for k in
          ("bench_exit", "csv_check_exit", "kernel_log_exit", "boot_log_exit", "export_exit")),
          "incomplete run or export")
    test = read(path / "TEST.TXT")
    check("size=640x360 expected_i422=460800 warmup=256 attempts=1024" in test, "camera format")
    result = re.search(r"success=(\d+)/1024 warmup_errors=(\d+)/256", test)
    check(result, "missing benchmark result")
    success, warm_errors = map(int, result.groups())
    with (path / "FRAMES.CSV").open(encoding="utf-8-sig", newline="") as src:
        rows = csv.reader(src)
        check(next(rows, []) == ["attempt", "latency_ns", "returned", "errno"], "CSV header")
        frames = [tuple(map(int, row)) for row in rows]
    check(len(frames) == 1024, "expected exactly 1024 samples")
    failures, burst, longest = [], 0, 0
    for i, (attempt, ns, size, err) in enumerate(frames, 1):
        check(attempt == i and ns > 0 and err >= 0, f"bad sample {i}")
        if err:
            check(size == -1 or 0 < size < 460800, f"inconsistent error {i}")
            failures.append(dict(run=path.name, attempt=i, latency_ns=ns, latency_ms=millis(ns),
                                 returned=size, errno=err))
            burst += 1
            longest = max(longest, burst)
        else:
            check(size == 460800, f"bad I422 byte count {i}")
            burst = 0
    check(success == len(frames) - len(failures) and end["result"] == (
        "COMPLETE_WITH_ERRORS" if failures or warm_errors else "COMPLETE"), "summary mismatch")
    stamps, events, windows = [], [], []
    jpeg_bytes = same_fid = uvc_err = 0
    pending, counters = [], None
    kernel = read(path / "KERNEL.LOG").splitlines()
    relevant = lambda line: any(key in line for key in
                                ("[JPU] Timeout!", "cvi-camera profile:", "cvi-camera jpu-v3"))
    check(list(filter(relevant, kernel)) == list(filter(relevant, read(path / "CAMERA.LOG").splitlines())),
          "camera/kernel log mismatch")
    for line in kernel:
        if not relevant(line):
            continue
        timestamp = re.search(r"^\[\s*(\d+\.\d+)", line)[1]
        if "[JPU] Timeout!" in line:
            match = TIMEOUT.search(line)
            check(match, "malformed JPU timeout")
            pending.append((timestamp, *match.groups()))
            continue
        if rec := RECOVERY.search(line):
            check(is_v3 and counters is None, "unexpected recovery summary")
            check(rec[1] == variant and (rec[6] is not None) == (variant in EXTENDED_PROFILE),
                  "kernel vs BOOT variant mismatch")
            counters = tuple(map(int, rec.groups()[1:5]))
            if rec[6] is not None:
                size, starts, errors = map(int, rec.groups()[5:])
                check(4096 * counters[0] <= size <= 320 * 1024 * counters[0], "invalid JPEG byte count")
                if stamps:  # Exclude the warmup window, including stream startup.
                    jpeg_bytes += size
                    same_fid += starts
                    uvc_err += errors
            continue
        profile = PROFILE.search(line)
        check(profile and int(profile[1]) == 256, "bad profile window")
        window = len(stamps)
        stamps.append(float(timestamp))
        lo = (window - 1) * 256
        failed_ids = [r[0] for r in frames[lo:lo+256] if r[3]] if window else []
        check(int(profile[2]) == (len(failed_ids) if window else warm_errors), "failure count by window")
        limits = ast.literal_eval(profile[3])
        histogram = dict(zip(profile[4].split(", "), ast.literal_eval(profile[5]), strict=True))
        check(sum(histogram["Total"]) == 256, "incomplete histogram")
        check(all(len(b) == len(limits) + 1 for b in histogram.values()), "invalid histogram bins")
        jpeg, aligned, retries, recovered = counters if counters else (0, 0, 0, 0)
        check(is_v3 == (counters is not None) and aligned <= jpeg and recovered <= retries,
              "missing or invalid recovery counters")
        retry_requests, seen_passes = set(), set()
        recovered_from_log = aligned_timeouts = 0
        for index, (stamp, status, polls, tail) in enumerate(pending):
            detail = dict(re.findall(r"(\w+)=(\w+)", tail))
            attempt, pairing = "", "unmatched"
            if is_v3:
                request = int(detail["request"])
                check((request - 1) // 256 == window and detail["pass"] in ("1", "2"),
                      "request outside its profile window")
                check(detail["empty"] in ("true", "false") and detail["reset_pending"] in ("true", "false"),
                      "invalid v3 timeout flags")
                key = (request, detail["pass"])
                check(key not in seen_passes, "duplicate timeout for one decode pass")
                seen_passes.add(key)
                check(detail["pass"] == "1" or request in retry_requests, "second timeout without retry")
                residue = int(detail["mod_256"])
                check(int(detail["jpeg_len"]) % 256 == residue, "bad length residue")
                aligned_timeouts += residue == 0
                if window:
                    attempt, pairing = request - 256, "request_id"
                if detail["pass"] == "1" and detail["empty"] == "true" and detail["reset_pending"] == "false":
                    retry_requests.add(request)
                    if window and not frames[attempt - 1][3]:
                        recovered_from_log += 1
                elif window:
                    check(frames[attempt - 1][3], "terminal timeout on successful request")
            elif window and len(failed_ids) == len(pending):
                # v2 has no request ID. Report the matching assumption explicitly.
                attempt, pairing = failed_ids[index], "inferred_by_window_order"
            event = dict.fromkeys(EVENT_KEYS, "")
            event.update({k: v for k, v in detail.items() if k in EVENT_KEYS})
            event.update(run=path.name, phase="measured" if window else "warmup", window=window,
                         attempt=attempt, match=pairing, status=status, polls=polls, log_seconds=stamp)
            if attempt:
                event.update(request_ms=millis(frames[attempt-1][1]), final_errno=frames[attempt-1][3])
            events.append(event)
        check(len(retry_requests) == retries and (not window or recovered_from_log == recovered),
              "retry counters disagree with timeout events or CSV")
        if is_v3:
            # Every success consumed a JPEG. A retry always consumed its first JPEG,
            # but UVC can fail before delivering the second one.
            check(256 - int(profile[2]) + retries <= jpeg <= 256 + retries,
                  "JPEG count inconsistent with requests and retries")
            check(aligned_timeouts <= aligned and len(pending) - aligned_timeouts <= jpeg - aligned,
                  "timeouts exceed JPEG count in alignment group")
        if window:
            windows.append((len(pending), jpeg, aligned, retries, recovered,
                            sum(histogram["JpuDecode"][:limits.index(2000)+1]),
                            histogram["JpuDecode"][-1], histogram["Uvc"][limits.index(66000)]))
        pending, counters = [], None
    check(len(stamps) == 5 and not pending and counters is None, "missing/extra profile window")
    timeouts, jpeg, aligned, retries, recovered, fast, stalled, typical = map(sum, zip(*windows))
    summary = dict(run=path.name, variant=variant, csv_rows=len(frames), warmup_errors=warm_errors,
                   warmup_timeouts=len(events)-timeouts, success=success, success_pct=f"{100*success/1024:.4f}",
                   first_pass_success=success-recovered, jpu_timeouts=timeouts, retries=retries,
                   recovered=recovered, failed=len(failures), longest_failure_burst=longest,
                   **latency_stats(frames),
                   failed_sum_ms=millis(sum(r["latency_ns"] for r in failures)),
                   measured_window_s=f"{stamps[-1]-stamps[0]:.6f}", jpu_le_2ms=fast, jpu_gt_1s=stalled,
                   uvc_50_to_66ms=typical, jpeg_inputs=jpeg if is_v3 else "", aligned_256=aligned if is_v3 else "")
    # A failed hardware reset can also be logged outside a timeout, including in warmup.
    warnings = [line for line in kernel if "reset_pending=true" in line]
    return BoardRun(summary, failures, events, frames, warnings, jpeg_bytes, same_fid, uvc_err)


def analyze(path):
    run = load_run(path)
    return run.summary, run.failures, run.events


def archive(src):
    check(re.fullmatch(r"RUN\d{4}", src.name), "select a BOOT/RUNxxxx directory")
    analyze(src)
    prefix = PREFIX[fields(src / "START.TXT")["variant"]]
    dest = RESULTS / f"{prefix}-{src.name}"
    index = 1
    while dest.exists():
        if all((dest / name).is_file() and sha(dest / name) == sha(src / name) for name in FILES):
            return dest
        index += 1
        dest = RESULTS / f"{prefix}-{src.name}-{index}"
    with TemporaryDirectory(dir=RESULTS) as temp:
        tmp = Path(temp) / dest.name
        tmp.mkdir()
        for name in FILES:
            shutil.copyfile(src / name, tmp / name)
            check(sha(tmp / name) == sha(src / name), f"copy verification failed: {name}")
        analyze(tmp)
        tmp.rename(dest)
    return dest


def write_csv(path, keys, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=keys, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def rate(count, total):
    return f"{count}/{total} ({100 * count / total:.4f}%)" if total else "0/0 (n/a)"


def pooled_report(names):
    """Only pool explicitly selected runs. The archive has no scene or power metadata."""
    archived = {path.name: path for path in archived_runs()}
    groups, seen = {}, set()
    for name in names:
        check(name in archived, f"unknown archived run: {name}")
        path = archived[name]
        run = load_archived(path)
        identity = tuple(sha(path / file) for file in FILES)
        check(identity not in seen, f"duplicate run: {name}")
        seen.add(identity)
        groups.setdefault(run.summary["variant"], []).append(run)

    lines = []
    for variant, runs in groups.items():
        def total(key):
            return sum(run.summary[key] for run in runs)

        frames = [row for run in runs for row in run.frames]
        stats = latency_stats(frames)
        longest = max(run.summary["longest_failure_burst"] for run in runs)
        lines.append(f"[{variant}] " + ", ".join(run.summary["run"] for run in runs))
        lines.append(f"  warmup_errors={total('warmup_errors')} warmup_timeouts={total('warmup_timeouts')}")
        lines.append(f"  first_pass_success={rate(total('first_pass_success'), len(frames))} "
                     f"success={rate(total('success'), len(frames))} failed={total('failed')} "
                     f"longest_failure_burst={longest}")
        lines.append(f"  jpu_timeouts={total('jpu_timeouts')} retries={total('retries')} "
                     f"recovered={total('recovered')} jpu_gt_1s={total('jpu_gt_1s')}")
        lines.append("  " + " ".join(f"{key}={value}" for key, value in stats.items()))
        if variant in V3_VARIANTS:
            aligned = total("aligned_256")
            hits = sum(event["phase"] == "measured" and int(event["mod_256"]) == 0
                       for run in runs for event in run.events)
            lines.append(f"  timeouts_per_jpeg aligned_256={rate(hits, aligned)} "
                         f"unaligned={rate(total('jpu_timeouts') - hits, total('jpeg_inputs') - aligned)}")
        if variant in EXTENDED_PROFILE:
            count = total("jpeg_inputs")
            average = f"{sum(run.jpeg_bytes for run in runs) / count:.1f}" if count else "n/a"
            lines.append(f"  mean_jpeg_bytes={average} same_fid_starts={sum(run.same_fid for run in runs)} "
                         f"uvc_error_packets={sum(run.uvc_err for run in runs)}")
        for run in runs:
            name = run.summary["run"]
            for attempt, ns, _, err in run.frames:
                if ns > 250_000_000:
                    lines.append(f"  {name} attempt={attempt} latency_ms={millis(ns)} errno={err}")
            for warning in run.reset_warnings:
                lines.append(f"  {name} {warning}")
    return "\n".join(lines)


def archived_runs():
    return sorted(p for p in RESULTS.glob("*-RUN[0-9][0-9][0-9][0-9]*") if p.is_dir())


def load_archived(path):
    try:
        run = load_run(path)
        check(path.name.startswith(PREFIX[run.summary["variant"]] + "-RUN"), "folder vs variant")
        return run
    except (KeyError, ValueError, OSError, TypeError, SyntaxError) as exc:
        raise ValueError(f"{path}: {exc}") from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--add", type=Path, nargs="+", help="BOOT/RUNxxxx directories to archive")
    mode.add_argument("--pool", metavar="NAME", nargs="+",
                      help="report selected results/ directory names by variant without writing files")
    args = parser.parse_args()
    if args.pool:
        print(pooled_report(args.pool))
        return
    RESULTS.mkdir(exist_ok=True)
    for src in args.add or ():
        print("Archived", archive(src))
    summaries, failures, timeouts = [], [], []
    for path in archived_runs():
        run = load_archived(path)
        summary = run.summary
        summaries.append(summary)
        failures.extend(run.failures)
        timeouts.extend(run.events)
        print(path.name, summary["success"], "successes,", summary["jpu_timeouts"], "measured timeouts")
    check(summaries, "no archived board runs")
    write_csv(RESULTS / "comparison.csv", list(summaries[0]), summaries)
    write_csv(RESULTS / "failures.csv", ["run", "attempt", "latency_ns", "latency_ms", "returned", "errno"], failures)
    write_csv(RESULTS / "jpu-timeouts.csv", EVENT_KEYS, timeouts)


if __name__ == "__main__":
    try:
        main()
    except (KeyError, ValueError, OSError, TypeError, SyntaxError) as exc:
        raise SystemExit(str(exc)) from exc
