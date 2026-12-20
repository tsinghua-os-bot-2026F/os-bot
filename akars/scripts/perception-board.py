"""Run a stationary SG2002 perception benchmark through the project's wired SSH config."""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import re
import subprocess
import time


ROOT = Path(__file__).resolve().parents[2]
CONFIG = str(ROOT / "card-tools/wired/ssh_config")
SSH = ["ssh", "-F", CONFIG, "aka00-wired"]
MODEL = "/root/tennis384-raw.cvimodel"
MODES = ("sync", "latest", "async", "both", "mmap")


def ssh(command):
    return subprocess.check_output(SSH + [command], text=True, timeout=60).strip()


def summarize(output):
    lines = output.splitlines()
    header = next(index for index, line in enumerate(lines) if line.startswith("seq,skipped,"))
    reader = csv.DictReader(io.StringIO("\n".join([lines[header]] + [
        line for line in lines[header + 1:] if re.match(r"^\d+,", line)
    ])))
    rows = [{key: int(value) for key, value in row.items()} for row in reader]
    if len(rows) < 2:
        raise ValueError("missing frame samples")
    seq = 0
    for row in rows:
        if row["skipped"] < 0 or row["seq"] != seq + row["skipped"] + 1:
            raise ValueError("invalid sequence")
        seq = row["seq"]
    metrics = {}
    for key in rows[0]:
        if key.endswith("_us"):
            values = sorted(row[key] for row in (rows[1:] if key == "result_interval_us" else rows))
            metrics[key] = [values[math.ceil(len(values) * quantile) - 1] for quantile in (.5, .95, .99, 1)]
    return dict(frames=len(rows), skipped=sum(row["skipped"] for row in rows), microseconds=metrics)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=120, choices=range(1, 301), metavar="1..300")
    parser.add_argument("--rounds", type=int, default=3, choices=range(1, 11))
    parser.add_argument("--modes", choices=MODES, nargs="+", default=["sync", "latest"])
    args = parser.parse_args()
    folder = ROOT / "card-tools/local/logs" / time.strftime("perception-%Y%m%d-%H%M%S")
    folder.mkdir(parents=True)
    print(folder, flush=True)
    remote = ssh("mktemp -d /tmp/perception-XXXXXX")
    if not re.fullmatch(r"/tmp/perception-[a-zA-Z0-9]+", remote):
        raise ValueError("unexpected staging path")
    files = [ROOT / "akars/target/perception/perception_bench", ROOT / "akars/profiles/06-p0.toml"]
    subprocess.run(["scp", "-O", "-F", CONFIG, *map(str, files), f"aka00-wired:{remote}/"], check=True)
    manifest = ssh(f"cd {remote} && chmod 700 perception_bench && sha256sum perception_bench 06-p0.toml {MODEL}")
    for path in files:
        if hashlib.sha256(path.read_bytes()).hexdigest() + "  " + path.name not in manifest.splitlines():
            raise ValueError("binary/profile checksum mismatch")
    (folder / "manifest.txt").write_text(manifest)
    results = []
    for repeat in range(args.rounds):
        for mode in args.modes[::1 if repeat % 2 == 0 else -1]:
            tag = f"{repeat+1}-{mode}"
            command = (f"cd {remote} && ! pidof akars perception_bench map_frames capture-bench >/dev/null && "
                       f"timeout -s KILL {args.seconds+30} ./perception_bench {MODEL} 06-p0.toml {mode} {args.seconds}")
            print(f"running {tag}", flush=True)
            try:
                proc = subprocess.run(SSH + [command], capture_output=True, timeout=args.seconds + 60)
            except subprocess.TimeoutExpired as error:
                (folder / (tag + ".stdout")).write_bytes(error.stdout or b"")
                (folder / (tag + ".log")).write_bytes(error.stderr or b"")
                results.append(dict(run=tag, seconds=args.seconds, exit=None, reason="ssh_timeout"))
                (folder / "results.json").write_text(json.dumps(results, indent=2))
                raise SystemExit(f"SSH timeout for {tag}, see {folder}") from error
            (folder / (tag + ".stdout")).write_bytes(proc.stdout)
            (folder / (tag + ".log")).write_bytes(proc.stderr)
            item = dict(run=tag, seconds=args.seconds, exit=proc.returncode)
            if proc.returncode == 0:
                item.update(summarize(proc.stdout.decode()))
            results.append(item)
            (folder / "results.json").write_text(json.dumps(results, indent=2))
            print(item, flush=True)
            if proc.returncode and mode != "mmap":
                raise SystemExit(f"failed {tag}, see {folder}")


if __name__ == "__main__":
    main()
