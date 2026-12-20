"""Compare automatic exposure with 8 and 12 ms using the wired camera test kernel."""
import argparse
import hashlib
from importlib import import_module
import json
from pathlib import Path
import re
import subprocess
import time


bench = import_module("perception-board")


def profiles(folder):
    baseline = (bench.ROOT / "akars/profiles/06-p0.toml").read_text(encoding="utf8")
    files = []
    for exposure in (0, 8, 12):
        path = folder / f"exp{exposure}.toml"
        options = "lock_exposure = false"
        if exposure:
            options = f"lock_exposure = true\ncam_auto_wb = true\ncam_exposure_100us = {exposure * 10}"
        config, matches = re.subn(r"(?m)^lock_exposure = false$", options, baseline)
        if matches != 1:
            raise ValueError("unexpected baseline exposure settings")
        path.write_bytes(config.encode())
        files.append(path)
    return files


def measure(stage, folder, tag, exposure, seconds):
    command = (f"cd {stage} && ! pidof akars map_frames perception_bench capture-bench >/dev/null && "
               f"timeout -s KILL {seconds+30} ./perception_bench {bench.MODEL} exp{exposure}.toml sync {seconds}")
    with (folder / f"{tag}.stdout").open("xb") as output, (folder / f"{tag}.log").open("xb") as errors:
        subprocess.run(bench.SSH + [command], stdout=output, stderr=errors, timeout=seconds+60, check=True)
    stats = bench.summarize((folder / f"{tag}.stdout").read_text())
    log = (folder / f"{tag}.log").read_text()
    diag = re.search(r"camera_delta=CameraDiag \{([^}]+)\}", log)
    quality = re.search(r"quality frames=(\d+) ball_frames=(\d+) mean_y=([\d.]+)", log)
    if diag is None or quality is None:
        raise ValueError("missing hardware diagnostics or quality statistics")
    counters = dict((key, int(value)) for key, value in re.findall(r"(\w+): (\d+)", diag[1]))
    if int(quality[1]) != stats["frames"] or counters["frames_ok"] != stats["frames"]:
        raise ValueError("inconsistent frame counters")
    return dict(tag=tag, requested_ms=exposure, diag=counters, ball_fraction=int(quality[2])/stats["frames"],
                mean_y=float(quality[3]), **stats)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=30, choices=range(2, 301), metavar="2..300")
    parser.add_argument("--rounds", type=int, default=3, choices=range(1, 11))
    args = parser.parse_args()
    folder = bench.ROOT / "card-tools/local/logs" / time.strftime("camera-feedback-%Y%m%d-%H%M%S")
    folder.mkdir(parents=True)
    print(folder, flush=True)
    stage = bench.ssh("mktemp -d /tmp/feedback-XXXXXX")
    if not re.fullmatch(r"/tmp/feedback-[a-zA-Z0-9]+", stage):
        raise ValueError("unexpected staging directory")
    files = [bench.ROOT / "akars/target/perception/perception_bench", *profiles(folder)]
    subprocess.run(["scp", "-O", "-F", bench.CONFIG, *map(str, files), f"aka00-wired:{stage}/"], check=True)
    manifest = bench.ssh(f"cd {stage} && chmod 700 perception_bench && sha256sum * {bench.MODEL}")
    (folder / "manifest.txt").write_text(manifest)
    if any(hashlib.sha256(path.read_bytes()).hexdigest() + "  " + path.name not in manifest.splitlines()
           for path in files):
        raise ValueError("staging checksum mismatch")
    if "20411c19cbff6f2cb1db656fac98dc8be8c9ad06b9f77839e9eca35885f5ba98  " + bench.MODEL not in manifest.splitlines():
        raise ValueError("unexpected tennis384 model checksum")
    results = []
    try:
        for repeat in range(args.rounds):
            for exposure in ((0, 8, 12) if repeat % 2 == 0 else (12, 8, 0)):
                item = measure(stage, folder, f"r{repeat+1}-exp{exposure}", exposure, args.seconds)
                results.append(item)
                (folder / "results.json").write_text(json.dumps(results, indent=2))
                diag = item["diag"]
                print(item["tag"], "interval_us(p50,p95,p99,max)=", item["microseconds"]["result_interval_us"],
                      "actual_exposure_100us=", diag["cur_exposure_100us"], "mean_y=", item["mean_y"],
                      "ball_fraction=", item["ball_fraction"], flush=True)
                if any(diag[key] for key in ("invalid_frames", "uvc_recoveries", "jpu_resets")):
                    raise SystemExit("camera error/recovery, inspect log")
                if exposure and (not diag["ctrl_flags"] & 1 or diag["cur_exposure_100us"] != exposure * 10):
                    raise SystemExit(f"device did not confirm requested {exposure} ms exposure, see readback in results.json")
                if not exposure and diag["ctrl_flags"] & 1:
                    raise SystemExit("device still reports locked exposure during automatic baseline")
    finally:
        restored = measure(stage, folder, "restore-auto", 0, 2)
        if restored["diag"]["ctrl_flags"] & 1:
            raise RuntimeError("automatic exposure restore did not clear the lock flag")


if __name__ == "__main__":
    main()
