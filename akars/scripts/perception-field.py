"""Operator measurements: one lifted-wheel test or one 1 m single-ball trial per invocation."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import tempfile
import time


ROOT = Path(__file__).resolve().parents[2]
CONFIG = str(ROOT / "card-tools/wired/ssh_config")
SSH = ["ssh", "-F", CONFIG, "aka00-wired"]
MODEL = "/root/tennis384-raw.cvimodel"


def remote(command, **kwargs):
    return subprocess.run(SSH + [command], **kwargs)


def quantiles(values):
    if not values:
        return None
    values.sort()
    return [values[math.ceil(len(values) * pct) - 1] / 1000 for pct in (.5, .95, .99, 1)]


def timings(path):
    with path.open() as handle:
        rows = list(csv.DictReader(handle))
    writes = [int(row["write_us"]) for row in rows]
    tagged = [row for row in rows if row["seq"]]
    return dict(writes=len(rows), tagged=len(tagged),
                interval_ms=quantiles([b - a for a, b in zip(writes, writes[1:])]),
                delivered_write_ms=quantiles([int(row["write_us"]) - int(row["delivered_us"]) for row in tagged]),
                request_write_ms=quantiles([int(row["write_us"]) - int(row["requested_us"]) for row in tagged]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("test", choices=["wheels", "field"])
    parser.add_argument("--trial", type=int, choices=range(1, 21), metavar="1..20")
    args = parser.parse_args()
    wheels = args.test == "wheels"
    if not wheels and args.trial is None:
        parser.error("field requires --trial 1..20")
    mode = "wheels" if wheels else ("sync", "latest", "latest", "sync")[(args.trial - 1) % 4]
    files = ROOT / "akars/target/perception"
    binary = files / ("wheel_timeout" if wheels else "akars")
    prompt = ("架空并固定底盘，车轮能自由转动，录像同时拍到车轮和终端。"
              if wheels else f"第 {args.trial} 轮 {mode}。球心距底盘前缘 1 m，摆好桶，架好相机。")
    print(prompt + "确认周围无人、网线留有余量、可从安全位置断电。")
    if input("准备好并启动本轮请输入 RUN：").strip() != "RUN":
        return
    folder = ROOT / "card-tools/local/logs" / (time.strftime("perception-field-%Y%m%d-%H%M%S-") + mode)
    folder.mkdir(parents=True)
    stage = remote("umask 077; mktemp -d /tmp/perf-field-XXXXXX", capture_output=True, text=True, check=True).stdout.strip()
    if not re.fullmatch(r"/tmp/perf-field-[a-zA-Z0-9]+", stage):
        raise ValueError("unexpected staging path")
    with tempfile.TemporaryDirectory() as tmp:
        paths = [binary]
        if not wheels:
            profile = (ROOT / "akars/profiles/06-p0.toml").read_text(encoding="utf-8")
            profile, count = re.subn(r"(?m)^latest_frame = false$", "latest_frame = " + str(mode == "latest").lower(), profile)
            if count != 1:
                raise ValueError("unexpected baseline profile")
            cfg = folder / "profile.toml"
            cfg.write_bytes(profile.encode())
            paths.append(cfg)
        manifest = Path(tmp) / "SHA256SUMS"
        manifest.write_bytes("".join(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.name}\n" for path in paths).encode())
        (folder / manifest.name).write_bytes(manifest.read_bytes())
        subprocess.run(["scp", "-O", "-F", CONFIG, *map(str, paths), str(manifest), f"aka00-wired:{stage}/"], check=True)
    guard = (f"cd {stage} && sha256sum -c SHA256SUMS && chmod 700 {binary.name} && "
             "! pidof akars wheel_timeout perception_bench map_frames capture-bench >/dev/null && ")
    cmd = ("./wheel_timeout --wheels-raised" if wheels else
           f"sha256sum {MODEL} && AKARS_COMMAND_TRACE=commands.csv timeout -s TERM 30 ./akars hunt {MODEL} "
           "--config profile.toml --stop-after-deposits 1")
    print(f"本轮日志 {folder}", flush=True)
    with (folder / "run.log").open("wb") as log:
        with subprocess.Popen(SSH + [guard + cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
            for line in proc.stdout:
                log.write(line)
                print(line.decode(errors="replace").rstrip(), flush=True)
            status = proc.wait()
    if status:
        print(f"进程退出码 {status}。确认车轮已经停止，保存本次结果。")
    result = dict(test=args.test, mode=mode, trial=args.trial, exit=status, remote=stage)
    if not wheels:
        exported = remote(f"cat {stage}/commands.csv", capture_output=True)
        if exported.returncode == 0 and exported.stdout.startswith(b"write_us,"):
            path = folder / "commands.csv"
            path.write_bytes(exported.stdout)
            result.update(timings(path))
        result["trace_complete"] = bool(re.search(rb"\[command-trace\] rows=\d+ lost=0", (folder / "run.log").read_bytes()))
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    result["video"] = input("原始视频文件名：").strip()
    if not wheels:
        result["deposited"] = input("球确实落在桶内请输入 YES：").strip() == "YES"
        if result["deposited"]:
            while True:
                try:
                    measured = float(input("视频中从任务启动至入桶的秒数："))
                    if math.isfinite(measured) and measured > 0:
                        result["duration_s"] = measured
                        break
                except ValueError:
                    pass
    result["observation"] = input("记录失败原因或车轮停止时间：").strip()
    (folder / "result.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
