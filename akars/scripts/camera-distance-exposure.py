"""Measure ball-recognition distance at several camera exposures over wired SSH.

The board only runs the camera and TPU perception benchmark.  It does not open
the motor or arm serial devices.  Before every distance group the operator is
asked to place the ball at a known distance, so the same scene can be tested at
every exposure level.  The automatic baseline uses automatic exposure and
automatic white balance.  Fixed exposure levels keep automatic white balance.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import math
import re
import shlex
import shutil
import statistics
import subprocess
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PROFILE = ROOT / "akars/profiles/06-p0.toml"
DEFAULT_BINARY = ROOT / "akars/target/perception/perception_bench"
REMOTE_MODEL = "/root/tennis384-raw.cvimodel"
CAMERA_KEYS = (
    "lock_exposure",
    "cam_exposure_100us",
    "cam_gain",
    "cam_wb_temp_k",
    "cam_auto_wb",
    "cam_warmup_frames",
)


def executable(name: str) -> str:
    path = shutil.which(name + ".exe") or shutil.which(name)
    if path is None:
        raise RuntimeError(f"找不到 {name}.exe，请先安装或启用 Windows OpenSSH")
    return path


SSH_BIN = executable("ssh")
SCP_BIN = executable("scp")
SSH_CONFIG = ROOT / "card-tools/wired/ssh_config"
SSH_TARGET = "aka00-wired"
SSH_BASE = [SSH_BIN, "-F", str(SSH_CONFIG), SSH_TARGET]


def run_ssh(command: str, timeout: int = 30, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(
        SSH_BASE + [command],
        capture_output=True,
        timeout=timeout,
        check=check,
    )


def ssh_text(command: str, timeout: int = 30) -> str:
    result = run_ssh(command, timeout=timeout)
    return result.stdout.decode("utf-8", errors="replace").strip()


def parse_exposure(value: str) -> int:
    text = value.strip().lower()
    if text in {"auto", "auto+awb", "auto_awb", "0", "0ms", "0.0ms"}:
        return 0
    if text.endswith("ms"):
        text = text[:-2].strip()
    try:
        milliseconds = float(text)
    except ValueError as error:
        raise ValueError(f"曝光必须是 auto 或毫秒数，收到 {value!r}") from error
    if not math.isfinite(milliseconds) or not (0.5 <= milliseconds <= 100.0):
        raise ValueError("曝光范围应为 0.5 到 100 ms")
    return int(round(milliseconds * 10.0))


def exposure_label(exposure_100us: int) -> str:
    if exposure_100us == 0:
        return "auto+AWB"
    milliseconds = exposure_100us / 10.0
    return f"{milliseconds:g}ms"


def exposure_file_label(exposure_100us: int) -> str:
    if exposure_100us == 0:
        return "auto"
    return "ms_" + exposure_label(exposure_100us).replace(".", "p")[:-2]


def deduplicate(values: list[int]) -> list[int]:
    result: list[int] = []
    for value in values:
        if value not in result:
            result.append(value)
    return result


def default_exposures(current: int, initial: int) -> list[int]:
    """Create a small sweep while keeping the requested endpoints first and last."""
    if current == initial:
        return [current]
    if current == 0 or initial == 0:
        numeric = current or initial
        candidates = [numeric]
        for offset in (20, 40, 60, 80, 120):
            candidate = numeric + offset
            if 5 <= candidate <= 300:
                candidates.append(candidate)
        candidates = sorted(set(candidates), reverse=current == 0)
        if current == 0:
            return deduplicate([0] + candidates)
        return deduplicate(candidates + [0])

    low, high = sorted((current, initial))
    values = list(range(low, high + 1, 20))
    if values[-1] != high:
        values.append(high)
    if current <= initial:
        return deduplicate(values)
    return deduplicate(list(reversed(values)))


def profile_with_exposure(baseline: str, exposure_100us: int) -> str:
    """Replace all camera controls, avoiding duplicate TOML keys in modified profiles."""
    config = baseline
    for key in CAMERA_KEYS:
        config = re.sub(rf"(?m)^{re.escape(key)}\s*=.*(?:\r?\n|$)", "", config)
    manual = exposure_100us != 0
    controls = "\n".join(
        [
            f"lock_exposure = {'true' if manual else 'false'}",
            f"cam_exposure_100us = {exposure_100us}",
            "cam_gain = 0",
            "cam_wb_temp_k = 0",
            "cam_auto_wb = true",
            "cam_warmup_frames = 3",
        ]
    ) + "\n"
    anchor = re.compile(r"(?m)^camera_mmap\s*=.*(?:\r?\n|$)")
    config, matches = anchor.subn(lambda match: match.group(0) + controls, config, count=1)
    if matches != 1:
        raise ValueError("profile 中找不到 [chassis] camera_mmap 配置")
    return config


def baseline_exposure(profile: Path) -> int:
    text = profile.read_text(encoding="utf-8")
    lock = re.search(r"(?m)^lock_exposure\s*=\s*(true|false)", text)
    value = re.search(r"(?m)^cam_exposure_100us\s*=\s*(\d+)", text)
    if lock and lock.group(1) == "true" and value:
        return int(value.group(1))
    return 0


def parse_distances(value: str) -> list[float]:
    distances = []
    for item in value.split(","):
        try:
            distance = float(item.strip())
        except ValueError as error:
            raise ValueError(f"距离不是数字：{item!r}") from error
        if not math.isfinite(distance) or not (0.2 <= distance <= 10.0):
            raise ValueError("距离范围应为 0.2 到 10 m")
        distances.append(distance)
    if not distances:
        raise ValueError("至少需要一个距离")
    return distances


def parse_diag(stderr: str) -> dict[str, int]:
    match = re.search(r"camera_delta=CameraDiag \{([^}]+)\}", stderr)
    if not match:
        return {}
    return {key: int(value) for key, value in re.findall(r"(\w+):\s*(-?\d+)", match.group(1))}


def consecutive_max(values: list[int]) -> int:
    longest = current = 0
    for value in values:
        if value:
            current += 1
            longest = max(longest, current)
        else:
            current = 0
    return longest


def parse_benchmark(stdout: bytes, stderr: bytes, minimum_frames: int, min_rate: float, min_run: int) -> dict:
    stdout_text = stdout.decode("utf-8", errors="replace")
    stderr_text = stderr.decode("utf-8", errors="replace")
    lines = stdout_text.splitlines()
    try:
        header = next(index for index, line in enumerate(lines) if line.startswith("seq,skipped,"))
    except StopIteration as error:
        raise ValueError("perception_bench 没有输出帧表") from error
    rows_text = [lines[header]] + [line for line in lines[header + 1:] if re.match(r"^\d+,", line)]
    rows = [{key: int(value) for key, value in row.items()} for row in csv.DictReader(io.StringIO("\n".join(rows_text)))]
    if not rows:
        raise ValueError("perception_bench 没有有效帧")
    sequence = 0
    for row in rows:
        if row["skipped"] < 0 or row["seq"] != sequence + row["skipped"] + 1:
            raise ValueError("帧序列不连续")
        sequence = row["seq"]
    detections = [row["ball_detected"] for row in rows]
    ball_rows = [row for row in rows if row["ball_detected"]]
    scores = [row["ball_score_milli"] / 1000.0 for row in ball_rows]
    areas = [row["ball_area_ppm"] / 1_000_000.0 for row in ball_rows]
    rate = len(ball_rows) / len(rows)
    longest = consecutive_max(detections)
    diag = parse_diag(stderr_text)
    quality = re.search(r"quality frames=(\d+) ball_frames=(\d+) mean_y=([\d.]+)", stderr_text)
    if quality and int(quality.group(1)) != len(rows):
        raise ValueError("quality 帧数与 CSV 不一致")
    return {
        "frames": len(rows),
        "skipped": sum(row["skipped"] for row in rows),
        "ball_frames": len(ball_rows),
        "ball_rate": rate,
        "longest_ball_run": longest,
        "median_ball_score": statistics.median(scores) if scores else 0.0,
        "median_ball_area_fraction": statistics.median(areas) if areas else 0.0,
        "mean_y": float(quality.group(3)) if quality else None,
        "camera_diag": diag,
        "stable": len(rows) >= minimum_frames and rate >= min_rate and longest >= min_run,
    }


def summarize_metrics(results: list[dict]) -> list[dict]:
    summary = []
    exposures = sorted({item["exposure_100us"] for item in results})
    distances = sorted({item["distance_m"] for item in results})
    for exposure in exposures:
        stable_distances = []
        for distance in distances:
            trials = [item for item in results if item["exposure_100us"] == exposure and item["distance_m"] == distance]
            if trials and all(item["stable"] for item in trials):
                stable_distances.append(distance)
        summary.append({
            "exposure_100us": exposure,
            "exposure": exposure_label(exposure),
            "max_stable_distance_m": max(stable_distances) if stable_distances else None,
            "stable_distances_m": stable_distances,
        })
    return summary


def prompt_token(title: str, default: str | None = None) -> str:
    suffix = f" [{default}]" if default is not None else ""
    value = input(f"{title}{suffix}: ").strip()
    return value or (default or "")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE)
    parser.add_argument("--binary", type=Path, default=DEFAULT_BINARY)
    parser.add_argument("--current-ms", help="当前或最近使用的曝光，输入 auto 或毫秒数")
    parser.add_argument("--initial-ms", help="最初始曝光，输入 auto 或毫秒数")
    parser.add_argument("--exposures", help="直接指定曝光档位，例如 8,10,12,16,20,auto")
    parser.add_argument("--distances", default="0.75,1.00,1.25,1.50,1.75,2.00,2.25,2.50,2.75,3.00")
    parser.add_argument("--seconds", type=int, default=5, choices=range(3, 61), metavar="3..60")
    parser.add_argument("--discard-frames", type=int, default=8, choices=range(0, 301))
    parser.add_argument("--repeats", type=int, default=1, choices=range(1, 4))
    parser.add_argument("--minimum-frames", type=int, default=30, choices=range(5, 301))
    parser.add_argument("--min-rate", type=float, default=0.80)
    parser.add_argument("--min-run", type=int, default=5, choices=range(1, 101))
    args = parser.parse_args()

    if not args.profile.is_absolute():
        args.profile = (ROOT / args.profile).resolve()
    if not args.binary.is_absolute():
        args.binary = (ROOT / args.binary).resolve()
    if not args.profile.is_file():
        raise SystemExit(f"找不到配置文件：{args.profile}")
    if not args.binary.is_file():
        raise SystemExit(f"找不到相机测试程序：{args.binary}，先运行 akars/scripts/build-perception.sh")
    if not (0.0 < args.min_rate <= 1.0):
        raise SystemExit("--min-rate 应在 0 到 1 之间")

    baseline = args.profile.read_text(encoding="utf-8")
    baseline_value = baseline_exposure(args.profile)
    baseline_token = exposure_label(baseline_value)
    if args.exposures:
        exposures = deduplicate([parse_exposure(item) for item in args.exposures.split(",")])
        current = initial = None
    else:
        current_text = args.current_ms or prompt_token("当前或最近使用的曝光，输入 auto 或毫秒数")
        initial_text = args.initial_ms or prompt_token("最初始曝光", baseline_token)
        if not current_text or not initial_text:
            raise SystemExit("必须提供当前曝光和最初始曝光")
        current = parse_exposure(current_text)
        initial = parse_exposure(initial_text)
        exposures = default_exposures(current, initial)
    restore_value = initial if initial is not None else baseline_value
    if restore_value not in exposures:
        exposures.append(restore_value)
    distances = parse_distances(args.distances)
    if len(exposures) == 1:
        print("警告：当前曝光和初始曝光相同，只有一档。可用 --exposures 手动指定多档。", flush=True)
    print("曝光档位：" + ", ".join(exposure_label(value) for value in exposures), flush=True)
    print("距离档位：" + ", ".join(f"{value:g}m" for value in distances), flush=True)
    print("判定条件：识别率 >= %.0f%%，最长连续识别 >= %d 帧，且有效帧 >= %d。" %
          (args.min_rate * 100.0, args.min_run, args.minimum_frames), flush=True)

    folder = ROOT / "akars/calibration/field-data" / time.strftime("camera-distance-exposure-%Y%m%d-%H%M%S")
    folder.mkdir(parents=True)
    (folder / "baseline.toml").write_text(baseline, encoding="utf-8")
    profiles: dict[int, Path] = {}
    for exposure in exposures:
        path = folder / f"{exposure_file_label(exposure)}.toml"
        path.write_text(profile_with_exposure(baseline, exposure), encoding="utf-8")
        profiles[exposure] = path
    manifest = {
        "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "profile": str(args.profile),
        "current_exposure_100us": current,
        "initial_exposure_100us": initial,
        "exposures_100us": exposures,
        "distances_m": distances,
        "seconds": args.seconds,
        "repeats": args.repeats,
        "minimum_frames": args.minimum_frames,
        "min_rate": args.min_rate,
        "min_run": args.min_run,
        "remote_model": REMOTE_MODEL,
        "definition": "ball class 0 after the board inference postprocessor",
        "automatic_baseline": "automatic exposure + automatic white balance",
        "fixed_levels": "fixed exposure + automatic white balance",
    }
    (folder / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"本地结果目录：{folder}", flush=True)

    stage = ssh_text("mktemp -d /tmp/camera-distance-exposure-XXXXXX")
    if not re.fullmatch(r"/tmp/camera-distance-exposure-[A-Za-z0-9]+", stage):
        raise RuntimeError(f"远端临时目录格式异常：{stage}")
    stage_created = True
    files = [args.binary, *profiles.values()]
    results: list[dict] = []
    staged = False
    try:
        subprocess.run(
            [SCP_BIN, "-O", "-F", str(SSH_CONFIG), *[str(path) for path in files], f"{SSH_TARGET}:{stage}/"],
            check=True,
        )
        remote_manifest = ssh_text(
            f"cd {shlex.quote(stage)} && chmod 700 perception_bench && sha256sum perception_bench *.toml {shlex.quote(REMOTE_MODEL)}"
        )
        (folder / "remote-manifest.txt").write_text(remote_manifest + "\n", encoding="utf-8")
        for path in files:
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if not any(line.startswith(digest + "  " + path.name) for line in remote_manifest.splitlines()):
                raise RuntimeError(f"远端文件校验失败：{path.name}")
        staged = True

        for distance in distances:
            print("\n请把球放在镜头正前方，球心距离镜头 %.2f m。车轮和机械臂保持静止。" % distance, flush=True)
            answer = input("摆好后输入 RUN 开始这一距离的全部曝光测试，输入其他内容退出：").strip().upper()
            if answer != "RUN":
                print(f"已停止，已有结果保存在 {folder}", flush=True)
                break
            for repeat in range(1, args.repeats + 1):
                ordered_exposures = exposures if repeat % 2 else list(reversed(exposures))
                for exposure in ordered_exposures:
                    label = exposure_label(exposure)
                    profile_name = profiles[exposure].name
                    tag = f"d{distance:.2f}m-r{repeat}-{exposure_file_label(exposure)}"
                    remote_command = (
                        f"cd {shlex.quote(stage)} && "
                        "! sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 && "
                        "! pidof akars map_frames capture-bench perception_bench >/dev/null 2>&1 && "
                        f"timeout -s KILL {args.seconds + 30} ./perception_bench "
                        f"{shlex.quote(REMOTE_MODEL)} {shlex.quote(profile_name)} sync {args.seconds} {args.discard_frames}"
                    )
                    print(f"测试 {tag}，请保持场景不动", flush=True)
                    try:
                        proc = subprocess.run(
                            SSH_BASE + [remote_command],
                            capture_output=True,
                            timeout=args.seconds + 60,
                        )
                    except subprocess.TimeoutExpired as error:
                        stdout = error.stdout or b""
                        stderr = error.stderr or b""
                        (folder / f"{tag}.stdout").write_bytes(stdout)
                        (folder / f"{tag}.log").write_bytes(stderr)
                        raise RuntimeError(f"SSH 超时，详情见 {folder / (tag + '.log')}") from error
                    (folder / f"{tag}.stdout").write_bytes(proc.stdout)
                    (folder / f"{tag}.log").write_bytes(proc.stderr)
                    if proc.returncode != 0:
                        raise RuntimeError(f"{tag} 失败，退出码 {proc.returncode}，详情见 {folder}")
                    metrics = parse_benchmark(proc.stdout, proc.stderr, args.minimum_frames, args.min_rate, args.min_run)
                    diag = metrics["camera_diag"]
                    if any(diag.get(key, 0) for key in ("invalid_frames", "uvc_recoveries", "jpu_resets")):
                        raise RuntimeError(f"{tag} 相机出现无效帧或恢复，详情见 {folder}")
                    if exposure:
                        if diag.get("ctrl_flags", 0) & 1 == 0 or diag.get("cur_exposure_100us") != exposure:
                            raise RuntimeError(
                                f"{tag} 未确认固定曝光，期望 {exposure_label(exposure)}，"
                                f"实际回读 {exposure_label(diag.get('cur_exposure_100us', 0))}，详情见 {folder}"
                            )
                    elif diag.get("ctrl_flags", 0) & 1:
                        raise RuntimeError(f"{tag} 自动曝光基准仍显示锁定，详情见 {folder}")
                    item = {
                        "tag": tag,
                        "distance_m": distance,
                        "repeat": repeat,
                        "exposure_100us": exposure,
                        "exposure": label,
                        **metrics,
                    }
                    results.append(item)
                    (folder / "results.json").write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
                    actual_exposure = diag.get("cur_exposure_100us")
                    actual_label = exposure_label(actual_exposure) if actual_exposure is not None else "?"
                    print(
                        f"  {label:>6} frames={metrics['frames']} rate={metrics['ball_rate']:.1%} "
                        f"run={metrics['longest_ball_run']} score={metrics['median_ball_score']:.3f} "
                        f"area={metrics['median_ball_area_fraction']:.4f} "
                        f"actual={actual_label} "
                        f"{'STABLE' if metrics['stable'] else 'unstable'}",
                        flush=True,
                    )
    finally:
        if staged:
            restore = restore_value
            restore_profile = profiles[restore]
            try:
                restore_command = (
                    f"cd {shlex.quote(stage)} && timeout -s KILL 35 ./perception_bench "
                    f"{shlex.quote(REMOTE_MODEL)} {shlex.quote(restore_profile.name)} sync 2 4"
                )
                restored = subprocess.run(SSH_BASE + [restore_command], capture_output=True, timeout=45)
                (folder / "restore.stdout").write_bytes(restored.stdout)
                (folder / "restore.log").write_bytes(restored.stderr)
                print(f"已尝试恢复曝光到 {exposure_label(restore)}，详情见 restore.log", flush=True)
            finally:
                subprocess.run(SSH_BASE + [f"rm -rf -- {shlex.quote(stage)}"], capture_output=True, timeout=20)
        elif stage_created:
            subprocess.run(SSH_BASE + [f"rm -rf -- {shlex.quote(stage)}"], capture_output=True, timeout=20)

    (folder / "summary.json").write_text(
        json.dumps(summarize_metrics(results), ensure_ascii=False, indent=2), encoding="utf-8"
    )
    with (folder / "results.csv").open("w", encoding="utf-8", newline="") as stream:
        fields = ["tag", "distance_m", "repeat", "exposure_100us", "exposure", "frames", "skipped",
                  "ball_frames", "ball_rate", "longest_ball_run", "median_ball_score",
                  "median_ball_area_fraction", "mean_y", "stable"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for item in results:
            writer.writerow({field: item.get(field) for field in fields})
    print("\n最远稳定距离汇总", flush=True)
    for item in summarize_metrics(results):
        distance = item["max_stable_distance_m"]
        print(f"  {item['exposure']:>6}: {distance if distance is not None else '无'} m", flush=True)
    print(f"完整数据已保存到 {folder}", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (KeyboardInterrupt, EOFError):
        raise SystemExit("已中止，已保存的结果保留在输出目录")
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"测试未完成：{error}")
