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
SSH_BASE = [SSH_BIN, "-n", "-F", str(SSH_CONFIG), SSH_TARGET]
IDLE = (
    "if [ -d /tmp/aka00-p0-active ] || sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 "
    "|| pidof akars board_view map_frames capture-bench perception_bench grab-cal turn-cal speed-cal "
    ">/dev/null 2>&1; then echo CAMERA_BUSY >&2; exit 3; fi; "
)


def run_ssh(command: str, timeout: int = 30, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(
        SSH_BASE + [command],
        capture_output=True,
        timeout=timeout,
        check=check,
    )


def ssh_text(command: str, timeout: int = 30) -> str:
    result = run_ssh(command, timeout=timeout, check=False)
    if result.returncode:
        detail = result.stderr.decode("utf-8", errors="replace").strip()
        if result.returncode == 255:
            raise RuntimeError(f"有线 SSH 未连通，请确认调试版小车已开机、网线已接好，再双击 21。\n{detail}")
        raise RuntimeError(f"车端准备失败，退出码 {result.returncode}。\n{detail}")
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
        if current == 0:
            return [0, 40, 60, 80, 100, 120, 160, 200]
        return deduplicate([max(5, current - 40), max(5, current - 20), current,
                            current + 20, current + 40, current + 80])
    if current == 0 or initial == 0:
        numeric = current or initial
        candidates = [numeric]
        for offset in (-40, -20, 20, 40, 80, 120):
            candidate = numeric + offset
            if 5 <= candidate <= 300:
                candidates.append(candidate)
        candidates = sorted(set(candidates))
        if current == 0:
            middle = [value for value in reversed(candidates) if value != initial]
            return deduplicate([0] + middle + [initial])
        lower = sorted((value for value in candidates if value < current), reverse=True)
        higher = sorted(value for value in candidates if value > current)
        return deduplicate([current] + lower + higher + [0])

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
        if distance != round(distance, 2) or distance in distances:
            raise ValueError("每个距离只填一次，精确到厘米。重复测量请用 --repeats")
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
    if not quality or (int(quality[1]), int(quality[2])) != (len(rows), len(ball_rows)):
        raise ValueError("quality 帧数或检出数与逐帧记录不一致")
    return {
        "frames": len(rows),
        "skipped": sum(row["skipped"] for row in rows),
        "ball_frames": len(ball_rows),
        "ball_rate": rate,
        "longest_ball_run": longest,
        "median_ball_score": statistics.median(scores) if scores else 0.0,
        "median_ball_area_fraction": statistics.median(areas) if areas else 0.0,
        "mean_y": float(quality.group(3)),
        "camera_diag": diag,
        "stable": len(rows) >= minimum_frames and rate >= min_rate and longest >= min_run,
    }


def trial(tag, distance, repeat, requested, stdout, stderr, plan):
    """Keep the requested setting for traceability, but compare only confirmed modes."""
    data = parse_benchmark(stdout, stderr, plan["minimum_frames"], plan["min_rate"], plan["min_run"])
    diag = data["camera_diag"]
    flags = diag.get("ctrl_flags")
    value = diag.get("cur_exposure_100us")
    actual = None
    reason = ""
    if flags is None or value is None:
        reason = "缺少曝光诊断"
    elif flags & 2:
        reason = "白平衡被锁定"
    elif b"unavailable" in stderr or b"request failed" in stderr or b"unsupported" in stderr:
        reason = "相机未接受控制请求"
    elif requested:
        if flags & 1 and value > 0:
            # The UVC driver can clamp a valid manual setting to its device range.
            actual = value
        else:
            reason = "未确认手动曝光锁定"
    elif flags & 1 or value != 0:
        reason = "自动档仍有手动曝光回读"
    else:
        actual = 0  # Automatic mode sentinel, not an exposure time.
    if not reason:
        if any(diag.get(k) != 0 for k in ("invalid_frames", "uvc_recoveries", "jpu_resets")):
            reason = "相机异常或诊断不全"
        elif diag.get("frames_ok") != data["frames"] + plan["discard_frames"] or data["skipped"]:
            reason = "相机与逐帧计数不符"
        elif data["frames"] < plan["minimum_frames"]:
            reason = "有效帧不足"
    data["stable"] = not reason and data["stable"]
    return dict(
        tag=tag, distance_m=distance, repeat=repeat,
        requested_100us=requested, requested=exposure_label(requested),
        exposure_100us=actual, exposure=exposure_label(actual) if actual is not None else "未确认",
        adjusted=actual is not None and actual != requested, valid=not reason, reason=reason,
        **data,
    )


def summarize_metrics(results: list[dict], plan: dict) -> list[dict]:
    summary = []
    exposures = sorted({item["exposure_100us"] for item in results if item["valid"]})
    distances = sorted(plan["distances_m"])
    expected = set(range(1, plan["repeats"] + 1))
    for exposure in exposures:
        measured = [item for item in results if item["exposure_100us"] == exposure]
        passed, tested = [], []
        for distance in distances:
            trials = [item for item in measured if item["distance_m"] == distance]
            # Multiple requests may map to one setting in the same repeat.
            if {t["repeat"] for t in trials if t["valid"]} == expected and all(t["valid"] for t in trials):
                tested.append(distance)
                if all(t["stable"] for t in trials):
                    passed.append(distance)
        consecutive = []
        for distance in distances:
            if distance not in passed:
                break
            consecutive.append(distance)
        summary.append({
            "exposure_100us": exposure,
            "exposure": exposure_label(exposure),
            "requested_100us": sorted({t["requested_100us"] for t in measured}),
            "tested_distances_m": tested,
            "stable_distances_m": passed,
            "max_stable_distance_m": consecutive[-1] if consecutive else None,
        })
    return summary


def save_results(folder, results, plan):
    """Checkpoint each completed trial before the next SSH call or restoration."""
    for name, records in (("results", results), ("summary", summarize_metrics(results, plan))):
        tmp = folder / f"{name}.json.tmp"
        tmp.write_text(json.dumps(records, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(folder / f"{name}.json")
    fields = [key for key in results[0] if key != "camera_diag"]
    try:
        with (folder / "results.csv.tmp").open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(results)
        (folder / "results.csv.tmp").replace(folder / "results.csv")
    except PermissionError:
        print("CSV 被占用，请关闭表格。统计已保存到 results.json。", flush=True)


def replay(folder):
    """Rebuild a separate report from completed trials, never counting restore captures."""
    plan = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    results = []
    for distance in plan["distances_m"]:
        for repeat in range(1, plan["repeats"] + 1):
            for exposure in plan["exposures_100us"]:
                tag = f"d{distance:.2f}m-r{repeat}-{exposure_file_label(exposure)}"
                out, log = folder / f"{tag}.stdout", folder / f"{tag}.log"
                if not out.is_file() or not log.is_file():
                    continue
                try:
                    results.append(trial(tag, distance, repeat, exposure, out.read_bytes(), log.read_bytes(), plan))
                except (KeyError, TypeError, ValueError) as error:
                    print(f"跳过不完整记录 {tag}，{error}")
    if not results:
        raise ValueError("没有可恢复的完整记录")
    output = folder / "recovered"
    output.mkdir(exist_ok=True)
    save_results(output, results, plan)
    print(f"已从原始帧恢复 {len(results)} 组，原文件保留。报告位于 {output}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, help="离线重算已有实测目录，原始记录保持不变")
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE)
    parser.add_argument("--binary", type=Path, default=DEFAULT_BINARY)
    parser.add_argument("--current-ms", help="当前或最近使用的曝光，输入 auto 或毫秒数")
    parser.add_argument("--initial-ms", help="最初始曝光，输入 auto 或毫秒数")
    parser.add_argument("--exposures", help="直接指定曝光档位，例如 8,10,12,16,20,auto")
    parser.add_argument("--distances", default="1.50,1.75,2.00,2.25,2.50,2.75,3.00")
    parser.add_argument("--seconds", type=int, default=5, choices=range(3, 61), metavar="3..60")
    parser.add_argument("--discard-frames", type=int, default=8, choices=range(0, 301))
    parser.add_argument("--repeats", type=int, default=1, choices=range(1, 4))
    parser.add_argument("--minimum-frames", type=int, default=30, choices=range(5, 301))
    parser.add_argument("--min-rate", type=float, default=0.80)
    parser.add_argument("--min-run", type=int, default=5, choices=range(1, 101))
    args = parser.parse_args()
    if args.replay is not None:
        replay(args.replay)
        return 0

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
    if args.exposures:
        exposures = deduplicate([parse_exposure(item) for item in args.exposures.split(",")])
        current = initial = None
    else:
        current = parse_exposure(args.current_ms) if args.current_ms else baseline_value
        initial = parse_exposure(args.initial_ms or "auto")
        exposures = default_exposures(current, initial)
    restore_value = 0
    if restore_value not in exposures:
        exposures.append(restore_value)
    distances = parse_distances(args.distances)
    if len(exposures) == 1:
        print("警告：当前曝光和初始曝光相同，只有一档。可用 --exposures 手动指定多档。", flush=True)
    print("保持有线连接，车不动，只移动一个球。每个距离输入一次 RUN 并回车。")
    print("所有档位使用自动白平衡，auto+AWB 是自动曝光对照组。")
    print("请求档位：" + ", ".join(exposure_label(value) for value in exposures), flush=True)
    print("手动档按相机回读值汇总。不同请求落到同一档时，保留各次记录并合并判定。")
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
        "discard_frames": args.discard_frames,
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
    files = [args.binary, *profiles.values()]
    results: list[dict] = []
    started = False
    try:
        subprocess.run(
            [SCP_BIN, "-O", "-F", str(SSH_CONFIG), *[str(path) for path in files], f"{SSH_TARGET}:{stage}/"],
            stdin=subprocess.DEVNULL,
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
        for index, distance in enumerate(distances, 1):
            print(f"\n第 {index}/{len(distances)} 组。沿地面从镜头正下方向正前方量 {distance:.2f} 米，球心对准标记。", flush=True)
            while True:
                answer = input("人退到镜头外，输入 RUN 回车开始，输入 Q 回车保存退出 > ").strip().upper()
                if answer in ("RUN", "Q"):
                    break
            if answer == "Q":
                print(f"已停止，已有结果保存在 {folder}", flush=True)
                break
            started = True
            for repeat in range(1, args.repeats + 1):
                ordered_exposures = exposures if repeat % 2 else list(reversed(exposures))
                for exposure in ordered_exposures:
                    label = exposure_label(exposure)
                    profile_name = profiles[exposure].name
                    tag = f"d{distance:.2f}m-r{repeat}-{exposure_file_label(exposure)}"
                    remote_command = (
                        IDLE +
                        f"cd {shlex.quote(stage)} && "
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
                        if b"CAMERA_BUSY" in proc.stderr:
                            raise RuntimeError("小车已有控制或相机任务，请等该任务结束后再测。")
                        raise RuntimeError(f"{tag} 失败，退出码 {proc.returncode}，详情见 {folder}")
                    item = trial(tag, distance, repeat, exposure, proc.stdout, proc.stderr, manifest)
                    results.append(item)
                    save_results(folder, results, manifest)
                    if not item["valid"]:
                        print(f"  {label} 本档无效，{item['reason']}。保留记录并继续。", flush=True)
                        continue
                    setting = f"请求 {label}，按回读 {item['exposure']} 统计" if item["adjusted"] else item["exposure"]
                    print(
                        f"  {setting} 检出 {item['ball_frames']}/{item['frames']} 帧 "
                        f"({item['ball_rate']:.1%})，最长连续 {item['longest_ball_run']} 帧，"
                        f"亮度 {item['mean_y']:.1f}，{'稳定' if item['stable'] else '未达标'}",
                        flush=True,
                    )
            passed = [r["exposure"] for r in summarize_metrics(results, manifest)
                      if distance in r["stable_distances_m"]]
            print(f"{distance:.2f} 米这一组已完成，稳定档位为 {', '.join(passed) or '无'}。", flush=True)
    finally:
        if started:
            restore = restore_value
            restore_profile = profiles[restore]
            try:
                restore_command = (
                    IDLE +
                    f"cd {shlex.quote(stage)} && timeout -s KILL 35 ./perception_bench "
                    f"{shlex.quote(REMOTE_MODEL)} {shlex.quote(restore_profile.name)} sync 2 4"
                )
                restored = subprocess.run(SSH_BASE + [restore_command], capture_output=True, timeout=45)
                (folder / "restore.stdout").write_bytes(restored.stdout)
                (folder / "restore.log").write_bytes(restored.stderr)
                flags = parse_diag(restored.stderr.decode("utf-8", errors="replace")).get("ctrl_flags")
                if restored.returncode or flags is None or flags & 3 or b"unavailable" in restored.stderr:
                    print("警告，未能确认相机已解除锁定，请查看 restore.log。", flush=True)
                else:
                    print("已请求恢复自动曝光和自动白平衡，驱动未报告锁定。", flush=True)
            finally:
                subprocess.run(SSH_BASE + [f"rm -rf -- {shlex.quote(stage)}"], capture_output=True, timeout=20)
        else:
            subprocess.run(SSH_BASE + [f"rm -rf -- {shlex.quote(stage)}"], capture_output=True, timeout=20)

    if not results:
        print("未开始采集，没有实测数据。")
        return 0
    print("\n从最近测点起连续达标的最远已测点，未测距离不作推断", flush=True)
    for item in summarize_metrics(results, manifest):
        distance = item["max_stable_distance_m"]
        value = f"{distance:.2f} 米" if distance is not None else "无连续达标点"
        print(f"  {item['exposure']:>6}  {value}", flush=True)
    print(f"完整数据已保存到 {folder}", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (KeyboardInterrupt, EOFError):
        raise SystemExit("已中止，已保存的结果保留在输出目录")
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"测试未完成：{error}")
