"""Offline frame midpoint delay calibration. Only a verified automatic triple can update profiles."""

import argparse
import csv
import hashlib
import json
import math
import os
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path

import frame_delay
import numpy as np

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10 in the existing TPU test environment.
    import tomli as tomllib

ROOT = Path(__file__).resolve().parents[1]
PROFILES = ("06-p0.toml", "07-p1.toml", "08-p2.toml")
SWEEPS = ("Left", "Right", "Verify")
STEPS = np.arange(171)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


def frames(rows):
    blocks = {}
    last = None
    for row in rows:
        require(row["alignment"] == "Ok", "时间对齐失败或编码器异常")
        seq = int(row["sequence"])
        if seq not in blocks:
            require(not blocks or seq == last + 1, "跳帧或帧号不连续")
            blocks[seq] = []
            last = seq
        require(seq == last, "帧号乱序")
        block = blocks[seq]
        require(
            not block
            or all(
                row[k] == block[0][k]
                for k in (
                    "left_ticks",
                    "right_ticks",
                    "midpoint_us",
                    "encoder_at_us",
                    "image_width",
                    "image_height",
                )
            ),
            "同一帧的编码器、时钟或分辨率不一致",
        )
        block.append(row)
    require(1 <= len(blocks) <= 2000, "空记录或样本过多")
    return list(blocks.values())


def clocks(blocks):
    t = np.array([int(b[0]["encoder_at_us"]) for b in blocks]) / 1000
    u = np.array([int(b[0]["midpoint_us"]) for b in blocks]) / 1000
    require(np.all((u <= t) & (u > t - 120)), "图像与编码器时钟不一致")
    for clock in (u, t):
        dt = np.diff(clock)
        require(np.all((dt > 0) & (dt <= 120)), "采样时钟回退或间隔超过 120 ms")
    return t, u


def stationary(rows, config):
    blocks = frames(rows)
    clocks(blocks)
    require(len(blocks) == 120, f"静止检查要求 120 帧，实际 {len(blocks)} 帧")
    seen = [sum(r["kind"] == "Bucket" for r in b) for b in blocks]
    require(
        all(n == 1 for n in seen),
        f"仅 {seen.count(1)}/120 帧检测到单个红桶，{seen.count(0)} 帧未检测到桶。请保持红桶完整可见。",
    )
    centers = []
    for block in blocks:
        buckets = [r for r in block if r["kind"] == "Bucket"]
        r = buckets[0]
        x, y, w, h = [float(r[k]) for k in ("cx", "cy", "width", "height")]
        require(int(r["image_width"]) == 640 and int(r["image_height"]) == 360, "仅适用于 640×360 模式")
        require(
            98 <= w <= 206 and 85 <= h <= 270 and 2 < y - h / 2 and y + h / 2 < 358,
            f"第 {r['sequence']} 帧桶框 {w:g}×{h:g} px，上沿 {y - h / 2:g} px，下沿 {y + h / 2:g} px。"
            "桶框宽度需为 98 至 206 px。请将桶放在约一米外并保持完整入画。",
        )
        require(
            abs(x - config["camera"]["cx"]) <= 46, f"桶中心 {x:g} px，请对准 {config['camera']['cx']:g} px 附近"
        )
        centers.append(x)
    require(np.ptp(centers) <= 6, "红桶位置变化过大")
    require(
        all(np.ptp([int(b[0][k]) for b in blocks]) <= 4 for k in ("left_ticks", "right_ticks")), "起始车轮未静止"
    )
    return {
        "frames": len(blocks),
        "center_px": float(np.median(centers)),
        "width_px": float(np.median([float(r["width"]) for r in rows if r["kind"] == "Bucket"])),
    }


@dataclass
class Windows:
    visual: np.ndarray
    encoder: np.ndarray
    starts: np.ndarray

    def errors(self, scale):
        return np.sqrt(np.mean((self.encoder * scale - self.visual[:, None]) ** 2, axis=0))

    def fit(self, subset=slice(None)):
        enc, vis = self.encoder[subset], self.visual[subset]
        power = np.sum(enc**2, axis=0)
        require(len(vis) >= 15 and np.min(power) > 1e-6, "有效转角窗口不足")
        scales = np.sum(enc * vis[:, None], axis=0) / power
        rms = np.sqrt(np.mean((enc * scales - vis[:, None]) ** 2, axis=0))
        d = int(np.argmin(rms))
        return d, float(scales[d]), float(rms[d]), float(rms[0])


def analyze(rows, config):
    blocks = frames(rows)
    t, u = clocks(blocks)
    _, headings, obs, clipped = frame_delay.capture(rows, config)
    n = len(t)
    require(n >= 100 and u[-1] - u[0] >= 4000, "往返时长不足 4 秒或少于 100 帧")
    valid = np.zeros(n, dtype=bool)
    visual = np.zeros(n)
    for i, _, angle in obs:
        valid[i] = True
        visual[i] = -math.degrees(angle)
    require(valid.sum() >= n * 0.78 and np.all(np.isfinite(visual)), "有效单桶帧不足或角度异常")
    h = np.degrees(headings)
    theta = np.interp(u[:, None] - STEPS, t, h)
    speed = (theta[:, 0] - theta[:, 150]) / 0.15
    mid = n // 2
    moving = valid & (abs(speed) > math.degrees(0.3)) & (abs(speed) < math.degrees(2.5))
    counts = [
        int((part & (speed * sign > 0)).sum())
        for part in (moving & (np.arange(n) < mid), moving & (np.arange(n) >= mid))
        for sign in (1, -1)
    ]
    require(min(counts) >= 12, f"前后半段各方向需至少 12 帧，实测 {counts}")
    require(np.ptp(h) >= 12 and np.ptp(visual[valid]) >= 12, "转角范围不足")
    ticks = [np.sum(np.abs(np.diff([int(b[0][k]) for b in blocks]))) for k in ("left_ticks", "right_ticks")]
    require(max(ticks) > 0 and min(ticks) >= 0.78 * max(ticks), "左右轮累计脉冲相差过大")

    def windows(k):
        # Only interpolate with full history. No window may cross a clipped or missing box.
        a = np.flatnonzero(np.convolve(valid.astype(int), np.ones(k + 1, dtype=int), "valid") == k + 1)
        return Windows(visual[a + k] - visual[a], theta[a + k] - theta[a], a)

    main = windows(5)
    d, g, rms, zero = main.fit()
    halves = [main.fit(index) for index in (main.starts + 5 < mid, main.starts >= mid)]
    offsets = [windows(3).fit()[0], d, windows(8).fit()[0]]
    split = [f[0] for f in halves]
    require(
        0 < d < 170 and 0 < min(split + offsets) and max(split + offsets) < 170,
        f"最优解落在边界，三种窗口 {offsets}，前后半段 {split}",
    )
    require(
        max(split + offsets) - min(split + offsets) <= 12, f"分段拟合不一致，三种窗口 {offsets}，前后半段 {split}"
    )
    require(0.80 <= g <= 1.25 and abs(halves[0][1] - halves[1][1]) <= 0.10, f"转角比例异常或漂移，比例 {g:.3f}")
    require(
        rms <= 1.0 and rms <= 0.90 * zero and zero - rms >= 0.06,
        f"时延证据不足，0 ms 误差 {zero:.3f}°，{d} ms 误差 {rms:.3f}°",
    )
    return {
        "delay_ms": d,
        "gain": g,
        "rms_deg": rms,
        "zero_deg": zero,
        "halves_ms": split,
        "windows_ms": offsets,
        "motion": counts,
        "frames": n,
        "windows": len(main.starts),
        "clipped": clipped,
    }, main


def read_record(path):
    cfg = tomllib.loads((path / "profile.toml").read_text(encoding="utf8"))
    with (path / "samples.csv").open(encoding="utf8", newline="") as f:
        rows = list(csv.DictReader(f))
    return rows, cfg


def pair(paths):
    require(len(paths) == 2, "手动复核需要两个目录")
    a, b = paths
    require((a / "profile.toml").read_bytes() == (b / "profile.toml").read_bytes(), "手动复核的配置不一致")
    require((a / "samples.csv").read_bytes() != (b / "samples.csv").read_bytes(), "需要两次独立采样")
    fits = [analyze(*read_record(p))[0] for p in paths]
    require(
        abs(fits[0]["delay_ms"] - fits[1]["delay_ms"]) <= 10 and abs(fits[0]["gain"] - fits[1]["gain"]) <= 0.10,
        "两轮时延或转角比例不一致",
    )
    return {
        "diagnostic_ms": round(sum(f["delay_ms"] for f in fits) / 2),
        "samples_ms": [f["delay_ms"] for f in fits],
    }


def automatic(path, sweep):
    rows, cfg = read_record(path)
    log_path = path / "run.log"
    require(log_path.is_file(), f"{path.name} 缺少 run.log")
    log = log_path.read_text(encoding="utf8")
    blocks = frames(rows)
    require(
        100 <= len(blocks) <= 600 and list(range(1, len(blocks) + 1)) == [int(b[0]["sequence"]) for b in blocks],
        "自动采样记录不完整",
    )
    require(all(sum(r["kind"] == "Bucket" for r in b) == 1 for b in blocks), "自动转向丢失单桶")
    for block in blocks:
        bucket = next(r for r in block if r["kind"] == "Bucket")
        x, y, w, h = [float(bucket[k]) for k in ("cx", "cy", "width", "height")]
        require(
            int(bucket["image_width"]) == 640
            and int(bucket["image_height"]) == 360
            and 98 <= w <= 206
            and 85 <= h <= 270
            and 2 < y - h / 2
            and y + h / 2 < 358
            and 10 <= x - w / 2
            and x + w / 2 <= 630,
            "自动采集的桶框位置或分辨率异常",
        )
    required = [
        f"[lag] sweep={sweep} pwm=28 segments=11",
        "[lag] stationary, BRAKE and STOP sent",
        f"[observe] usable_frames={len(blocks)} skipped=0 encoder_errors=0 resets=0",
        f"[lag] complete sweep={sweep} segments=11",
    ]
    require(
        all(log.splitlines().count(s) == 1 for s in required)
        and "[lag] abort" not in log
        and "[lag] motor abort" not in log,
        f"{path.name} 未确认正常完成 {sweep}、数据质量或停车",
    )
    brakes = re.findall(r"^\[lag\] brake leg=(\d+) ticks=(-?\d+),(-?\d+)$", log, re.MULTILINE)
    require([int(b[0]) for b in brakes] == list(range(1, 12)), "未记录完整的 11 段制动")
    first = blocks[0][0]
    previous = int(first["left_ticks"]) + int(first["right_ticks"])
    for i, (_, l, r) in enumerate(brakes):
        total = int(l) + int(r)
        require((total - previous) * (-1 if (i % 2 == 1) ^ (sweep == "Right") else 1) > 50, "左右往返顺序异常")
        previous = total
    for key in ("left_ticks", "right_ticks"):
        require(
            np.ptp([int(b[0][key]) for b in blocks[:12]]) <= 4
            and np.ptp([int(b[0][key]) for b in blocks[-4:]]) <= 12,
            "起止车轮不稳定",
        )
    result, main = analyze(rows, cfg)
    require(result["clipped"] == 0, "自动采集出现贴边框")
    result.update(
        sweep=sweep,
        folder=path.name,
        hashes={
            name: digest((path / name).read_bytes())
            for name in ("samples.csv", "profile.toml", "run.log", "map.csv")
        },
    )
    return result, main


def preflight(paths, profiles):
    """Stop after any failed training sweep, before asking for further motion."""
    require(1 <= len(paths) <= 2, "需要按顺序给出一至两轮自动标定")
    results, windows = [], []
    signatures = set()
    for path, sweep in zip(paths, SWEEPS):
        profile = profiles[0]
        require((path / "profile.toml").read_bytes() == profile, f"{path.name} 配置与待更新版本不一致")
        trial, win = automatic(path, sweep)
        signature = trial["hashes"]["samples.csv"]
        require(signature not in signatures, "重复记录不能作为独立复测")
        signatures.add(signature)
        results.append(trial)
        windows.append(win)
    if len(paths) == 1:
        return {"measurements": results}
    a, b = results
    require(
        abs(a["delay_ms"] - b["delay_ms"]) <= 10 and abs(a["gain"] - b["gain"]) <= 0.10,
        "两轮标定的时延相差超过 10 ms 或转角比例不一致",
    )
    delay = round((a["delay_ms"] + b["delay_ms"]) / 2)
    gain = (a["gain"] + b["gain"]) / 2
    for win in windows:
        curve = win.errors(gain)
        require(curve[delay] < curve[0], "合并候选值未能同时改善两轮标定")
    return {"candidate_ms": delay, "training_gain": gain, "measurements": results}


def validate(paths, profiles):
    require(len(paths) == 3, "需要两轮标定和一轮独立复测")
    training = preflight(paths[:2], profiles)
    delay, gain = training["candidate_ms"], training["training_gain"]
    results = training["measurements"]
    require((paths[2] / "profile.toml").read_bytes() == profiles[1], "复测需使用当前 P1")
    test, held_out = automatic(paths[2], "Verify")
    require(
        all(test["hashes"]["samples.csv"] != fit["hashes"]["samples.csv"] for fit in results),
        "重复记录不能作为独立复测",
    )
    results.append(test)
    require(
        abs(test["delay_ms"] - delay) <= 10 and abs(test["gain"] - gain) <= 0.10, "独立复测的时延或比例不一致"
    )
    require(
        max(r["delay_ms"] for r in results) - min(r["delay_ms"] for r in results) <= 10, "三轮时延极差超过 10 ms"
    )
    # Freeze BOTH parameters from training. Compare to 0 and the current setting on held-out data.
    curve = held_out.errors(gain)
    zero = float(curve[0])
    held = float(curve[delay])
    current = [tomllib.loads(blob.decode("utf8"))["localization"]["frame_delay_ms"] for blob in profiles]
    require(
        held <= 1.0 and held <= zero * 0.90 and zero - held >= 0.06,
        f"独立复测改善不足，0 ms {zero:.3f}°，{delay} ms {held:.3f}°",
    )
    require(all(held <= curve[d] + 1e-8 for d in current), "独立复测未优于现有补偿")
    unscaled = held_out.errors(1.0)
    require(
        unscaled[delay] < unscaled[0] and all(unscaled[delay] <= unscaled[d] + 1e-8 for d in current),
        "保持实车轮距与焦距时，候选延迟未改善复测误差",
    )
    for sign in (1, -1):
        mask = held_out.encoder[:, 0] * sign > 1.0
        side = held_out.encoder[mask] * gain - held_out.visual[mask, None]
        require(
            len(side) >= 12 and np.mean(side[:, delay] ** 2) < np.mean(side[:, 0] ** 2),
            "独立复测需左右转分别改善",
        )
    return {
        "frame_delay_ms": delay,
        "training_gain": gain,
        "held_out_zero_deg": zero,
        "unscaled_zero_deg": float(unscaled[0]),
        "unscaled_deg": float(unscaled[delay]),
        "held_out_deg": held,
        "previous_ms": current,
        "measurements": results,
    }


def revised(blob, delay):
    cfg = tomllib.loads(blob.decode("utf8"))
    cfg["localization"]["frame_delay_ms"] = delay
    updated, count = re.subn(
        rb"(?m)^(frame_delay_ms[ \t]*=[ \t]*)[0-9]+(?=[ \t]*(?:#.*)?\r?$)",
        lambda m: m[1] + str(delay).encode(),
        blob,
    )
    require(count == 1 and tomllib.loads(updated.decode("utf8")) == cfg, "配置更新必须只修改一项时延")
    return updated


def replace(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        tmp = Path(f.name)
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    try:
        tmp.chmod(path.stat().st_mode)
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def commit(paths, before, report, output):
    after = [revised(b, report["frame_delay_ms"]) for b in before]
    output.mkdir(parents=True, exist_ok=False)
    for file, old in zip(paths, before):
        (output / file.name).write_bytes(old)
    (output / "verified.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf8"
    )
    changed = []
    try:
        for file, old, new in zip(paths, before, after):
            require(file.read_bytes() == old, f"{file.name} 已被其他程序修改")
            if new != old:
                replace(file, new)
                changed.append((file, old, new))
        require([p.read_bytes() for p in paths] == after, "写入后校验失败")
    except BaseException:
        for file, old, new in reversed(changed):
            if file.read_bytes() == new:
                replace(file, old)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["static", "fit", "pair", "train", "verify", "apply"])
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        if args.mode in ("static", "fit"):
            require(len(args.folders) == 1 and args.output is None, "只接受一个目录")
            data = read_record(args.folders[0])
            report = stationary(*data) if args.mode == "static" else analyze(*data)[0]
        elif args.mode == "pair":
            require(args.output is None, "手动标定仅供诊断")
            report = pair(args.folders)
        else:
            files = [ROOT / "profiles" / name for name in PROFILES]
            before = [p.read_bytes() for p in files]
            require((args.mode == "apply") == (args.output is not None), "写入配置需指定新备份目录 --output")
            report = preflight(args.folders, before) if args.mode == "train" else validate(args.folders, before)
            if args.mode == "apply":
                commit(files, before, report, args.output)
        print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
    except (KeyError, ValueError, IndexError, ZeroDivisionError, OSError, TypeError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
