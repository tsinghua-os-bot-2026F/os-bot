"""Analyze one P0 drive. Uses only the standard library. Never talks to the robot."""
import csv
import hashlib
import json
import math
import re
import statistics
import tomllib
from pathlib import Path


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    if any(None in r or None in r.values() or any("\0" in v for v in r.values()) for r in rows):
        raise ValueError(f"CSV 行不完整 {path.name}")
    return rows


def write_csv(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def mm_between(a, b, cfg):
    chassis = cfg["chassis"]
    unit = math.pi * chassis["wheel_diameter_mm"] / cfg["motor"]["ppr"]
    def mm(side):
        k = side + "_ticks"
        d = (int(b[k]) - int(a[k]) + 2**31) % 2**32 - 2**31
        return d * chassis["encoder_" + side + "_sign"] * cfg["localization"][side + "_scale"] * unit
    return mm("left"), mm("right")


def difference(a, b, cfg):
    left, right = mm_between(a, b, cfg)
    return dict(left_mm=round(left, 3), right_mm=round(right, 3),
                net_mm=round((left + right) / 2, 3), right_minus_left_mm=round(right - left, 3),
                yaw_deg=round(math.degrees((right - left) / cfg["chassis"]["wheel_base_mm"]), 3))


def interval(a, b, field="elapsed_us"):
    return round((int(b[field]) - int(a[field])) / 1000, 3)


def near_window(control, cfg):
    stage = next((i for i, r in enumerate(control) if r["field_action"] == "stage"), None)
    if stage is None:
        return [], {}
    first = next((i for i in range(stage - 1, -1, -1)
                  if control[i]["field_action"] == "drive"), None)
    if first is None:
        return [], {}
    window = control[first + 1:stage + 1]
    stop = next((r for r in window if r["field_action"] == "brake" and
                 abs(float(r["v_mm_s"])) < 5), None)
    if not window or stop is None:
        return window, {}
    end = window[-1]
    last = next((r for r in reversed(window) if r["field_action"] in ("creep", "align", "retreat")), None)
    return window, dict(near_brake_seq=window[0]["sequence"], first_slow_seq=stop["sequence"],
                        stage_seq=end["sequence"], stage_offset_px=end["offset_px"],
                        near_brake_to_stage_ms=interval(window[0], end), slow_to_stage_ms=interval(stop, end),
                        last_adjust_to_stage_ms=interval(last, end) if last else None,
                        slow_to_stage_mm=difference(stop, end, cfg)["net_mm"],
                        adjustments=sum(r["field_action"] in ("creep", "align", "retreat") for r in window))


def pickup_actions(control, motion, cfg, issues):
    pulses = []
    for k, r in enumerate(motion):
        if r["event"] != "begin":
            continue
        seq = r["seq"]
        rows = [x for x in motion[k:] if x["seq"] == seq and x["kind"] == r["kind"]]
        samples = [x for x in rows if x["event"] == "sample"]
        if rows[-1]["event"] != "brake" or not samples:
            issues.append("微调采样不完整 #" + seq)
            continue
        end = rows[-1]
        before = next((x for x in control if x["sequence"] == seq), None)
        after = None
        # Use the final still view before another command. A zero forward
        # speed alone can also describe an in-place turn.
        final_view = None
        for x in control:
            if int(x["sequence"]) <= int(seq):
                continue
            if x["field_action"] != "brake" or x["state"] != "chase":
                break
            if abs(float(x["v_mm_s"])) < 5 and x["offset_px"]:
                if after is None:
                    after = x
                if abs(float(x["omega_rad_s"])) < 0.05:
                    final_view = x
        action = dict(seq=seq, kind=r["kind"], goal=float(r["goal"]),
                      unit="rad" if r["kind"] == "align" else "mm",
                      drive_ms=interval(r, end, "us"), samples=len(samples),
                      at_brake=float(end["measured"]), predicted=float(end["predicted"]),
                      trim_samples=sum(x["cmd_left"] != x["base_left"] or x["cmd_right"] != x["base_right"]
                                       for x in samples),
                      start_offset_px=before["offset_px"] if before else None)
        if after:
            action.update(settled_seq=after["sequence"], settled_offset_px=after["offset_px"],
                          **difference(r, after, cfg))
            if r["kind"] != "align":
                action["roll_after_last_sample_mm"] = difference(end, after, cfg)["net_mm"]
        else:
            action["settled_seq"] = None
        if final_view is not None and before and before["offset_px"]:
            action.update(last_still_seq=final_view["sequence"],
                          drift_px=int(final_view["offset_px"]) - int(before["offset_px"]),
                          wheel_gap_mm=difference(r, final_view, cfg)["right_minus_left_mm"])
        pulses.append(action)
    return pulses


def approach(control, cfg):
    rows = [r for r in control if r["state"] in ("bucket_approach", "bucket_brake", "deposit_release")]
    if not rows or rows[-1]["state"] != "deposit_release":
        return rows, {}
    end = rows[-1]
    i = next((i for i, r in enumerate(rows) if float(r["tracked_bucket_area"] or 0) >= cfg["bucket"]["area_brake"]), None)
    if i is None:
        return rows, {}
    zone = rows[i:]
    first = zone[0]
    for r in rows:
        r.update({"to_release_" + k: v for k, v in difference(r, end, cfg).items()})
        r["to_release_ms"] = interval(r, end)
    moving = [float(r["v_mm_s"]) for r in zone if r["left_pwm"] and
              r["right_pwm"] and min(int(r["left_pwm"]), int(r["right_pwm"])) > 0]
    crossings = sum(float(x["tracked_bucket_area"] or 0) >= cfg["bucket"]["area_deposit"] >
                    float(y["tracked_bucket_area"] or 0) for x, y in zip(zone, zone[1:]))
    return rows, dict(zone_seq=first["sequence"], release_seq=end["sequence"],
                      zone_entry_mm_s=float(first["v_mm_s"]), zone_ms=interval(first, end),
                      zone_mm=first["to_release_net_mm"], moving_min_mm_s=min(moving, default=None),
                      rim_fallbacks=crossings, release_mm_s=float(end["v_mm_s"]),
                      release_area=float(end["tracked_bucket_area"] or 0),
                      stopped=end["stop_confirmed"] == "true")


def read_control(path, issues):
    # Every record is one line of machine-generated ASCII. Never let a bad
    # byte join two fields or a truncated row turn into a zero measurement.
    with path.open("rb") as f:
        header = next(csv.reader([f.readline().decode("utf-8-sig")]))
        rows, rejected = [], []
        for line, raw in enumerate(f, 2):
            try:
                fields = next(csv.reader([raw.decode("utf-8")], strict=True))
                if not raw.endswith(b"\n") or len(fields) != len(header) or b"\0" in raw:
                    raise ValueError("截断或列数异常")
                row = dict(zip(header, fields))
                for key in ("elapsed_us", "sequence", "dropped_rows", "capture_us"):
                    int(row[key])
                for key in ("v_mm_s", "omega_rad_s", "tracked_bucket_area"):
                    if row[key] and not math.isfinite(float(row[key])):
                        raise ValueError("非有限数值")
                if row["tracked_bucket_area"] and not 0 <= float(row["tracked_bucket_area"]) <= 1:
                    raise ValueError("桶面积比例不在 0 到 1 之间")
                for key in ("left_ticks", "right_ticks", "left_pwm", "right_pwm", "offset_px"):
                    if row[key]:
                        int(row[key])
                rows.append(row)
            except (ValueError, csv.Error) as exc:
                seq = raw.split(b",", 2)[1:2]
                rejected.append(dict(line=line, sequence=seq[0].decode() if seq and seq[0].isdigit() else "",
                                     error=str(exc), raw_hex=raw.hex()))
    if rejected:
        issues.append(f"control.csv 隔离 {len(rejected)} 行")
        write_csv(path.with_name("control-rejected.csv"), rejected)
        write_csv(path.with_name("control-valid.csv"), rows)
    return rows


def motion_approach(motion, cfg, issues):
    """Use the independent motion clock for all groups. No inferred stop flags."""
    bucket = [x for x in motion if x["kind"] == "bucket"]
    if not bucket or bucket[-1]["event"] != "release":
        return [], {}
    if any(int(y["seq"]) != int(x["seq"]) + 1 or int(y["us"]) <= int(x["us"])
           for x, y in zip(bucket, bucket[1:])):
        issues.append("靠桶运动记录不连续")
        return [], {}
    start = next((i for i, r in enumerate(bucket)
                  if r["event"] in ("approach","boost","predictive_brake")), None)
    if start is None:
        return [], {}
    rows = [dict(x) for x in bucket[start:]]
    if any(not r["left_ticks"] or not r["right_ticks"] for r in rows):
        issues.append("靠桶编码器读数缺失")
        return [], {}
    end = rows[-1]
    for r in rows:
        r["to_release_ms"] = interval(r, end, "us")
        r["net_to_release_mm"] = difference(r, end, cfg)["net_mm"]
    i = next((i for i, r in enumerate(rows) if float(r["bucket_area"] or 0) >= cfg["bucket"]["area_brake"]), None)
    if i is None:
        return rows, {}
    zone = rows[i:]
    first = zone[0]
    def driving(x):
        return min(int(x["pwm_left"] or 0), int(x["pwm_right"] or 0)) > 0
    moving = [float(x["v_mm_s"]) for x in zone if driving(x)]
    below = sum(interval(a,b,"us") for a,b in zip(zone,zone[1:]) if driving(a) and abs(float(a["v_mm_s"])) < 20)
    result = dict(motion_zone_seq=first["seq"], motion_release_seq=end["seq"],
                  motion_zone_ms=first["to_release_ms"], motion_zone_mm=first["net_to_release_mm"],
                  motion_entry_mm_s=float(first["v_mm_s"]), motion_release_mm_s=float(end["v_mm_s"]),
                  motion_release_area=float(end["bucket_area"]) if end["bucket_area"] else None,
                  motion_min_mm_s=min(moving, default=None), motion_under20_ms=round(below,3))
    # Interpolate only where the last forward approach crosses the same
    # encoder distance. This is not ground-truth distance to the rim.
    for mm in (100, 50, 30, 20):
        for a,b in reversed(list(zip(rows,rows[1:]))):
            d0,d1 = a["net_to_release_mm"], b["net_to_release_mm"]
            if d0 >= mm > d1:
                result[f"motion_last_{mm}mm_ms"] = round(
                    b["to_release_ms"] + (mm-d1)/(d0-d1)*interval(a,b,"us"),3)
                break
    return rows, result


def analyze(folder):
    code = (folder / "exit_code").read_text().strip()
    log_path = folder / "run.log"
    log = "" if code == "139" and not log_path.exists() else log_path.read_text(encoding="utf-8", errors="replace")
    mode = (folder / "mode").read_text().strip()
    field = json.loads((folder / "field.json").read_text(encoding="utf-8")) if (folder / "field.json").is_file() else {}
    request = folder / "request.json"
    review = request.is_file() and json.loads(request.read_text(encoding="utf-8")).get("review")
    identity = dict(run=folder.name, mode="review" if review else mode, result=field.get("result","unknown"),
                    setup=field.get("setup",""), notes=field.get("notes",""),
                    build=hashlib.sha256((folder / "BUILD").read_bytes()).hexdigest()[:12])
    issues = []
    if code == "139" or re.search(r"(?m)^Segmentation fault\b", log):
        # SIGSEGV can bypass the final motion/command flush. Never score absent
        # streams as zero activity or lose the exit reason to a CSV parse error.
        issues.append(f"程序段错误退出（退出码 {code}），无法从日志确认最终停车")
        try:
            control = read_control(folder / "control.csv", issues)
        except (OSError, csv.Error, ValueError, KeyError, StopIteration) as exc:
            control = []
            issues.append(f"控制记录无法解析 {exc}")
        slowest = max(control, key=lambda x: int(x["capture_us"]), default=None)
        result = dict(**identity, exit_reason="segmentation_fault", exit_code=code,
                      eligible=False, issues=" / ".join(issues),
                      frames=len(control), expected_frames=None,
                      max_capture_ms=int(slowest["capture_us"]) / 1000 if slowest else None,
                      max_capture_seq=slowest["sequence"] if slowest else None)
        (folder / "summary.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        print("本轮", folder.name, result["issues"])
        return result
    cfg = tomllib.loads((folder / "profile.toml").read_text(encoding="utf-8"))
    control = read_control(folder / "control.csv", issues)
    motion = read_csv(folder / "motion.csv")
    commands = read_csv(folder / "commands.csv")
    # A run aborted before any fine correction or return legitimately has
    # zero motion rows. Preserve the control and motor streams in that case.
    if not control or not commands:
        raise ValueError("采集记录为空，保留原始数据")
    if not motion:
        issues.append("未记录抓前微调或回桶动作")
    for items, column in [(control, "sequence"), (control, "elapsed_us"), (motion, "us"), (commands, "write_us")]:
        if any(int(a[column]) > int(b[column]) or (column == "sequence" and a[column] == b[column])
               for a, b in zip(items, items[1:])):
            issues.append(column + " 顺序异常")
    for name, pattern, items in [("motion", r"\[p0\] motion_rows=(\d+) lost=(\d+)", motion),
                                 ("commands", r"\[command-trace\] rows=(\d+) lost=(\d+)", commands)]:
        match = re.search(pattern, log)
        if not match or int(match[1]) != len(items) or int(match[2]):
            issues.append(name + " 缺行或未完成")
    summary = re.search(r"\[hunt-summary\] (.*)", log)
    counters = dict(re.findall(r"(\w+)=(\w+)", summary[1])) if summary else {}
    slowest = max(control, key=lambda x: int(x["capture_us"]))
    longest = round(int(slowest["capture_us"]) / 1000, 3)
    if longest >= 120 or counters.get("reason") == "capture_deadline":
        issues.append(f"取图超时 #{slowest['sequence']} 等待 {longest} ms")
    if counters.get("reason") != "deposit_limit" or counters.get("deposits") != "1":
        issues.append("单球流程未正常结束 " + counters.get("reason","unknown"))
    expected = int(counters.get("frames", -1))
    if expected != len(control) or any(int(r["dropped_rows"]) for r in control):
        issues.append(f"控制记录完整行 {len(control)}/{expected}")
    if "[trace] writer failed" in log or "[trace] dropped rows" in log:
        issues.append("车端控制日志写入异常")
    if code != "0":
        issues.append("车端返回异常")
    if f"[p0] trial={mode.capitalize()} " not in log or "[p0] brake=visual" not in log:
        issues.append("试验版本或分组不符")
    if review and "[far-ball-summary]" not in log:
        issues.append("缺少远球复查统计")
    for name in ("encoder_failures", "encoder_timeouts", "capture_errors", "inference_errors", "stale_brakes", "resets", "misses", "drops"):
        if counters.get(name) != "0":
            issues.append(name + "=" + counters.get(name, "?"))
    if any(r["healthy"] != "1" or r["event"] == "feedback_lost" for r in motion):
        issues.append("反馈异常")
    if any(r["reason"] == "assist_brake" for r in control):
        issues.append("仍有地图刹车")
    if "paired write failed" in log or "brake write failed" in log or "stop write failed" in log:
        issues.append("底盘写入失败")
    if not any(r["cmd"] == "17" for r in commands) or not any(r["cmd"] == "18" for r in commands):
        issues.append("缺少制动或停车写入")
    if not any(r["cmd"] == "16" for r in commands):
        issues.append("无行驶写入")
    near, ns = near_window(control, cfg)
    actions = pickup_actions(control, motion, cfg, issues)
    creep = [a for a in actions if a["kind"] == "creep" and "drift_px" in a]
    if creep:
        ns.update(creep_drift_px=statistics.median(a["drift_px"] for a in creep),
                  creep_wheel_gap_mm=round(statistics.median(a["wheel_gap_mm"] for a in creep), 3))
    ar, stats = approach(control, cfg)
    mar, motion_stats = motion_approach(motion, cfg, issues)
    if "stage_seq" not in ns:
        issues.append("缺少抓前停车窗口")
    if not stats or not stats.get("stopped"):
        issues.append("缺少投放停稳确认字段")
    phases = {k: int(v) for v, k in re.findall(r"\[phase\] elapsed_ms=(\d+).*? to=(\w+)", log)}
    if "deposit_release" not in phases:
        issues.append("无松爪时间")
    trim = sum(x["trim_samples"] for x in actions)
    boosts = sum(r["event"] == "boost" for r in motion)
    if (trim and mode != "pickup") or (boosts and mode != "bucket"):
        issues.append("非预期跨组控制")
    if not (trim if mode == "pickup" else boosts if mode == "bucket" else True):
        issues.append("本轮未触发候选控制")
    write_csv(folder / "near.csv", near)
    write_csv(folder / "adjustments.csv", actions)
    write_csv(folder / "approach.csv", ar)
    write_csv(folder / "approach-motion.csv", mar)
    if field.get("result") != "in":
        issues.append("现场未确认进桶")
    if field.get("speed_group") and field.get("events") != "0":
        issues.append("现场有异常或未看清，请查阅现场记录")
    result = dict(**identity, exit_reason=counters.get("reason","unknown"),
                  max_capture_ms=longest, max_capture_seq=slowest["sequence"],
                  eligible=not issues, issues=" / ".join(issues),
                  to_release_ms=phases.get("deposit_release"), frames=len(control), expected_frames=expected,
                  ignored_holds=sum(r["reason"] == "p0_ignore_hold" for r in control),
                  trim_samples=trim, boost_frames=boosts, **ns, **stats, **motion_stats)
    (folder / "summary.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),encoding="utf-8")
    print("本轮", result["run"], result["mode"], "现场", result["result"])
    print("最后一段追球低速至预降", ns.get("slow_to_stage_ms"), "ms，净前移", ns.get("slow_to_stage_mm"), "mm，本段微调", ns.get("adjustments"), "次，全轮差速采样", trim)
    print("靠桶慢区至松爪（独立运动记录）", motion_stats.get("motion_zone_ms"), "ms，净前移",
          motion_stats.get("motion_zone_mm"), "mm，动态限速帧", boosts)
    print("控制到松爪", result["to_release_ms"], "ms。", result["issues"] or "可参与同场地对照")
    return result


def compare(root):
    runs = [json.loads(x.read_text(encoding="utf-8")) for x in sorted(root.glob("*/summary.json"))]
    write_csv(root / "runs.csv", runs)
    groups = {}
    for r in runs:
        groups.setdefault((r["build"], r["setup"], r["mode"]), []).append(r)
    report = []
    for (build, setup, mode), all_rows in sorted(groups.items()):
        ok = [x for x in all_rows if x["eligible"]]
        base = [x for x in groups.get((build,setup,"base"),[]) if x["eligible"]]
        s = dict(build=build, setup=setup, mode=mode, attempts=len(all_rows),
                 in_bucket=sum(r["result"] == "in" for r in all_rows), valid=len(ok), base_valid=len(base))
        for k in ("to_release_ms","adjustments","slow_to_stage_ms","slow_to_stage_mm","zone_ms","zone_mm","zone_entry_mm_s"):
            if ok:
                mv = statistics.median(x[k] for x in ok)
                s[k] = round(mv, 3)
                if base:
                    s[k + "_minus_base"] = round(mv-statistics.median(x[k] for x in base), 3)
        report.append(s)
    write_csv(root / "comparison.csv", report)
