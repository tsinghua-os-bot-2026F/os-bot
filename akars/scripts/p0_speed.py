"""One manual P0 run per launch. Match cruise trials by starting distance."""
import argparse
import csv
import datetime as dt
import json
import re
import statistics
import tomllib

import p0_field as field
from p0_measure import difference, read_csv, write_csv

GROUPS = {"1": ("基线", 70, 70, 11), "2": ("只提速追球", 74, 70, 11),
          "3": ("只提速回桶", 70, 74, 11), "6": ("行进中提前纠偏（旧试验）", 70, 70, 5),
          "7": ("过滤小红块，前挪等速", 70, 70, 11), "8": ("过滤小红块，前挪双轮补偿", 70, 70, 11)}
# Ball area, bucket area and visual lookahead (ms). Preserve the measured deceleration.
FAST = {"80": (0.018, 0.16, 80), "85": (0.015, 0.13, 100),
        "90": (0.013, 0.115, 100), "95": (0.0118, 0.10, 100), "100": (0.0108, 0.085, 100)}
GROUPS.update({g: ("384 远球复查", int(g), int(g), 11) for g in FAST})
ACTIVE = ("90", "95", "100")
DISTANCES = ("60", "240", "160")
PLAN = [(group, cm) for group in ACTIVE for cm in DISTANCES]
PREVIOUS = [(group, cm) for group in ("80", "85") for cm in ("60", "120", "180", "240")]
PROFILE = "06-p0.toml"
EVENTS = dict(zip("01234567?", ["无异常", "挤球", "重抓", "碰桶", "掉球", "冲过头", "打滑", "其他", "看不清"]))
DATA_ERRORS = (OSError, ValueError, KeyError, TypeError, csv.Error)
ORDER = ("7", "8", "8", "7")
# 1.5% of 640x360. Both matching trials share this same isolated profile.
TRIAL_RED_PIXELS = 3456


def trial_mode(group):
    return "pickup" if group == "8" else "base"


def description(group):
    name, chase, bucket, dead = GROUPS[group]
    return f"{group} {name}（追球 {chase}，回桶 {bucket}，转向死区 ±{dead} px）"


def profile_bytes(raw, group):
    original = tomllib.loads(raw.decode("utf-8"))
    c, b = original["chassis"], original["bucket"]
    field.require(c["chase_speed_far"] == b["approach_speed"] == 70
                  and c["lane_break_px"] == 11 and c["pd_kp"] > 0
                  and b["min_area_fullres"] == 1000 and b["vision_mode"] == "hsv"
                  and (original["camera"]["image_width"], original["camera"]["image_height"]) == (640, 360)
                  and original["grab"]["settled_pickup"] and original["grab"]["grab_offset_px"] == 64
                  and b["predictive_approach"] and b["instant_stop_release"]
                  and b["area_deposit"] == 0.90 and b["brake_speed"] == 20
                  and b["stop_confirm_timeout_ms"] > 0 and b["stop_after_deposit"]
                  and original["arm"]["verify_after_close"], "P0 基准配置已变化，请重新确定对照组。")
    _, chase, bucket, dead = GROUPS[group]
    changes = [(c, "chase_speed_far", chase), (b, "approach_speed", bucket),
               (c, "lane_break_px", dead),
               (b, "min_area_fullres", TRIAL_RED_PIXELS if group in ORDER else 1000)]
    if group in FAST:
        field.require(c["smooth_approach"] and c["chase_far_area"] == 0.030
                      and c["brake_lookahead_ms"] == 60 and c["brake_decel_mm_s2"] == 799
                      and c["chase_speed_near"] == 20 and c["stop_v_mm_s"] == 35
                      and b["area_brake"] == 0.5 and "cruise_end_area" not in b
                      and original["motor"]["speed_scale"] == 80 and original["motor"]["min_speed"] == 18,
                      "基准制动或电机参数变化，请重新核对提速曲线。")
        ball_end, bucket_end, lead = FAST[group]
        changes.extend([(c, "chase_far_area", ball_end), (c, "brake_lookahead_ms", lead)])
        b["cruise_end_area"] = bucket_end
        raw = raw.replace(b"[bucket]\n", f"[bucket]\ncruise_end_area = {bucket_end}\n".encode(), 1)
    for section, key, value in changes:
        if section[key] != value:
            raw, n = re.subn(f"(?m)^{key} = [0-9.]+$".encode(), f"{key} = {value}".encode(), raw)
            field.require(n == 1, f"未能定位唯一的参数 {key}。")
            section[key] = value
    field.require(tomllib.loads(raw.decode("utf-8")) == original, "存在预期外的配置差异。")
    return raw


def package(group):
    digest = field.package()
    data = profile_bytes((field.BIN / PROFILE).read_bytes(), group)
    if group == "1":
        return field.BIN, digest
    # Separate files and remote cache for each variant. Never edit 18's active package.
    folder = field.BIN.parent / "speed" / digest / ("7" if group == "8" else group)
    folder.mkdir(parents=True, exist_ok=True)
    for name in field.NAMES:
        payload = data if name == PROFILE else (field.BIN / name).read_bytes()
        (folder / name).write_bytes(payload)
    manifest = "".join(f"{field.sha((folder / n).read_bytes())}  {n}\n" for n in field.NAMES).encode()
    (folder / "SHA256SUMS").write_bytes(manifest)
    return folder, field.sha(manifest)


def phase_times(log):
    # Count retries in total time. Only split phases on the successful return.
    events = [(int(ms), name) for ms, name in
              re.findall(r"\[phase\] elapsed_ms=(\d+).*? to=(\w+)", log)]
    def last(name):
        return next((ms for ms, phase in reversed(events) if phase == name), None)
    def delta(start, end):
        return end - start if None not in (start, end) and start <= end else None
    lift, release = map(last, ("lift", "deposit_release"))
    def first_after(start, name):
        return next((ms for ms, phase in events if phase == name and start is not None and ms >= start), None)
    find = first_after(lift, "bucket_find")
    approach = first_after(find, "bucket_approach")
    result = dict(to_lift_ms=lift, find_ms=delta(find, approach), return_ms=delta(approach, release),
                  to_release_ms=release, clamps=sum(name == "clamp" for _, name in events),
                  pickup_reacquires=log.count("[pickup] reacquire "),
                  bucket_locks=sum(name == "bucket_approach" for _, name in events),
                  bucket_researches=max(0, sum(name == "bucket_find" for _, name in events) - 1))
    confirmed = re.findall(r"\[grab\] confirmed .*?cx=(\d+) off=(-?\d+) w=(\d+)", log)
    if confirmed:
        result["grab_x"], result["grab_offset_px"], result["grab_width"] = map(int, confirmed[-1])
    return result


def correction_stats(folder):
    # Independent of control.csv, which can lose rows during the return.
    # "begin" times share a clock. The interval includes settling and rechecking.
    motion = read_csv(folder / "motion.csv")
    steps = [r for r in motion if r["event"] == "begin"]
    result = dict(all_adjustments=len(steps), align_count=sum(r["kind"] == "align" for r in steps),
                  creep_count=sum(r["kind"] == "creep" for r in steps),
                  retreat_count=sum(r["kind"] == "retreat" for r in steps))
    # Use the independent motion stream even when the control trace is damaged.
    locks = [float(a["bucket_area"]) for a, b in zip(motion, motion[1:])
             if a["event"] == "find" and a["bucket_area"] and b["event"] in ("approach", "boost")]
    if locks:
        result["first_bucket_area_pct"] = round(100 * locks[0], 3)
    creeps = [r for r in motion if r["kind"] == "creep" and r["event"] == "sample"]
    result["trim_pwm_samples"] = sum(r["pwm_left"] != r["pwm_right"] for r in creeps)
    if len(steps) >= 2 and steps[0]["kind"] == "align" and steps[1]["kind"] == "creep":
        result["align_to_creep_ms"] = round((int(steps[1]["us"]) - int(steps[0]["us"])) / 1000, 3)
    return result


def motion_stats(folder, cfg, summary):
    # Keep both distance estimates on their own encoder clocks. Do not subtract
    # a command timestamp from a control timestamp (the epochs are different).
    motion = read_csv(folder / "motion.csv")
    bucket = [r for r in motion if r["kind"] == "bucket"]
    control = read_csv(folder / "control.csv")
    by_seq = {r["sequence"]: r for r in control}
    brakes = {r["seq"] for r in read_csv(folder / "commands.csv") if r["cmd"] == "18"}
    def peak(rows):
        return round(max((float(r["v_mm_s"]) for r in rows), default=0) / 10, 2) if rows else None
    chase = [r for r in control if r["state"] == "chase" and r["field_action"] == "drive"
             and min(int(r["left_pwm"] or 0), int(r["right_pwm"] or 0)) > 0]
    returning = [r for r in bucket if r["event"] in ("approach", "boost")]
    info = dict(chase_peak_cm_s=peak(chase), return_peak_cm_s=peak(returning),
                predicted_brake_frames=sum(r["event"] == "predictive_brake" for r in bucket),
                all_adjustments=sum(r["event"] == "begin" for r in motion),
                return_full_frames=sum(int(r["cmd_left"]) + int(r["cmd_right"]) ==
                                       2 * cfg["bucket"]["approach_speed"] for r in returning))
    if "cruise_end_area" in cfg["bucket"]:
        # With differential steering, integer deadzone/scale rounding can change
        # the PWM sum. Compare against the minimum sum at the requested cruise.
        c, m = cfg["chassis"], cfg["motor"]
        def pwm(command):
            dead = m["min_speed"]
            return (dead + (command - 1) * (100 - dead) // 99) * m["speed_scale"] // 100
        far = c["chase_speed_far"]
        floor = min(pwm(far + d) + pwm(far - d)
                    for d in range(min(c["turn_pulse_speed_diff"], 100 - far) + 1))
        info["chase_cruise_pwm_frames"] = sum(int(r["left_pwm"]) + int(r["right_pwm"]) >= floor for r in chase)
        info["straight_pwm"] = pwm(far)
        # Peaks alone can be one encoder sample. Report sustained motion as well.
        for label, rows in (("chase", chase), ("return", returning)):
            key = "sequence" if label == "chase" else "seq"
            windows = (rows[i:i+5] for i in range(len(rows)-4))
            speeds = [statistics.mean(float(r["v_mm_s"]) for r in window)
                      for window in windows if int(window[-1][key]) - int(window[0][key]) == 4]
            info[label + "_best5_cm_s"] = round(max(speeds)/10, 2) if speeds else None
        # A brake after a missing ball is a tracking interruption, not the final pickup brake.
        interruptions = 0
        following = False
        for r in control:
            if r["state"] != "chase" or r["field_action"] == "stage":
                break
            if r["field_action"] == "drive":
                following = True
            elif r["sequence"] in brakes:
                if following and r["balls"] == "0":
                    interruptions += 1
                following = False
        info["tracking_brakes"] = interruptions
        # Compare measured remaining travel at the raw area crossings. Prediction
        # and steering can reduce the actual wheel command before these landmarks.
        stage = by_seq.get(str(summary.get("stage_seq")))
        if stage:
            entry = next((r for r in chase if int(r["sequence"]) < int(stage["sequence"])
                          and float(r["area"]) >= cfg["chassis"]["chase_far_area"]), None)
            if entry:
                info.update(ball_cross_mm=difference(entry, stage, cfg)["net_mm"],
                            ball_cross_v_mm_s=entry["v_mm_s"])
        if bucket and bucket[-1]["event"] == "release":
            entry = next((r for r in bucket if r["event"] in ("approach", "predictive_brake")
                          and float(r["bucket_area"] or 0) >= cfg["bucket"]["cruise_end_area"]), None)
            if entry:
                info.update(bucket_cross_mm=difference(entry, bucket[-1], cfg)["net_mm"],
                            bucket_cross_v_mm_s=entry["v_mm_s"])
    start = by_seq.get(str(summary.get("near_brake_seq")))
    stop = by_seq.get(str(summary.get("first_slow_seq")))
    if start and stop and start["sequence"] in brakes:
        info.update(ball_brake_mm=difference(start, stop, cfg)["net_mm"],
                    ball_stop_offset_px=stop["offset_px"], ball_stop_area=stop["area"])
        if stop["offset_px"]:
            info["stop_abs_offset_px"] = abs(int(stop["offset_px"]))
    if bucket and bucket[-1]["event"] == "release" and summary.get("stopped"):
        # Last uninterrupted brake sequence, excluding pre-emptive braking and turns.
        final = None
        for row in reversed(bucket[:-1]):
            if row["seq"] not in brakes or row["pwm_left"] or row["pwm_right"]:
                break
            final = row
        if final:
            info.update(bucket_brake_mm=difference(final, bucket[-1], cfg)["net_mm"],
                        bucket_brake_v_mm_s=final["v_mm_s"])
    return info


def load_run(folder, request):
    group = request.get("speed_group")
    summary_file = folder / "summary.json"
    label = "review" if request.get("review") else request["mode"]
    result = dict(run=folder.name, setup=request["setup"], group=group or "18-" + label,
                  build=request["digest"][:12], result="unknown", valid=False, issues="记录不完整")
    if (group, request["setup"]) in PLAN + PREVIOUS:
        result["distance_cm"] = int(request["setup"])
    field_file = folder / "field.json"
    if field_file.exists():
        observed = json.loads(field_file.read_text(encoding="utf-8"))
        result.update(result=observed["result"], events="、".join(EVENTS[x] for x in observed.get("events", "")),
                      regrab="2" in observed.get("events", ""))
    if not summary_file.exists():
        return result
    summary = json.loads(summary_file.read_text(encoding="utf-8"))
    if summary.get("exit_reason") == "segmentation_fault":
        # Abnormal termination leaves buffered counters unknown, including
        # the number of corrections. Do not infer a clean run from empty CSVs.
        for key in ("exit_reason", "exit_code", "max_capture_ms", "max_capture_seq", "issues"):
            result[key] = summary.get(key)
        return result
    raw = (folder / "profile.toml").read_bytes()
    cfg = tomllib.loads(raw.decode("utf-8"))
    settings = (cfg["chassis"]["chase_speed_far"], cfg["bucket"]["approach_speed"],
                cfg["chassis"]["lane_break_px"])
    result.update(chase=settings[0], bucket=settings[1], lane_break_px=settings[2],
                  min_red_px=cfg["bucket"]["min_area_fullres"], trial=label)
    manifest = (folder / "BUILD").read_bytes()
    if group and (settings != GROUPS[group][1:] or not cfg["bucket"].get("predictive_approach")
                  or request["mode"] != trial_mode(group) or (folder / "mode").read_text().strip() != request["mode"]
                  or result["min_red_px"] != (TRIAL_RED_PIXELS if group in ORDER else 1000)
                  or request["digest"] != field.sha(manifest)
                  or f"{field.sha(raw)}  {PROFILE}".encode() not in manifest.splitlines()):
        result["issues"] = "实际配置与测试组不一致"
        return result
    if group in ("1", "6"):
        # Match the complete reference manifest, including the executable and
        # launcher. A pre-fix group 1 is not a control for a post-fix group 6.
        reference = raw.replace(b"\nlane_break_px = 5\n", b"\nlane_break_px = 11\n")
        if group == "6" and raw == reference:
            result["issues"] = "无法还原对照组参数"
            return result
        result["reference"] = field.sha(manifest.replace(field.sha(raw).encode(), field.sha(reference).encode()))[:12]
    elif group in ORDER:
        result["reference"] = result["build"]
    log = (folder / "run.log").read_text(encoding="utf-8", errors="replace")
    if group in FAST:
        ball_end, bucket_end, lead = FAST[group]
        review = re.search(r"\[far-ball-summary\] attempts=(\d+) accepted=(\d+)", log)
        expected = f"[p0-speed] speed={group} ball_area={ball_end} bucket_area={bucket_end} lookahead_ms={lead}"
        if (not request.get("review") or not review or expected not in log
                or "distance_cm" not in result or summary["mode"] != "review"
                or cfg["chassis"]["chase_far_area"] != ball_end
                or cfg["bucket"]["cruise_end_area"] != bucket_end
                or cfg["chassis"]["brake_lookahead_ms"] != lead):
            result["issues"] = "未确认远球复查、减速参数或距离"
            return result
        result.update(review_frames=int(review[1]), review_accepted=int(review[2]),
                      ball_end=ball_end, bucket_end=bucket_end, lead_ms=lead)
    result.update(phase_times(log))
    if group:
        result.update(correction_stats(folder))
    result["regrab"] = result.get("regrab", False) or result["clamps"] > 1
    for key in ("exit_reason", "max_capture_ms", "max_capture_seq",
                "adjustments", "near_brake_to_stage_ms", "slow_to_stage_ms", "slow_to_stage_mm", "motion_last_100mm_ms",
                "trim_samples", "creep_drift_px", "creep_wheel_gap_mm", "last_adjust_to_stage_ms",
                "motion_last_50mm_ms", "motion_zone_ms", "motion_zone_mm", "stopped"):
        result[key] = summary.get(key)
    result["issues"] = summary["issues"]
    if group == "8" and result["creep_count"] and not result["trim_pwm_samples"]:
        result["issues"] = " / ".join(filter(None, [result["issues"], "前挪未产生实际差速"]))
    if (summary["frames"] == summary["expected_frames"] and "控制日志写入异常" not in summary["issues"]
            and "sequence 顺序异常" not in summary["issues"]):
        try:
            result.update(motion_stats(folder, cfg, summary))
        except DATA_ERRORS as exc:
            result["issues"] = f"分段记录损坏 {exc}"
            return result
    result["valid"] = bool(summary["eligible"] and not result["issues"] and result["clamps"] == 1 and summary.get("stopped")
                           and result["result"] == "in" and result.get("return_ms") is not None
                           and (not group or result.get("events") == EVENTS["0"]))
    if not result["valid"] and not result["issues"]:
        result["issues"] = "请复查夹取次数、停稳和现场结果"
    return result


def report(*, quiet=False):
    root = field.ROOT
    exclusions = field.APP / "calibration" / "speed-exclusions.json"
    excluded = json.loads(exclusions.read_text(encoding="utf-8")) if exclusions.exists() else {}
    runs = []
    for file in sorted(root.glob("run-*/request.json")):
        request = {}
        try:
            request = json.loads(file.read_text(encoding="utf-8"))
            if request["mode"] == "observe":
                continue
            runs.append(load_run(file.parent, request))
        except DATA_ERRORS as exc:
            runs.append(dict(run=file.parent.name, setup=request.get("setup", "?"),
                             group=request.get("speed_group", "18-" + request.get("mode", "?")),
                             build=request.get("digest", "?")[:12], result="unknown", valid=False, issues=str(exc)))
    for file in sorted(root.glob("run-*.unavailable.json")):
        request = json.loads(file.read_text(encoding="utf-8"))
        if "speed_group" in request:
            runs.append(dict(run=file.name.split(".")[0], setup=request["setup"],
                             group=request["speed_group"], build=request["digest"][:12],
                             result="unknown", valid=False, issues="未取回，断电或启动状态未知"))
    groups = {}
    for row in runs:
        if row["run"] in excluded:
            row.update(valid=False, excluded=True, issues=excluded[row["run"]])
            continue
        groups.setdefault((row["setup"], row["group"], row["build"]), []).append(row)
    table = []
    for (setup, group, build), samples in sorted(groups.items()):
        valid = [x for x in samples if x["valid"]]
        row = dict(setup=setup, group=group, build=build, attempts=len(samples),
                   scored=sum(x["result"] != "unknown" for x in samples),
                   in_bucket=sum(x["result"] == "in" for x in samples),
                   squeezes=sum(EVENTS["1"] in x.get("events", "") for x in samples),
                   timeouts=sum(x.get("exit_reason") == "capture_deadline" or
                                (x.get("max_capture_ms") or 0) >= 120 for x in samples),
                   regrabs=sum(bool(x.get("regrab")) for x in samples), valid=len(valid))
        row["segfaults"] = sum(x.get("exit_reason") == "segmentation_fault" for x in samples)
        row["reference"] = next((x["reference"] for x in samples if x.get("reference")), "")
        for key in ("to_release_ms", "to_lift_ms", "find_ms", "return_ms", "slow_to_stage_ms",
                    "motion_last_100mm_ms", "chase_peak_cm_s", "return_peak_cm_s",
                    "chase_best5_cm_s", "return_best5_cm_s", "tracking_brakes",
                    "chase_cruise_pwm_frames", "return_full_frames", "ball_cross_mm", "bucket_cross_mm",
                    "near_brake_to_stage_ms", "stop_abs_offset_px", "align_count", "creep_count",
                    "creep_drift_px", "creep_wheel_gap_mm", "last_adjust_to_stage_ms",
                    "trim_pwm_samples", "bucket_locks", "first_bucket_area_pct", "pickup_reacquires",
                    "retreat_count", "grab_x", "grab_width", "align_to_creep_ms",
                    "all_adjustments", "ball_brake_mm", "bucket_brake_mm", "predicted_brake_frames"):
            values = [r[key] for r in valid if r.get(key) is not None]
            row[key] = round(statistics.median(values), 2) if values else None
        table.append(row)
        if group in GROUPS and not quiet:
            elapsed = f"{row['to_release_ms']/1000:.2f} 秒" if valid else "暂无"
            print(f"{setup} 第{group}组 {build}  共 {len(samples)} 轮，进桶 {row['in_bucket']} 轮，"
                  f"挤球 {row['squeezes']} 轮，段错误 {row['segfaults']} 轮，取图超时 {row['timeouts']} 轮，有效 {len(valid)} 轮，"
                  f"启动控制到松爪中位数 {elapsed}")
    for row in table:
        if row["group"] != "8" or not row["reference"]:
            continue
        base = next((b for b in table if b["group"] == "7" and b["setup"] == row["setup"]
                     and b["build"] == row["reference"]), None)
        if not base or min(row["valid"], base["valid"]) < 2:
            if not quiet:
                print(row["setup"], "第 7、8 组暂不汇总耗时差，先检查每轮纠偏和锁桶。")
            continue
        for key in ("to_release_ms", "to_lift_ms", "near_brake_to_stage_ms", "align_count", "stop_abs_offset_px",
                    "creep_drift_px", "creep_wheel_gap_mm"):
            if row.get(key) is not None and base.get(key) is not None:
                row[key + "_minus_base"] = round(row[key] - base[key], 2)
        if not quiet:
            print(row["setup"], "第 8 组比第 7 组的中位耗时变化（负值为加快）",
                  "至抬爪", row.get("to_lift_ms_minus_base", "未知"), "ms，至松爪",
                  row.get("to_release_ms_minus_base", "未知"), "ms。")
    try:
        write_csv(root / "speed-runs.csv", runs)
        write_csv(root / "speed-groups.csv", table)
    except PermissionError:
        print("表格文件正被占用。请关闭表格并重新打开 19 号脚本更新报告，原始日志保留。")
    else:
        if runs and not quiet:
            print("分段数据和对照表保存在", root)
    return runs


def prepare(group):
    folder, digest = package(group)
    path = field.stage(digest, folder)
    print("车端已校验", description(group), digest[:12], path)
    return path, digest


def show_plan(rows):
    builds = {group: package(group)[1][:12] for group in ACTIVE}
    done = {}
    for r in sorted(rows, key=lambda row: row["run"]):
        key = r["group"], r["setup"]
        if key in PLAN and not r.get("excluded") and r["build"] == builds[key[0]]:
            done[key] = "通过" if r["valid"] else "待复查"
    print("384 远球复查开启。每档三轮，起点按摄像头到球心的水平距离计。")
    for group in ACTIVE:
        print(f"追球/回桶 {group}    " + "    ".join(
            f"{cm}cm {done.get((group, cm), '未跑')}" for cm in DISTANCES))
    if "待复查" in done.values():
        print("存在未通过的轮次，请先检查现场情况和日志。需要复测可直接输入档位和距离。")
        return None
    for key in PLAN:
        if key not in done:
            print("建议下一轮", *key)
            return key
    print("本版本九轮均已通过。")
    return None


def choose_trial(value, suggested):
    choice = value.split()
    if not choice:
        return suggested
    if len(choice) == 2 and tuple(choice) in PLAN + PREVIOUS:
        return tuple(choice)
    if len(choice) == 1 and choice[0] in GROUPS and choice[0] not in FAST:
        return choice[0], None
    if value != "0":
        print("请输入档位和距离，例如 90 60。未启动。")
    return None


def series_status(rows, setup, reference):
    # Advice only. Each launch still needs a manual group selection and RUN.
    samples = [r for r in rows if r["setup"] == setup and r["group"] in ORDER
               and r.get("reference") == reference]
    if not samples:
        print("当前摆位和程序尚无本次对照记录。建议先跑第 7 组。")
        return
    print("同版本同摆位已跑组号", " → ".join(r["group"] for r in samples))
    if not samples[-1]["valid"] or samples[-1].get("pickup_reacquires") or samples[-1].get("bucket_researches"):
        print("上次没有通过完整检查，建议先分析记录再继续。")
    elif len(samples) == 2:
        print("首对测试已完成，建议先查看记录再决定是否复测。")
    elif tuple(r["group"] for r in samples) == ORDER[:len(samples)] and len(samples) < len(ORDER):
        print("下一轮建议选第", ORDER[len(samples)], "组。")
    elif all(sum(r["valid"] and r["group"] == g for r in samples) >= 2 for g in set(ORDER)):
        print("两组均已有至少 2 轮有效记录，建议先查看结果。")


def bench():
    print("只做一次双轮短转和相机超时刹车验证，机械臂不动作。保持网线连接。")
    print("固定车身，让全部车轮悬空，移开手和线缆，随时准备断电。落地时禁止运行。")
    path, digest = prepare("1")
    if input("确认车轮已架空且固定牢靠，输入 RAISED 执行，其他输入取消 > ").strip() != "RAISED":
        print("已取消。")
        return
    field.require(not field.PENDING.exists(), "有待取任务，请先补取。")
    name = "bench-" + dt.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    target = field.ROOT / name
    target.mkdir(parents=True)
    print("请保持架空。短转后如车轮持续旋转，立即断电。", flush=True)
    command = (
        f"cd {path} && sh p0-board.sh check >/dev/null || exit 1; "
        f"timeout -s TERM 5 ./akars camera-deadline --wheels-raised --drive >{name}.log 2>&1; "
        f"rc=$?; cat {name}.log; echo bench_exit=$rc"
    )
    try:
        output = field.ssh(command, timeout=14)
    except Exception:
        print("未收到完整回执，请确认已停车。若车轮未停立即断电，不要重复发起。")
        raise
    (target / "bench.log").write_bytes(output)
    (target / "build.txt").write_text(digest + "\n" + path, encoding="ascii")
    print(output.decode("utf-8", errors="replace"))
    print("日志已保存到", target)
    field.require(b"bench_exit=0" in output and b"[camera-check] wheel feedback stopped" in output,
                  "未确认双轮启动并停稳，暂停落地测试。")
    print("编码器检测到双轮转动后已停稳。请核对肉眼观察结果，先反馈日志。")


def recover():
    info = json.loads(field.PENDING.read_text(encoding="utf-8"))
    try:
        dest = field.recover()
    except DATA_ERRORS:
        if not field.PENDING.exists():
            report()
        raise
    if field.PENDING.exists():
        return
    rows = report(quiet=info.get("speed_group") in FAST)
    if not dest or not info.get("speed_group"):
        return
    row = next((r for r in rows if r["run"] == dest.name), None)
    if row:
        print("抓前原地纠偏", row.get("align_count"), "次，前挪", row.get("creep_count"),
              "次，抓取确认 x", row.get("grab_x"), "，最大取图等待", row.get("max_capture_ms"), "ms。")
        if row["group"] in FAST:
            print("最快连续 5 帧平均速度，追球", row.get("chase_best5_cm_s") or "未知",
                  "cm/s，回桶", row.get("return_best5_cm_s") or "未知", "cm/s。")
            print("追球接近巡航输出", row.get("chase_cruise_pwm_frames", "未知"),
                  "帧，回桶满档", row.get("return_full_frames", "未知"), "帧。短距离可能达不到巡航速度。")
            print("追球丢帧制动", row.get("tracking_brakes", "未知"), "次，末段追球和回桶刹车行程分别为",
                  row.get("ball_brake_mm", "未知"), "和", row.get("bucket_brake_mm", "未知"), "mm。")
        else:
            print("前挪实际差速采样", row.get("trim_pwm_samples"), "次，球心偏差变化中位数",
                  row.get("creep_drift_px"), "px，首次锁桶面积", row.get("first_bucket_area_pct"), "%。")
    if row and row["valid"]:
        print("本轮有效。追球峰值", row.get("chase_peak_cm_s"), "cm/s，回桶峰值",
              row.get("return_peak_cm_s"), "cm/s，预判制动", row.get("predicted_brake_frames"), "帧。")
        if row["group"] in ORDER:
            series_status(rows, row["setup"], row["reference"])
    else:
        print("本轮先保留，暂停对照。请反馈现场情况。", row["issues"] if row else "")
    if info["speed_group"] in FAST:
        show_plan(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", choices=["menu", "report", "prepare", "prepare-fast"], default="menu")
    action = parser.parse_args().action
    if action == "report":
        report()
        return
    if field.PENDING.exists():
        print("18 或 19 号有待取任务，本次只补取，不发运动指令。")
        recover()
        return
    if action in ("prepare", "prepare-fast"):
        for group in ACTIVE if action == "prepare-fast" else GROUPS:
            prepare(group)
        print("测试包已准备好，未启动运动。")
        return
    print("AKARS 单球提速对照  ·  每次启动一轮，手动确认后才倒计时")
    rows = report(quiet=True)
    suggested = show_plan(rows)
    print("输入 90 60、95 240 或 100 160 等组合。4 查看统计，0 退出。")
    print("80、85 档可按上轮距离手动复测，不计入本轮进度。")
    print("旧组仍可选 1 基线、2 追球、3 回桶、6 纠偏、7/8 前挪。5 为架空双轮测试。")
    prompt = "回车选建议轮，或输入档位和距离" if suggested else "输入档位和距离，回车退出"
    value = input(prompt + " > ").strip()
    if value == "4":
        report()
        return
    if value == "5":
        bench()
        return
    selected = choose_trial(value, suggested)
    if selected is None:
        return
    group, setup = selected
    if group in FAST:
        ball, bucket, lead = FAST[group]
        round_name = f"第 {PLAN.index(selected)+1}/{len(PLAN)} 轮" if selected in PLAN else "上轮复测"
        print(f"{round_name}。摄像头正前方 {setup} cm 放球，红桶放在起点后侧。")
        print("固定轮位、朝向和桶位，只移动球。两档使用相同标记。")
        print(f"球框占比 {ball:.2%}、红桶占比 {bucket:.1%} 开始减速，追球前瞻 {lead} ms。")
        if setup == "60":
            print("短距主要观察能否平稳停下，允许起步就限速。")
    else:
        print("标记轮位、朝向、球心和桶边。沿用相同摆位即可，无需米尺。")
        setup = input("摆位编号，回车用新摆位 S5，沿用旧摆位请填写原编号 > ").strip() or "S5"
    field.require(re.fullmatch(r"[\w-]{1,32}", setup), "摆位编号请只用文字、数字、下划线或短横线。")
    path, digest = prepare(group)
    if group in ORDER:
        series_status(rows, setup, digest[:12])
    samples = [x for x in rows if x["setup"] == setup and x["group"] == group and x["build"] == digest[:12]]
    print("此摆位同组已记录", len(samples), "轮，有效", sum(x["valid"] for x in samples), "轮。")
    if group in ORDER:
        print("本组红色区域门槛约为画面的 1.5%，请观察是否漏掉远桶或追错红色物体。")
    elif group == "6":
        print("第 6 组未见改善，不建议继续。当前对照请选 7、8。")
    elif group != "1":
        print("这是未验证的提速档。")
    print("出现连续摆动、挤球、冲过头、碰桶、重抓、掉球或取图超时，请暂停后续测试。")
    print("本轮包含抓球、投放和退车。请清空运动区，留出退车空间，准备随时断电。")
    print("看到“车端已接管”后再拔网线。断开网线或关闭窗口不能停车。")
    distance = f"，球距 {setup} cm" if group in FAST else ""
    if input(f"确认 {description(group)}{distance}，车端等待 45 秒。输入 RUN 启动一轮，其他输入退出 > ").strip() != "RUN":
        print("已取消，未启动。")
        return
    mode = "review" if group in FAST else trial_mode(group)
    field.launch(path, mode, 45, setup, digest, speed_group=group)
    input("待退车结束、车轮和机械臂完全停稳，再接回网线，保持供电，网络恢复后回车 > ")
    recover()


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        print("操作未完成。", str(exc) or "已退出电脑端。")
        if field.PENDING.exists():
            print("任务可能已启动。确认已停稳后再双击 19 补取，请勿重复启动。")
        raise SystemExit(1)
