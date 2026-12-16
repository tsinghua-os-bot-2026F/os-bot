import argparse
import csv
import math
import queue
import re
import subprocess
import threading
from collections import Counter
from pathlib import Path


def records(stream, *, strict=False):
    for row in csv.DictReader(stream):
        if not row.get("phase") or row["phase"] == "phase" or row.get("objects") is None:
            if strict:
                raise ValueError("incomplete trace row or duplicate header")
            continue
        objects = []
        for raw in row["objects"].split("|"):
            if not raw:
                continue
            identity, kind, forward, left, confidence, state, distance, bearing, visible, error = raw.split(":")
            objects.append(dict(identity=int(identity), kind=kind, forward=float(forward), left=float(left),
                                confidence=float(confidence), state=state, distance=float(distance), bearing=float(bearing),
                                visible=visible == "1", error=float(error)))
        row["objects"] = objects
        if strict:
            if len({obj["identity"] for obj in objects}) != len(objects):
                raise ValueError("duplicate object ID")
            for obj in objects:
                if obj["identity"] <= 0 or obj["kind"] not in ("Ball", "Bucket") or not all(
                        math.isfinite(obj[field]) for field in ("forward", "left", "confidence", "distance", "bearing", "error")):
                    raise ValueError("invalid map object")
        for field in ("ms", "epoch", "target", "switches", "misses", "drops", "releases", "lost", "sectors"):
            row[field] = int(row[field])
        for field in ("frames", "corrections", "pending", "carried", "heading_locks", "contact_loops", "route_solves"):
            row[field] = int(row.get(field, 0))
        for field in ("x", "y", "heading", "path_mm", "bearing", "fov", "yaw", "error_mm"):
            row[field] = float(row[field])
            if not math.isfinite(row[field]):
                raise ValueError(f"nonfinite field {field}")
        yield row


def summary(data):
    if not data:
        raise ValueError("empty map trace")
    last = data[-1]
    seconds = (last["ms"] - data[0]["ms"]) / 1000
    searching = sum(max(0, after["ms"] - before["ms"]) for before, after in zip(data, data[1:])
                    if before["reason"] in ("explore", "memory", "full_scan", "assist_turn") and before["phase"] != "observe"
                    and before["guidance"].startswith("Rotate")) / 1000
    fps = (last["frames"] - data[0]["frames"]) / seconds if seconds and last["frames"] else None
    rate = f"{fps:.2f}" if fps is not None else "n/a"
    bad_frames = sum(row["quality"] == "Lost" for row in data)
    print(f"samples={len(data)} duration_s={seconds:.2f} vision_fps={rate} path_mm={last['path_mm']:.0f} search_s={searching:.2f} "
          f"releases={last['releases']} misses={last['misses']} drops={last['drops']} switches={last['switches']} "
          f"resets={last['epoch']} corrections={last['corrections']} lost_pose_rows={bad_frames} dropped_rows={last['lost']}")
    if 'reset_cause' in last:
        print(f"heading_locks={last['heading_locks']} contact_loops={last['contact_loops']} route_solves={last['route_solves']}")
    previous = 0
    for sample in data:
        difference = sample['epoch'] - previous
        if difference > 0:
            cause = sample.get('reset_cause') or 'Unknown'
            print(f"reset_ms={sample['ms']} phase={sample['phase']} epoch={sample['epoch']} "
                  f"last_cause={cause} skipped_epochs={difference - 1}")
        previous = sample['epoch']


def sample_summary(stream):
    fields = ("capture_us", "encoder_us", "encoder_gap_us", "preprocess_us", "forward_us",
              "postprocess_us", "bucket_us", "age_us")
    counts = Counter()
    timings = {field: [] for field in fields}
    previous = None
    for row in csv.DictReader(stream):
        sequence = int(row["sequence"])
        if not row.get("alignment"):
            raise ValueError("samples need alignment and timing columns")
        values = tuple(int(row[field]) for field in fields)
        frame = sequence, row["alignment"], values
        if frame == previous:
            continue
        if (previous and sequence != previous[0] + 1) or min(values) < 0:
            raise ValueError(f"missing or inconsistent frame {sequence}")
        previous = frame
        counts[row["alignment"]] += 1
        for field, value in zip(fields, values):
            if row["alignment"] == "EncoderError" and field not in ("capture_us", "encoder_us"):
                continue
            if field != "encoder_gap_us" or value:
                timings[field].append(value)
    if not counts:
        raise ValueError("empty samples")
    print(f"frames={sum(counts.values())}", *(f"{key}={value}" for key, value in sorted(counts.items())))
    for field, values in timings.items():
        if values:
            values.sort()
            size = len(values)
            print(f"{field} n={size} p50={values[(size-1)//2]} p95={values[math.ceil(size*0.95)-1]} max={values[-1]}")


def remote_command(config, remote):
    if not re.fullmatch(r"/tmp/[a-zA-Z0-9_./-]+\.csv", remote) or ".." in remote:
        raise ValueError("choose a trace under /tmp")
    return ["ssh", "-T", "-F", str(config), "aka00-wired", f"tail -n +1 -F {remote}"]


def viewer(data, process):
    import tkinter as tk
    from tkinter import ttk
    root = tk.Tk()
    root.title("AKARS  ·  场地观测与轨迹回放")
    root.geometry("1080x760")
    root.minsize(820, 560)
    root.configure(background="#101c2b")
    status = tk.StringVar(value="正在等待车端轨迹…")
    tk.Label(root, textvariable=status, font=("Microsoft YaHei", 12, "bold"), bg="#101c2b", fg="#e1edf9", pady=14).pack(fill="x")
    bar = tk.Frame(root, bg="#101c2b")
    bar.pack(side="bottom", fill="x", padx=18, pady=12)
    board = tk.Canvas(root, bg="#132337", highlightthickness=0)
    board.pack(fill="both", expand=True, padx=14)
    current = tk.IntVar(value=max(0, len(data) - 1))
    playing = tk.BooleanVar(value=process is not None)
    ttk.Checkbutton(bar, text="跟随实车" if process else "播放", variable=playing).pack(side="left")
    slider = tk.Scale(bar, orient="horizontal", from_=0, to=max(len(data) - 1, 1), variable=current,
                      showvalue=False, highlightthickness=0, bg="#101c2b", troughcolor="#314961", borderwidth=0)
    slider.pack(side="left", fill="x", expand=True, padx=18)
    slider.bind("<Button-1>", lambda event: playing.set(False))
    inbox = queue.Queue()
    if process:
        def receive():
            try:
                for sample in records(process.stdout):
                    inbox.put(sample)
            except (ValueError, KeyError, csv.Error) as error:
                inbox.put(str(error))
            finally:
                inbox.put("连接结束，可回看已接收的数据")
        threading.Thread(target=receive, daemon=True).start()
    previous = None
    message = ""

    def render():
        nonlocal previous, message
        while not inbox.empty():
            item = inbox.get_nowait()
            if isinstance(item, str):
                message = item
            else:
                data.append(item)
        if not data:
            if message:
                status.set(message)
            root.after(100, render)
            return
        slider.configure(to=max(len(data) - 1, 1))
        index = min(current.get(), len(data) - 1)
        if playing.get():
            if process:
                index = len(data) - 1
            elif index == len(data) - 1:
                index = 0
            else:
                index += 1
                if index == len(data) - 1:
                    playing.set(False)
            current.set(index)
        row = data[index]
        delay = 80
        if playing.get() and not process and index + 1 < len(data):
            delay = max(10, min(500, data[index + 1]["ms"] - row["ms"]))
        width, height = board.winfo_width(), board.winfo_height()
        key = index, width, height, message, len(data)
        if key == previous or width < 200:
            root.after(delay, render)
            return
        previous = key
        board.delete("all")
        quality = row['quality'] if row.get('alignment', 'Ok') == 'Ok' else row['alignment']
        status.set(f"{row['ms']/1000:6.1f} 秒    {row['phase']}   ·   {quality}    位置 ({row['x']:.0f}, {row['y']:.0f}) mm    "
                   f"朝向 {row['heading']:.1f}°    里程 {row['path_mm']/1000:.2f} m    已发松爪 {row['releases']} 次")
        area = width - 294
        trail = [item for item in data[:index + 1] if item["epoch"] == row["epoch"]]
        extent = max(1400, *(max(abs(item["x"]), abs(item["y"])) + 300 for item in trail),
                     *(max(abs(item["forward"]), abs(item["left"])) + 200 for item in row["objects"]))
        scale = min(area, height) / (extent * 2)

        def screen(forward, left):
            return area / 2 - left * scale, height / 2 - forward * scale

        def label(horizontal, vertical, text, color="#d8e9fc", size=10):
            board.create_text(horizontal, vertical, text=text, anchor="nw", fill=color, font=("Microsoft YaHei", size))

        for offset in range(-int(extent // 500), int(extent // 500) + 1):
            line = offset * 500
            color = "#38516b" if offset == 0 else "#213950"
            board.create_line(*screen(line, -extent), *screen(line, extent), fill=color)
            board.create_line(*screen(-extent, line), *screen(extent, line), fill=color)
        path = [screen(item["x"], item["y"]) for item in trail]
        if len(path) > 1:
            board.create_line(*path, fill="#6f9bae", width=2)
        start = screen(row["x"], row["y"])

        def endpoint(angle, length):
            radians = math.radians(row["heading"] + angle)
            return screen(row["x"] + math.cos(radians) * length, row["y"] + math.sin(radians) * length)

        board.create_polygon(start, *[endpoint(row["yaw"] + row["fov"] * (step / 20 - 0.5), 680) for step in range(21)],
                             fill="#244966", outline="#4984ae", stipple="gray50")
        board.create_line(*start, *endpoint(0, 145), fill="#8ed1ff", arrow=tk.LAST, width=5)
        label(16, 14, "↑ +X     ← +Y      网格 0.5 m", "#a8bcd0")
        label(16, height - 30, message or f"定位段 {row['epoch']}    已扫描 {row['sectors'].bit_count()} 个方向    误差估计 {row['error_mm']:.0f} mm")
        label(area, 16, f"目标  {row['target'] or '—'}     {row['reason']}", "#5de0d6", 12)
        label(area, 51, f"{row['guidance']}   相对方向 {row['bearing']:+.1f}°")
        label(area, 78, f"切换 {row['switches']}   抓空 {row['misses']}   掉球 {row['drops']}   丢行 {row['lost']}", "#aec6dd")
        for number, obj in enumerate(sorted(row["objects"], key=lambda entry: (entry["identity"] != row["target"], entry["distance"]))):
            horizontal, vertical = screen(obj["forward"], obj["left"])
            selected = obj["identity"] == row["target"]
            if selected:
                board.create_line(*start, horizontal, vertical, fill="#65ddd1", width=2, dash=(6, 4), arrow=tk.LAST)
            ball = obj["kind"] == "Ball"
            color = "#e0e858" if ball else "#ff8270"
            if obj["state"] in ("Deposited", "Lost", "Cooldown"):
                color = "#8597aa"
            marker = board.create_oval if ball else board.create_rectangle
            radius = 6 if ball else 11
            marker(horizontal-radius, vertical-radius, horizontal+radius, vertical+radius, outline=color,
                   fill=color if obj["visible"] else "", width=2)
            name = f"{'球' if ball else '桶'}{obj['identity']}"
            label(horizontal+10, vertical-22, name, color)
            top = 116 + number * 36
            if top < height - 30:
                label(area, top, f"{name}   {obj['distance']:.0f} mm  {obj['bearing']:+.0f}°   {obj['confidence']:.0%}", color)
                label(area, top+17, obj["state"], "#9fb6cc", 8)
        root.after(delay, render)

    root.after(20, render)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description="Replay local AKARS map logs or monitor a car's read-only SSH trace")
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--trace", type=Path)
    inputs.add_argument("--samples", type=Path)
    inputs.add_argument("--live")
    parser.add_argument("--ssh-config", type=Path, default=Path(__file__).resolve().parents[2] / "card-tools/wired/ssh_config")
    parser.add_argument("--summary", action="store_true")
    args = parser.parse_args()
    if args.samples:
        with args.samples.open(encoding="utf-8-sig", newline="") as stream:
            sample_summary(stream)
    elif args.trace:
        with args.trace.open(encoding="utf-8-sig", newline="") as stream:
            data = list(records(stream))
        summary(data)
        if not args.summary:
            viewer(data, None)
    else:
        if args.summary:
            parser.error("--summary needs --trace")
        process = subprocess.Popen(remote_command(args.ssh_config, args.live), stdout=subprocess.PIPE, text=True, encoding="utf-8")
        try:
            viewer([], process)
        finally:
            process.terminate()
            process.wait(timeout=5)


if __name__ == "__main__":
    main()
