"""Wired, operator-confirmed AKARS grip calibration. See tools/16-夹爪标定.cmd."""
import argparse
import csv
import hashlib
import html
import io
import os
from pathlib import Path
import queue
import re
import subprocess
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from PIL import Image, ImageTk

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "calibration" / "field-data"
SSH = ["ssh.exe", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
       "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2",
       "-F", str(ROOT.parent / "card-tools/wired/ssh_config"),
       "aka00-wired", "sh /tmp/akars.sh grip"]
# Distance scan at a horizontally safe center. Width 308 was already measured
# at x=414 and remains the reference. Each new width is tried once.
DISTANCE_X = 414
REFERENCE_WIDTH = 308
FARTHER_WIDTHS = (258, 268, 278, 288, 298)
CLOSER_WIDTHS = (318, 328, 338, 348, 358)
WIDTHS = FARTHER_WIDTHS + CLOSER_WIDTHS
PLAN = [(DISTANCE_X, w) for w in WIDTHS]
PREVIEW_X_TOL = 4
WIDTH_TOL = 5
LABELS = {"clean": "直接夹稳", "push": "挤动后夹住", "miss": "挤走或空夹",
          "drop": "抬起后掉球", "unsure": "看不清"}
RESULTS = {"held": "抬起和保持两次回读均夹住", "miss": "闭爪回读为空夹",
           "drop": "抬起或保持时掉球", "blocked": "落爪未到位或回读缺失，已取消闭爪",
           "unknown": "夹爪回读不确定", "unstable": "5 帧复测未通过，未下爪，请重新摆球",
           "not_ready": "准备位回读异常，未下爪", "return_fault": "复位未确认，请检查夹爪",
           "aborted": "动作中断，请检查夹爪", "photo": "静态拍照完成"}
STAGES = {"before": "下爪前", "descending": "预降中", "staged": "预降末",
          "lower1": "落爪初段", "lower2": "落爪末段", "preclose": "闭爪前",
          "closing1": "闭爪初段", "closing2": "闭爪中段", "lifting": "抬起中",
          "lifted": "抬起后", "hold": "保持", "after": "回位后", "photo": "相机检查"}


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def decode(data):
    img = Image.open(io.BytesIO(data))
    if img.size != (640, 360) or img.format != "JPEG":
        raise ValueError("收到的照片尺寸或格式异常")
    img.load()
    return img


def evidence(folder):
    row = read_csv(folder / "trial.csv")[0]
    shots = read_csv(folder / "frames.csv")
    label_path = folder / "label.txt"
    label = label_path.read_text("ascii").strip() if label_path.exists() else ""
    row.update(trial=folder.name, label=label)
    stages = {s["stage"]: s for s in shots}
    for name in ("staged", "preclose", "closing2"):
        f = stages.get(name, {})
        valid = f.get("balls") == "1" and float(f["confidence"]) >= .5
        for column in ("x", "w", "effective_area"):
            row[name + "_" + column] = f[column] if valid else ""
    row["preclose_dx"] = (round(float(row["preclose_x"]) - float(row["median_x"]), 1)
                          if row["preclose_x"] else "")
    row["complete"] = int({"before", "staged", "preclose", "closing1", "hold"} <= stages.keys())
    row["clean"] = int(label == "clean" and row["result"] == "held" and row["complete"])
    return row, shots


def report(base):
    """Make the report from the original per-attempt records, including rejected attempts."""
    records, details = [], []
    completed = {}
    for folder in sorted(base.glob("t[0-9][0-9][0-9]")):
        if not (folder / "received").exists():
            continue
        row, shots = evidence(folder)
        records.append(row)
        key = int(row["target_x"]), int(row["target_w"])
        if key in PLAN and row["label"] in LABELS:
            completed[key] = row
        target = f'目标 x {key[0]} / 宽 {key[1]}　' if key in PLAN else ""
        title = (f'{folder.name}　{target}实测 x {row["median_x"]}　宽 {row["median_w"]}　'
                 f'面积 {row["median_area"]}　{RESULTS[row["result"]]}　'
                 f'{LABELS.get(row["label"], "未标记")}')
        if row["preclose_dx"] != "":
            title += f'　闭爪前横移 {row["preclose_dx"]:+.1f} px'
        photos = []
        for frame in shots:
            if frame["stage"] not in STAGES:
                continue
            file = html.escape(folder.name + "/" + frame["file"], quote=True)
            cx = frame["x"] if frame["balls"] == "1" else "—"
            caption = f'{STAGES[frame["stage"]]} · {frame["received_ms"]} ms · x {cx}'
            photos.append(f'<a href="{file}"><img loading="lazy" src="{file}">{html.escape(caption)}</a>')
        details.append(f'<section><b>{html.escape(title)}</b><div>{"".join(photos)}</div></section>')
    if records:
        with (base / "summary.csv").open("w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
    matrix = ["<tr><th>目标球心 x=414</th>" + "".join(
        f"<th>宽 {w}<small>{'更远' if w < REFERENCE_WIDTH else '更近'}</small></th>"
        for w in WIDTHS) + "</tr>",
              "<tr><th>本轮一次</th>"]
    for key in PLAN:
        row = completed.get(key)
        if not row:
            matrix.append("<td>待测</td>")
            continue
        color = "good" if row["clean"] else ""
        value = LABELS[row["label"]]
        value += f'<small>实测 x {row["median_x"]}　宽 {row["median_w"]}</small>'
        if row["preclose_dx"] != "":
            value += f'<small>闭爪前横移 {row["preclose_dx"]:+.1f} px</small>'
        matrix.append(f'<td class="{color}">{value}</td>')
    matrix.append("</tr>")
    page = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<title>AKARS 夹爪标定</title><style>
body{max-width:1150px;margin:32px auto;padding:0 20px;background:#f1f5f9;color:#162e42;font:16px/1.7 "Microsoft YaHei",sans-serif}
section,table{background:white;border-radius:12px;margin:18px 0;padding:18px}
table{width:100%;table-layout:fixed}td,th{background:#edf3fa;text-align:center;padding:10px}
.good{background:#b8ebd3}small{display:block}div{display:grid;grid-template-columns:repeat(auto-fit,minmax(235px,1fr));gap:14px;margin-top:12px}
img{display:block;width:100%;border-radius:6px}a{font-size:14px;color:#166491;text-decoration:none}
</style><h1>夹爪标定　/　640 × 360</h1>
<p>本轮固定球心 x=414，每个未测框宽只抓一次。宽 308 是上一轮 x=414 的已测参考，不重复试抓。
绿色表示本次直接夹稳、抬起和保持回读均通过且关键照片齐全。单次结果不能证明该距离稳定。
框宽越小表示球越远，框宽越大表示球越近。底部贴边时仍可参考完整的左右边界，左右边界被遮挡则该次无效。</p>
<table>"""
    page += "".join(matrix) + """</table>
<p>点击图片可看原图。图注为相对本轮起点的收帧时间和单球检测中心。爪子遮挡可能改变检测框，需看图复核。
<a href="summary.csv">下载逐次汇总</a></p>""" + "".join(reversed(details)) + "</html>"
    (base / "index.html").write_text(page, encoding="utf-8")
    return {key: row["label"] for key, row in completed.items()}


class Link:
    def __init__(self, check=False):
        self.check = check
        self.base = None
        self.active = None
        self.events = queue.Queue()
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.client = subprocess.Popen(SSH, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        threading.Thread(target=self.heartbeat, daemon=True).start()
        threading.Thread(target=self.receive, daemon=True).start()

    def send(self, command):
        if self.check and command not in ("+", "preview", "photo", "quit"):
            raise ValueError("相机检查禁止发送动作")
        with self.lock:
            self.client.stdin.write((command + "\n").encode("ascii"))
            self.client.stdin.flush()

    def heartbeat(self):
        try:
            while not self.stop.is_set():
                self.send("+")
                self.stop.wait(.15)
        except OSError:
            self.stop.set()

    def close(self):
        self.stop.set()
        try:
            self.send("quit")
            self.client.stdin.close()
        except OSError:
            pass
        try:
            self.client.wait(timeout=4)
        except subprocess.TimeoutExpired:
            self.client.terminate()
            self.client.wait(timeout=3)

    def save(self, name, data):
        folder = self.active or self.base
        allowed = (r"(?:[a-z0-9]+\.jpg|frames\.csv|events\.csv|trial\.csv)"
                   if self.active else r"(?:profile\.toml|BUILD)")
        if not folder or not re.fullmatch(allowed, name) or not data:
            raise ValueError("未识别的记录文件 " + name)
        if name.endswith(".jpg"):
            decode(data)
        with (folder / name).open("xb") as f:
            f.write(data)
        with (folder / "SHA256SUMS").open("a", encoding="ascii") as f:
            f.write(f"{hashlib.sha256(data).hexdigest()}  {name}\n")

    def receive(self):
        stream = self.client.stdout
        try:
            while True:
                header = stream.readline(4096)
                if not header:
                    raise EOFError("小车已断开。请查看终端提示，核实手臂已停稳。")
                if not header.startswith(b"GRIP "):
                    print(header.decode("utf-8", "replace").strip(), flush=True)
                    continue
                _, kind, *args, size = header.decode("ascii").split()
                n = int(size)
                if not 0 <= n <= 2_000_000:
                    raise ValueError("照片长度异常")
                payload = stream.read(n)
                if len(payload) != n:
                    raise EOFError("照片传输中断")
                if kind == "start":
                    if not re.fullmatch(r"/tmp/akars-grip-[a-zA-Z0-9]{6}", args[0]):
                        raise ValueError("车端目录无效")
                    self.base = DATA / (time.strftime("grip-%Y%m%d-%H%M%S-") + args[0][-6:])
                    self.base.mkdir(parents=True)
                    (self.base / "remote.txt").write_text(args[0], encoding="ascii")
                    print("本次标定保存在", self.base, flush=True)
                elif kind == "begin":
                    if self.active or not re.fullmatch(r"t[0-9]{3}", args[0]):
                        raise ValueError("重复或无效的试次")
                    self.active = self.base / args[0]
                    self.active.mkdir()
                elif kind == "file":
                    self.save(args[0], payload)
                elif kind == "done":
                    folder = self.active
                    if folder.name != args[0] or read_csv(folder / "trial.csv")[0]["result"] != args[1]:
                        raise ValueError("试次编号或回读不一致")
                    for frame in read_csv(folder / "frames.csv"):
                        if not (folder / frame["file"]).is_file():
                            raise ValueError("缺少照片 " + frame["file"])
                    if not (folder / "events.csv").is_file():
                        raise ValueError("缺少舵机记录")
                    (folder / "received").touch()
                    self.active = None
                    self.events.put((kind, args, folder))
                elif kind == "frame":
                    self.events.put((kind, list(map(float, args)), decode(payload)))
                elif kind in ("ready", "home"):
                    self.events.put((kind, args, None))
                else:
                    raise ValueError("未识别的车端消息 " + kind)
        except Exception as exc:
            if not self.stop.is_set():
                self.events.put(("error", [str(exc)], None))
            self.stop.set()


def camera_check():
    link = Link(check=True)
    try:
        frames = 0
        while True:
            kind, args, data = link.events.get(timeout=18)
            if kind == "ready":
                link.send("preview")
            elif kind == "frame":
                frames += 1
                print("收到第", frames, "帧预览", data.size, "检测数", int(args[0]), flush=True)
                link.send("photo" if frames == 3 else "preview")
            elif kind == "done" and args[1] == "photo":
                report(link.base)
                print("静态拍照、推理及回传完成", data)
                return
            else:
                raise RuntimeError(f"{kind} {args}")
    finally:
        link.close()


class Survey:
    def __init__(self, root, link):
        self.root, self.link = root, link
        self.mode = "connect"
        self.ready = self.aligned = self.waiting = False
        self.latest = 0
        self.selected = PLAN[0]
        self.completed = {}
        self.buttons = {}
        self.verdict = {}
        self.review = None
        root.title("AKARS   /   夹爪标定")
        root.configure(bg="#eef3f8")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.exit)
        root.bind("<Escape>", self.exit)
        style = ttk.Style()
        style.theme_use("clam")
        style.configure(".", font=("Microsoft YaHei UI", 10), background="#eef3f8", foreground="#152939")
        style.configure("TButton", background="#ffffff", padding=(6, 7), borderwidth=1)
        style.map("TButton", background=[("active", "#dceffa")])
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 14, "bold"))
        style.configure("Hint.TLabel", foreground="#496477")
        style.configure("Action.TButton", background="#13654e", foreground="white")
        style.map("Action.TButton", background=[("disabled", "#d7e2e9"), ("active", "#12795c")],
                  foreground=[("disabled", "#738593")])
        top = ttk.Frame(root, padding=(16, 11, 16, 6))
        top.pack(fill="x")
        ttk.Label(top, text="AKARS    /    夹爪标定", style="Title.TLabel").pack(side="left")
        self.status = ttk.Label(top, text="正在连接小车…", style="Hint.TLabel")
        self.status.pack(side="right")
        main = ttk.Frame(root, padding=(16, 4, 16, 4))
        main.pack(fill="x")
        left = ttk.Frame(main)
        left.pack(side="left", anchor="n")
        self.screen = tk.Canvas(left, width=640, height=360, bg="#142635", highlightthickness=0)
        self.screen.pack()
        self.guidance = ttk.Label(left, text="连接后只预览。请先清空爪下，固定车身。", style="Title.TLabel")
        self.guidance.pack(anchor="w", pady=(7, 1))
        self.reading = ttk.Label(left, text="蓝线为目标位置，绿色框为当前球。", style="Hint.TLabel")
        self.reading.pack(anchor="w")
        right = ttk.Frame(main, padding=(16, 0, 0, 0))
        right.pack(side="left", anchor="n", fill="both", expand=True)
        self.title = ttk.Label(right, text="", style="Title.TLabel")
        self.title.pack(anchor="w")
        ttk.Label(right, text="固定 x=414　点选未测距离档，每档只抓一次", style="Hint.TLabel").pack(anchor="w", pady=3)
        grid = ttk.Frame(right)
        grid.pack(fill="x")
        for c in range(1, 6):
            grid.columnconfigure(c, weight=1)
        for row, caption, widths in ((0, "更远　框窄", FARTHER_WIDTHS),
                                     (2, "更近　框宽", CLOSER_WIDTHS)):
            ttk.Label(grid, text=caption).grid(row=row, column=0, padx=(0, 4), sticky="w")
            for c, width in enumerate(widths, 1):
                key = (DISTANCE_X, width)
                ttk.Label(grid, text=f"宽 {width}", anchor="center").grid(
                    row=row, column=c, sticky="ew")
                btn = ttk.Button(grid, width=6, command=lambda p=key: self.select(p))
                btn.grid(row=row + 1, column=c, padx=2, pady=2, sticky="ew")
                self.buttons[key] = btn
        self.home = ttk.Button(right, text="1   清空爪下，复位并张爪", command=lambda: self.confirm("home"))
        self.home.pack(fill="x", pady=(12, 4))
        self.go = ttk.Button(right, text="2   手已离开，试抓一次", command=lambda: self.confirm("trial"),
                             style="Action.TButton")
        self.go.pack(fill="x", pady=3)
        self.photo = ttk.Button(right, text="只拍照，不动作", command=lambda: self.request("photo"))
        self.photo.pack(fill="x", pady=3)
        self.note = ttk.Label(right, text=f"固定球心 x={DISTANCE_X}。框宽 308 是已测参考，本轮扫描更远和更近各 5 档。每次确认后等 3 秒，车轮不动。",
                              wraplength=330, justify="left", style="Hint.TLabel")
        self.note.pack(anchor="w", pady=(6, 0))
        bottom = ttk.Frame(root, padding=(16, 5, 16, 12))
        bottom.pack(fill="x")
        self.label = ttk.Label(bottom, text=f"x={DISTANCE_X} 距离扫描，共 {len(PLAN)} 抓。每抓重新摆球，评价后只切换目标。")
        self.label.pack(anchor="w", pady=(0, 5))
        choices = ttk.Frame(bottom)
        choices.pack(fill="x")
        for i, (key, name) in enumerate(LABELS.items()):
            btn = ttk.Button(choices, text=name, command=lambda k=key: self.grade(k))
            btn.grid(row=0, column=i, sticky="ew", padx=(0, 5))
            choices.columnconfigure(i, weight=1)
            self.verdict[key] = btn
        self.open_btn = ttk.Button(choices, text="查看报告", command=self.open_report, state="disabled")
        self.open_btn.grid(row=0, column=5, padx=5)
        ttk.Button(choices, text="退出  Esc", command=self.exit).grid(row=0, column=6)
        ttk.Label(bottom, text="动作期间切勿伸手。异常时立即断电。退出只能停止后续指令，不能撤回已发送的动作。",
                  foreground="#9b4815").pack(anchor="w", pady=(8, 0))
        self.refresh()
        root.after(40, self.tick)

    def exit(self, *_):
        self.mode = "exit"
        self.root.destroy()

    def refresh(self):
        x, w = self.selected
        self.title.configure(text=f"目标    x {x}   ·   宽 {w}" if self.mode != "complete" else "本轮标定已完成")
        preview = self.mode == "preview"
        valid = preview and self.ready and self.aligned and time.monotonic() - self.latest < 1
        self.home.configure(state="normal" if preview else "disabled")
        self.photo.configure(state="normal" if preview else "disabled")
        self.go.configure(state="normal" if valid else "disabled")
        for key, button in self.buttons.items():
            button.configure(text="已测" if key in self.completed else "待测",
                             style="Action.TButton" if key == self.selected else "TButton",
                             state="normal" if preview and key not in self.completed else "disabled")
        for button in self.verdict.values():
            button.configure(state="normal" if self.mode == "label" else "disabled")

    def select(self, key):
        if self.mode != "preview" or key in self.completed or key not in PLAN:
            return
        self.selected, self.aligned = key, False
        self.refresh()

    def draw(self, args, image):
        n, x, y, w, h, area, usable, score = args
        tx, tw = self.selected
        self.latest = time.monotonic()
        self.image = ImageTk.PhotoImage(image)
        c = self.screen
        c.delete("all")
        c.create_image(0, 0, image=self.image, anchor="nw")
        for pos in (tx-tw/2, tx+tw/2):
            c.create_line(pos, 0, pos, 360, fill="#24d9ff", width=2, dash=(6, 3))
        c.create_line(tx, 0, tx, 360, fill="#24d9ff", width=2)
        self.aligned = bool(usable and abs(tx-x) <= PREVIEW_X_TOL and abs(tw-w) <= WIDTH_TOL)
        if n:
            color = "#55ff99" if self.aligned else "#ffcc4d"
            c.create_rectangle(x-w/2, y-h/2, x+w/2, y+h/2, outline=color, width=3)
            c.create_oval(x-5, y-5, x+5, y+5, fill=color, outline="#122638")
        text = "只放一颗球，距离镜头约 11.5 cm"
        if n == 1:
            move = []
            if abs(tx-x) > PREVIEW_X_TOL:
                move.append("画面向右" if x < tx else "画面向左")
            if abs(tw-w) > WIDTH_TOL:
                move.append("靠近镜头" if w < tw else "远离镜头")
            text = "　·　".join(move) or ("位置合适，松手后再确认" if usable else "球框受遮挡，请重新摆放")
        elif n > 1:
            text = "检测到多个球，请只保留一个"
        self.guidance.configure(text=text if self.ready else "请先清空爪下，点击右侧第 1 步复位")
        self.reading.configure(text=(f"实测  x {x:.1f}　宽 {w:.1f}　有效面积 {area:.3f}　置信度 {score:.2f}"
                                     if n == 1 else f"检测到 {int(n)} 个球　蓝线为目标球心和左右边缘"))
        self.status.configure(text="实时画面    640 × 360    ·    " + ("已复位" if self.ready else "只预览"))
        self.refresh()

    def confirm(self, kind):
        if self.mode != "preview":
            return
        if kind == "trial" and not (self.ready and self.aligned and time.monotonic() - self.latest < 1):
            return
        what = ("复位并张开夹爪。请先移开球和其他物品。"
                if kind == "home" else "仅试抓一次，夹稳后会放下球再张爪复位。请只留一个球。")
        self.mode = "confirm"
        self.refresh()
        yes = messagebox.askokcancel("确认手已离开", what + "\n\n确认后等待 3 秒。动作完成前不要触碰车、球或夹爪。",
                                     default="cancel", parent=self.root)
        if self.mode != "confirm":
            return
        if yes:
            self.request(kind)
        else:
            self.mode = "preview"
            self.aligned = False
            self.refresh()

    def request(self, kind):
        if self.link.stop.is_set():
            return
        self.mode = kind
        self.aligned = False
        self.started = time.monotonic()
        self.refresh()
        self.guidance.configure(text="请勿伸手，等待回位确认" if kind != "photo" else "正在拍照…")
        self.reading.configure(text="当前画面已暂停，动作完成后可查看照片。")
        try:
            self.link.send(kind if kind != "trial" else "trial %d %d" % self.selected)
        except OSError as exc:
            self.fail(str(exc))

    def finish(self, args, folder):
        _, result = args
        self.review = folder
        self.completed = report(self.link.base)
        self.open_btn.configure(state="normal")
        self.label.configure(text=f"{folder.name}　{RESULTS[result]}　照片和日志已保存。")
        self.mode = "preview"
        if result in ("not_ready", "return_fault", "unknown", "blocked", "aborted"):
            self.ready = False
            messagebox.showwarning("需要检查", RESULTS[result] + "。先确认夹爪已停稳，排除阻挡再复位。",
                                   parent=self.root)
        if result not in ("photo", "unstable", "not_ready", "aborted"):
            self.mode = "label"
            self.status.configure(text="回看本次试抓    ·    已保存到电脑")
            self.guidance.configure(text="请按现场情况选择下方结果")
            row, _ = evidence(folder)
            dx = row["preclose_dx"]
            shift = f"闭爪前横移 {dx:+.1f} px（右为正）" if dx != "" else "闭爪前球心不可用"
            self.reading.configure(text=f"实测 x {row['median_x']}　宽 {row['median_w']}　{shift}，请结合照片判断。")
            self.screen.delete("all")
            self.stills = []
            for i, stage in enumerate(("before", "preclose", "closing2", "hold")):
                x, y = (i % 2) * 320, (i // 2) * 180
                path = folder / (stage + ".jpg")
                if path.exists():
                    with Image.open(path) as im:
                        self.stills.append(ImageTk.PhotoImage(im.resize((320, 180))))
                    self.screen.create_image(x, y, image=self.stills[-1], anchor="nw")
                self.screen.create_rectangle(x, y, x+116, y+24, fill="#10283d", outline="")
                self.screen.create_text(x+7, y+12, anchor="w", fill="white",
                                        text=STAGES[stage] + ("" if path.exists() else " · 无图"))
        self.refresh()

    def grade(self, label):
        if self.mode != "label":
            return
        (self.review / "label.txt").write_text(label + "\n", encoding="ascii")
        self.completed = report(self.link.base)
        pending = [key for key in PLAN if key not in self.completed]
        message = f"x={DISTANCE_X} 已测 {len(self.completed)} / {len(PLAN)} 个距离档。"
        self.label.configure(text=f"{self.review.name}　已记录“{LABELS[label]}”　{message}")
        if pending:
            self.mode = "preview"
            self.select(pending[0])
        else:
            self.mode = "complete"
            self.status.configure(text="本轮完成    ·    已保存到电脑")
            self.guidance.configure(text="所有位置已测完，点击下方“查看报告”回看。")
            self.refresh()

    def open_report(self):
        os.startfile(str(self.link.base / "index.html"))

    def fail(self, reason):
        self.mode = "fault"
        self.link.stop.set()
        self.refresh()
        self.status.configure(text="标定已停止")
        self.guidance.configure(text="请确认夹爪已停稳，必要时断电。")
        messagebox.showerror("标定停止", reason, parent=self.root)

    def tick(self):
        try:
            while not self.link.events.empty():
                kind, args, data = self.link.events.get_nowait()
                if kind == "error":
                    raise RuntimeError(args[0])
                if kind == "ready":
                    self.mode = "preview"
                elif kind == "frame":
                    self.waiting = False
                    if self.mode == "preview":
                        self.draw(args, data)
                elif kind == "home":
                    self.mode = "preview"
                    self.ready = args == ["ok"]
                    self.label.configure(text="复位完成，可以放球。" if self.ready else "复位未确认。请检查夹爪和舵机回读。")
                    self.refresh()
                elif kind == "done":
                    self.finish(args, data)
            if self.link.stop.is_set():
                raise RuntimeError("连接已停止。请检查线缆与车端状态。")
            if self.mode == "preview":
                if not self.waiting:
                    self.link.send("preview")
                    self.waiting = True
                    self.requested = time.monotonic()
                elif time.monotonic() - self.requested > 5:
                    raise RuntimeError("相机预览超时，请检查车端。")
            elif self.mode in ("home", "trial"):
                left = 3 - int(time.monotonic() - self.started)
                status = f"即将动作    {left} 秒" if left > 0 else "动作或保存中"
                self.status.configure(text=status + "    ·    请勿伸手")
            if self.mode not in ("fault", "exit"):
                self.root.after(65, self.tick)
        except Exception as exc:
            self.fail(str(exc))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("-CheckOnly", "--check-only", action="store_true")
    options = parser.parse_args()
    if options.check_only:
        camera_check()
    else:
        window = tk.Tk()
        connection = Link()
        try:
            app = Survey(window, connection)
            window.mainloop()
        finally:
            connection.close()
