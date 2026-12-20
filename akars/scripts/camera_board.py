"""Guided on-vehicle camera calibration. Only the camera is opened on the car."""
import argparse
import os
import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import cv2
import numpy as np

import board_fit as fit
from board_camera import Camera

LOGS = fit.ROOT.parent / "card-tools/local/logs"
BG, INK, NAVY, BLUE, GREEN, AMBER = "#edf2f7", "#142b41", "#10263b", "#1463c1", "#007559", "#ae5206"
FONT = "Microsoft YaHei UI"


def label(parent, text, size=15, color=INK, bg="white", bold=False, **kw):
    return tk.Label(parent, text=text, font=(FONT, -size, "bold" if bold else "normal"),
                    fg=color, bg=bg, anchor="w", justify="left", **kw)


def button(parent, text, callback, primary=False):
    return tk.Button(parent, command=callback, text=text, relief="flat", cursor="hand2",
                     bg=BLUE if primary else "#e2ebf6", fg="white" if primary else INK,
                     activebackground="#b5d9ff", activeforeground=INK, bd=0, padx=15, pady=8,
                     font=(FONT, -15, "bold" if primary else "normal"))


def stream(out, stop):
    try:
        with Camera() as cam:
            while not stop.is_set():
                raw = cam.read()
                stamp = time.monotonic()
                points = fit.detect(raw)
                if not out.empty():
                    try:
                        out.get_nowait()
                    except queue.Empty:
                        pass
                out.put((stamp, raw, points))
    except Exception as err:
        out.put(str(err))


def placement(place):
    d, y = place
    side = f"向车{'左' if y > 0 else '右'} {abs(y)//10} cm" if y else "正中"
    return f"前方 {d//10} cm  ·  {side}"


class Guide:
    def __init__(self, root):
        self.root = root
        root.title("AKA-00    /    相机标定")
        root.configure(bg=BG)
        root.resizable(False, False)
        self.session = self.last = self.worker = self.photo = None
        self.index = 0
        self.stop = threading.Event()
        self.events = queue.Queue()
        self.online = self.ready = self.closing = False
        self.auto = tk.BooleanVar()
        self.since = None
        self.blocker = ""
        self.original = None
        top = tk.Frame(root, bg=NAVY, padx=19, pady=12)
        top.pack(fill="x")
        label(top, "AKA-00     /     相机标定", 20, "white", NAVY, True).pack(side="left")
        label(top, "640 × 360     ·     仅相机     ·     全程停车", 14, "#b9dfec", NAVY).pack(side="right")
        content = tk.Frame(root, bg=BG)
        content.pack(padx=16, pady=14)
        left = tk.Frame(content, bg="white")
        left.grid(row=0, column=0, sticky="nsew")
        self.canvas = tk.Canvas(left, width=640, height=360, bg=NAVY, highlightthickness=0)
        self.canvas.pack()
        self.status = label(left, "先量纸，再连接小车。纸张保持横向，标题朝上。", 15, bold=True, wraplength=602)
        self.status.pack(anchor="w", padx=14, pady=(10, 6))
        self.hint = label(left, "画面里需要看清全部 54 个内角点和棋盘四周白边。", 14,
                          color="#475f77", wraplength=610)
        self.hint.pack(anchor="w", padx=14, pady=(0, 8))
        self.panel = tk.Frame(content, width=345, height=456, bg="white")
        self.panel.grid(row=0, column=1, padx=(14, 0), sticky="nsew")
        self.panel.pack_propagate(False)
        self.controls = tk.Frame(root, bg=BG)
        self.controls.pack(fill="x", padx=16, pady=(0, 12))
        self.paper()
        self.start_screen()
        root.bind("<space>", self.space)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(75, self.tick)

    def clear(self):
        for panel in (self.panel, self.controls):
            for child in panel.winfo_children():
                child.destroy()

    def paper(self):
        c = self.canvas
        c.delete("all")
        c.create_rectangle(105, 12, 535, 316, fill="white", outline="")
        c.create_text(126, 36, text="AKA-00   相机内参标定板", anchor="w", font=(FONT, -12, "bold"), fill=INK)
        for j in range(7):
            for i in range(10):
                if (i+j) % 2 == 0:
                    x, y = 175 + 29*i, 62 + 29*j
                    c.create_rectangle(x, y, x+29, y+29, fill="black", outline="")
        c.create_line(336, 291, 481, 291, width=2, fill=BLUE, arrow="both")
        c.create_text(410, 282, fill=BLUE, text="A   100 mm", font=(FONT, -12, "bold"))
        c.create_line(320, 236, 320, 316, width=3, fill="#ee6631", arrow="both")
        c.create_oval(315, 231, 325, 241, outline="#ee6631", width=3)
        c.create_line(320, 236, 128, 236, fill="#ee6631", dash=(4, 3))
        c.create_text(307, 285, anchor="e", text="B   约 55 mm", fill=AMBER, font=(FONT, -15, "bold"))
        c.create_text(320, 339, text="B 从最下面一排内角点量到纸张底边，包含最后一格和白边。",
                      fill="white", font=(FONT, -14))

    def start_screen(self):
        self.clear()
        self.line = tk.StringVar()
        self.bottom = tk.StringVar()
        label(self.panel, "准备  /  复核打印尺寸", 19, bold=True).pack(anchor="w", padx=17, pady=(17, 8))
        label(self.panel, "把纸贴平在硬板上，底边对齐。用直尺量图中两处，输入实际毫米数。", 15,
              wraplength=305).pack(anchor="w", padx=17, pady=(0, 9))
        for title, variable, color in [("A    右下角标尺两端距离", self.line, BLUE),
                                       ("B    最下排内角点到纸底", self.bottom, AMBER)]:
            label(self.panel, title, 15, color, bold=True).pack(anchor="w", padx=17, pady=(7, 3))
            form = tk.Frame(self.panel, bg="white")
            form.pack(anchor="w", padx=17, pady=(0, 5))
            field = tk.Entry(form, textvariable=variable, width=12, font=(FONT, -19),
                             relief="solid", bd=1, justify="center")
            field.pack(side="left")
            label(form, "  mm").pack(side="left")
            if variable == self.line:
                field.focus_set()
        label(self.panel, "保持相机安装不变。关闭抓球、夹爪标定和其他相机程序。网线连接后再开始。", 14,
              wraplength=303, color="#475f77").pack(anchor="w", padx=17, pady=11)
        button(self.panel, "新建记录并打开预览", self.begin, True).pack(fill="x", padx=17, pady=4)
        button(self.panel, "继续已保存的记录", self.resume).pack(fill="x", padx=17, pady=4)
        label(self.controls, "16 张镜头标定     /     9 张地面定位     /     3 张独立复测", 14, bg=BG).pack(side="left")
        button(self.controls, "退出", self.close).pack(side="right")

    def begin(self):
        try:
            params = fit.settings(float(self.line.get()), float(self.bottom.get()))
            folder = LOGS / datetime.now().strftime("camera-board-%Y%m%d-%H%M%S-%f")
            self.session = fit.Session(folder, params)
        except (OSError, ValueError) as err:
            messagebox.showerror("请检查纸张尺寸", "请填写 A、B 两个实际毫米数。" if "float" in str(err) else str(err))
            return
        self.start()

    def resume(self):
        file = filedialog.askopenfilename(title="选择该次记录的 session.json", initialdir=LOGS,
                                          filetypes=[("拍摄记录", "session.json")])
        if not file:
            return
        try:
            self.session = fit.Session(Path(file).parent)
        except (OSError, ValueError, KeyError, TypeError) as err:
            messagebox.showerror("无法读取", str(err))
            return
        try:
            self.session.calculate()
        except (ValueError, cv2.error, OSError) as err:
            self.blocker = str(err)
        self.start()

    def start(self):
        self.clear()
        self.title = label(self.panel, "", 15, BLUE, bold=True)
        self.title.pack(anchor="w", padx=16, pady=(16, 6))
        self.progress = ttk.Progressbar(self.panel, length=310, maximum=fit.TOTAL)
        self.progress.pack(pady=3)
        self.pose = label(self.panel, "", 18, bold=True, wraplength=308)
        self.pose.pack(anchor="w", padx=16, pady=(12, 5))
        self.diagram = tk.Canvas(self.panel, width=306, height=137, bg="#eff5fb", highlightthickness=0)
        self.diagram.pack(pady=6)
        self.help = label(self.panel, "", 14, wraplength=308)
        self.help.pack(anchor="w", padx=16, pady=5)
        self.stats = label(self.panel, "", 14, GREEN, wraplength=306)
        self.stats.pack(anchor="w", padx=16, pady=5)
        self.shoot = button(self.controls, "保存   空格", self.capture, True)
        self.shoot.pack(side="left")
        self.automatic = tk.Checkbutton(self.controls, text="稳定 2 秒自动拍", font=(FONT, -14), bg=BG,
                                        variable=self.auto, command=self.reset_timer)
        self.automatic.pack(side="left", padx=7)
        self.select = ttk.Combobox(self.controls, state="readonly", width=15, font=(FONT, -14))
        self.select.pack(side="left", padx=4)
        self.select.bind("<<ComboboxSelected>>", self.choose_step)
        for name, action in [("保存并退出", self.close), ("打开记录", self.open_folder), ("重连", self.connect)]:
            button(self.controls, name, action).pack(side="right", padx=(6, 0))
        self.show_step(self.session.next)
        if self.session.result is None:
            self.connect()

    def reset_timer(self):
        self.since = None

    def choose_step(self, _event):
        self.auto.set(False)
        self.show_step(self.select.current())
        if self.index < fit.TOTAL and (not self.online or self.stop.is_set()):
            if self.worker and self.worker.is_alive():
                self.status.config(text="等待上次连接结束，稍后请按「重连」。", fg=AMBER)
            else:
                self.connect()

    def open_folder(self):
        os.startfile(self.session.result or self.session.folder)

    def show_step(self, i):
        self.index = i
        s = self.session
        self.ready = False
        self.last = self.since = self.original = None
        self.shoot.config(state="disabled")
        self.progress["value"] = len(s.points)
        options = [f"{j+1:02}   {'重拍' if j in s.points else '待拍'} · " +
                   ("举板" if j < fit.N else "竖板" if j < fit.N+len(fit.FIT) else "复测")
                   for j in range(min(s.next+1, fit.TOTAL))]
        if s.next == fit.TOTAL:
            options.append("查看结果")
        self.select.config(values=options)
        self.select.current(i)
        if i in s.points or i in (fit.N, fit.N+len(fit.FIT), fit.TOTAL):
            self.auto.set(False)
        self.diagram.delete("all")
        self.stats.config(text="" if not s.lens else f"镜头 RMS   {s.lens['rms_px']:.3f} px")
        if i == fit.TOTAL and s.result:
            passed = all(x["passed"] for x in s.checks)
            self.title.config(text="28 / 28    ·    已保存")
            self.pose.config(text="棋盘检查通过" if passed else "独立测距需要复核", fg=GREEN if passed else AMBER)
            for n, row in enumerate(s.checks):
                self.diagram.create_text(10, 24+43*n, anchor="w", font=(FONT, -13, "bold"),
                    fill=GREEN if row["passed"] else AMBER,
                    text=f"{placement(fit.CHECK[n])}    {row['error_mm']:.1f} mm   {row['bearing_error_deg']:+.1f}°")
            self.help.config(text="已生成候选配置。实车球、桶测距仍需另行验证。"
                             if passed else "只保存诊断数据。先检查尺子起点、板面和相机位置，再重测。")
            self.status.config(text="每处允许位置误差 ≤ 80 mm、方位误差 ≤ 5°。原车配置未改动。",
                               fg=GREEN if passed else AMBER)
            self.hint.config(text=s.result.name + "   ·   点击「打开记录」查看。")
            self.stop.set()
            return
        self.pose.config(fg=INK)
        if i >= fit.TOTAL or (i >= fit.N and not s.lens) or (i >= fit.N+len(fit.FIT) and not s.fitted):
            self.blocker = self.blocker or "上一步还没通过检查，请先重拍。"
            self.title.config(text="照片已保存   /   请检查")
            self.pose.config(text="请选择需要重拍的照片")
            self.help.config(text=self.blocker, fg=AMBER)
            self.status.config(text=self.blocker, fg=AMBER)
            self.hint.config(text="从下方列表选择照片编号，重拍会保留原图并重新计算。")
            return
        self.blocker = ""
        self.help.config(fg=INK)
        if i < fit.N:
            self.title.config(text=f"01     镜头内参    /    {i+1}  共 16 张")
            self.pose.config(text=fit.VIEWS[i])
            self.lens_guide(i)
            self.help.config(text="只需调整纸的位置与角度。可把整车平稳放到高台边缘，纸举到镜头正前方。不要改变相机支架角度。")
        else:
            n = i - fit.N
            self.title.config(text=f"02     地面定位    /    {n+1}  共 9 张" if n < 9
                              else f"03     独立复测    /    {n-8}  共 3 张")
            self.pose.config(text=placement(fit.PLACES[n]))
            self.floor_guide(fit.PLACES[n])
            self.help.config(text="车轮落地。纸底中点压在地面标记上。板面竖直，纸底与轮轴平行。前距从底盘前沿量，左右以车头方向为准。")
            if s.fitted:
                self.stats.config(text=f"地面拟合最大误差   {max(s.fitted['fit_error_mm']):.1f} mm")
        self.hint.config(text="保存后再移动纸张。可从下方列表重拍。每张照片都会在电脑上保存。")
        self.status.config(text="等待相机画面…" if self.online else "请连接相机。", fg=INK)

    def lens_guide(self, i):
        g = self.diagram
        x, y = {1:(76,42), 2:(230,42), 3:(76,94), 4:(230,94),
                9:(83,68), 10:(223,68), 11:(153,43), 12:(153,94)}.get(i, (153,68))
        size = [50, 42, 42, 42, 42, 55, 55, 55, 55, 43, 43, 42, 42, 73, 36, 31][i]
        angle = np.radians(20 if i == 14 else -20 if i == 15 else 0)
        for row in range(7):
            for col in range(10):
                points = []
                for a, b in [(0,0),(1,0),(1,1),(0,1)]:
                    u, v = (col+a-5)/5, (row+b-3.5)/5
                    z = 1 + (.23*u if i in (5,10) else -.23*u if i in (6,9)
                             else .32*v if i in (7,12) else -.32*v if i in (8,11) else 0)
                    points.extend([x+size*(u*np.cos(angle)-v*np.sin(angle))/z,
                                   y+size*(v*np.cos(angle)+u*np.sin(angle))/z])
                g.create_polygon(*points, fill=NAVY if (row+col)%2 == 0 else "white")

    def floor_guide(self, place):
        g = self.diagram
        d, side = place
        x, y = 153-side*.32, 109-d*.08
        g.create_line(153, 9, 153, 116, fill="#9cb6ca", dash=(4, 3))
        g.create_text(10, 11, text="车左", font=(FONT,-13), anchor="w", fill=INK)
        g.create_text(296, 11, text="车右", font=(FONT,-13), anchor="e", fill=INK)
        g.create_rectangle(116, 109, 190, 137, fill=NAVY, outline="")
        g.create_text(153, 122, text="车头 ↑", font=(FONT,-14), fill="white")
        g.create_line(153, 109, 153, y, fill=BLUE, arrow="last", width=2)
        g.create_text(161, (109+y)//2+6, text=f"{d//10} cm", anchor="w", font=(FONT,-14), fill=BLUE)
        if side:
            g.create_line(153,y,x,y,fill=BLUE, width=2, arrow="last")
        g.create_rectangle(x-35, y-4, x+35, y+4, fill=GREEN, outline="")
        g.create_oval(x-4, y-4, x+4, y+4, fill="#ffb742", outline="")
        g.create_text(x,y-15, text="纸底中点", font=(FONT,-13), fill=GREEN)

    def connect(self):
        if self.worker and self.worker.is_alive():
            self.stop.set()
            self.status.config(text="正在断开旧连接，请稍后再按重连。", fg=AMBER)
            return
        self.events, self.stop = queue.Queue(), threading.Event()
        self.last = self.since = self.original = None
        self.ready = False
        self.online = True
        self.status.config(text="正在连接有线相机…", fg=BLUE)
        self.worker = threading.Thread(target=stream, args=(self.events, self.stop), daemon=True)
        self.worker.start()

    def tick(self):
        if self.closing:
            return
        try:
            if self.online and self.stop.is_set():
                self.online = self.ready = False
                self.shoot.config(state="disabled")
            if self.online:
                try:
                    item = self.events.get_nowait()
                except queue.Empty:
                    if self.original and time.monotonic()-self.original[0] > 1.5:
                        self.ready = False
                        self.shoot.config(state="disabled")
                        self.status.config(text="画面中断，旧帧不可保存。请检查网线或重连。", fg=AMBER)
                else:
                    if isinstance(item, str):
                        self.online = self.ready = False
                        self.shoot.config(state="disabled")
                        hint = "请先退出夹爪标定、抓球或其他相机测试，再点「重连」。" if "CAMERA_BUSY" in item else item[-95:]
                        self.status.config(text="连接已停止。"+hint, fg=AMBER)
                    elif self.index < fit.TOTAL:
                        self.display(*item)
        finally:
            self.root.after(60, self.tick)

    def display(self, stamp, raw, pts):
        pic = cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)
        if pts is not None:
            for p in np.rint(pts).astype(int):
                cv2.circle(pic, tuple(p), 2, (79, 235, 135), -1, cv2.LINE_AA)
            if self.session.lens and self.index >= fit.N:
                try:
                    xy = fit.floor_pixel(pts, self.session.setup, self.session.lens["camera"])
                    cv2.drawMarker(pic, tuple(np.rint(xy).astype(int)), (0,175,255), cv2.MARKER_CROSS, 17, 2)
                except (ValueError, cv2.error):
                    pass
        self.photo = tk.PhotoImage(data=cv2.imencode(".png", pic)[1].tobytes())
        self.canvas.delete("all")
        self.canvas.create_image(0, 0, anchor="nw", image=self.photo)
        if self.blocker:
            return
        try:
            issue = self.session.check(self.index, pts)
        except cv2.error:
            issue = "暂时无法确定角点位置，请调整纸张。"
        if not issue and (self.last is None or stamp-self.last[0] > 1.
                          or np.linalg.norm(pts-self.last[1], axis=1).mean() > 1.6):
            issue = "已找到 54 个点，请保持不动。"
        self.last = None if pts is None else (stamp, pts)
        self.ready = not issue and time.monotonic() - stamp < 1.
        self.original = (stamp, raw, pts)
        self.shoot.config(state="normal" if self.ready else "disabled")
        if not self.ready:
            self.since = None
            self.status.config(text=issue or "等待最新画面…", fg=AMBER)
        elif self.auto.get():
            if self.since is None:
                self.since = stamp
            left = 2. - (stamp - self.since)
            if left <= 0:
                self.capture()
            else:
                self.status.config(text=f"54 / 54    ·    保持不动，{left:.1f} 秒后保存", fg=GREEN)
        else:
            self.status.config(text="54 / 54    ·    确认摆位正确后，按空格保存当前画面", fg=GREEN)

    def space(self, event):
        if self.session:
            self.capture()
            return "break"

    def capture(self):
        if not self.ready or not self.original or time.monotonic()-self.original[0] > 1.:
            return
        self.ready = False
        self.shoot.config(state="disabled")
        try:
            self.session.capture(self.index, *self.original[1:])
            self.blocker = ""
            self.root.bell()
        except (OSError, ValueError, cv2.error) as err:
            self.blocker = str(err)
            self.auto.set(False)
            messagebox.showwarning("本轮需复核", self.blocker)
        self.show_step(self.session.next)

    def close(self):
        self.closing = True
        self.stop.set()
        if self.worker:
            self.worker.join(timeout=3.)
        self.root.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    cv2.setNumThreads(3)
    if args.check:
        try:
            with Camera() as cam:
                for number in range(3):
                    shot = cam.read()
                    print(f"相机 {number+1}/3   640 × 360   棋盘角点 {54 if fit.detect(shot) is not None else 0}/54")
        except OSError as error:
            if "CAMERA_BUSY" in str(error):
                raise SystemExit("小车正在运行其他测试。请先退出夹爪标定、抓球或其他相机程序。")
            raise SystemExit(f"相机检查失败，请检查有线调试连接。{error}")
        print("预览连接正常。检查模式没有保存照片。")
    else:
        window = tk.Tk()
        Guide(window)
        window.mainloop()
