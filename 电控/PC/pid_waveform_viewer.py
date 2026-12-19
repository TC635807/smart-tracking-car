"""Dual-wheel real-time PID waveform viewer for Ackermann Task 2 (USART1 FireWater).

Reads 14-channel FireWater frames from USART1 (115200 baud):
    PID:L_tgt,L_real,L_err,L_p,L_i,L_d,L_out,R_tgt,R_real,R_err,R_p,R_i,R_d,R_out
Displays Left Wheel and Right Wheel side-by-side with Chinese labels, live readouts,
limit reference lines (+-30 integral limit, +-80 output limit), and quick test buttons.
"""
from collections import deque
import os
import queue
import sys
import threading

_tcl_dir = os.path.join(sys.base_prefix, "tcl", "tcl8.6")
_tk_dir = os.path.join(sys.base_prefix, "tcl", "tk8.6")
if os.path.isfile(os.path.join(_tcl_dir, "init.tcl")):
    os.environ.setdefault("TCL_LIBRARY", _tcl_dir)
if os.path.isfile(os.path.join(_tk_dir, "tk.tcl")):
    os.environ.setdefault("TK_LIBRARY", _tk_dir)

import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports

CHANNELS = [
    ("目标转速 (RPM)", "#1f77b4", 2.2, True),
    ("实测转速 (RPM)", "#2ca02c", 2.2, True),
    ("误差 err (RPM)", "#ff7f0e", 1.6, True),
    ("比例 P", "#17becf", 1.4, False),
    ("积分 I (±30)", "#9467bd", 2.2, True),
    ("微分 D", "#8c564b", 1.4, False),
    ("输出占空比 (±80%)", "#d62728", 2.2, True),
]

MAX_POINTS = 240  # ~12 seconds at 20 Hz


class WheelPlotPanel(ttk.LabelFrame):
    def __init__(self, master, title: str, offset: int):
        super().__init__(master, text=title, padding=6)
        self.offset = offset
        self.data = [deque(maxlen=MAX_POINTS) for _ in range(7)]
        self.vars = []
        self.val_labels = []

        self.canvas = tk.Canvas(self, bg="#ffffff", highlightthickness=1, highlightbackground="#cccccc")
        self.canvas.pack(fill=tk.BOTH, expand=True)

        ctrl = ttk.Frame(self)
        ctrl.pack(fill=tk.X, pady=(6, 0))
        for idx, (name, color, _w, default_on) in enumerate(CHANNELS):
            row = idx // 2
            col = (idx % 2) * 3
            var = tk.BooleanVar(value=default_on)
            self.vars.append(var)

            swatch = tk.Canvas(ctrl, width=14, height=10, highlightthickness=0)
            swatch.create_rectangle(0, 2, 14, 8, fill=color, outline="")
            swatch.grid(row=row, column=col, padx=(4, 2), pady=2, sticky="w")

            cb = ttk.Checkbutton(ctrl, text=name, variable=var)
            cb.grid(row=row, column=col + 1, sticky="w", padx=(0, 4))

            lbl = ttk.Label(ctrl, text="0.00", width=8, anchor="e", font=("Consolas", 9, "bold"))
            lbl.grid(row=row, column=col + 2, sticky="e", padx=(0, 10))
            self.val_labels.append(lbl)

    def append_sample(self, values: list[float]) -> None:
        for i in range(7):
            v = values[self.offset + i]
            self.data[i].append(v)
            self.val_labels[i].config(text=f"{v:7.2f}")

    def clear(self) -> None:
        for dq in self.data:
            dq.clear()
        for lbl in self.val_labels:
            lbl.config(text="0.00")

    def redraw(self, auto_scale: bool) -> None:
        c = self.canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 60 or h < 60:
            return

        pad_l, pad_r, pad_t, pad_b = 52, 14, 14, 22
        pw = w - pad_l - pad_r
        ph = h - pad_t - pad_b

        # Compute Y range
        y_min, y_max = -90.0, 90.0
        if auto_scale:
            vis_vals = []
            for i in range(7):
                if self.vars[i].get() and self.data[i]:
                    vis_vals.extend(self.data[i])
            if vis_vals:
                lo, hi = min(vis_vals), max(vis_vals)
                span = max(hi - lo, 20.0)
                margin = span * 0.15
                y_min = min(lo - margin, -10.0)
                y_max = max(hi + margin, 10.0)

        def to_y(val: float) -> float:
            ratio = (val - y_min) / (y_max - y_min)
            return pad_t + ph * (1.0 - ratio)

        # Grid & Y ticks
        c.create_rectangle(pad_l, pad_t, pad_l + pw, pad_t + ph, outline="#bbbbbb")
        for k in range(5):
            yv = y_min + (y_max - y_min) * k / 4.0
            py = to_y(yv)
            c.create_line(pad_l, py, pad_l + pw, py, fill="#eeeeee")
            c.create_text(pad_l - 6, py, text=f"{yv:.0f}", anchor="e", fill="#555555", font=("Consolas", 8))

        # Reference lines: 0, +-30 (integral limit), +-80 (output limit)
        for ref, color, label in [
            (0.0, "#888888", "0"),
            (30.0, "#c8a2e8", "+30(I限)"),
            (-30.0, "#c8a2e8", "-30"),
            (80.0, "#f2a2a2", "+80(输出限)"),
            (-80.0, "#f2a2a2", "-80"),
        ]:
            if y_min <= ref <= y_max:
                py = to_y(ref)
                dash = (4, 3) if ref != 0.0 else ()
                c.create_line(pad_l, py, pad_l + pw, py, fill=color, dash=dash)
                if ref != 0.0:
                    c.create_text(pad_l + pw - 4, py - 7, text=label, anchor="e", fill=color, font=("Microsoft YaHei UI", 7))

        # Plot each enabled channel
        for i, (_name, color, width, _def) in enumerate(CHANNELS):
            if not self.vars[i].get():
                continue
            dq = self.data[i]
            n = len(dq)
            if n < 2:
                continue
            pts = []
            step_x = pw / max(MAX_POINTS - 1, 1)
            start_x = pad_l + (MAX_POINTS - n) * step_x
            for idx, val in enumerate(dq):
                px = start_x + idx * step_x
                py = to_y(max(y_min, min(y_max, val)))
                pts.extend((px, py))
            c.create_line(*pts, fill=color, width=width)


class PidWaveformApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("智能小车任务二 - 双轮 PID 实时波形监控 (USART1 FireWater)")
        self.geometry("1260x720")

        self.ser = None
        self.stop_evt = threading.Event()
        self.rx_queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self.paused = False

        self._build_ui()
        self._refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

        # Auto-connect COM9 if available
        if "COM9" in self.port_cb["values"]:
            self.port_var.set("COM9")
            self.after(200, self._toggle_connect)

        self.after(40, self._poll_ui)

    def _build_ui(self):
        # Top bar: serial connection + view controls
        top = ttk.Frame(self, padding=(8, 6))
        top.pack(fill=tk.X)

        ttk.Label(top, text="串口:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=10, state="readonly")
        self.port_cb.pack(side=tk.LEFT, padx=(4, 4))
        ttk.Button(top, text="刷新", width=6, command=self._refresh_ports).pack(side=tk.LEFT, padx=(0, 6))

        ttk.Label(top, text="波特率: 115200").pack(side=tk.LEFT, padx=(0, 8))
        self.conn_btn = ttk.Button(top, text="连接", width=8, command=self._toggle_connect)
        self.conn_btn.pack(side=tk.LEFT, padx=(0, 8))

        self.status_lbl = ttk.Label(top, text="未连接", foreground="#cc0000", font=("Microsoft YaHei UI", 9, "bold"))
        self.status_lbl.pack(side=tk.LEFT, padx=(0, 16))

        self.pause_btn = ttk.Button(top, text="暂停波形", width=9, command=self._toggle_pause)
        self.pause_btn.pack(side=tk.LEFT, padx=3)
        ttk.Button(top, text="清空曲线", width=9, command=self._clear_all).pack(side=tk.LEFT, padx=3)

        self.auto_scale_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="自动缩放Y轴", variable=self.auto_scale_var).pack(side=tk.LEFT, padx=8)

        # Quick experiment command bar
        cmdbar = ttk.LabelFrame(self, text="快捷测试指令（请先架空驱动轮再点击运动指令！）", padding=(8, 4))
        cmdbar.pack(fill=tk.X, padx=8, pady=(0, 6))

        quick_cmds = [
            ("位置式", "M position"),
            ("增量式", "M incremental"),
            ("增益(1,0.2,0)", "K B 1.0 0.2 0.0"),
            ("角速度=0", "W 0"),
            ("低速 0.3m/s", "V 0.3"),
            ("中速 0.5m/s", "V 0.5"),
            ("查参数 K", "K"),
            ("查PID D", "D"),
        ]
        for label, cmd in quick_cmds:
            ttk.Button(cmdbar, text=label, command=lambda c=cmd: self._send_cmd(c)).pack(side=tk.LEFT, padx=3)

        stop_btn = tk.Button(
            cmdbar, text="急停 S", bg="#d62728", fg="white", font=("Microsoft YaHei UI", 9, "bold"),
            padx=10, command=lambda: self._send_cmd("S")
        )
        stop_btn.pack(side=tk.RIGHT, padx=4)

        # Side-by-side wheel panels
        mid = ttk.Frame(self, padding=(8, 0))
        mid.pack(fill=tk.BOTH, expand=True)
        mid.columnconfigure(0, weight=1)
        mid.columnconfigure(1, weight=1)
        mid.rowconfigure(0, weight=1)

        self.left_panel = WheelPlotPanel(mid, "左轮实时波形 (Left Wheel - I0~I6)", offset=0)
        self.left_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 4))

        self.right_panel = WheelPlotPanel(mid, "右轮实时波形 (Right Wheel - I7~I13)", offset=7)
        self.right_panel.grid(row=0, column=1, sticky="nsew", padx=(4, 0))

        # Bottom command input + log
        bot = ttk.Frame(self, padding=(8, 6))
        bot.pack(fill=tk.X)

        ttk.Label(bot, text="手动命令:").pack(side=tk.LEFT)
        self.cmd_entry = ttk.Entry(bot, width=28)
        self.cmd_entry.pack(side=tk.LEFT, padx=6)
        self.cmd_entry.bind("<Return>", lambda _e: self._send_custom())
        ttk.Button(bot, text="发送", width=7, command=self._send_custom).pack(side=tk.LEFT, padx=(0, 12))

        self.log_lbl = ttk.Label(bot, text="就绪：等待串口数据...", foreground="#444444")
        self.log_lbl.pack(side=tk.LEFT, fill=tk.X, expand=True)

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set("COM9" if "COM9" in ports else ports[0])

    def _toggle_connect(self):
        if self.ser and self.ser.is_open:
            self._disconnect()
            return
        port = self.port_var.get().strip()
        if not port:
            self.log_lbl.config(text="请先选择串口")
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.1)
            self.stop_evt.clear()
            threading.Thread(target=self._reader_loop, daemon=True).start()
            self.conn_btn.config(text="断开")
            self.status_lbl.config(text=f"已连接 {port}", foreground="#008800")
            self.log_lbl.config(text=f"已连接到 {port} (115200)，正在接收 14 通道 PID 波形...")
        except Exception as exc:
            self.log_lbl.config(text=f"打开 {port} 失败: {exc}")

    def _disconnect(self):
        self.stop_evt.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.conn_btn.config(text="连接")
        self.status_lbl.config(text="未连接", foreground="#cc0000")

    def _reader_loop(self):
        while not self.stop_evt.is_set() and self.ser and self.ser.is_open:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("PID:"):
                    parts = line[4:].split(",")
                    if len(parts) == 14:
                        vals = [float(x) for x in parts]
                        self.rx_queue.put(("pid", vals))
                        continue
                self.rx_queue.put(("msg", line))
            except Exception as exc:
                self.rx_queue.put(("err", str(exc)))
                break

    def _send_cmd(self, cmd: str):
        if not (self.ser and self.ser.is_open):
            self.log_lbl.config(text="未连接串口，无法发送命令")
            return
        try:
            self.ser.write((cmd.strip() + "\r\n").encode("ascii"))
            self.log_lbl.config(text=f">> 已发送: {cmd}")
        except Exception as exc:
            self.log_lbl.config(text=f"发送失败: {exc}")

    def _send_custom(self):
        txt = self.cmd_entry.get().strip()
        if txt:
            self._send_cmd(txt)
            self.cmd_entry.delete(0, tk.END)

    def _toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.config(text="继续波形" if self.paused else "暂停波形")

    def _clear_all(self):
        self.left_panel.clear()
        self.right_panel.clear()

    def _poll_ui(self):
        updated = False
        while True:
            try:
                kind, payload = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "pid":
                if not self.paused:
                    self.left_panel.append_sample(payload)
                    self.right_panel.append_sample(payload)
                    updated = True
            elif kind == "msg":
                self.log_lbl.config(text=f"回显: {payload}")
            elif kind == "err":
                self.log_lbl.config(text=f"串口异常: {payload}")
                self._disconnect()
        if updated or not self.paused:
            auto = self.auto_scale_var.get()
            self.left_panel.redraw(auto)
            self.right_panel.redraw(auto)
        self.after(40, self._poll_ui)

    def _on_close(self):
        self._disconnect()
        self.destroy()


if __name__ == "__main__":
    app = PidWaveformApp()
    app.mainloop()
