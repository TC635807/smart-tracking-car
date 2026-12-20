#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Ackermann 小车 蓝牙上位机（Tkinter）

功能：
  1. 方向遥控（单字节协议，按下即走、松开即停）
       0x41 前进  0x42 后退  0x43 左转  0x44 右转
       0x45 左前  0x46 右前  0x47 左后  0x48 右后  0x5A 停止
  2. 开环占空比      !P <左> <右>
  3. 舵机脉宽/角度   !U <us> / !A <deg>
  4. 闭环目标速度    !V <m/s> / !W <rad/s> / !C
  5. 状态与 PID      !Q / !D
  6. PID 遥测帧      !T 1 打开（100ms 一帧），实时画速度曲线
       帧格式：AA 55 | 01 | 24 | 12 x int16 LE | XOR
       每通道：目标rpm, 实测rpm, out*100, pout*100, iout*100, dout*100

依赖：
  pip install pyserial
  （tkinter 随 Python 自带）

用法：
  python bt_control.py
  先点"刷新"，选蓝牙对应的 COM 口，点"连接"。
  Bluetooth 使用 9600 和 ! 命令；USB 调试口使用 115200 和无前缀命令。
  PID 参数通过 K 读写，仅 RAM 生效；模块上电不自动改名。
"""

import math
import os
import queue
import sys

_tcl_dir = os.path.join(sys.base_prefix, "tcl", "tcl8.6")
_tk_dir = os.path.join(sys.base_prefix, "tcl", "tk8.6")
if os.path.isfile(os.path.join(_tcl_dir, "init.tcl")):
    os.environ.setdefault("TCL_LIBRARY", _tcl_dir)
if os.path.isfile(os.path.join(_tk_dir, "tk.tcl")):
    os.environ.setdefault("TK_LIBRARY", _tk_dir)
import re
import threading
import tkinter as tk
from collections import deque
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None
    list_ports = None

PI = 3.14159265
WHEEL_PERIMETER_M = PI * 0.0835     # 轮径 0.0835m（实测 8.35 cm）
CONNECTION_BAUD = {"USB": 115200, "Bluetooth": 9600}
MAX_POINTS = 600                    # 10Hz 下约 60 秒

REMOTE_CODES = {
    "左前": 0x45,
    "前进": 0x41,
    "右前": 0x46,
    "左转": 0x43,
    "停止": 0x5A,
    "右转": 0x44,
    "左后": 0x47,
    "后退": 0x42,
    "右后": 0x48,
}
STOP_CODE = 0x5A
REPEAT_MS = 40                      # 按住时重发间隔：5 个 0x41 约 0.3s 完成解锁

# 键盘遥控：闭环下发 "!J <v> <w>"，W/S 前后、A/D 左右，可同时按
JOY_SPEED_MPS = 0.30
JOY_TURN_RADS = 1.0
JOY_CREEP_MPS = 0.18                # 只按转向键时的前进速度（阿克曼不能原地转）
JOY_MS = 50                         # 按住时重发周期


class FrameParser:
    """把串口字节流拆成 ASCII 文本行和二进制遥测帧。"""

    def __init__(self, on_frame, on_text):
        self.buf = bytearray()
        self.on_frame = on_frame
        self.on_text = on_text

    def feed(self, data):
        self.buf.extend(data)
        texts = []
        while True:
            idx = self.buf.find(b"\xaa\x55")
            if idx < 0:
                # 只保留真正可能构成半个帧头的 AA；普通文本末尾应立即交付。
                end = len(self.buf) - (1 if self.buf.endswith(b"\xaa") else 0)
                if end:
                    texts.append(bytes(self.buf[:end]))
                    del self.buf[:end]
                break
            if idx > 0:
                texts.append(bytes(self.buf[:idx]))
                del self.buf[:idx]
            if len(self.buf) < 5:
                break
            length = self.buf[3]
            total = 4 + length + 1
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            chk = 0
            for b in frame[2:total - 1]:
                chk ^= b
            if chk == frame[-1]:
                del self.buf[:total]
                self.on_frame(frame)
            else:
                # 校验错：丢掉帧头继续找
                texts.append(bytes(self.buf[:1]))
                del self.buf[:1]
        if texts:
            self.on_text(b"".join(texts))


class App:
    def __init__(self, root):
        self.root = root
        self.root.title("Ackermann 小车上位机")
        self.root.geometry("1120x820")
        self.root.minsize(1000, 760)

        self.ser = None
        self.connection_mode = "Bluetooth"
        self._text_pending = ""
        self.reader = None
        self.stop_event = threading.Event()
        self.rx_queue = queue.Queue()
        self.parser = FrameParser(self._bg_frame, self._bg_text)

        self.samples = deque(maxlen=MAX_POINTS)   # (tgtL, realL, tgtR, realR) m/s
        self.telemetry_on = False

        self._repeat_code = None       # 当前按住的方向码
        self._repeat_after = None      # after() 句柄

        self._keys = set()             # 键盘当前按住的方向键
        self._joy_after = None

        self._build_ui()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self._poll)

        self.root.bind("<KeyPress>", self._on_key_press)
        self.root.bind("<KeyRelease>", self._on_key_release)
        self.root.bind("<FocusOut>", lambda e: self.root.after_idle(self._check_keyboard_focus))
        self.root.bind("<FocusIn>", lambda e: self.root.after_idle(self._check_keyboard_focus))

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        top = ttk.Frame(self.root, padding=(8, 6))
        top.pack(fill="x")

        ttk.Label(top, text="串口:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=16,
                                       state="readonly")
        self.port_combo.pack(side="left", padx=4)

        ttk.Button(top, text="刷新", command=self.refresh_ports).pack(side="left")
        self.connect_btn = ttk.Button(top, text="连接", command=self.toggle_connect)
        self.connect_btn.pack(side="left", padx=6)

        ttk.Label(top, text="连接方式:").pack(side="left", padx=(8, 0))
        self.mode_var = tk.StringVar(value="Bluetooth")
        self.mode_combo = ttk.Combobox(top, textvariable=self.mode_var,
                                      values=tuple(CONNECTION_BAUD), width=10, state="readonly")
        self.mode_combo.pack(side="left", padx=4)
        ttk.Label(top, text="USB 115200 / 蓝牙 9600").pack(side="left")
        self.conn_label = ttk.Label(top, text="未连接", foreground="#b00")
        self.conn_label.pack(side="left", padx=10)

        body = ttk.Frame(self.root, padding=(8, 0, 8, 8))
        body.pack(fill="both", expand=True)

        left = ttk.Frame(body, width=330)
        left.pack(side="left", fill="y")
        left.pack_propagate(False)

        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True, padx=(10, 0))

        self._build_controls(left)
        self._build_pid_controls(right)
        self._build_plot(right)

    def _build_controls(self, parent):
        # --- 遥控 ---
        remote = ttk.LabelFrame(parent, text="方向遥控（蓝牙首次先按住前进解锁）",
                                padding=6)
        remote.pack(fill="x", pady=(0, 6))
        for r, row in enumerate((
                ("左前", "前进", "右前"),
                ("左转", "停止", "右转"),
                ("左后", "后退", "右后"))):
            for c, name in enumerate(row):
                b = ttk.Button(remote, text=name)
                b.grid(row=r, column=c, padx=3, pady=3, sticky="nsew")
                self._bind_momentary(b, REMOTE_CODES[name])
        for c in range(3):
            remote.columnconfigure(c, weight=1)

        ttk.Button(parent, text="键盘接管（WASD / 方向键）", command=self.take_keyboard).pack(fill="x")
        self.keyboard_label = ttk.Label(parent,
            text="输入框内不遥控；点键盘接管后操作。松键/切出窗口停车，空格急停。",
            wraplength=310, foreground="#555")
        self.keyboard_label.pack(fill="x", pady=(2, 6))

        # --- 开环占空比 ---
        duty = ttk.LabelFrame(parent, text="电机占空比（开环）", padding=6)
        duty.pack(fill="x", pady=(0, 6))
        ttk.Label(duty, text="左轮 %").grid(row=0, column=0, sticky="w")
        self.duty_l = ttk.Entry(duty, width=8)
        self.duty_l.insert(0, "30")
        self.duty_l.grid(row=0, column=1, padx=4)
        ttk.Label(duty, text="右轮 %").grid(row=1, column=0, sticky="w")
        self.duty_r = ttk.Entry(duty, width=8)
        self.duty_r.insert(0, "30")
        self.duty_r.grid(row=1, column=1, padx=4)
        ttk.Button(duty, text="发送 P", command=self.send_duty).grid(
            row=0, column=2, rowspan=2, padx=6, sticky="ns")

        # --- 舵机 ---
        servo = ttk.LabelFrame(parent, text="舵机 PWM", padding=6)
        servo.pack(fill="x", pady=(0, 6))
        ttk.Label(servo, text="脉宽 us").grid(row=0, column=0, sticky="w")
        self.servo_us = ttk.Entry(servo, width=8)
        self.servo_us.insert(0, "1500")
        self.servo_us.grid(row=0, column=1, padx=4)
        ttk.Button(servo, text="发送 U", command=self.send_servo_us).grid(
            row=0, column=2, padx=4)
        ttk.Label(servo, text="角度 °").grid(row=1, column=0, sticky="w")
        self.servo_deg = ttk.Entry(servo, width=8)
        self.servo_deg.insert(0, "0")
        self.servo_deg.grid(row=1, column=1, padx=4)
        ttk.Button(servo, text="发送 A", command=self.send_servo_deg).grid(
            row=1, column=2, padx=4)

        # --- 闭环 ---
        closed = ttk.LabelFrame(parent, text="闭环（逆解）", padding=6)
        closed.pack(fill="x", pady=(0, 6))
        ttk.Label(closed, text="速度 m/s").grid(row=0, column=0, sticky="w")
        self.speed_var = ttk.Entry(closed, width=8)
        self.speed_var.insert(0, "0.20")
        self.speed_var.grid(row=0, column=1, padx=4)
        ttk.Button(closed, text="发送 V", command=self.send_speed).grid(
            row=0, column=2, padx=4)
        ttk.Label(closed, text="角速度 rad/s").grid(row=1, column=0, sticky="w")
        self.yaw_var = ttk.Entry(closed, width=8)
        self.yaw_var.insert(0, "0.0")
        self.yaw_var.grid(row=1, column=1, padx=4)
        ttk.Button(closed, text="发送 W", command=self.send_yaw).grid(
            row=1, column=2, padx=4)
        ttk.Button(closed, text="恢复自动 C", command=lambda: self.send("C")).grid(
            row=2, column=0, columnspan=2, pady=(4, 0), sticky="ew")
        ttk.Button(closed, text="停车 S", command=lambda: self.send("S")).grid(
            row=2, column=2, pady=(4, 0), sticky="ew")

        # --- 数据 ---
        data = ttk.LabelFrame(parent, text="数据", padding=6)
        data.pack(fill="x")
        row = ttk.Frame(data)
        row.pack(fill="x")
        ttk.Button(row, text="状态 Q", command=lambda: self.send("Q")).pack(
            side="left", expand=True, fill="x")
        ttk.Button(row, text="PID 数据 D", command=lambda: self.send("D")).pack(
            side="left", expand=True, fill="x", padx=4)
        self.telem_btn = ttk.Button(data, text="打开 PID 遥测 !T 1",
                                    command=self.toggle_telemetry)
        self.telem_btn.pack(fill="x", pady=(4, 0))

        self.live_label = ttk.Label(parent, text="L: --    R: --", justify="left")
        self.live_label.pack(fill="x", pady=(6, 0))

    def _build_pid_controls(self, parent):
        panel = ttk.LabelFrame(parent, text="速度环 PID 在线调参（RAM生效，重启恢复默认）", padding=6)
        panel.pack(fill="x", pady=(0, 6))
        self.pid_vars = {}
        self.pid_mode = tk.StringVar(value="position")
        ttk.Label(panel, text="统一PID模式").grid(row=0, column=0, padx=3)
        ttk.Combobox(panel, textvariable=self.pid_mode, values=("position", "incremental"),
                     width=14, state="readonly").grid(row=0, column=1, columnspan=2, padx=3)
        ttk.Button(panel, text="应用双轮模式", command=self.send_pid_mode).grid(row=0, column=3, padx=3)
        ttk.Button(panel, text="读取当前设置", command=lambda: self.send("K")).grid(row=0, column=4)
        for col, text in enumerate(("电机", "Kp", "Ki", "Kd")):
            ttk.Label(panel, text=text).grid(row=1, column=col, padx=3)
        for row, (wheel, name) in enumerate((("L", "左轮"), ("R", "右轮")), 2):
            ttk.Label(panel, text=name).grid(row=row, column=0)
            self.pid_vars[wheel] = [tk.StringVar() for _ in range(3)]
            for col, value in enumerate(self.pid_vars[wheel], 1):
                ttk.Entry(panel, textvariable=value, width=10).grid(row=row, column=col, padx=3, pady=2)
            ttk.Button(panel, text="应用" + name + "增益", command=lambda w=wheel: self.send_pid(w)).grid(row=row, column=4, padx=2)
        self.pid_status = ttk.Label(panel, text="双轮模式始终一致；增益可分别设置，切换模式同时清除双轮旧积分。", foreground="#555")
        self.pid_status.grid(row=4, column=0, columnspan=5, sticky="w", pady=(4, 0))

    def send_pid_mode(self):
        mode = self.pid_mode.get()
        if mode not in ("position", "incremental"):
            messagebox.showerror("PID 模式无效", "请选择 position 或 incremental。")
            return
        self.send("M %s" % mode)
        self.pid_status.configure(text="统一模式已发送，等待固件读回确认。")

    def send_pid(self, wheel):
        try:
            gains = [float(value.get()) for value in self.pid_vars[wheel]]
            if not all(math.isfinite(value) and 0 <= value <= 1000 for value in gains):
                raise ValueError("增益必须是 0~1000 的有限非负数")
        except ValueError:
            messagebox.showerror("PID 参数无效", "Kp、Ki、Kd 必须填写 0~1000 的有限非负数。")
            return
        self.send("K %s %s" % (wheel, " ".join("%.9g" % value for value in gains)))
        self.pid_status.configure(text="已发送，等待固件读回确认。")

    def _handle_text_line(self, line):
        if line.startswith("PID:"):
            parts = line[4:].split(",")
            if len(parts) == 14:
                try:
                    v = [float(x) for x in parts]
                    # 复用蓝牙遥测绘图格式：[tgt_l, real_l, out_l*100, ..., tgt_r, real_r, out_r*100, ...]
                    self._on_pid_frame([
                        v[0], v[1], v[6] * 100.0, v[3] * 100.0, v[4] * 100.0, v[5] * 100.0,
                        v[7], v[8], v[13] * 100.0, v[10] * 100.0, v[11] * 100.0, v[12] * 100.0,
                    ])
                    return
                except ValueError:
                    pass
        self._append_log(line)
        mode_match = re.fullmatch(r"\[PIDMODE\] (position|incremental)", line)
        if mode_match:
            mode = mode_match.group(1)
            self.pid_mode.set(mode)
            self.pid_status.configure(text="双轮统一模式已由固件确认：%s" % mode)
            return
        match = re.fullmatch(r"\[PIDCFG ([LR])\] kp=(\S+) ki=(\S+) kd=(\S+)", line)
        if match:
            wheel = match.group(1)
            try:
                values = [float(value) for value in match.groups()[1:]]
                if not all(math.isfinite(value) for value in values):
                    return
                for var, value in zip(self.pid_vars[wheel], values):
                    var.set("%.6g" % value)
            except ValueError:
                return
            self.pid_status.configure(text="%s轮参数已由固件读回确认。" % ("左" if wheel == "L" else "右"))

    def _build_plot(self, parent):
        plot = ttk.LabelFrame(parent, text="速度曲线（目标 / 实测，m/s）", padding=4)
        plot.pack(fill="both", expand=True)

        self.canvas = tk.Canvas(plot, background="white", height=300,
                                highlightthickness=1, highlightbackground="#ccc")
        self.canvas.pack(fill="both", expand=True)

        log_frame = ttk.LabelFrame(parent, text="串口信息", padding=4)
        log_frame.pack(fill="both", expand=False, pady=(8, 0))

        self.log = tk.Text(log_frame, height=9, wrap="none", state="disabled")
        scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        self.log.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

    def _bind_momentary(self, button, code):
        if code == STOP_CODE:
            button.bind("<ButtonPress-1>", lambda e: self.stop_all())
            return
        button.bind("<ButtonPress-1>", lambda e: self._press(code))
        button.bind("<ButtonRelease-1>", lambda e: self._release())
        button.bind("<Leave>", lambda e: self._release())

    def _press(self, code):
        """按住方向键：立刻发一帧，然后每 REPEAT_MS 重发，
        保证固件能收到连续 5 个 0x41 完成遥控解锁。"""
        self._release()
        self._repeat_code = code
        self.send_raw(code)
        self._repeat_after = self.root.after(REPEAT_MS, self._repeat_send)

    def _repeat_send(self):
        self._repeat_after = None
        if self._repeat_code is None:
            return
        self.send_raw(self._repeat_code)
        self._repeat_after = self.root.after(REPEAT_MS, self._repeat_send)

    def _release(self):
        if self._repeat_after is not None:
            try:
                self.root.after_cancel(self._repeat_after)
            except Exception:
                pass
            self._repeat_after = None
        if self._repeat_code is None:
            return
        self._repeat_code = None
        self.send_raw(STOP_CODE)

    # ------------------------------------------------------ 键盘闭环遥控
    def take_keyboard(self):
        self.root.focus_set()
        self.keyboard_label.configure(text="键盘已接管：WASD / 方向键，可组合；松键停车，空格急停。")

    @staticmethod
    def _control_key(event):
        key = event.keysym.lower()
        aliases = {"up": "w", "down": "s", "left": "a", "right": "d"}
        key = aliases.get(key, key)
        if key not in ("w", "a", "s", "d"):
            key = {87: "w", 65: "a", 83: "s", 68: "d"}.get(getattr(event, "keycode", 0), key)
        return key

    def _on_key_press(self, event):
        if event.keysym.lower() == "space":
            self._keys.clear()
            self._joy_stop()
            return "break"
        key = self._control_key(event)
        if key in ("w", "a", "s", "d"):
            self._joy_key(event, key, True)
            if key in self._keys:
                return "break"

    def _on_key_release(self, event):
        key = self._control_key(event)
        if key in ("w", "a", "s", "d") and key in self._keys:
            self._joy_key(event, key, False)
            return "break"

    def _check_keyboard_focus(self):
        focus = self.root.focus_get()
        if self._keys and (focus is None or isinstance(focus, (tk.Entry, ttk.Entry, tk.Text, tk.Spinbox, ttk.Spinbox))):
            self._keys.clear()
            self._joy_stop()

    def _joy_key(self, event, key, pressed):
        if pressed and isinstance(self.root.focus_get(), (tk.Entry, ttk.Entry, tk.Text, tk.Spinbox, ttk.Spinbox)):
            return
        if pressed:
            self._keys.add(key)
            self._joy_start()
        else:
            self._keys.discard(key)
            if not self._keys:
                self._joy_stop()

    def _joy_start(self):
        if self._joy_after is None:
            self._joy_after = self.root.after(0, self._joy_tick)

    def _joy_tick(self):
        self._joy_after = None
        if not self._keys:
            return
        self._joy_send()
        self._joy_after = self.root.after(JOY_MS, self._joy_tick)

    def _joy_send(self):
        keys = self._keys
        v = (JOY_SPEED_MPS if "w" in keys else 0.0) \
            - (JOY_SPEED_MPS if "s" in keys else 0.0)
        w = (JOY_TURN_RADS if "a" in keys else 0.0) \
            - (JOY_TURN_RADS if "d" in keys else 0.0)
        if w != 0.0:
            if v == 0.0:
                v = JOY_CREEP_MPS        # 只打方向：给一点前进速度才能转弯
            elif v < 0.0:
                v = -JOY_CREEP_MPS       # 倒车打方向，速度收一点
        self.send_silent("J %.3f %.3f" % (v, w))

    def _joy_stop(self):
        if self._joy_after is not None:
            try:
                self.root.after_cancel(self._joy_after)
            except Exception:
                pass
            self._joy_after = None
        self.stop_all()

    def _on_space(self, event):
        if isinstance(self.root.focus_get(), (tk.Entry, ttk.Entry)):
            return
        self._keys.clear()
        self._joy_stop()

    def stop_all(self):
        self.send_raw(STOP_CODE)        # 遥控解锁状态下立即停
        self.send("S")                  # 未解锁 / 开环时也一定停

    # -------------------------------------------------------------- 串口
    def refresh_ports(self):
        ports = []
        port_objs = []
        if list_ports is not None:
            port_objs = list(list_ports.comports())
            ports = [p.device for p in port_objs]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        # 根据端口描述自动匹配 USB (115200) 或 Bluetooth (9600)，防止波特率选错导致指令无响应
        sel = self.port_var.get()
        for p in port_objs:
            if p.device == sel:
                desc = ((p.description or "") + " " + (p.hwid or "")).upper()
                if any(k in desc for k in ("USB", "CH9102", "CH340", "CP210", "FTDI")):
                    self.mode_var.set("USB")
                elif "BTHENUM" in desc or "BLUETOOTH" in desc:
                    self.mode_var.set("Bluetooth")
                break

    def toggle_connect(self):
        if self.ser is not None:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        if serial is None:
            messagebox.showerror("缺少依赖", "请先安装 pyserial：pip install pyserial")
            return
        port = self.port_var.get()
        if not port:
            messagebox.showwarning("未选择串口", "先点刷新，选择一个 COM 口")
            return
        try:
            mode = self.mode_var.get()
            baud = CONNECTION_BAUD[mode]
            self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=1)
            self.connection_mode = mode
        except Exception as exc:
            messagebox.showerror("打开串口失败", str(exc))
            self.ser = None
            return

        self.stop_event.clear()
        self.samples.clear()
        self.parser.buf.clear()
        self._text_pending = ""
        self.reader = threading.Thread(target=self._reader, daemon=True)
        self.reader.start()

        self.connect_btn.configure(text="断开")
        self.conn_label.configure(text="已连接 %s" % port, foreground="#080")
        self.mode_combo.configure(state="disabled")
        self._append_log("已连接 %s @ %d (%s)" % (port, baud, mode))
        self.send("Q")
        self.send("K")
        self.take_keyboard()

    def disconnect(self):
        self._release()
        self._keys.clear()
        if self._joy_after is not None:
            self.root.after_cancel(self._joy_after)
            self._joy_after = None
        if self.ser is not None:
            self.send("S")
        self.stop_event.set()
        ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        self.connect_btn.configure(text="连接")
        self.mode_combo.configure(state="readonly")
        self.conn_label.configure(text="未连接", foreground="#b00")
        self._append_log("已断开")

    def _reader(self):
        while not self.stop_event.is_set():
            ser = self.ser
            if ser is None:
                break
            try:
                data = ser.read(64)
            except Exception:
                break
            if data:
                self.parser.feed(data)
        self.rx_queue.put(("closed", None))

    # ------------------------------------------------------- 数据回调（后台线程）
    def _bg_frame(self, frame):
        if frame[2] != 0x01 or frame[3] != 24:
            return
        vals = struct_unpack(frame[4:4 + 24])
        if vals is None:
            return
        self.rx_queue.put(("frame", vals))

    def _bg_text(self, data):
        text = data.decode("ascii", errors="replace")
        if text:  # 换行可能单独到达，必须保留供主线程拼装完整回复。
            self.rx_queue.put(("text", text))

    # ------------------------------------------------------------ 主线程轮询
    def _poll(self):
        try:
            while True:
                kind, payload = self.rx_queue.get_nowait()
                if kind == "text":
                    self._text_pending += payload
                    while "\n" in self._text_pending:
                        line, self._text_pending = self._text_pending.split("\n", 1)
                        self._handle_text_line(line.rstrip("\r"))
                    if len(self._text_pending) > 4096:
                        self._append_log(self._text_pending)
                        self._text_pending = ""
                elif kind == "frame":
                    self._on_pid_frame(payload)
                elif kind == "closed":
                    if self.ser is not None:
                        self.disconnect()
        except queue.Empty:
            pass

        self._draw_plot()
        self.root.after(50, self._poll)

    def _on_pid_frame(self, vals):
        tgt_l, real_l, out_l = vals[0], vals[1], vals[2] / 100.0
        tgt_r, real_r, out_r = vals[6], vals[7], vals[8] / 100.0

        v_tl = tgt_l * WHEEL_PERIMETER_M / 60.0
        v_rl = real_l * WHEEL_PERIMETER_M / 60.0
        v_tr = tgt_r * WHEEL_PERIMETER_M / 60.0
        v_rr = real_r * WHEEL_PERIMETER_M / 60.0
        self.samples.append((v_tl, v_rl, v_tr, v_rr))

        self.live_label.configure(
            text="L: 目标 %.3f / 实测 %.3f m/s  输出 %.1f%%\n"
                 "R: 目标 %.3f / 实测 %.3f m/s  输出 %.1f%%"
                 % (v_tl, v_rl, out_l, v_tr, v_rr, out_r))

    # ---------------------------------------------------------------- 绘图
    def _draw_plot(self):
        c = self.canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 80 or h < 80:
            return

        left, right, top, bottom = 52, 12, 14, 26
        pw = w - left - right
        ph = h - top - bottom
        c.create_rectangle(left, top, left + pw, top + ph, outline="#bbb")

        data = list(self.samples)
        peak = 0.05
        for s in data:
            for v in s:
                peak = max(peak, abs(v))
        peak = math.ceil(peak * 10.0) / 10.0

        for i in range(5):
            y = top + ph * i / 4.0
            c.create_line(left, y, left + pw, y, fill="#eee")
            val = peak * (1 - i / 2.0)
            c.create_text(left - 6, y, text="%.2f" % val, anchor="e",
                          font=("Consolas", 8), fill="#666")

        c.create_text(left + 4, top - 8, text="m/s", anchor="w",
                      font=("Consolas", 8), fill="#666")

        if len(data) < 2:
            return

        def to_xy(idx, value):
            x = left + (idx / float(MAX_POINTS - 1)) * pw
            y = top + ph * (0.5 - value / (2.0 * peak))
            return x, y

        series = (
            (0, "#1f77b4", None, "L 目标"),
            (1, "#1f77b4", (4, 2), "L 实测"),
            (2, "#d62728", None, "R 目标"),
            (3, "#d62728", (4, 2), "R 实测"),
        )
        start = MAX_POINTS - len(data)
        for idx, color, dash, _name in series:
            pts = []
            for i, s in enumerate(data):
                x, y = to_xy(start + i, s[idx])
                pts.extend((x, y))
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=2, dash=dash)

        lx = left + 8
        for _idx, color, dash, name in series:
            c.create_line(lx, top + 10, lx + 22, top + 10, fill=color,
                          width=2, dash=dash)
            c.create_text(lx + 26, top + 10, text=name, anchor="w",
                          font=("Microsoft YaHei", 8), fill="#333")
            lx += 88

    # ---------------------------------------------------------------- 操作
    def _format_command(self, text):
        return ("!" if self.connection_mode == "Bluetooth" else "") + text

    def send_raw(self, code):
        if self.ser is None:
            return
        if self.connection_mode == "USB":
            targets = {
                0x41: (JOY_SPEED_MPS, 0.0), 0x42: (-JOY_SPEED_MPS, 0.0),
                0x43: (JOY_CREEP_MPS, JOY_TURN_RADS), 0x44: (JOY_CREEP_MPS, -JOY_TURN_RADS),
                0x45: (JOY_SPEED_MPS, JOY_TURN_RADS), 0x46: (JOY_SPEED_MPS, -JOY_TURN_RADS),
                0x47: (-JOY_CREEP_MPS, JOY_TURN_RADS), 0x48: (-JOY_CREEP_MPS, -JOY_TURN_RADS),
            }
            if code == STOP_CODE:
                self.send_silent("S")
            elif code in targets:
                self.send_silent("J %.3f %.3f" % targets[code])
            return
        try:
            self.ser.write(bytes([code]))
        except Exception as exc:
            self._append_log("发送失败: %s" % exc)

    def send(self, text):
        if self.ser is None:
            self._append_log("未连接，无法发送: %s" % text)
            return
        try:
            self.ser.write((self._format_command(text) + "\r\n").encode("ascii"))
            self._append_log(">> " + self._format_command(text))
        except Exception as exc:
            self._append_log("发送失败: %s" % exc)

    def send_silent(self, text):
        """键盘按住时每 50ms 发一次的命令，不写日志"""
        if self.ser is None:
            return
        try:
            self.ser.write((self._format_command(text) + "\r\n").encode("ascii"))
        except Exception as exc:
            self._append_log("发送失败: %s" % exc)

    def send_duty(self):
        left = self.duty_l.get().strip() or "0"
        right = self.duty_r.get().strip() or left
        self.send("P %s %s" % (left, right))

    def send_servo_us(self):
        self.send("U %s" % (self.servo_us.get().strip() or "1500"))

    def send_servo_deg(self):
        self.send("A %s" % (self.servo_deg.get().strip() or "0"))

    def send_speed(self):
        self.send("V %s" % (self.speed_var.get().strip() or "0"))

    def send_yaw(self):
        self.send("W %s" % (self.yaw_var.get().strip() or "0"))

    def toggle_telemetry(self):
        if self.connection_mode != "Bluetooth":
            self._append_log("USART1 已默认实时接收 PID 波形；蓝牙二进制遥测需切换 Bluetooth。")
            return
        self.telemetry_on = not self.telemetry_on
        self.send("T %d" % (1 if self.telemetry_on else 0))
        self.telem_btn.configure(
            text=("关闭 PID 遥测 !T 0" if self.telemetry_on
                  else "打开 PID 遥测 !T 1"))
        if not self.telemetry_on:
            self.samples.clear()

    # ---------------------------------------------------------------- 日志
    def _append_log(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", text + "\n")
        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > 600:
            self.log.delete("1.0", "%d.0" % (lines - 500))
        self.log.see("end")
        self.log.configure(state="disabled")

    def on_close(self):
        self.disconnect()
        self.root.destroy()


def struct_unpack(payload):
    """12 个 int16 小端。"""
    if len(payload) != 24:
        return None
    return [
        int.from_bytes(payload[i:i + 2], "little", signed=True)
        for i in range(0, 24, 2)
    ]


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
