#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""智能小车测速毛刺分析与 PID 对比可视化交互上位机 (USART1 115200 / 100Hz).

功能特性:
  1. [实时串口调试与在线切换演示]
     - 直连 USART1 (默认 COM9, 115200), 自动启用 R 3 (100Hz 高速同步遥测)
     - 一键免重烧实时切换 3 种测速模式:
         F 0: 原始 5ms M法 (任务二原工程基线)
         F 1: 方法一 - 一阶低通滤波 (IIR LPF, 支持 FA 在线调 alpha)
         F 2: 方法二 - 滑动窗口多周期计数测速 (Sliding-Window M-Method, 支持 FW 在线调 W)
     - 同步实时绘制: 转速(目标/原始/生效) + 编码器5ms增量Δc与累计计数 + PID占空比输出
     - 实时计算滑动 2s 窗口波动指标 (标准差 σ / 峰峰值 P-P / PWM 抖动 σ)
     - 一键执行 [在线不停机切换演示 F0→F1→F2] 或 [全自动同参数阶跃对比实验]
  2. [改进前后同参数阶跃对比]
     - 加载并叠加展示 F0 / F1 / F2 同目标速度、同 PID 参数下的实车阶跃与稳态曲线
     - 支持低速/较高速度切换、左/右轮切换、瞬态/稳态视图放大、交互缩放平移与导出 PNG
     - 自动计算并展示波动标准差、峰峰值、PWM抖动、上升时间 tr、调节时间 ts、超调量 OS%
  3. [任务二基线与在线切换回放]
     - 直观展示低速 vs 较高速度编码器计数与 5ms 原始速度曲线，以及 F0→F1→F2 无扰切换全过程
"""
from __future__ import annotations

from collections import deque
import csv
import json
import os
import queue
import statistics
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

_tcl_dir = os.path.join(sys.base_prefix, "tcl", "tcl8.6")
_tk_dir = os.path.join(sys.base_prefix, "tcl", "tk8.6")
if os.path.isfile(os.path.join(_tcl_dir, "init.tcl")):
    os.environ.setdefault("TCL_LIBRARY", _tcl_dir)
if os.path.isfile(os.path.join(_tk_dir, "tk.tcl")):
    os.environ.setdefault("TK_LIBRARY", _tk_dir)

import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
import numpy as np
import serial
import serial.tools.list_ports

matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(SCRIPT_DIR, "experiment_data")

MODE_INFO = {
    0: ("F0 原始 5ms M法", "#d62728"),
    1: ("F1 方法一: 一阶低通 LPF", "#1f77b4"),
    2: ("F2 方法二: 滑动窗口测速", "#2ca02c"),
}

CSV_HEADERS = [
    "pc_t_s", "mcu_t_ms", "mode",
    "L_cnt", "L_delta", "L_raw_rpm", "L_rpm", "L_tgt_rpm", "L_out",
    "R_cnt", "R_delta", "R_raw_rpm", "R_rpm", "R_tgt_rpm", "R_out",
]

LIVE_MAX_PTS = 800  # 8 seconds at 100Hz


def parse_spd_line(line: str) -> Optional[List[float]]:
    if not line.startswith("SPD:"):
        return None
    parts = line[4:].split(",")
    if len(parts) != 14:
        return None
    try:
        return [float(x) for x in parts]
    except ValueError:
        return None


def load_csv_dict(path: str) -> Dict[str, np.ndarray]:
    cols: Dict[str, List[float]] = {}
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for h in reader.fieldnames or []:
            cols[h] = []
        for row in reader:
            for h, v in row.items():
                cols[h].append(float(v))
    return {k: np.array(v, dtype=float) for k, v in cols.items()}


def compute_metrics_from_dict(d: Dict[str, np.ndarray], wheel: str) -> Dict[str, float]:
    tgt_arr = d[f"{wheel}_tgt_rpm"]
    if len(tgt_arr) == 0 or np.max(tgt_arr) <= 1.0:
        return {}
    step_idx = int(np.argmax(tgt_arr > 1.0))
    rel_t = d["mcu_t_ms"][step_idx:] - d["mcu_t_ms"][step_idx]
    rpm = d[f"{wheel}_rpm"][step_idx:]
    out = d[f"{wheel}_out"][step_idx:]
    target = float(np.max(tgt_arr[step_idx:]))

    ss_mask = rel_t >= 1500.0
    if int(np.sum(ss_mask)) < 20:
        ss_mask = np.arange(len(rel_t)) >= len(rel_t) // 2
    ss_rpm = rpm[ss_mask]
    ss_out = out[ss_mask]

    ss_mean = float(np.mean(ss_rpm))
    ss_std = float(np.std(ss_rpm, ddof=1)) if len(ss_rpm) > 1 else 0.0
    ss_pp = float(np.ptp(ss_rpm)) if len(ss_rpm) > 0 else 0.0
    out_std = float(np.std(ss_out, ddof=1)) if len(ss_out) > 1 else 0.0

    t10_idx = np.where(rpm >= 0.10 * target)[0]
    t90_idx = np.where(rpm >= 0.90 * target)[0]
    t10 = float(rel_t[t10_idx[0]]) if len(t10_idx) else np.nan
    t90 = float(rel_t[t90_idx[0]]) if len(t90_idx) else np.nan
    tr = (t90 - t10) if (not np.isnan(t10) and not np.isnan(t90)) else np.nan

    trans = rpm[rel_t <= 1500.0]
    peak = float(np.max(trans)) if len(trans) else ss_mean
    os_pct = max(0.0, (peak - target) / target * 100.0) if target > 0 else 0.0

    band = max(0.05 * target, 3.0)
    outside = np.where(np.abs(rpm - target) > band)[0]
    if len(outside) == 0:
        ts = 0.0
    elif outside[-1] >= len(rel_t) - 1:
        ts = float(rel_t[-1])  # did not settle inside band
    else:
        ts = float(rel_t[outside[-1] + 1])

    return {
        "target": target,
        "mean": ss_mean,
        "std": ss_std,
        "pp": ss_pp,
        "out_std": out_std,
        "tr": tr,
        "ts": ts,
        "os": os_pct,
        "band": band,
        "unsettled": bool(len(outside) > 0 and outside[-1] >= len(rel_t) - 3),
    }


class SpeedGlitchStudioApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("智能循迹小车 — 测速毛刺改善与 PID 实时交互对比平台 (USART1 100Hz)")
        self.geometry("1420x860")
        self.minsize(1180, 740)

        # Serial state
        self.ser: Optional[serial.Serial] = None
        self.stop_evt = threading.Event()
        self.rx_queue: queue.Queue[Tuple[str, object]] = queue.Queue()
        self.paused = False
        self.auto_running = False
        self.recording_buf: Optional[List[List[float]]] = None
        self.recording_t0: float = 0.0
        self.record_lock = threading.Lock()

        # Live rolling data buffers (100Hz)
        self.t0_mcu: Optional[float] = None
        self.buf_t = deque(maxlen=LIVE_MAX_PTS)
        self.buf_mode = deque(maxlen=LIVE_MAX_PTS)
        self.buf_l_cnt = deque(maxlen=LIVE_MAX_PTS)
        self.buf_l_d = deque(maxlen=LIVE_MAX_PTS)
        self.buf_l_raw = deque(maxlen=LIVE_MAX_PTS)
        self.buf_l_rpm = deque(maxlen=LIVE_MAX_PTS)
        self.buf_l_tgt = deque(maxlen=LIVE_MAX_PTS)
        self.buf_l_out = deque(maxlen=LIVE_MAX_PTS)
        self.buf_r_cnt = deque(maxlen=LIVE_MAX_PTS)
        self.buf_r_d = deque(maxlen=LIVE_MAX_PTS)
        self.buf_r_raw = deque(maxlen=LIVE_MAX_PTS)
        self.buf_r_rpm = deque(maxlen=LIVE_MAX_PTS)
        self.buf_r_tgt = deque(maxlen=LIVE_MAX_PTS)
        self.buf_r_out = deque(maxlen=LIVE_MAX_PTS)
        self.full_live_log: List[List[float]] = []

        self.hz_count = 0
        self.hz_last_ts = time.perf_counter()
        self.cur_mode_id = 0

        # Loaded comparison datasets
        self.compare_datasets: Dict[str, Dict[int, Dict[str, np.ndarray]]] = {}
        self.live_switch_data: Optional[Dict[str, np.ndarray]] = None

        self._build_ui()
        self._refresh_ports()
        self._load_disk_datasets()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

        # Auto-select COM9 if available
        if "COM9" in self.port_cb["values"]:
            self.port_var.set("COM9")

        self.after(45, self._ui_tick)

    # ------------------------------------------------------------------ UI Build
    def _build_ui(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except Exception:
            pass

        # === Top global toolbar ===
        top = ttk.Frame(self, padding=(10, 6))
        top.pack(fill=tk.X)

        ttk.Label(top, text="串口:", font=("Microsoft YaHei UI", 9, "bold")).pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=10, state="readonly")
        self.port_cb.pack(side=tk.LEFT, padx=(4, 4))
        ttk.Button(top, text="刷新", width=6, command=self._refresh_ports).pack(side=tk.LEFT, padx=(0, 6))

        ttk.Label(top, text="115200 8N1").pack(side=tk.LEFT, padx=(0, 8))
        self.conn_btn = ttk.Button(top, text="连接串口", width=9, command=self._toggle_connect)
        self.conn_btn.pack(side=tk.LEFT, padx=(0, 8))

        self.conn_status = ttk.Label(top, text="● 未连接", foreground="#cc0000", font=("Microsoft YaHei UI", 9, "bold"))
        self.conn_status.pack(side=tk.LEFT, padx=(0, 12))

        self.hz_lbl = ttk.Label(top, text="0 Hz", width=9, foreground="#555555", font=("Consolas", 9, "bold"))
        self.hz_lbl.pack(side=tk.LEFT, padx=(0, 12))

        self.active_mode_badge = tk.Label(
            top, text="当前测速: F0 原始 5ms M法", bg="#fdecea", fg="#b71c1c",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=2, relief=tk.GROOVE
        )
        self.active_mode_badge.pack(side=tk.LEFT, padx=(0, 12))

        self.estop_btn = tk.Button(
            top, text=" 急停 S ", bg="#d62728", fg="white", activebackground="#a00000",
            font=("Microsoft YaHei UI", 10, "bold"), padx=12, pady=2, command=self._emergency_stop
        )
        self.estop_btn.pack(side=tk.RIGHT, padx=(8, 0))

        self.log_var = tk.StringVar(value="就绪：可点击 [连接串口] 进行实车 100Hz 调试，或直接切换到对比标签页查看实车数据。")
        ttk.Label(top, textvariable=self.log_var, foreground="#333333").pack(side=tk.RIGHT, padx=8)

        # === Main Notebook ===
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.tab_live = ttk.Frame(self.nb)
        self.tab_compare = ttk.Frame(self.nb)
        self.tab_baseline = ttk.Frame(self.nb)

        self.nb.add(self.tab_live, text="  1. 实时串口调试 & 在线切换演示  ")
        self.nb.add(self.tab_compare, text="  2. 改进前后同参数阶跃对比 & 指标分析  ")
        self.nb.add(self.tab_baseline, text="  3. 任务二基线 (低/高速) & 切换回放  ")

        self._build_live_tab()
        self._build_compare_tab()
        self._build_baseline_tab()

    # ------------------------------------------------------------ Tab 1: Live
    def _build_live_tab(self) -> None:
        # Left control panel + Right matplotlib live chart
        paned = ttk.PanedWindow(self.tab_live, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        ctrl = ttk.Frame(paned, padding=6, width=320)
        plot_frame = ttk.Frame(paned, padding=4)
        paned.add(ctrl, weight=0)
        paned.add(plot_frame, weight=1)

        # --- Section 1: Speed Filter Mode Switch ---
        f_mode = ttk.LabelFrame(ctrl, text="测速改善方法（串口实时免重烧切换）", padding=8)
        f_mode.pack(fill=tk.X, pady=(0, 8))

        self.mode_btns: Dict[int, tk.Button] = {}
        btn_specs = [
            (0, "F0  原始 5ms M法（改进前基线）", "#fdecea", "#b71c1c"),
            (1, "F1  方法一：一阶低通滤波 (LPF)", "#e8f1fb", "#0d47a1"),
            (2, "F2  方法二：滑动窗口计数测速", "#eaf7ea", "#1b5e20"),
        ]
        for mid, text, bg, fg in btn_specs:
            b = tk.Button(
                f_mode, text=text, bg=bg, fg=fg, font=("Microsoft YaHei UI", 9, "bold"),
                anchor="w", padx=8, pady=5, relief=tk.RAISED,
                command=lambda m=mid: self._switch_filter_mode(m)
            )
            b.pack(fill=tk.X, pady=3)
            self.mode_btns[mid] = b

        # Filter parameter row
        fp = ttk.Frame(f_mode)
        fp.pack(fill=tk.X, pady=(6, 0))
        ttk.Label(fp, text="LPF α:").grid(row=0, column=0, sticky="w")
        self.alpha_var = tk.StringVar(value="0.25")
        ttk.Entry(fp, textvariable=self.alpha_var, width=7).grid(row=0, column=1, padx=4)
        ttk.Button(fp, text="应用 FA", width=8, command=self._apply_alpha).grid(row=0, column=2, padx=2)

        ttk.Label(fp, text="窗口 W:").grid(row=1, column=0, sticky="w", pady=(4, 0))
        self.win_var = tk.StringVar(value="4")
        ttk.Entry(fp, textvariable=self.win_var, width=7).grid(row=1, column=1, padx=4, pady=(4, 0))
        ttk.Button(fp, text="应用 FW", width=8, command=self._apply_win).grid(row=1, column=2, padx=2, pady=(4, 0))
        self.win_ms_lbl = ttk.Label(fp, text="(=20ms)", foreground="#555555")
        self.win_ms_lbl.grid(row=1, column=3, sticky="w", pady=(4, 0))

        # --- Section 2: PID & Speed Control ---
        f_pid = ttk.LabelFrame(ctrl, text="PID 参数与目标车速（请先架空车轮）", padding=8)
        f_pid.pack(fill=tk.X, pady=(0, 8))

        g = ttk.Frame(f_pid)
        g.pack(fill=tk.X)
        ttk.Label(g, text="Kp").grid(row=0, column=0)
        ttk.Label(g, text="Ki").grid(row=0, column=1)
        ttk.Label(g, text="Kd").grid(row=0, column=2)
        self.kp_var = tk.StringVar(value="0.45")
        self.ki_var = tk.StringVar(value="0.06")
        self.kd_var = tk.StringVar(value="0.03")
        ttk.Entry(g, textvariable=self.kp_var, width=7).grid(row=1, column=0, padx=3)
        ttk.Entry(g, textvariable=self.ki_var, width=7).grid(row=1, column=1, padx=3)
        ttk.Entry(g, textvariable=self.kd_var, width=7).grid(row=1, column=2, padx=3)
        ttk.Button(g, text="下发双轮 K", command=self._apply_pid).grid(row=1, column=3, padx=(6, 0))

        sp = ttk.Frame(f_pid)
        sp.pack(fill=tk.X, pady=(8, 0))
        ttk.Button(sp, text="低速 0.18", width=9, command=lambda: self._run_speed(0.18)).pack(side=tk.LEFT, padx=2)
        ttk.Button(sp, text="高速 0.42", width=9, command=lambda: self._run_speed(0.42)).pack(side=tk.LEFT, padx=2)
        self.custom_v_var = tk.StringVar(value="0.25")
        ttk.Entry(sp, textvariable=self.custom_v_var, width=6).pack(side=tk.LEFT, padx=(6, 2))
        ttk.Button(sp, text="设速V", width=6, command=self._run_custom_speed).pack(side=tk.LEFT)

        # --- Section 3: One-Click Video Demo Scripts ---
        f_demo = ttk.LabelFrame(ctrl, text="视频演示与全自动实验", padding=8)
        f_demo.pack(fill=tk.X, pady=(0, 8))

        self.demo_switch_btn = tk.Button(
            f_demo, text="▶ 在线不停机切换演示 (F0→F1→F2, 9s)",
            bg="#1565c0", fg="white", font=("Microsoft YaHei UI", 9, "bold"),
            pady=5, command=self._start_live_switch_demo
        )
        self.demo_switch_btn.pack(fill=tk.X, pady=3)

        self.demo_auto_btn = tk.Button(
            f_demo, text="▶ 一键全自动同参数对比 (低速/当前速)",
            bg="#2e7d32", fg="white", font=("Microsoft YaHei UI", 9, "bold"),
            pady=5, command=self._start_auto_compare
        )
        self.demo_auto_btn.pack(fill=tk.X, pady=3)

        # --- Section 4: View Options ---
        f_view = ttk.LabelFrame(ctrl, text="显示与记录", padding=8)
        f_view.pack(fill=tk.X, pady=(0, 8))

        r1 = ttk.Frame(f_view)
        r1.pack(fill=tk.X)
        ttk.Label(r1, text="监测车轮:").pack(side=tk.LEFT)
        self.live_wheel_var = tk.StringVar(value="L")
        ttk.Radiobutton(r1, text="左轮", variable=self.live_wheel_var, value="L").pack(side=tk.LEFT, padx=4)
        ttk.Radiobutton(r1, text="右轮", variable=self.live_wheel_var, value="R").pack(side=tk.LEFT, padx=4)

        self.show_raw_bg_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(f_view, text="叠加显示原始 5ms 锯齿曲线（强烈推荐）", variable=self.show_raw_bg_var).pack(anchor="w", pady=(4, 0))

        r2 = ttk.Frame(f_view)
        r2.pack(fill=tk.X, pady=(6, 0))
        self.pause_btn = ttk.Button(r2, text="暂停", width=7, command=self._toggle_pause)
        self.pause_btn.pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="清空", width=7, command=self._clear_live).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="计数清零", width=8, command=lambda: self._send_cmd("Z")).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="导出CSV", width=8, command=self._export_live_csv).pack(side=tk.LEFT, padx=2)

        # --- Section 5: Live Rolling 2s Stats ---
        f_stat = ttk.LabelFrame(ctrl, text="近 2 秒实时统计指标", padding=8)
        f_stat.pack(fill=tk.BOTH, expand=True)

        self.stat_labels: Dict[str, ttk.Label] = {}
        stat_items = [
            ("tgt", "目标转速 (RPM):"),
            ("mean", "实测均值 (RPM):"),
            ("std", "稳态波动 σ (RPM):"),
            ("pp", "峰峰值 P-P (RPM):"),
            ("raw_std", "原始5ms σ (RPM):"),
            ("out_std", "PWM 输出波动 σ (%):"),
            ("delta", "5ms 增量 Δc:"),
        ]
        for idx, (k, txt) in enumerate(stat_items):
            ttk.Label(f_stat, text=txt).grid(row=idx, column=0, sticky="w", pady=2)
            lbl = ttk.Label(f_stat, text="--", font=("Consolas", 10, "bold"), foreground="#1a237e")
            lbl.grid(row=idx, column=1, sticky="e", padx=(10, 0), pady=2)
            self.stat_labels[k] = lbl
        f_stat.columnconfigure(1, weight=1)

        # --- Right Matplotlib Live Figure ---
        self.live_fig = Figure(figsize=(9.5, 7.2), dpi=100)
        self.ax_l_rpm = self.live_fig.add_subplot(311)
        self.ax_l_enc = self.live_fig.add_subplot(312, sharex=self.ax_l_rpm)
        self.ax_l_cnt = self.ax_l_enc.twinx()
        self.ax_l_out = self.live_fig.add_subplot(313, sharex=self.ax_l_rpm)
        self.live_fig.subplots_adjust(left=0.075, right=0.92, top=0.95, bottom=0.07, hspace=0.28)

        # Pre-create lines for fast updates
        self.line_tgt, = self.ax_l_rpm.plot([], [], "k--", lw=1.3, label="目标转速")
        self.line_raw, = self.ax_l_rpm.plot([], [], color="#d62728", lw=0.95, alpha=0.38, label="原始 5ms 转速 (背景对照)")
        self.line_rpm, = self.ax_l_rpm.plot([], [], color="#1f77b4", lw=2.0, label="当前反馈转速 (送入PID)")
        self.ax_l_rpm.set_ylabel("转速 (RPM)")
        self.ax_l_rpm.set_title("实时转速与毛刺抑制效果 (100 Hz)", fontsize=10, fontweight="bold")
        self.ax_l_rpm.grid(True, alpha=0.3)
        self.ax_l_rpm.legend(loc="upper left", fontsize=8.5, ncol=3)

        self.line_delta, = self.ax_l_enc.plot([], [], color="#ff7f0e", lw=1.3, drawstyle="steps-post", label="5ms 脉冲增量 Δc")
        self.line_cnt, = self.ax_l_cnt.plot([], [], color="#6a1b9a", lw=1.2, ls="--", alpha=0.75, label="累计编码器计数")
        self.ax_l_enc.set_ylabel("5ms 增量 Δc", color="#d84315")
        self.ax_l_cnt.set_ylabel("累计计数 (counts)", color="#6a1b9a")
        self.ax_l_enc.grid(True, alpha=0.3)
        self.ax_l_enc.legend(loc="upper left", fontsize=8.5)
        self.ax_l_cnt.legend(loc="upper right", fontsize=8.5)

        self.line_out, = self.ax_l_out.plot([], [], color="#2e7d32", lw=1.6, label="PID 输出占空比 (%)")
        self.ax_l_out.set_ylabel("占空比 (%)")
        self.ax_l_out.set_xlabel("运行时间 t (s)")
        self.ax_l_out.grid(True, alpha=0.3)
        self.ax_l_out.legend(loc="upper left", fontsize=8.5)

        self.live_canvas = FigureCanvasTkAgg(self.live_fig, master=plot_frame)
        self.live_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        tb = NavigationToolbar2Tk(self.live_canvas, plot_frame, pack_toolbar=False)
        tb.update()
        tb.pack(side=tk.BOTTOM, fill=tk.X)

    # ------------------------------------------------------------ Tab 2: Compare
    def _build_compare_tab(self) -> None:
        bar = ttk.Frame(self.tab_compare, padding=(10, 6))
        bar.pack(fill=tk.X)

        ttk.Label(bar, text="工况:", font=("Microsoft YaHei UI", 9, "bold")).pack(side=tk.LEFT)
        self.cmp_speed_var = tk.StringVar(value="low")
        self.cmp_speed_cb = ttk.Combobox(bar, textvariable=self.cmp_speed_var, width=22, state="readonly")
        self.cmp_speed_cb.pack(side=tk.LEFT, padx=(4, 12))
        self.cmp_speed_cb.bind("<<ComboboxSelected>>", lambda _e: self._redraw_compare())

        ttk.Label(bar, text="车轮:").pack(side=tk.LEFT)
        self.cmp_wheel_var = tk.StringVar(value="L")
        ttk.Radiobutton(bar, text="左轮", variable=self.cmp_wheel_var, value="L", command=self._redraw_compare).pack(side=tk.LEFT, padx=3)
        ttk.Radiobutton(bar, text="右轮", variable=self.cmp_wheel_var, value="R", command=self._redraw_compare).pack(side=tk.LEFT, padx=(3, 12))

        ttk.Label(bar, text="时间窗:").pack(side=tk.LEFT)
        self.cmp_zoom_var = tk.StringVar(value="full")
        for val, label in [("full", "全程 (0~3.2s)"), ("step", "启动瞬态 (0~0.7s)"), ("steady", "稳态细节 (1.5~3.2s)")]:
            ttk.Radiobutton(bar, text=label, variable=self.cmp_zoom_var, value=val, command=self._redraw_compare).pack(side=tk.LEFT, padx=4)

        self.cmp_show_f = {
            0: tk.BooleanVar(value=True),
            1: tk.BooleanVar(value=True),
            2: tk.BooleanVar(value=True),
        }
        ttk.Separator(bar, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=10)
        for mid, txt in [(0, "F0原始"), (1, "F1低通"), (2, "F2滑窗")]:
            ttk.Checkbutton(bar, text=txt, variable=self.cmp_show_f[mid], command=self._redraw_compare).pack(side=tk.LEFT, padx=3)

        ttk.Button(bar, text="重新加载实验数据", command=self._load_disk_datasets).pack(side=tk.RIGHT, padx=4)

        # Figure area
        fig_wrap = ttk.Frame(self.tab_compare)
        fig_wrap.pack(fill=tk.BOTH, expand=True, padx=8)

        self.cmp_fig = Figure(figsize=(12.5, 5.4), dpi=100)
        self.cmp_canvas = FigureCanvasTkAgg(self.cmp_fig, master=fig_wrap)
        self.cmp_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        tb = NavigationToolbar2Tk(self.cmp_canvas, fig_wrap, pack_toolbar=False)
        tb.update()
        tb.pack(side=tk.BOTTOM, fill=tk.X)

        # Metrics comparison table
        tbl_frame = ttk.LabelFrame(self.tab_compare, text="同目标速度、同 PID 参数量化对比表", padding=6)
        tbl_frame.pack(fill=tk.X, padx=8, pady=(4, 6))

        cols = ("mode", "tgt", "mean", "std", "pp", "out_std", "tr", "ts", "os")
        headers = {
            "mode": "测速模式",
            "tgt": "目标 (RPM)",
            "mean": "稳态均值",
            "std": "波动标准差 σ (降幅)",
            "pp": "峰峰值 P-P (降幅)",
            "out_std": "PWM 抖动 σ",
            "tr": "上升时间 tr",
            "ts": "调节时间 ts",
            "os": "超调量 OS%",
        }
        widths = {"mode": 220, "tgt": 90, "mean": 95, "std": 170, "pp": 170, "out_std": 115, "tr": 100, "ts": 125, "os": 95}
        self.cmp_tree = ttk.Treeview(tbl_frame, columns=cols, show="headings", height=4)
        for c in cols:
            self.cmp_tree.heading(c, text=headers[c])
            self.cmp_tree.column(c, width=widths[c], anchor="center" if c != "mode" else "w")
        self.cmp_tree.pack(fill=tk.X)

    # ------------------------------------------------------------ Tab 3: Baseline & Switch
    def _build_baseline_tab(self) -> None:
        bar = ttk.Frame(self.tab_baseline, padding=(10, 6))
        bar.pack(fill=tk.X)
        ttk.Label(bar, text="视图选择:", font=("Microsoft YaHei UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 8))
        self.base_view_var = tk.StringVar(value="baseline")
        ttk.Radiobutton(
            bar, text="任务二原工程基线：低速 (0.18 m/s) vs 较高速度 (0.42 m/s) 编码器计数与速度曲线",
            variable=self.base_view_var, value="baseline", command=self._redraw_baseline
        ).pack(side=tk.LEFT, padx=6)
        ttk.Radiobutton(
            bar, text="恒速不停机在线切换实车回放 (F0 → F1 → F2)",
            variable=self.base_view_var, value="switch", command=self._redraw_baseline
        ).pack(side=tk.LEFT, padx=10)

        fig_wrap = ttk.Frame(self.tab_baseline)
        fig_wrap.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 6))
        self.base_fig = Figure(figsize=(12.5, 6.8), dpi=100)
        self.base_canvas = FigureCanvasTkAgg(self.base_fig, master=fig_wrap)
        self.base_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        tb = NavigationToolbar2Tk(self.base_canvas, fig_wrap, pack_toolbar=False)
        tb.update()
        tb.pack(side=tk.BOTTOM, fill=tk.X)

    # ------------------------------------------------------------ Serial Logic
    def _refresh_ports(self) -> None:
        raw_ports = list(serial.tools.list_ports.comports())
        # Put USB serial ports first
        raw_ports.sort(key=lambda p: (0 if ("CH9102" in p.description or "CH340" in p.description or "USB" in p.description) else 1, p.device))
        names = [p.device for p in raw_ports]
        self.port_cb["values"] = names
        if names and self.port_var.get() not in names:
            self.port_var.set("COM9" if "COM9" in names else names[0])

    def _toggle_connect(self) -> None:
        if self.ser and self.ser.is_open:
            self._disconnect()
            return
        port = self.port_var.get().strip()
        if not port:
            self.log_var.set("请先选择串口")
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.08)
            self.stop_evt.clear()
            threading.Thread(target=self._reader_loop, daemon=True).start()
            self.conn_btn.config(text="断开串口")
            self.conn_status.config(text=f"● 已连接 {port}", foreground="#008800")
            self.log_var.set(f"已连接 {port} (115200)，已开启 100Hz 同步测速遥测 R 3")
            # Enable 100Hz telemetry and query current state
            self._send_cmd("R 3")
            self._send_cmd("F")
            self._send_cmd("K")
        except Exception as exc:
            messagebox.showerror("串口打开失败", f"无法打开 {port}：\n{exc}")

    def _disconnect(self) -> None:
        self.auto_running = False
        self.stop_evt.set()
        if self.ser:
            try:
                self.ser.write(b"S\r\n")
                time.sleep(0.05)
                self.ser.write(b"R 0\r\n")
                time.sleep(0.05)
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.conn_btn.config(text="连接串口")
        self.conn_status.config(text="● 未连接", foreground="#cc0000")
        self.hz_lbl.config(text="0 Hz")

    def _reader_loop(self) -> None:
        while not self.stop_evt.is_set() and self.ser and self.ser.is_open:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                vals = parse_spd_line(line)
                if vals is not None:
                    with self.record_lock:
                        if self.recording_buf is not None:
                            self.recording_buf.append([round(time.perf_counter() - self.recording_t0, 4)] + vals)
                    self.rx_queue.put(("spd", vals))
                else:
                    self.rx_queue.put(("msg", line))
            except Exception as exc:
                self.rx_queue.put(("err", str(exc)))
                break

    def _send_cmd(self, cmd: str) -> bool:
        if not (self.ser and self.ser.is_open):
            self.log_var.set("未连接串口，请先点击 [连接串口]")
            return False
        try:
            self.ser.write((cmd.strip() + "\r\n").encode("ascii"))
            self.ser.flush()
            self.log_var.set(f">> 已发送: {cmd}")
            return True
        except Exception as exc:
            self.log_var.set(f"发送失败: {exc}")
            return False

    def _emergency_stop(self) -> None:
        self.auto_running = False
        self._send_cmd("S")

    def _switch_filter_mode(self, mode_id: int) -> None:
        if self._send_cmd(f"F {mode_id}"):
            self._update_mode_badge(mode_id)

    def _update_mode_badge(self, mode_id: int) -> None:
        self.cur_mode_id = mode_id
        name, color = MODE_INFO.get(mode_id, ("未知", "#333333"))
        bg_map = {0: "#fdecea", 1: "#e8f1fb", 2: "#eaf7ea"}
        self.active_mode_badge.config(text=f"当前测速: {name}", bg=bg_map.get(mode_id, "#eeeeee"), fg=color)
        for mid, btn in self.mode_btns.items():
            btn.config(relief=tk.SUNKEN if mid == mode_id else tk.RAISED, bd=3 if mid == mode_id else 1)
        self.line_rpm.set_color(color)

    def _apply_alpha(self) -> None:
        try:
            a = float(self.alpha_var.get())
            a = max(0.02, min(1.0, a))
            self.alpha_var.set(f"{a:.2f}")
            self._send_cmd(f"FA {a:.2f}")
        except ValueError:
            self.log_var.set("无效的 alpha 数值")

    def _apply_win(self) -> None:
        try:
            w = int(float(self.win_var.get()))
            w = max(1, min(20, w))
            self.win_var.set(str(w))
            self.win_ms_lbl.config(text=f"(={w*5}ms)")
            self._send_cmd(f"FW {w}")
        except ValueError:
            self.log_var.set("无效的窗口长度")

    def _apply_pid(self) -> None:
        try:
            kp = float(self.kp_var.get())
            ki = float(self.ki_var.get())
            kd = float(self.kd_var.get())
            self._send_cmd("M position")
            self._send_cmd(f"K B {kp:.4g} {ki:.4g} {kd:.4g}")
        except ValueError:
            self.log_var.set("无效的 PID 参数")

    def _run_speed(self, v_mps: float) -> None:
        self.custom_v_var.set(f"{v_mps:.2f}")
        self._send_cmd("W 0")
        self._send_cmd(f"V {v_mps:.2f}")

    def _run_custom_speed(self) -> None:
        try:
            v = float(self.custom_v_var.get())
            self._run_speed(max(-0.8, min(0.8, v)))
        except ValueError:
            self.log_var.set("无效的目标速度")

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.pause_btn.config(text="继续" if self.paused else "暂停")

    def _clear_live(self) -> None:
        self.t0_mcu = None
        for dq in (
            self.buf_t, self.buf_mode,
            self.buf_l_cnt, self.buf_l_d, self.buf_l_raw, self.buf_l_rpm, self.buf_l_tgt, self.buf_l_out,
            self.buf_r_cnt, self.buf_r_d, self.buf_r_raw, self.buf_r_rpm, self.buf_r_tgt, self.buf_r_out,
        ):
            dq.clear()
        self.full_live_log.clear()

    def _export_live_csv(self) -> None:
        if not self.full_live_log:
            messagebox.showinfo("提示", "当前没有可导出的实时数据")
            return
        os.makedirs(DATA_DIR, exist_ok=True)
        path = filedialog.asksaveasfilename(
            initialdir=DATA_DIR, defaultextension=".csv",
            initialfile=f"live_capture_{time.strftime('%H%M%S')}.csv",
            filetypes=[("CSV 文件", "*.csv")]
        )
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(CSV_HEADERS)
            w.writerows(self.full_live_log)
        self.log_var.set(f"已导出 {len(self.full_live_log)} 条数据 -> {os.path.basename(path)}")

    # ------------------------------------------------------------ One-Click Demos
    def _start_live_switch_demo(self) -> None:
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("未连接", "请先点击 [连接串口] 连上 COM9！")
            return
        if self.auto_running:
            return
        try:
            v = float(self.custom_v_var.get())
            if abs(v) < 0.05:
                v = 0.18
        except ValueError:
            v = 0.18
        self.auto_running = True
        self._clear_live()
        threading.Thread(target=self._worker_live_switch, args=(v,), daemon=True).start()

    def _worker_live_switch(self, v_mps: float) -> None:
        try:
            self.after(0, lambda: self.log_var.set(f"在线切换演示进行中 (V={v_mps:.2f} m/s): 即将依次运行 F0 -> F1 -> F2 ..."))
            self._apply_pid()
            time.sleep(0.08)
            self._apply_alpha()
            self._apply_win()
            self._send_cmd("S")
            time.sleep(0.6)
            self._send_cmd("Z")
            self._send_cmd("W 0")
            self._send_cmd("F 0")
            self._send_cmd("R 3")
            time.sleep(0.1)

            buf: List[List[float]] = []
            with self.record_lock:
                self.recording_buf = buf
                self.recording_t0 = time.perf_counter()

            self._send_cmd(f"V {v_mps:.2f}")
            for sec, mid, msg in [
                (3.0, 1, "已无扰切换至 F1 (一阶低通滤波)"),
                (3.0, 2, "已无扰切换至 F2 (滑动窗口测速)"),
                (3.0, None, "在线切换演示完成，自动停车"),
            ]:
                t_end = time.time() + sec
                while time.time() < t_end and self.auto_running:
                    time.sleep(0.05)
                if not self.auto_running:
                    break
                if mid is not None:
                    self._send_cmd(f"F {mid}")
                    self.after(0, lambda m=msg: self.log_var.set(m))

            with self.record_lock:
                self.recording_buf = None
            self._send_cmd("S")
            if len(buf) > 50:
                os.makedirs(DATA_DIR, exist_ok=True)
                fpath = os.path.join(DATA_DIR, f"live_switch_{v_mps:.2f}mps_F0_F1_F2.csv")
                with open(fpath, "w", newline="", encoding="utf-8") as f:
                    w = csv.writer(f)
                    w.writerow(CSV_HEADERS)
                    w.writerows(buf)
                self.live_switch_data = load_csv_dict(fpath)
                self.after(0, self._redraw_baseline)
                self.after(0, lambda: self.log_var.set(f"在线切换演示完成并保存 ({len(buf)} 帧)，可在标签页 3 回放！"))
        finally:
            self.auto_running = False

    def _start_auto_compare(self) -> None:
        if not (self.ser and self.ser.is_open):
            messagebox.showwarning("未连接", "请先点击 [连接串口] 连上 COM9！")
            return
        if self.auto_running:
            return
        try:
            v = float(self.custom_v_var.get())
            if abs(v) < 0.05:
                v = 0.18
        except ValueError:
            v = 0.18
        self.auto_running = True
        threading.Thread(target=self._worker_auto_compare, args=(v,), daemon=True).start()

    def _worker_auto_compare(self, v_mps: float) -> None:
        try:
            label = f"live_{v_mps:.2f}mps"
            self.compare_datasets[label] = {}
            self._apply_pid()
            self._apply_alpha()
            self._apply_win()
            time.sleep(0.1)

            for mid, mkey in [(0, "raw"), (1, "lpf"), (2, "win")]:
                if not self.auto_running:
                    break
                self.after(0, lambda m=mid: self.log_var.set(f"全自动对比中 ({v_mps:.2f} m/s): 正在采集 F{m} ({MODE_INFO[m][0]}) ..."))
                self._send_cmd("S")
                time.sleep(0.75)
                self._send_cmd("Z")
                self._send_cmd("W 0")
                self._send_cmd(f"F {mid}")
                self._send_cmd("R 3")
                time.sleep(0.1)

                buf: List[List[float]] = []
                with self.record_lock:
                    self.recording_buf = buf
                    self.recording_t0 = time.perf_counter()

                time.sleep(0.25)
                self._send_cmd(f"V {v_mps:.2f}")
                t_end = time.time() + 3.4
                while time.time() < t_end and self.auto_running:
                    time.sleep(0.05)

                with self.record_lock:
                    self.recording_buf = None
                self._send_cmd("S")

                if len(buf) > 50:
                    os.makedirs(DATA_DIR, exist_ok=True)
                    fpath = os.path.join(DATA_DIR, f"step_live_{v_mps:.2f}mps_F{mid}_{mkey}.csv")
                    with open(fpath, "w", newline="", encoding="utf-8") as f:
                        w = csv.writer(f)
                        w.writerow(CSV_HEADERS)
                        w.writerows(buf)
                    self.compare_datasets[label][mid] = load_csv_dict(fpath)

            def finish_ui():
                self._refresh_compare_combo(select_key=label)
                self._redraw_compare()
                self.nb.select(self.tab_compare)
                self.log_var.set(f"全自动同参数对比完成 (V={v_mps:.2f} m/s)，已自动切换至对比分析页！")
            if self.auto_running:
                self.after(0, finish_ui)
        finally:
            self._send_cmd("S")
            self.auto_running = False

    # ------------------------------------------------------------ UI Poll & Live Redraw
    def _ui_tick(self) -> None:
        got_new = False
        while True:
            try:
                kind, payload = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "spd":
                vals: List[float] = payload  # type: ignore[assignment]
                self.hz_count += 1
                mcu_ms = vals[0]
                fmode = int(vals[1])
                if fmode != self.cur_mode_id:
                    self._update_mode_badge(fmode)
                if not self.paused:
                    if self.t0_mcu is None:
                        self.t0_mcu = mcu_ms
                    t_s = (mcu_ms - self.t0_mcu) / 1000.0
                    self.buf_t.append(t_s)
                    self.buf_mode.append(fmode)
                    self.buf_l_cnt.append(vals[2])
                    self.buf_l_d.append(vals[3])
                    self.buf_l_raw.append(vals[4])
                    self.buf_l_rpm.append(vals[5])
                    self.buf_l_tgt.append(vals[6])
                    self.buf_l_out.append(vals[7])
                    self.buf_r_cnt.append(vals[8])
                    self.buf_r_d.append(vals[9])
                    self.buf_r_raw.append(vals[10])
                    self.buf_r_rpm.append(vals[11])
                    self.buf_r_tgt.append(vals[12])
                    self.buf_r_out.append(vals[13])
                    self.full_live_log.append([round(t_s, 4)] + vals)
                    got_new = True
            elif kind == "msg":
                text = str(payload)
                self.log_var.set(f"MCU: {text}")
            elif kind == "err":
                self.log_var.set(f"串口异常: {payload}")
                self._disconnect()

        now = time.perf_counter()
        if now - self.hz_last_ts >= 0.5:
            hz = self.hz_count / (now - self.hz_last_ts)
            self.hz_lbl.config(text=f"{hz:.0f} Hz")
            self.hz_count = 0
            self.hz_last_ts = now

        if got_new and self.nb.index(self.nb.select()) == 0:
            self._redraw_live()

        self.after(50, self._ui_tick)

    def _redraw_live(self) -> None:
        if len(self.buf_t) < 2:
            return
        t = list(self.buf_t)
        if self.live_wheel_var.get() == "L":
            cnt, d, raw, rpm, tgt, out = (
                list(self.buf_l_cnt), list(self.buf_l_d), list(self.buf_l_raw),
                list(self.buf_l_rpm), list(self.buf_l_tgt), list(self.buf_l_out)
            )
        else:
            cnt, d, raw, rpm, tgt, out = (
                list(self.buf_r_cnt), list(self.buf_r_d), list(self.buf_r_raw),
                list(self.buf_r_rpm), list(self.buf_r_tgt), list(self.buf_r_out)
            )

        self.line_tgt.set_data(t, tgt)
        self.line_rpm.set_data(t, rpm)
        if self.show_raw_bg_var.get():
            self.line_raw.set_data(t, raw)
            self.line_raw.set_visible(True)
        else:
            self.line_raw.set_visible(False)

        self.line_delta.set_data(t, d)
        self.line_cnt.set_data(t, cnt)
        self.line_out.set_data(t, out)

        xmin, xmax = t[0], max(t[-1], t[0] + 1.0)
        self.ax_l_rpm.set_xlim(xmin, xmax)

        vis_rpm = rpm + tgt + (raw if self.show_raw_bg_var.get() else [])
        lo_r, hi_r = min(vis_rpm), max(vis_rpm)
        span_r = max(hi_r - lo_r, 20.0)
        self.ax_l_rpm.set_ylim(lo_r - 0.12 * span_r, hi_r + 0.15 * span_r)

        lo_d, hi_d = min(d), max(d)
        self.ax_l_enc.set_ylim(lo_d - 2, max(hi_d + 2, lo_d + 5))
        lo_c, hi_c = min(cnt), max(cnt)
        self.ax_l_cnt.set_ylim(lo_c - 10, max(hi_c + 10, lo_c + 50))

        lo_o, hi_o = min(out), max(out)
        span_o = max(hi_o - lo_o, 10.0)
        self.ax_l_out.set_ylim(lo_o - 0.15 * span_o, hi_o + 0.15 * span_o)

        self.live_canvas.draw_idle()

        # Rolling 2s stats (last 200 points)
        w = min(200, len(rpm))
        w_rpm = rpm[-w:]
        w_raw = raw[-w:]
        w_out = out[-w:]
        self.stat_labels["tgt"].config(text=f"{tgt[-1]:6.1f}")
        self.stat_labels["mean"].config(text=f"{statistics.mean(w_rpm):6.2f}")
        self.stat_labels["std"].config(text=f"{(statistics.stdev(w_rpm) if w > 1 else 0.0):6.2f}")
        self.stat_labels["pp"].config(text=f"{(max(w_rpm) - min(w_rpm)):6.1f}")
        self.stat_labels["raw_std"].config(text=f"{(statistics.stdev(w_raw) if w > 1 else 0.0):6.2f}")
        self.stat_labels["out_std"].config(text=f"{(statistics.stdev(w_out) if w > 1 else 0.0):6.2f}")
        self.stat_labels["delta"].config(text=f"{int(d[-1]):4d}")

    # ------------------------------------------------------------ Disk Datasets & Tab 2/3
    def _load_disk_datasets(self) -> None:
        self.compare_datasets.clear()
        self.live_switch_data = None
        if not os.path.isdir(DATA_DIR):
            return

        summary_path = os.path.join(DATA_DIR, "summary_metrics.json")
        if os.path.isfile(summary_path):
            with open(summary_path, "r", encoding="utf-8") as f:
                summary = json.load(f)
            for _k, run in summary.get("runs", {}).items():
                sp = run["speed_label"]
                v = run["speed_mps"]
                group = f"{sp} ({v:.2f} m/s)"
                fpath = os.path.join(DATA_DIR, run["file"])
                if os.path.isfile(fpath):
                    self.compare_datasets.setdefault(group, {})[int(run["mode_id"])] = load_csv_dict(fpath)
            sw = summary.get("live_switch_demo", {})
            if sw.get("file"):
                sw_path = os.path.join(DATA_DIR, sw["file"])
                if os.path.isfile(sw_path):
                    self.live_switch_data = load_csv_dict(sw_path)

        self._refresh_compare_combo()
        self._redraw_compare()
        self._redraw_baseline()

    def _refresh_compare_combo(self, select_key: Optional[str] = None) -> None:
        keys = list(self.compare_datasets.keys())
        self.cmp_speed_cb["values"] = keys
        if select_key and select_key in keys:
            self.cmp_speed_var.set(select_key)
        elif keys and self.cmp_speed_var.get() not in keys:
            self.cmp_speed_var.set(keys[0])

    def _redraw_compare(self) -> None:
        self.cmp_fig.clear()
        for item in self.cmp_tree.get_children():
            self.cmp_tree.delete(item)

        group = self.cmp_speed_var.get()
        if group not in self.compare_datasets:
            self.cmp_canvas.draw_idle()
            return

        wheel = self.cmp_wheel_var.get()
        w_cn = "左轮" if wheel == "L" else "右轮"
        zoom = self.cmp_zoom_var.get()
        group_data = self.compare_datasets[group]

        ax1 = self.cmp_fig.add_subplot(211)
        ax2 = self.cmp_fig.add_subplot(212, sharex=ax1)

        if zoom == "step":
            tmin, tmax = -0.05, 0.70
        elif zoom == "steady":
            tmin, tmax = 1.50, 3.30
        else:
            tmin, tmax = -0.10, 3.30

        metrics_by_mode: Dict[int, Dict[str, float]] = {}
        tgt_ref = None
        band_ref = None
        for mid in (0, 1, 2):
            if mid not in group_data:
                continue
            d = group_data[mid]
            m = compute_metrics_from_dict(d, wheel)
            metrics_by_mode[mid] = m
            if tgt_ref is None and m:
                tgt_ref = m["target"]
                band_ref = m["band"]

        if tgt_ref is not None and band_ref is not None:
            ax1.axhline(tgt_ref, color="black", ls="--", lw=1.3, label=f"目标转速 ({tgt_ref:.1f} RPM)")
            ax1.axhspan(tgt_ref - band_ref, tgt_ref + band_ref, color="#cccccc", alpha=0.22, label=f"±{band_ref:.1f} RPM 误差带")

        for mid in (0, 1, 2):
            if mid not in group_data or not self.cmp_show_f[mid].get():
                continue
            d = group_data[mid]
            tgt_arr = d[f"{wheel}_tgt_rpm"]
            idx = int(np.argmax(tgt_arr > 1.0))
            t = (d["mcu_t_ms"] - d["mcu_t_ms"][idx]) / 1000.0
            mask = (t >= tmin) & (t <= tmax)
            name, color = MODE_INFO[mid]
            lw = 1.25 if mid == 0 else 2.1
            alpha = 0.78 if mid == 0 else 0.95
            m = metrics_by_mode.get(mid, {})
            ts_lbl = "未稳" if m.get("unsettled") else f"{m.get('ts', 0):.0f}ms"
            lbl = f"{name} (σ={m.get('std', 0):.2f}, P-P={m.get('pp', 0):.1f}, ts={ts_lbl})"
            ax1.plot(t[mask], d[f"{wheel}_rpm"][mask], color=color, lw=lw, alpha=alpha, label=lbl)
            ax2.plot(t[mask], d[f"{wheel}_out"][mask], color=color, lw=lw * 0.9, alpha=alpha,
                     label=f"{name} PWM 抖动 σ={m.get('out_std', 0):.2f}%")

        ax1.set_title(f"实车同参数对比 — {group} | {w_cn}（支持下方工具栏框选缩放与平移）", fontsize=11, fontweight="bold")
        ax1.set_ylabel("转速 (RPM)")
        ax1.grid(True, alpha=0.3)
        ax1.legend(loc="lower right", fontsize=8.5)

        ax2.set_ylabel("PID 输出占空比 (%)")
        ax2.set_xlabel("阶跃后时间 t (s)")
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc="upper right", fontsize=8.5)

        self.cmp_fig.subplots_adjust(left=0.065, right=0.98, top=0.92, bottom=0.11, hspace=0.26)
        self.cmp_canvas.draw_idle()

        # Populate table with % reductions relative to F0
        base_m = metrics_by_mode.get(0)
        for mid in (0, 1, 2):
            m = metrics_by_mode.get(mid)
            if not m:
                continue
            name, _ = MODE_INFO[mid]
            if base_m and mid != 0 and base_m["std"] > 0:
                std_drop = (1.0 - m["std"] / base_m["std"]) * 100.0
                pp_drop = (1.0 - m["pp"] / base_m["pp"]) * 100.0
                std_str = f"{m['std']:.2f} RPM (-{std_drop:.1f}%)"
                pp_str = f"{m['pp']:.1f} RPM (-{pp_drop:.1f}%)"
            else:
                std_str = f"{m['std']:.2f} RPM (基线)"
                pp_str = f"{m['pp']:.1f} RPM (基线)"
            ts_str = f">{m['ts']:.0f} ms (未收敛)" if m["unsettled"] else f"{m['ts']:.0f} ms"
            tr_str = f"{m['tr']:.0f} ms" if not np.isnan(m["tr"]) else "--"
            self.cmp_tree.insert("", tk.END, values=(
                name, f"{m['target']:.1f}", f"{m['mean']:.2f}", std_str, pp_str,
                f"{m['out_std']:.2f} %", tr_str, ts_str, f"{m['os']:.1f} %"
            ))

    def _redraw_baseline(self) -> None:
        self.base_fig.clear()
        view = self.base_view_var.get()

        if view == "baseline":
            low_key = next((k for k in self.compare_datasets if k.startswith("low")), None)
            high_key = next((k for k in self.compare_datasets if k.startswith("high")), None)
            if not low_key or not high_key or 0 not in self.compare_datasets[low_key] or 0 not in self.compare_datasets[high_key]:
                self.base_canvas.draw_idle()
                return
            low = self.compare_datasets[low_key][0]
            high = self.compare_datasets[high_key][0]
            axes = self.base_fig.subplots(3, 2, sharex="col")
            for col, (title, d) in enumerate([(f"低速 {low_key} — 原始 5ms M法", low), (f"较高速度 {high_key} — 原始 5ms M法", high)]):
                idx = int(np.argmax(d["L_tgt_rpm"] > 1.0))
                t = (d["mcu_t_ms"] - d["mcu_t_ms"][idx]) / 1000.0
                mask = (t >= -0.2) & (t <= 3.3)
                tt = t[mask]
                axes[0, col].plot(tt, d["L_cnt"][mask], label="左轮累计计数", lw=1.7)
                axes[0, col].plot(tt, d["R_cnt"][mask], ls="--", label="右轮累计计数", lw=1.5)
                axes[0, col].set_title(title, fontsize=10.5, fontweight="bold")
                axes[0, col].set_ylabel("累计计数")
                axes[0, col].grid(True, alpha=0.3)
                axes[0, col].legend(loc="upper left", fontsize=8)

                axes[1, col].step(tt, d["L_delta"][mask], where="post", label="左轮 5ms 增量 Δc", lw=1.3)
                axes[1, col].step(tt, d["R_delta"][mask], where="post", alpha=0.8, label="右轮 5ms 增量 Δc", lw=1.1)
                axes[1, col].set_ylabel("5ms 增量 Δc")
                axes[1, col].grid(True, alpha=0.3)
                axes[1, col].legend(loc="lower right", fontsize=8)

                axes[2, col].plot(tt, d["L_tgt_rpm"][mask], "k--", lw=1.2, label="目标转速")
                axes[2, col].plot(tt, d["L_rpm"][mask], color="#d62728", lw=1.2, label="左轮原始转速")
                axes[2, col].plot(tt, d["R_rpm"][mask], color="#2ca02c", lw=1.0, alpha=0.75, label="右轮原始转速")
                axes[2, col].set_ylabel("转速 (RPM)")
                axes[2, col].set_xlabel("阶跃后时间 t (s)")
                axes[2, col].grid(True, alpha=0.3)
                axes[2, col].legend(loc="lower right", fontsize=8)
            self.base_fig.subplots_adjust(left=0.065, right=0.98, top=0.93, bottom=0.08, hspace=0.25, wspace=0.18)
        else:
            if self.live_switch_data is None:
                self.base_canvas.draw_idle()
                return
            sw = self.live_switch_data
            t = (sw["mcu_t_ms"] - sw["mcu_t_ms"][0]) / 1000.0
            mode = sw["mode"]
            idx_f1 = int(np.argmax(mode == 1)) if np.any(mode == 1) else len(t) // 3
            idx_f2 = int(np.argmax(mode == 2)) if np.any(mode == 2) else 2 * len(t) // 3
            t_f1, t_f2 = t[idx_f1], t[idx_f2]

            ax1, ax2 = self.base_fig.subplots(2, 1, sharex=True)
            for ax in (ax1, ax2):
                ax.axvspan(0, t_f1, color="#fdecea", alpha=0.55)
                ax.axvspan(t_f1, t_f2, color="#e8f1fb", alpha=0.55)
                ax.axvspan(t_f2, t[-1], color="#eaf7ea", alpha=0.55)
                ax.axvline(t_f1, color="#1f77b4", ls=":", lw=1.5)
                ax.axvline(t_f2, color="#2ca02c", ls=":", lw=1.5)

            ax1.plot(t, sw["L_tgt_rpm"], "k--", lw=1.2, label="目标转速")
            ax1.plot(t, sw["L_raw_rpm"], color="#d62728", lw=0.9, alpha=0.35, label="原始 5ms 转速 (背景对照)")
            ax1.plot(t, sw["L_rpm"], color="#111111", lw=1.9, label="左轮实际反馈转速 (F0 → F1 → F2)")
            ax1.set_title("恒速不停机在线无扰切换实车回放（红区 F0 原始 → 蓝区 F1 一阶低通 → 绿区 F2 滑动窗口）", fontsize=11, fontweight="bold")
            ax1.set_ylabel("转速 (RPM)")
            ax1.grid(True, alpha=0.3)
            ax1.legend(loc="lower right", fontsize=8.5)

            ax2.plot(t, sw["L_out"], color="#1565c0", lw=1.5, label="左轮 PID 输出占空比 (%)")
            ax2.plot(t, sw["R_out"], color="#ef6c00", lw=1.3, alpha=0.8, label="右轮 PID 输出占空比 (%)")
            ax2.set_ylabel("PWM 占空比 (%)")
            ax2.set_xlabel("运行时间 t (s)")
            ax2.grid(True, alpha=0.3)
            ax2.legend(loc="upper right", fontsize=8.5)
            self.base_fig.subplots_adjust(left=0.065, right=0.98, top=0.92, bottom=0.09, hspace=0.22)

        self.base_canvas.draw_idle()

    def _on_close(self) -> None:
        self._disconnect()
        self.destroy()


if __name__ == "__main__":
    app = SpeedGlitchStudioApp()
    app.mainloop()
