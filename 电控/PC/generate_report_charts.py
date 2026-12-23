#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate high-DPI Chinese publication figures from real-car CSV datasets in PC/experiment_data/."""
from __future__ import annotations

import csv
import json
import os
import statistics
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "experiment_data")
FIG_DIR = os.path.join(BASE_DIR, "figures")


def load_csv(fname: str) -> Dict[str, np.ndarray]:
    path = os.path.join(BASE_DIR, fname)
    cols: Dict[str, List[float]] = {}
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for h in reader.fieldnames or []:
            cols[h] = []
        for row in reader:
            for h, v in row.items():
                cols[h].append(float(v))
    return {k: np.array(v, dtype=float) for k, v in cols.items()}


def align_step(d: Dict[str, np.ndarray], wheel: str = "L"):
    tgt = d[f"{wheel}_tgt_rpm"]
    idx = int(np.argmax(tgt > 1.0))
    t_ms = d["mcu_t_ms"] - d["mcu_t_ms"][idx]
    return t_ms / 1000.0, idx


def plot_part1_baseline(summary: dict) -> str:
    """Figure 1: Task 2 original 5ms M-method encoder counts & velocity at low vs high speed."""
    low = load_csv(summary["runs"]["low_F0_raw"]["file"])
    high = load_csv(summary["runs"]["high_F0_raw"]["file"])
    tl, _ = align_step(low, "L")
    th, _ = align_step(high, "L")

    fig, axes = plt.subplots(3, 2, figsize=(13.5, 9.2), sharex="col")
    fig.suptitle(
        "任务二原工程实车测速记录：低速 (0.18 m/s) vs 较高速度 (0.42 m/s)\n"
        "5 ms 原始 M 法测速（1560 脉冲/圈 → 单脉冲量化台阶 = 7.69 RPM）",
        fontsize=13, fontweight="bold", y=0.98
    )

    datasets = [
        (0, "低速工况：V = 0.18 m/s (目标 41.2 RPM)", low, tl, 41.2),
        (1, "较高速度工况：V = 0.42 m/s (目标 96.1 RPM)", high, th, 96.1),
    ]

    for col, title, d, t, tgt in datasets:
        mask = (t >= -0.2) & (t <= 3.3)
        tt = t[mask]

        # Row 0: Cumulative encoder counts
        ax = axes[0, col]
        ax.plot(tt, d["L_cnt"][mask], color="#1f77b4", lw=1.8, label="左轮累计计数 L_cnt")
        ax.plot(tt, d["R_cnt"][mask], color="#ff7f0e", lw=1.6, ls="--", label="右轮累计计数 R_cnt")
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.set_ylabel("累计编码器计数 (counts)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper left", fontsize=8.5)

        # Row 1: 5ms delta counts (step plot showing +-1 quantization!)
        ax = axes[1, col]
        ax.step(tt, d["L_delta"][mask], where="post", color="#1f77b4", lw=1.3, label="左轮 5ms 增量 Δc_L")
        ax.step(tt, d["R_delta"][mask], where="post", color="#ff7f0e", lw=1.1, alpha=0.8, label="右轮 5ms 增量 Δc_R")
        ax.set_ylabel("5ms 计数增量 Δc")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower right", fontsize=8.5)

        # Row 2: Raw RPM velocity curve
        ax = axes[2, col]
        ax.plot(tt, d["L_tgt_rpm"][mask], "k--", lw=1.3, label=f"目标转速 ({tgt:.1f} RPM)")
        ax.plot(tt, d["L_rpm"][mask], color="#d62728", lw=1.2, alpha=0.9, label="左轮原始转速 (5ms M法)")
        ax.plot(tt, d["R_rpm"][mask], color="#2ca02c", lw=1.0, alpha=0.75, label="右轮原始转速 (5ms M法)")
        ax.set_ylabel("转速 (RPM)")
        ax.set_xlabel("阶跃后时间 t (s)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower right", fontsize=8.5)

        # Annotate quantization step
        ss_l = d["L_rpm"][t >= 1.5]
        ax.text(
            0.02, 0.92,
            f"左轮稳态 σ={np.std(ss_l, ddof=1):.2f} RPM, 峰峰值={np.ptp(ss_l):.1f} RPM",
            transform=ax.transAxes, fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.3", fc="#fff8e1", ec="#e0a800", alpha=0.92),
            va="top"
        )

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    out = os.path.join(FIG_DIR, "fig1_task2_baseline_low_vs_high.png")
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return out


def plot_step_comparison(summary: dict, speed_label: str, speed_title: str, fname_out: str) -> str:
    """Figure 2 / 3: Controlled 3-mode comparison (F0 vs F1 vs F2) with identical PID & target."""
    cfg = summary["config"]
    modes = [
        ("F0_raw", "F0 原始 5ms M法（改进前）", "#d62728", 1.15, 0.78),
        ("F1_lpf", f"F1 方法一：一阶低通滤波 (α={cfg['lpf_alpha']})", "#1f77b4", 2.0, 0.95),
        ("F2_win", f"F2 方法二：滑动窗口测速 (W={cfg['win_size']}, {cfg['win_ms']}ms)", "#2ca02c", 2.1, 0.95),
    ]

    fig = plt.figure(figsize=(14.0, 9.6))
    gs = fig.add_gridspec(3, 2, height_ratios=[1.25, 1.0, 0.95], hspace=0.34, wspace=0.22)
    fig.suptitle(
        f"同目标速度与同 PID 参数改进前后对比 — {speed_title}\n"
        f"控制参数一致：{cfg['pid_mode']} PID, Kp={cfg['kp']}, Ki={cfg['ki']}, Kd={cfg['kd']}",
        fontsize=13, fontweight="bold", y=0.98
    )

    loaded = {}
    for mkey, _, _, _, _ in modes:
        run = summary["runs"][f"{speed_label}_{mkey}"]
        loaded[mkey] = (run, load_csv(run["file"]))

    for col, (wheel, wname) in enumerate([("L", "左轮 (Left)"), ("R", "右轮 (Right)")]):
        # Panel A: Full step response (0 ~ 3.2s)
        ax1 = fig.add_subplot(gs[0, col])
        # Panel B: Transient zoom (-0.05 ~ 0.65s) for response time & overshoot
        ax2 = fig.add_subplot(gs[1, col])
        # Panel C: PID PWM output duty (%) showing control chatter reduction
        ax3 = fig.add_subplot(gs[2, col])

        tgt_val = loaded["F0_raw"][0]["left" if wheel == "L" else "right"]["target_rpm"]
        band = loaded["F0_raw"][0]["left" if wheel == "L" else "right"]["band_rpm"]

        for ax in (ax1, ax2):
            ax.axhline(tgt_val, color="black", ls="--", lw=1.2, label=f"目标转速 ({tgt_val:.1f} RPM)")
            ax.axhspan(tgt_val - band, tgt_val + band, color="#cccccc", alpha=0.22, label=f"±{band:.1f} RPM 误差带")

        for mkey, label, color, lw, alpha in modes:
            run, d = loaded[mkey]
            m = run["left" if wheel == "L" else "right"]
            t, _ = align_step(d, wheel)
            rpm = d[f"{wheel}_rpm"]
            out = d[f"{wheel}_out"]

            m1 = (t >= -0.1) & (t <= 3.2)
            ax1.plot(t[m1], rpm[m1], color=color, lw=lw, alpha=alpha,
                     label=f"{label} | σ={m['ss_std_rpm']:.2f}, P-P={m['ss_pp_rpm']:.1f}")

            m2 = (t >= -0.05) & (t <= 0.70)
            ax2.plot(t[m2], rpm[m2], color=color, lw=lw, alpha=alpha,
                     label=f"{mkey.split('_')[0]}: tr={m['rise_time_ms']:.0f}ms, ts={m['settling_time_ms']:.0f}ms, OS={m['overshoot_pct']:.1f}%")

            m3 = (t >= 1.2) & (t <= 3.2)
            ax3.plot(t[m3], out[m3], color=color, lw=lw * 0.9, alpha=alpha,
                     label=f"{mkey.split('_')[0]} PWM 波动 σ={m['ss_out_std_pct']:.2f}%")

        ax1.set_title(f"{wname} — 全程转速对比（稳态毛刺抑制）", fontsize=10.5, fontweight="bold")
        ax1.set_ylabel("转速 (RPM)")
        ax1.grid(True, alpha=0.3)
        ax1.legend(loc="lower right", fontsize=7.6)

        ax2.set_title(f"{wname} — 阶跃启动局部放大（响应时间与超调对比）", fontsize=10.5, fontweight="bold")
        ax2.set_ylabel("转速 (RPM)")
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc="lower right", fontsize=7.8)

        ax3.set_title(f"{wname} — 稳态 PID 输出占空比（执行器抖动对比）", fontsize=10.5, fontweight="bold")
        ax3.set_ylabel("PWM 占空比 (%)")
        ax3.set_xlabel("阶跃后时间 t (s)")
        ax3.grid(True, alpha=0.3)
        ax3.legend(loc="upper right", fontsize=8.0)

    fig.subplots_adjust(top=0.90, bottom=0.06, left=0.06, right=0.98)
    out = os.path.join(FIG_DIR, fname_out)
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return out


def plot_live_switch_and_bars(summary: dict) -> str:
    """Figure 4: Continuous live-switch F0 -> F1 -> F2 + quantitative summary bar chart."""
    sw = load_csv(summary["live_switch_demo"]["file"])
    t = (sw["mcu_t_ms"] - sw["mcu_t_ms"][0]) / 1000.0
    mode = sw["mode"]

    fig = plt.figure(figsize=(14.0, 8.6))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.15, 1.0], hspace=0.36, wspace=0.25)
    fig.suptitle(
        "在线无扰切换实车演示 (F0 → F1 → F2) 与核心量化指标总览",
        fontsize=13, fontweight="bold", y=0.98
    )

    # Top spanning panel: Continuous live switch
    ax_top = fig.add_subplot(gs[0, :])
    idx_f1 = int(np.argmax(mode == 1))
    idx_f2 = int(np.argmax(mode == 2))
    t_f1 = t[idx_f1]
    t_f2 = t[idx_f2]

    ax_top.axvspan(0, t_f1, color="#fdecea", alpha=0.55, label="阶段1: F0 原始 5ms M法")
    ax_top.axvspan(t_f1, t_f2, color="#e8f1fb", alpha=0.55, label="阶段2: F1 一阶低通滤波 (α=0.25)")
    ax_top.axvspan(t_f2, t[-1], color="#eaf7ea", alpha=0.55, label="阶段3: F2 20ms滑动窗口 (W=4)")
    ax_top.axvline(t_f1, color="#1f77b4", ls=":", lw=1.6)
    ax_top.axvline(t_f2, color="#2ca02c", ls=":", lw=1.6)

    ax_top.plot(t, sw["L_tgt_rpm"], "k--", lw=1.2, label="目标转速 (41.2 RPM)")
    ax_top.plot(t, sw["L_raw_rpm"], color="#d62728", lw=0.9, alpha=0.35, label="原始 5ms 转速 (背景对照)")
    ax_top.plot(t, sw["L_rpm"], color="#111111", lw=1.8, label="左轮实际送入 PID 的反馈转速")

    ax_top.set_title("恒速 V = 0.18 m/s 不停机在线切换测速模式实车波形（直观展示毛刺瞬间消除）", fontsize=11, fontweight="bold")
    ax_top.set_ylabel("转速 (RPM)")
    ax_top.set_xlabel("运行时间 t (s)")
    ax_top.set_ylim(0, 62)
    ax_top.grid(True, alpha=0.3)
    ax_top.legend(loc="lower right", ncol=3, fontsize=8.3)

    # Bottom-left: Steady-state Speed Std Dev comparison
    ax_bl = fig.add_subplot(gs[1, 0])
    groups = ["低速 0.18m/s\n左轮", "低速 0.18m/s\n右轮", "高速 0.42m/s\n左轮", "高速 0.42m/s\n右轮"]
    keys = [("low", "left"), ("low", "right"), ("high", "left"), ("high", "right")]
    x = np.arange(len(groups))
    w = 0.25
    for i, (mkey, mname, col) in enumerate([
        ("F0_raw", "F0 原始5ms", "#d62728"),
        ("F1_lpf", "F1 一阶低通", "#1f77b4"),
        ("F2_win", "F2 滑动窗口", "#2ca02c"),
    ]):
        vals = [summary["runs"][f"{sp}_{mkey}"][wh]["ss_std_rpm"] for sp, wh in keys]
        bars = ax_bl.bar(x + (i - 1) * w, vals, width=w, color=col, alpha=0.88, label=mname)
        for b, v in zip(bars, vals):
            ax_bl.text(b.get_x() + b.get_width() / 2, v + 0.08, f"{v:.2f}", ha="center", va="bottom", fontsize=7.8)
    ax_bl.set_xticks(x)
    ax_bl.set_xticklabels(groups, fontsize=9)
    ax_bl.set_ylabel("稳态转速标准差 σ (RPM)")
    ax_bl.set_title("稳态波动标准差对比（越低越平稳）", fontsize=10.5, fontweight="bold")
    ax_bl.set_ylim(0, 4.8)
    ax_bl.grid(True, axis="y", alpha=0.3)
    ax_bl.legend(fontsize=8.5)

    # Bottom-right: Settling time & Overshoot comparison (F1 vs F2, noting F0 cannot settle in band)
    ax_br = fig.add_subplot(gs[1, 1])
    for i, (mkey, mname, col) in enumerate([
        ("F1_lpf", "F1 一阶低通 调节时间 ts (ms)", "#1f77b4"),
        ("F2_win", "F2 滑动窗口 调节时间 ts (ms)", "#2ca02c"),
    ]):
        vals = [summary["runs"][f"{sp}_{mkey}"][wh]["settling_time_ms"] for sp, wh in keys]
        bars = ax_br.bar(x + (i - 0.5) * 0.34, vals, width=0.34, color=col, alpha=0.88, label=mname)
        for b, v in zip(bars, vals):
            ax_br.text(b.get_x() + b.get_width() / 2, v + 8, f"{v:.0f}ms", ha="center", va="bottom", fontsize=8.0)
    ax_br.set_xticks(x)
    ax_br.set_xticklabels(groups, fontsize=9)
    ax_br.set_ylabel("进入误差带调节时间 ts (ms)")
    ax_br.set_title("方法一 vs 方法二调节时间对比（注：F0 因毛刺超出误差带无法稳定收敛）", fontsize=10.0, fontweight="bold")
    ax_br.set_ylim(0, 500)
    ax_br.grid(True, axis="y", alpha=0.3)
    ax_br.legend(loc="upper left", fontsize=8.5)

    fig.subplots_adjust(top=0.90, bottom=0.08, left=0.06, right=0.98)
    out = os.path.join(FIG_DIR, "fig4_live_switch_and_summary.png")
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return out


def main() -> None:
    os.makedirs(FIG_DIR, exist_ok=True)
    with open(os.path.join(BASE_DIR, "summary_metrics.json"), "r", encoding="utf-8") as f:
        summary = json.load(f)

    f1 = plot_part1_baseline(summary)
    f2 = plot_step_comparison(summary, "low", "低速 V = 0.18 m/s (目标 41.2 RPM)", "fig2_compare_low_0.18mps.png")
    f3 = plot_step_comparison(summary, "high", "较高速度 V = 0.42 m/s (目标 96.1 RPM)", "fig3_compare_high_0.42mps.png")
    f4 = plot_live_switch_and_bars(summary)
    for p in (f1, f2, f3, f4):
        print("Generated:", p)


if __name__ == "__main__":
    main()
