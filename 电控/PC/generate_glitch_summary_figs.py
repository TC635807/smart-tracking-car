#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate two publication-grade figures focusing on:
  1) fig_summary_read_vs_output_glitch.png  (All-in-one master figure)
  2) fig_steady_zoom_read_vs_output.png     (Zoomed steady-state waveforms: low & high speed)
All data come strictly from real-car 100 Hz CSV recordings in experiment_data/.
"""
from __future__ import annotations

import csv
import json
import os
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "experiment_data")
FIG_DIR = os.path.join(BASE_DIR, "figures")

C_F0 = "#D62728"   # 基线红
C_F1 = "#1F77B4"   # 方法一蓝 (LPF)
C_F2 = "#2CA02C"   # 方法二绿 (滑动窗口)
C_RAW = "#9AA0A6"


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


def align_step(d: Dict[str, np.ndarray], wheel: str = "L") -> np.ndarray:
    tgt = d[f"{wheel}_tgt_rpm"]
    idx = int(np.argmax(tgt > 1.0))
    return (d["mcu_t_ms"] - d["mcu_t_ms"][idx]) / 1000.0


def build_master_figure(summary: dict) -> str:
    """Figure 1 (All-in-one): Live switch read->output sync + quantified bars + causal scatter."""
    live = load_csv(summary["live_switch_demo"]["file"])
    t = (live["mcu_t_ms"] - live["mcu_t_ms"][0]) / 1000.0
    mode = live["mode"]
    l_raw = live["L_raw_rpm"]
    l_rpm = live["L_rpm"]
    l_tgt = live["L_tgt_rpm"]
    l_out = live["L_out"]

    # Trim initial ramp-up so all 3 live regions are steady-state comparison
    # Find mode transitions
    t_f0_end = float(t[np.argmax(mode == 1)])
    t_f1_end = float(t[np.argmax(mode == 2)])
    t_start = 0.75
    t_end = float(t[-1]) - 0.15
    m = (t >= t_start) & (t <= t_end)
    tt = t[m]

    fig = plt.figure(figsize=(15.4, 9.4), facecolor="white")
    gs = gridspec.GridSpec(
        2, 2,
        width_ratios=[1.32, 1.0],
        height_ratios=[1.0, 1.0],
        wspace=0.24,
        hspace=0.30,
        left=0.06, right=0.97, top=0.89, bottom=0.075,
    )

    fig.suptitle(
        "测速毛刺治理全景对比：基线 F0 vs 方法一（一阶低通）vs 方法二（20ms 滑动窗口）\n"
        "读取毛刺（测速反馈）→ 输出毛刺（PID PWM 抖动）因果传递关系与实车定量对比（同目标、同 PID：Kp=0.45, Ki=0.06, Kd=0.03）",
        fontsize=13.2, fontweight="bold", y=0.975, color="#1A1A1A",
    )

    # ---------- Panel (a): Top-Left — Live Switch Measured RPM (Read Glitch) ----------
    ax_a = fig.add_subplot(gs[0, 0])
    ax_b = fig.add_subplot(gs[1, 0], sharex=ax_a)

    # Background shading for 3 live segments
    regions = [
        (t_start, t_f0_end, "#FDECEC", C_F0, "F0 基线\n原始 5ms M法"),
        (t_f0_end, t_f1_end, "#EBF4FC", C_F1, "F1 方法一\n一阶低通 α=0.25"),
        (t_f1_end, t_end, "#EAF7EC", C_F2, "F2 方法二\n滑动窗口 20ms(W=4)"),
    ]
    for ax in (ax_a, ax_b):
        for x0, x1, bg, _, _ in regions:
            ax.axvspan(x0, x1, color=bg, alpha=0.65, zorder=0)
        ax.axvline(t_f0_end, color="#555555", ls="--", lw=1.2, zorder=2)
        ax.axvline(t_f1_end, color="#555555", ls="--", lw=1.2, zorder=2)
        ax.grid(True, alpha=0.28, linestyle=":")

    # Plot raw 5ms speed in faint gray behind filtered speed
    ax_a.plot(tt, l_raw[m], color=C_RAW, lw=0.95, alpha=0.55, label="编码器原始 5ms 测速（±7.69 RPM 量化底噪）", zorder=2)
    ax_a.plot(tt, l_tgt[m], color="#222222", ls="--", lw=1.2, label="目标转速 (41.2 RPM / 0.18 m/s)", zorder=3)

    # Color-coded active feedback curve per mode
    for mid, col, lbl in [
        (0, C_F0, "F0 反馈转速（基线，未滤波）"),
        (1, C_F1, "F1 反馈转速（方法一：一阶低通）"),
        (2, C_F2, "F2 反馈转速（方法二：20ms 窗）"),
    ]:
        seg = m & (mode == mid)
        ax_a.plot(t[seg], l_rpm[seg], color=col, lw=2.0 if mid > 0 else 1.45, label=lbl, zorder=4)
        ax_b.plot(t[seg], l_out[seg], color=col, lw=1.9 if mid > 0 else 1.45, label=lbl.replace("反馈转速", "PID PWM 输出"), zorder=4)

    # Annotate per-region read stats in clean top header boxes (above all spikes) & output stats at bottom
    for mid, (x0, x1, _, col, tag) in enumerate(regions):
        sub = (t >= x0 + 0.25) & (t <= x1 - 0.10) & (mode == mid)
        r_std = float(np.std(l_rpm[sub], ddof=1))
        r_pp = float(np.ptp(l_rpm[sub]))
        o_std = float(np.std(l_out[sub], ddof=1))
        o_pp = float(np.ptp(l_out[sub]))
        xc = 0.5 * (x0 + x1)

        ax_a.text(
            xc, 57.6, f"{tag}\n读取 σ={r_std:.2f} | P-P={r_pp:.1f} RPM",
            ha="center", va="top", fontsize=8.4, fontweight="bold", color=col,
            bbox=dict(boxstyle="round,pad=0.28", fc="white", ec=col, alpha=0.95, lw=1.1),
            zorder=8,
        )
        ax_b.text(
            xc, 9.4, f"输出 σ={o_std:.2f}% | P-P={o_pp:.1f}%",
            ha="center", va="bottom", fontsize=8.3, fontweight="bold", color=col,
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=col, alpha=0.94, lw=0.9),
            zorder=8,
        )

    ax_a.set_title("(a) 不断电实时切换：读取毛刺对比（送入 PID 的测速反馈）", fontsize=11.0, fontweight="bold", pad=6)
    ax_a.set_ylabel("测速反馈转速 (RPM)", fontsize=10.0)
    ax_a.set_ylim(31.5, 58.8)
    ax_a.set_xlim(t_start, t_end)
    ax_a.legend(loc="lower center", fontsize=7.6, ncol=2, framealpha=0.95, bbox_to_anchor=(0.5, 0.015))
    plt.setp(ax_a.get_xticklabels(), visible=False)

    ax_b.set_title("(b) 同步对应：输出毛刺对比（PID 计算出的电机 PWM 占空比）", fontsize=11.0, fontweight="bold", pad=6)
    ax_b.set_ylabel("PID 输出 PWM (%)", fontsize=10.0)
    ax_b.set_xlabel(f"不断电运行时间 t (s)   [{t_f0_end:.1f}s 切入方法一 F1，{t_f1_end:.1f}s 切入方法二 F2]", fontsize=9.8)
    ax_b.set_ylim(8.6, 22.2)
    ax_b.axhline(14.5, color="#444444", ls=":", lw=1.0, alpha=0.6)
    ax_b.annotate(
        "毛刺直传：读取抖动 → PWM 啸叫",
        xy=(1.55, 18.0), xytext=(0.90, 20.6),
        fontsize=8.1, color=C_F0, fontweight="bold", zorder=9,
        arrowprops=dict(arrowstyle="->", color=C_F0, lw=1.2),
    )
    ax_b.annotate(
        "切入滤波瞬间，PWM 抖动立即抹平",
        xy=(t_f0_end + 0.12, 14.9), xytext=(t_f0_end + 0.35, 19.8),
        fontsize=8.1, color=C_F1, fontweight="bold", zorder=9,
        arrowprops=dict(arrowstyle="->", color=C_F1, lw=1.2),
    )

    # ---------- Panel (c): Top-Right — Quantified Read & Output Glitch Reduction Bars ----------
    ax_c = fig.add_subplot(gs[0, 1])
    runs = summary["runs"]

    # Average of Left & Right wheels for clean unbiased comparison
    def avg_metric(run_key: str, field: str) -> float:
        return 0.5 * (runs[run_key]["left"][field] + runs[run_key]["right"][field])

    categories = [
        "低速 读取σ\n(RPM)",
        "低速 输出σ\n(PWM %)",
        "高速 读取σ\n(RPM)",
        "高速 输出σ\n(PWM %)",
    ]
    v_f0 = [
        avg_metric("low_F0_raw", "ss_std_rpm"),
        avg_metric("low_F0_raw", "ss_out_std_pct"),
        avg_metric("high_F0_raw", "ss_std_rpm"),
        avg_metric("high_F0_raw", "ss_out_std_pct"),
    ]
    v_f1 = [
        avg_metric("low_F1_lpf", "ss_std_rpm"),
        avg_metric("low_F1_lpf", "ss_out_std_pct"),
        avg_metric("high_F1_lpf", "ss_std_rpm"),
        avg_metric("high_F1_lpf", "ss_out_std_pct"),
    ]
    v_f2 = [
        avg_metric("low_F2_win", "ss_std_rpm"),
        avg_metric("low_F2_win", "ss_out_std_pct"),
        avg_metric("high_F2_win", "ss_std_rpm"),
        avg_metric("high_F2_win", "ss_out_std_pct"),
    ]

    x = np.arange(len(categories)) * 1.12
    w = 0.27
    ax_c.bar(x - w, v_f0, width=w, color=C_F0, alpha=0.88, label="F0 基线 (5ms M法)")
    ax_c.bar(x,     v_f1, width=w, color=C_F1, alpha=0.90, label="F1 方法一 (低通 α=0.25)")
    ax_c.bar(x + w, v_f2, width=w, color=C_F2, alpha=0.90, label="F2 方法二 (20ms 窗口)")

    for i in range(len(categories)):
        ax_c.text(x[i] - w, v_f0[i] + 0.08, f"{v_f0[i]:.2f}", ha="center", va="bottom", fontsize=7.6, color=C_F0, fontweight="bold")
        d1 = (1.0 - v_f1[i] / v_f0[i]) * 100.0
        d2 = (1.0 - v_f2[i] / v_f0[i]) * 100.0
        ax_c.text(x[i] - 0.02, v_f1[i] + 0.07, f"{v_f1[i]:.2f}\n-{d1:.0f}%", ha="center", va="bottom", fontsize=7.0, color=C_F1, fontweight="bold")
        ax_c.text(x[i] + w + 0.02, v_f2[i] + 0.07, f"{v_f2[i]:.2f}\n-{d2:.0f}%", ha="center", va="bottom", fontsize=7.0, color=C_F2, fontweight="bold")

    ax_c.set_xticks(x)
    ax_c.set_xticklabels(categories, fontsize=9.0)
    ax_c.set_ylabel("稳态标准差 σ（RPM 或 %）", fontsize=9.8)
    ax_c.set_ylim(0, 4.65)
    ax_c.set_title("(c) 高/低速读取毛刺与输出毛刺定量降幅（左右轮均值）", fontsize=11.0, fontweight="bold", pad=6)
    ax_c.grid(True, axis="y", alpha=0.28, linestyle=":")
    ax_c.legend(loc="upper right", fontsize=8.0, framealpha=0.94)

    # ---------- Panel (d): Bottom-Right — Causal Scatter: Read Glitch -> Output Glitch ----------
    ax_d = fig.add_subplot(gs[1, 1])

    pts_x, pts_y = [], []
    spec = [
        ("F0_raw", C_F0, "s", "F0 基线（未收敛 / 强抖动）"),
        ("F1_lpf", C_F1, "o", "F1 方法一（最低输出抖动，ts≈354ms）"),
        ("F2_win", C_F2, "^", "F2 方法二（最快收敛 ts≈230ms，最小P-P）"),
    ]
    for key_sfx, col, mk, lbl in spec:
        xs, ys = [], []
        for spd_lbl in ("low", "high"):
            rk = f"{spd_lbl}_{key_sfx}"
            for wh in ("left", "right"):
                rx = runs[rk][wh]["ss_std_rpm"]
                ry = runs[rk][wh]["ss_out_std_pct"]
                xs.append(rx)
                ys.append(ry)
                pts_x.append(rx)
                pts_y.append(ry)
        ax_d.scatter(xs, ys, s=82, color=col, marker=mk, edgecolors="white", linewidths=1.0, label=lbl, zorder=5)

    # Linear fit proving strong causal correlation between Read Glitch and Output Glitch
    px = np.array(pts_x)
    py = np.array(pts_y)
    coef = np.polyfit(px, py, 1)
    corr = float(np.corrcoef(px, py)[0, 1])
    x_line = np.linspace(0.3, 4.15, 50)
    ax_d.plot(x_line, coef[0] * x_line + coef[1], color="#444444", ls="--", lw=1.5, alpha=0.8,
              label=f"线性传递趋势（r = {corr:.2f}, 斜率 ≈ {coef[0]:.2f}%/RPM）", zorder=3)

    # Highlight zones
    ax_d.axvspan(0.45, 1.25, ymin=0.02, ymax=0.33, color="#E8F8EC", alpha=0.55, zorder=1)
    ax_d.text(0.85, 0.80, "低毛刺理想区\nF1: 最小输出σ\nF2: 最短响应ts",
              ha="center", va="bottom", fontsize=8.3, color="#1B5E20",
              bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#81C784", alpha=0.92))

    ax_d.annotate(
        "F0 基线区：读取毛刺放大为\n1.0~2.1% PWM 高频抖动",
        xy=(3.55, 1.90), xytext=(2.15, 2.02),
        fontsize=8.2, color=C_F0, fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.22", fc="#FFF5F5", ec=C_F0, alpha=0.92),
        arrowprops=dict(arrowstyle="->", color=C_F0, lw=1.2),
    )

    ax_d.set_title("(d) 读取毛刺 → 输出毛刺因果关系（含高低速左右轮 12 组实测点）", fontsize=11.0, fontweight="bold", pad=6)
    ax_d.set_xlabel("输入端：稳态读取毛刺 σ (RPM)", fontsize=9.8)
    ax_d.set_ylabel("执行端：稳态输出毛刺 PWM σ (%)", fontsize=9.8)
    ax_d.set_xlim(0.35, 4.20)
    ax_d.set_ylim(0.05, 2.48)
    ax_d.grid(True, alpha=0.28, linestyle=":")
    ax_d.legend(loc="lower right", fontsize=7.6, framealpha=0.94)

    out_path = os.path.join(FIG_DIR, "fig_summary_read_vs_output_glitch.png")
    fig.savefig(out_path, dpi=220)
    plt.close(fig)
    return out_path


def build_zoomed_waveform_figure(summary: dict) -> str:
    """Figure 2: Side-by-side 1.2s steady-state zoom at Low (0.18 m/s) & High (0.42 m/s),
    comparing Read RPM (top) and PID PWM Output (bottom) for F0 / F1 / F2."""
    runs = summary["runs"]
    fig, axes = plt.subplots(2, 2, figsize=(14.6, 8.6), sharex="col", facecolor="white")
    fig.suptitle(
        "稳态细节同框放大对比：基线 F0 vs 方法一 F1（一阶低通）vs 方法二 F2（20ms 滑动窗口）\n"
        "上排：测速读取波形（RPM）  |  下排：同步 PID 输出波形（PWM %）  |  左列：低速 0.18 m/s  |  右列：高速 0.42 m/s",
        fontsize=12.8, fontweight="bold", y=0.975,
    )

    cols_cfg = [
        (0, "low", "低速工况：V = 0.18 m/s（目标 41.2 RPM）", 41.2, (33.5, 50.5), (10.5, 20.0)),
        (1, "high", "较高速度工况：V = 0.42 m/s（目标 96.1 RPM）", 96.1, (89.5, 108.5), (27.5, 34.5)),
    ]
    modes = [
        ("F0_raw", "F0 基线 (5ms M法)", C_F0, 1.35, 0.85, "-"),
        ("F1_lpf", "F1 方法一 (低通 α=0.25)", C_F1, 2.1, 0.95, "-"),
        ("F2_win", "F2 方法二 (20ms 窗口)", C_F2, 2.1, 0.95, "-"),
    ]

    t_lo, t_hi = 1.60, 2.80

    for col_idx, spd_lbl, title, tgt_rpm, rpm_lim, pwm_lim in cols_cfg:
        ax_r = axes[0, col_idx]
        ax_o = axes[1, col_idx]

        # Stability reference band
        band = 3.0 if spd_lbl == "low" else 4.8
        ax_r.axhspan(tgt_rpm - band, tgt_rpm + band, color="#E8F5E9", alpha=0.55, zorder=0, label=f"允许稳态带 (±{band:.1f} RPM)")
        ax_r.axhline(tgt_rpm, color="#222222", ls="--", lw=1.2, zorder=1)

        for msfx, mname, mcol, lw, alpha, ls in modes:
            rk = f"{spd_lbl}_{msfx}"
            d = load_csv(runs[rk]["file"])
            t = align_step(d, "L")
            mask = (t >= t_lo) & (t <= t_hi)
            m_info = runs[rk]["left"]
            ax_r.plot(
                t[mask], d["L_rpm"][mask], color=mcol, lw=lw, alpha=alpha, ls=ls,
                label=f"{mname}：σ={m_info['ss_std_rpm']:.2f}, P-P={m_info['ss_pp_rpm']:.1f} RPM",
            )
            ax_o.plot(
                t[mask], d["L_out"][mask], color=mcol, lw=lw, alpha=alpha, ls=ls,
                label=f"{mname}：σ={m_info['ss_out_std_pct']:.2f}%, P-P={m_info['ss_out_pp_pct']:.1f}%",
            )

        ax_r.set_title(title + " — 读取毛刺", fontsize=11.0, fontweight="bold")
        ax_r.set_ylabel("左轮读取转速 (RPM)", fontsize=10.0)
        ax_r.set_ylim(*rpm_lim)
        ax_r.grid(True, alpha=0.3, linestyle=":")
        ax_r.legend(loc="upper right", fontsize=8.0, framealpha=0.93)

        ax_o.set_title(title + " — 输出毛刺", fontsize=11.0, fontweight="bold")
        ax_o.set_ylabel("左轮 PID 输出 PWM (%)", fontsize=10.0)
        ax_o.set_xlabel("阶跃后稳态时间窗口 t (s)", fontsize=9.8)
        ax_o.set_xlim(t_lo, t_hi)
        ax_o.set_ylim(*pwm_lim)
        ax_o.grid(True, alpha=0.3, linestyle=":")
        ax_o.legend(loc="upper right", fontsize=8.0, framealpha=0.93)

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.915])
    out_path = os.path.join(FIG_DIR, "fig_steady_zoom_read_vs_output.png")
    fig.savefig(out_path, dpi=220)
    plt.close(fig)
    return out_path


def main():
    with open(os.path.join(BASE_DIR, "summary_metrics.json"), "r", encoding="utf-8") as f:
        summary = json.load(f)
    p1 = build_master_figure(summary)
    p2 = build_zoomed_waveform_figure(summary)
    print("GENERATED:", p1)
    print("GENERATED:", p2)


if __name__ == "__main__":
    main()
