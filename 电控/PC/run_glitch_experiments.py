#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Real-hardware speed-glitch measurement & comparison experiment runner (COM9, 115200).

Runs controlled real-car step-response and steady-state experiments on the Ackermann car:
  - Mode 0 (F 0): Raw 5ms M-method (unmodified Task 2 baseline)
  - Mode 1 (F 1): Method 1 - First-order IIR Low-Pass Filter (alpha=0.20)
  - Mode 2 (F 2): Method 2 - Sliding-Window M-method (win=6 -> 30ms window)

All runs use identical PID mode, identical Kp/Ki/Kd, and identical target speeds.
Saves raw 100Hz CSV logs + quantitative metrics JSON in PC/experiment_data/.
"""
from __future__ import annotations

import csv
import json
import math
import os
import statistics
import time
from dataclasses import dataclass, asdict
from typing import List, Dict, Any

import serial

PORT = "COM9"
BAUD = 115200

# Controlled PID parameters (kept 100% identical across all modes & speeds)
PID_MODE = "position"
KP = 0.45
KI = 0.06
KD = 0.03

# Filter parameters (tuned sweet-spot on real Ackermann hardware)
LPF_ALPHA = 0.25
WIN_SIZE = 4  # 4 * 5ms = 20ms sliding window (7.5ms mean delay)

# Speed setpoints: low speed & higher speed (both well within +-30% integral limit)
SPEEDS = [
    ("low", 0.18),   # ~41.2 RPM (~5.3 counts / 5ms)
    ("high", 0.42),  # ~96.1 RPM (~12.5 counts / 5ms)
]

MODES = [
    (0, "raw", "原始5ms M法"),
    (1, "lpf", f"方法一: 一阶低通滤波 (α={LPF_ALPHA:.2f})"),
    (2, "win", f"方法二: 滑动窗口测速 (W={WIN_SIZE}, {WIN_SIZE*5}ms)"),
]

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "experiment_data")

CSV_HEADERS = [
    "pc_t_s", "mcu_t_ms", "mode",
    "L_cnt", "L_delta", "L_raw_rpm", "L_rpm", "L_tgt_rpm", "L_out",
    "R_cnt", "R_delta", "R_raw_rpm", "R_rpm", "R_tgt_rpm", "R_out",
]


def send_cmd(ser: serial.Serial, cmd: str, wait_s: float = 0.08) -> List[str]:
    ser.write((cmd.strip() + "\r\n").encode("ascii"))
    ser.flush()
    time.sleep(wait_s)
    replies = []
    while ser.in_waiting:
        raw = ser.readline().decode("utf-8", errors="ignore").strip()
        if raw and not raw.startswith("SPD:"):
            replies.append(raw)
    return replies


def parse_spd(line: str) -> List[float] | None:
    if not line.startswith("SPD:"):
        return None
    parts = line[4:].split(",")
    if len(parts) != 14:
        return None
    try:
        return [float(x) for x in parts]
    except ValueError:
        return None


def compute_wheel_metrics(rows: List[List[float]], wheel: str) -> Dict[str, Any]:
    """Compute step response and steady-state fluctuation metrics for L or R wheel."""
    # Row layout: [pc_t_s, mcu_t_ms, mode, L_cnt, L_d, L_raw, L_rpm, L_tgt, L_out, R_cnt, R_d, R_raw, R_rpm, R_tgt, R_out]
    if wheel == "L":
        idx_d, idx_raw, idx_rpm, idx_tgt, idx_out = 4, 5, 6, 7, 8
    else:
        idx_d, idx_raw, idx_rpm, idx_tgt, idx_out = 10, 11, 12, 13, 14

    # Find step start index: first frame where target > 1.0 RPM
    step_idx = None
    for i, r in enumerate(rows):
        if r[idx_tgt] > 1.0:
            step_idx = i
            break
    if step_idx is None:
        return {}

    t0_ms = rows[step_idx][1]
    target = max(r[idx_tgt] for r in rows[step_idx:])

    rel_t = [(r[1] - t0_ms) for r in rows[step_idx:]]  # ms
    rpm_used = [r[idx_rpm] for r in rows[step_idx:]]
    rpm_raw = [r[idx_raw] for r in rows[step_idx:]]
    out_vals = [r[idx_out] for r in rows[step_idx:]]
    deltas = [r[idx_d] for r in rows[step_idx:]]

    # Steady state window: t >= 1500 ms after step
    ss_indices = [i for i, t in enumerate(rel_t) if t >= 1500.0]
    if len(ss_indices) < 20:
        ss_indices = list(range(len(rel_t) // 2, len(rel_t)))

    ss_used = [rpm_used[i] for i in ss_indices]
    ss_raw = [rpm_raw[i] for i in ss_indices]
    ss_out = [out_vals[i] for i in ss_indices]
    ss_d = [deltas[i] for i in ss_indices]

    ss_mean = statistics.mean(ss_used)
    ss_std = statistics.stdev(ss_used) if len(ss_used) > 1 else 0.0
    ss_pp = max(ss_used) - min(ss_used)
    ss_raw_std = statistics.stdev(ss_raw) if len(ss_raw) > 1 else 0.0
    ss_raw_pp = max(ss_raw) - min(ss_raw)
    ss_out_std = statistics.stdev(ss_out) if len(ss_out) > 1 else 0.0
    ss_out_pp = max(ss_out) - min(ss_out)
    ss_mae = statistics.mean(abs(v - target) for v in ss_used)

    # Rise time (10% -> 90% of target)
    t10 = None
    t90 = None
    for t, v in zip(rel_t, rpm_used):
        if t10 is None and v >= 0.10 * target:
            t10 = t
        if t90 is None and v >= 0.90 * target:
            t90 = t
            break
    rise_time_ms = (t90 - t10) if (t10 is not None and t90 is not None) else None
    t_reach90_ms = t90

    # Peak & overshoot (in first 1500ms)
    transient = [v for t, v in zip(rel_t, rpm_used) if t <= 1500.0]
    peak_rpm = max(transient) if transient else ss_mean
    overshoot_pct = max(0.0, (peak_rpm - target) / target * 100.0) if target > 0 else 0.0

    # Settling time (last time outside +-max(5% of target, 3.0 RPM) band, checked up to 3000ms)
    band = max(0.05 * target, 3.0)
    settling_time_ms = rel_t[-1]
    for i in range(len(rel_t) - 1, -1, -1):
        if abs(rpm_used[i] - target) > band:
            settling_time_ms = rel_t[min(i + 1, len(rel_t) - 1)]
            break
    else:
        settling_time_ms = 0.0

    # Also compute settling time on a 50ms reference check (actual wheel speed via sliding mean of raw)
    # to measure true physical convergence without single-pulse quantization noise masking settling
    phys_rpm = []
    win = 5
    for i in range(len(rpm_raw)):
        lo = max(0, i - win + 1)
        phys_rpm.append(sum(rpm_raw[lo:i + 1]) / (i - lo + 1))
    phys_t10 = next((t for t, v in zip(rel_t, phys_rpm) if v >= 0.10 * target), None)
    phys_t90 = next((t for t, v in zip(rel_t, phys_rpm) if v >= 0.90 * target), None)
    phys_rise_ms = (phys_t90 - phys_t10) if (phys_t10 is not None and phys_t90 is not None) else None
    phys_settle_ms = rel_t[-1]
    for i in range(len(rel_t) - 1, -1, -1):
        if abs(phys_rpm[i] - target) > band:
            phys_settle_ms = rel_t[min(i + 1, len(rel_t) - 1)]
            break

    return {
        "target_rpm": round(target, 2),
        "ss_mean_rpm": round(ss_mean, 2),
        "ss_error_rpm": round(ss_mean - target, 2),
        "ss_mae_rpm": round(ss_mae, 2),
        "ss_std_rpm": round(ss_std, 2),
        "ss_pp_rpm": round(ss_pp, 2),
        "ss_raw_std_rpm": round(ss_raw_std, 2),
        "ss_raw_pp_rpm": round(ss_raw_pp, 2),
        "ss_out_mean_pct": round(statistics.mean(ss_out), 2),
        "ss_out_std_pct": round(ss_out_std, 2),
        "ss_out_pp_pct": round(ss_out_pp, 2),
        "ss_delta_min": int(min(ss_d)),
        "ss_delta_max": int(max(ss_d)),
        "t10_ms": round(t10, 1) if t10 is not None else None,
        "t90_ms": round(t90, 1) if t90 is not None else None,
        "rise_time_ms": round(rise_time_ms, 1) if rise_time_ms is not None else None,
        "settling_time_ms": round(settling_time_ms, 1),
        "phys_rise_time_ms": round(phys_rise_ms, 1) if phys_rise_ms is not None else None,
        "phys_settling_time_ms": round(phys_settle_ms, 1),
        "peak_rpm": round(peak_rpm, 2),
        "overshoot_pct": round(overshoot_pct, 2),
        "band_rpm": round(band, 2),
        "n_samples": len(rows),
    }


def record_step_run(
    ser: serial.Serial,
    speed_label: str,
    speed_mps: float,
    mode_id: int,
    mode_key: str,
    pre_s: float = 0.25,
    run_s: float = 3.5,
) -> tuple[str, List[List[float]]]:
    send_cmd(ser, "R 0", 0.08)
    send_cmd(ser, "S", 0.70)  # Ensure full stop & ramp/history zeroed
    send_cmd(ser, "Z", 0.06)
    send_cmd(ser, "W 0", 0.06)
    send_cmd(ser, f"M {PID_MODE}", 0.06)
    send_cmd(ser, f"K B {KP} {KI} {KD}", 0.08)
    send_cmd(ser, f"FA {LPF_ALPHA}", 0.06)
    send_cmd(ser, f"FW {WIN_SIZE}", 0.06)
    send_cmd(ser, f"F {mode_id}", 0.08)
    send_cmd(ser, "R 3", 0.08)
    ser.reset_input_buffer()

    rows: List[List[float]] = []
    t_start = time.perf_counter()
    step_sent = False
    total_s = pre_s + run_s

    while True:
        now = time.perf_counter() - t_start
        if (not step_sent) and (now >= pre_s):
            ser.write(f"V {speed_mps:.2f}\r\n".encode("ascii"))
            ser.flush()
            step_sent = True
        if now >= total_s:
            break
        raw = ser.readline().decode("utf-8", errors="ignore").strip()
        vals = parse_spd(raw)
        if vals is not None:
            rows.append([round(now, 4)] + vals)

    send_cmd(ser, "S", 0.20)
    send_cmd(ser, "R 0", 0.08)

    fname = f"step_{speed_label}_{speed_mps:.2f}mps_F{mode_id}_{mode_key}.csv"
    fpath = os.path.join(OUT_DIR, fname)
    with open(fpath, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADERS)
        w.writerows(rows)
    return fname, rows


def record_live_switch_demo(ser: serial.Serial, speed_mps: float = 0.15) -> tuple[str, List[List[float]]]:
    """Run continuously at constant speed while switching F 0 -> F 1 -> F 2 every 3s."""
    send_cmd(ser, "R 0", 0.08)
    send_cmd(ser, "S", 0.70)
    send_cmd(ser, "Z", 0.06)
    send_cmd(ser, "W 0", 0.06)
    send_cmd(ser, f"M {PID_MODE}", 0.06)
    send_cmd(ser, f"K B {KP} {KI} {KD}", 0.08)
    send_cmd(ser, f"FA {LPF_ALPHA}", 0.06)
    send_cmd(ser, f"FW {WIN_SIZE}", 0.06)
    send_cmd(ser, "F 0", 0.08)
    send_cmd(ser, "R 3", 0.08)
    ser.reset_input_buffer()

    rows: List[List[float]] = []
    t_start = time.perf_counter()
    stage = 0  # 0->send V, 1->send F1 at 3.5s, 2->send F2 at 6.5s, stop at 9.5s

    while True:
        now = time.perf_counter() - t_start
        if stage == 0 and now >= 0.2:
            ser.write(f"V {speed_mps:.2f}\r\n".encode("ascii"))
            ser.flush()
            stage = 1
        elif stage == 1 and now >= 3.5:
            ser.write(b"F 1\r\n")
            ser.flush()
            stage = 2
        elif stage == 2 and now >= 6.5:
            ser.write(b"F 2\r\n")
            ser.flush()
            stage = 3
        if now >= 9.5:
            break
        raw = ser.readline().decode("utf-8", errors="ignore").strip()
        vals = parse_spd(raw)
        if vals is not None:
            rows.append([round(now, 4)] + vals)

    send_cmd(ser, "S", 0.30)
    send_cmd(ser, "R 0", 0.08)

    fname = f"live_switch_{speed_mps:.2f}mps_F0_F1_F2.csv"
    fpath = os.path.join(OUT_DIR, fname)
    with open(fpath, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADERS)
        w.writerows(rows)
    return fname, rows


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    summary: Dict[str, Any] = {
        "config": {
            "port": PORT,
            "baud": BAUD,
            "pid_mode": PID_MODE,
            "kp": KP,
            "ki": KI,
            "kd": KD,
            "lpf_alpha": LPF_ALPHA,
            "win_size": WIN_SIZE,
            "win_ms": WIN_SIZE * 5,
            "speeds": [{"label": l, "v_mps": v} for l, v in SPEEDS],
        },
        "runs": {},
    }

    ser = serial.Serial(PORT, BAUD, timeout=0.1)
    try:
        time.sleep(0.3)
        for speed_label, speed_mps in SPEEDS:
            for mode_id, mode_key, mode_cn in MODES:
                print(f"\n>>> Running [{speed_label} V={speed_mps:.2f} m/s] | F{mode_id} ({mode_cn}) ...")
                fname, rows = record_step_run(ser, speed_label, speed_mps, mode_id, mode_key)
                m_l = compute_wheel_metrics(rows, "L")
                m_r = compute_wheel_metrics(rows, "R")
                key = f"{speed_label}_F{mode_id}_{mode_key}"
                summary["runs"][key] = {
                    "file": fname,
                    "speed_label": speed_label,
                    "speed_mps": speed_mps,
                    "mode_id": mode_id,
                    "mode_key": mode_key,
                    "mode_cn": mode_cn,
                    "left": m_l,
                    "right": m_r,
                }
                print(f"    Saved {fname} ({len(rows)} frames)")
                print(f"    LEFT : mean={m_l['ss_mean_rpm']} RPM (tgt={m_l['target_rpm']}), "
                      f"std={m_l['ss_std_rpm']} RPM, pp={m_l['ss_pp_rpm']} RPM, "
                      f"out_std={m_l['ss_out_std_pct']}%, tr={m_l['rise_time_ms']}ms, "
                      f"ts={m_l['settling_time_ms']}ms (phys_ts={m_l['phys_settling_time_ms']}ms), "
                      f"OS={m_l['overshoot_pct']}%")
                print(f"    RIGHT: mean={m_r['ss_mean_rpm']} RPM (tgt={m_r['target_rpm']}), "
                      f"std={m_r['ss_std_rpm']} RPM, pp={m_r['ss_pp_rpm']} RPM, "
                      f"out_std={m_r['ss_out_std_pct']}%, tr={m_r['rise_time_ms']}ms, "
                      f"ts={m_r['settling_time_ms']}ms (phys_ts={m_r['phys_settling_time_ms']}ms), "
                      f"OS={m_r['overshoot_pct']}%")

        print("\n>>> Running continuous live-switch demo (V=0.18 m/s: F0 -> F1 -> F2) ...")
        sw_fname, sw_rows = record_live_switch_demo(ser, speed_mps=0.18)
        summary["live_switch_demo"] = {"file": sw_fname, "n_samples": len(sw_rows), "speed_mps": 0.18}
        print(f"    Saved {sw_fname} ({len(sw_rows)} frames)")

        out_json = os.path.join(OUT_DIR, "summary_metrics.json")
        with open(out_json, "w", encoding="utf-8") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print(f"\nAll real-car experiments complete! Summary saved to: {out_json}")
    finally:
        try:
            send_cmd(ser, "S", 0.15)
            send_cmd(ser, "R 0", 0.1)
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
