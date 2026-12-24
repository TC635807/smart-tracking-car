# -*- coding: utf-8 -*-
"""Systematic parameter sweep for final_task.py across tight hairpins and race circuit."""

import os
import sys

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)
from run_benchmark import load_module, run_episode
from tracks import (
    build_closed_race_circuit,
    build_photo_hairpin,
    build_rapid_chicane_s,
    build_sharp_90_corner,
    build_ultra_hairpin_r16,
)

ft = load_module("final_task", os.path.abspath(os.path.join(SIM_DIR, "..", "src", "final_task.py")))

TRACKS = [
    build_photo_hairpin(),
    build_ultra_hairpin_r16(),
    build_sharp_90_corner(),
    build_rapid_chicane_s(),
    build_closed_race_circuit(),
]

CANDIDATES = [
    ("V2_base", dict(V_STRAIGHT_MAX=0.66, V_CORNER_MIN=0.23, A_LAT_MAX=0.84, A_BRAKE_PLAN=1.35, FF_LAG_S=0.24, K_FF=1.15, LD_MIN_M=0.16, DIFF_ENTER_KAPPA=4.85, DIFF_ENTER_PSI_HARD=0.86)),
    ("C1_earlybrake", dict(V_STRAIGHT_MAX=0.66, V_CORNER_MIN=0.20, A_LAT_MAX=0.58, A_BRAKE_PLAN=1.10, FF_LAG_S=0.26, K_FF=1.30, LD_MIN_M=0.13, DIFF_ENTER_KAPPA=4.70, DIFF_ENTER_PSI_HARD=0.82)),
    ("C2_tightcarve", dict(V_STRAIGHT_MAX=0.68, V_CORNER_MIN=0.20, A_LAT_MAX=0.52, A_BRAKE_PLAN=1.00, FF_LAG_S=0.28, K_FF=1.40, LD_MIN_M=0.12, DIFF_ENTER_KAPPA=4.60, DIFF_ENTER_PSI_HARD=0.78)),
    ("C3_fast_balanced", dict(V_STRAIGHT_MAX=0.68, V_CORNER_MIN=0.22, A_LAT_MAX=0.66, A_BRAKE_PLAN=1.15, FF_LAG_S=0.26, K_FF=1.35, LD_MIN_M=0.13, DIFF_ENTER_KAPPA=4.75, DIFF_ENTER_PSI_HARD=0.82)),
    ("C4_low_lat_fast_diff", dict(V_STRAIGHT_MAX=0.68, V_CORNER_MIN=0.21, A_LAT_MAX=0.46, A_BRAKE_PLAN=0.95, FF_LAG_S=0.28, K_FF=1.40, LD_MIN_M=0.12, DIFF_ENTER_KAPPA=4.50, DIFF_ENTER_PSI_HARD=0.75, DIFF_ASSIST_SPEED=0.30)),
]

for name, ov in CANDIDATES:
    passes = 0
    tot_t = 0.0
    worst_cte = 0.0
    details = []
    for t in TRACKS:
        r = run_episode("final_task", ft, t, max_time_s=15.0, overrides=ov)
        if r["finished"]:
            passes += 1
            tot_t += r["time_s"]
            details.append(f"{t['name'][:5]}:{r['time_s']:.2f}s({r['max_cte_cm']:.0f}cm)")
        else:
            tot_t += 15.0
            details.append(f"{t['name'][:5]}:FAIL({r['completion_pct']:.0f}%)")
        if r["max_cte_cm"] > worst_cte:
            worst_cte = r["max_cte_cm"]
    print(f"{name:<20} | {passes}/5 | sumT={tot_t:5.2f}s | worstCTE={worst_cte:4.1f}cm | " + "  ".join(details), flush=True)
