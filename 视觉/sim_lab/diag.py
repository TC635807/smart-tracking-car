# -*- coding: utf-8 -*-
import math
import os
import sys

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)
from run_benchmark import load_module, run_episode
from tracks import build_offtrack_recovery_test

ft = load_module("final_task", os.path.abspath(os.path.join(SIM_DIR, "..", "src", "final_task.py")))
r = run_episode("final_task", ft, build_offtrack_recovery_test(), max_time_s=8.0)
print("offtrack_recovery:", r["finished"], r["fail_reason"], "time=", r["time_s"], "maxCTE=", r["max_cte_cm"])
for row in r["traj"][14:55]:
    print(
        f"  t={row['t']:4.2f} st={row['status']:<8} v={row['v']:.2f}/{row['cmd_v']:.2f} "
        f"str={row['steer']:+.2f} m={row['mode']} k={row['k']:+5.2f} "
        f"cte={row['cte']*100:4.1f}cm xy=({row['fx']:+.2f},{row['fy']:+.2f}) th={math.degrees(row['th']):+5.1f}d"
    )
