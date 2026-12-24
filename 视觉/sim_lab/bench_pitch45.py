"""Reproduce the P45-R2 straight, corner and loop tests. No hardware access."""
import argparse
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from run_benchmark import ALL_TRACKS, load_module, run_episode

DEFAULT_SRC = Path(__file__).resolve().parents[1] / "src" / "final_task.py"
SCENARIOS = [(12, 45, 0), (11, 45, 0), (15, 45, 0), (12, 40, 0), (12, 50, 0), (12, 45, 1)]


def make_track(index):
    if index < len(ALL_TRACKS):
        return ALL_TRACKS[index]()
    # Start with the front axle on the line, tangent to the loop.
    kind = index - len(ALL_TRACKS)
    if kind == 0:
        name = "straight_3m"
        pts = [(i * 0.01, 0.0) for i in range(301)]
    else:
        radius = (0.30, 0.24, 0.20)[(kind - 1) // 2]
        sign = 1 if kind % 2 else -1
        name = "loop_%d_%s" % (round(radius * 100), "left" if sign == 1 else "right")
        count = round(2 * math.pi * radius * 100)
        step = 2 * math.pi / count
        pts = [(radius * math.sin(i * step), sign * radius * (1 - math.cos(i * step)))
               for i in range(count)]
    return dict(name=name, pts=pts, closed=kind != 0, start_pose=(-0.144, 0, 0), glare_spots=[])


def simulate(case):
    src, index, fps, pitch, delay = case
    mod = load_module("controller", src)
    # For an older file, change only the calibration and usable distance.
    calibration = None if src == DEFAULT_SRC else dict(CAM_PITCH_DEG=45, MAX_LOOKAHEAD_M=0.36)
    r = run_episode("final_task", mod, make_track(index), cam_pitch_deg=pitch, fps=fps,
                    max_time_s=30, cmd_delay_frames=delay, overrides=calibration)
    row = "%s,%d,%d,%d,%s,%.2f,%.2f,%.2f,%.2f,%.2f" % (
        r["track"], fps, pitch, delay, r["fail_reason"] or "PASS", r["time_s"],
        r["mean_cte_cm"], r["max_cte_cm"], r["recover_pct"], r["diff_pct"])
    return r["finished"], row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sweep", action="store_true", help="also vary FPS, physical pitch and delay")
    p.add_argument("--baseline", type=Path, help="older final_task.py with 45 degree calibration")
    p.add_argument("--workers", type=int, default=4)
    args = p.parse_args()
    source = args.baseline.resolve() if args.baseline else DEFAULT_SRC
    cases = [(source, i, *scenario) for scenario in (SCENARIOS if args.sweep else SCENARIOS[:1])
             for i in range(len(ALL_TRACKS) + 7)]
    failed = 0
    print("track,fps,pitch,extra_delay_frames,result,seconds,mean_cm,max_cm,recovery_pct,diff_pct")
    with ProcessPoolExecutor(args.workers) as pool:
        for passed, row in pool.map(simulate, cases):
            print(row, flush=True)
            failed += int(not passed)
    return int(failed > 0)


if __name__ == "__main__":
    raise SystemExit(main())
