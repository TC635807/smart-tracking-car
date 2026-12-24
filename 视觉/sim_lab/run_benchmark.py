# -*- coding: utf-8 -*-
"""Headless benchmark, A/B comparison (task3 vs final_task), robustness sweep, and SVG report.

Runs BOTH the actual `src/task3_vision_nav.py` and `src/final_task.py` inside the
high-fidelity STM32 Ackermann/Diff + 3D pitched-camera simulator across all 6 tracks.
"""

import importlib.util
import math
import os
import sys
import time

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(SIM_DIR, "..", "src"))
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from k210_mock import SIM_CLOCK, patch_time_module
from tracks import ALL_TRACKS
from vehicle_sim import AckermannVehicle, CameraModel

patch_time_module(time)


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def advance_track_progress(x, y, pts, prog_idx, closed=False):
    """Advance progress index cleanly along track even across tight hairpins."""
    n = len(pts)
    best_d = 1e9
    best_delta = 0
    # Asymmetric forward window: allow slight backward (-10cm) and generous forward (+95cm)
    # so even if car cuts inside a 20cm hairpin apex it smoothly picks up the exit leg!
    for delta in range(-10, 96):
        idx = prog_idx + delta
        if closed:
            idx %= n
        else:
            if idx < 0 or idx >= n:
                continue
        d = math.hypot(x - pts[idx][0], y - pts[idx][1])
        # Tiny forward-locality bias to prefer continuous progress over jumping legs prematurely
        score = d + max(0, delta - 35) * 0.0025
        if score < best_d:
            best_d = score
            best_delta = delta
    # True geometric cross-track error across entire track
    true_cte = 1e9
    for i in range(0, n, 2):
        d = math.hypot(x - pts[i][0], y - pts[i][1])
        if d < true_cte:
            true_cte = d
    new_idx = (prog_idx + best_delta) % n if closed else max(0, min(n - 1, prog_idx + best_delta))
    return new_idx, best_delta, true_cte


def _compute_signed_breakdown(traj, pts, closed):
    """Compute straight-line mean CTE and corner inside/outside peak deviation (cm)."""
    n = len(pts)
    st_list = []
    max_in = 0.0
    max_out = 0.0
    for row in traj:
        fx, fy = row["fx"], row["fy"]
        bi = 0
        bd = 1e9
        for i in range(0, n, 2):
            d = math.hypot(fx - pts[i][0], fy - pts[i][1])
            if d < bd:
                bd = d
                bi = i
        i0 = (bi - 2) % n if closed else max(0, bi - 2)
        i1 = (bi + 2) % n if closed else min(n - 1, bi + 2)
        tx, ty = pts[i1][0] - pts[i0][0], pts[i1][1] - pts[i0][1]
        tn = math.hypot(tx, ty)
        if tn < 1e-6:
            continue
        tx /= tn
        ty /= tn
        sd = (-ty * (fx - pts[bi][0]) + tx * (fy - pts[bi][1])) * 100.0
        sp = 8
        p0 = pts[(bi - sp) % n] if closed else pts[max(0, bi - sp)]
        p1 = pts[bi]
        p2 = pts[(bi + sp) % n] if closed else pts[min(n - 1, bi + sp)]
        ax, ay = p1[0] - p0[0], p1[1] - p0[1]
        bx, by = p2[0] - p1[0], p2[1] - p1[1]
        cx, cy = p2[0] - p0[0], p2[1] - p0[1]
        den = math.hypot(ax, ay) * math.hypot(bx, by) * math.hypot(cx, cy)
        k = (2.0 * (ax * by - ay * bx)) / den if den > 1e-6 else 0.0
        if abs(k) < 0.8:
            st_list.append(abs(sd))
        else:
            in_cm = sd if k > 0 else -sd
            if in_cm >= 0.0:
                if in_cm > max_in:
                    max_in = in_cm
            else:
                if -in_cm > max_out:
                    max_out = -in_cm
    mean_st = (sum(st_list) / float(len(st_list))) if st_list else 0.0
    return mean_st, max_in, max_out


def run_episode(
    algo_name,
    mod,
    track,
    cam_pitch_deg=None,
    cam_h_m=0.145,
    diff_yaw_eff=0.60,
    max_lat_accel=2.0,
    fps=25.0,
    max_time_s=18.0,
    enable_glare=True,
    enable_tiles=True,
    cmd_delay_frames=0,
    force_hairpin_overshoot=False,
    overrides=None,
):
    """Physical pitch can differ from calibration. Delay is extra to the two chassis queue frames."""
    if cam_pitch_deg is None:
        cam_pitch_deg = getattr(mod, "CAM_PITCH_DEG", 45.0)
    SIM_CLOCK.now_ms = 0
    dt_s = 1.0 / fps
    dt_ms = int(round(dt_s * 1000.0))

    pts = track["pts"]
    closed = track["closed"]
    n_pts = len(pts)
    sx, sy, sth = track["start_pose"]
    glare = track["glare_spots"] if enable_glare else ()

    cam = CameraModel(cam_x_m=0.145, cam_h_m=cam_h_m, pitch_deg=cam_pitch_deg)
    veh = AckermannVehicle(x=sx, y=sy, theta=sth, diff_yaw_eff=diff_yaw_eff, max_lat_accel=max_lat_accel)

    if algo_name == "final_task":
        if overrides:
            # Keep parameter sweeps independent even when a candidate sets fewer fields.
            mod = load_module(mod.__name__, mod.__file__)
            for k, v in overrides.items():
                setattr(mod, k, v)
        # Constructor defaults are bound on import. Apply calibration overrides explicitly.
        geom = mod.CameraGeometry(mod.CAM_X_M, mod.CAM_H_M, mod.CAM_PITCH_DEG,
                                  mod.CAM_HFOV_DEG, mod.MAX_LOOKAHEAD_M, mod.TAPE_WIDTH_M)
        vision = mod.CurveVisionEngine(geom)
        ctrl = mod.ApexRaceController(port=None, dry_run=True)
    else:
        vision = mod.AntiGlareLineVision()
        ctrl = mod.CarController(port=None, dry_run=True)

    # Closed-loop progress and the finish line must use the same axle.
    # Otherwise a 14.4 cm wheelbase gives the car a head start on small loops.
    if closed:
        sx, sy = veh.front_axle_xy()
    # Find initial track index nearest start pose
    prog_idx = 0
    bd0 = 1e9
    for i, p in enumerate(pts):
        d = math.hypot(sx - p[0], sy - p[1])
        if d < bd0:
            bd0 = d
            prog_idx = i
    start_idx = prog_idx
    total_prog = 0
    max_steps = int(max_time_s * fps)
    # Open tracks use a roughly 24 cm finish tolerance (1 cm samples).
    target_prog = n_pts if closed else max(20, n_pts - 24 - start_idx)
    disturbed = False
    is_offtrack_test = (track["name"] == "offtrack_recovery")
    if is_offtrack_test:
        # Start on the straight cleanly, then inject a forced off-track kick at t=0.6s
        veh.x, veh.y, veh.theta = 0.12, 0.0, 0.0
        prog_idx = 12
        start_idx = 12
        target_prog = max(20, n_pts - 24 - start_idx)

    traj = []
    cmd_queue = []
    max_cte = 0.0
    cte_sum = 0.0
    offtrack_frames = 0
    recover_frames = 0
    diff_frames = 0
    finished = False
    finish_time_s = max_time_s
    fail_reason = ""
    speed_sum = 0.0
    overshoot_injected = False

    for step in range(max_steps):
        now_ms = SIM_CLOCK.now_ms
        img = cam.render(veh.x, veh.y, veh.theta, pts, closed=closed, glare_spots=glare, enable_tiles=enable_tiles)

        if algo_name == "final_task":
            vf = vision.process(img, step, ctrl.slam.map_pts)
            cmd = ctrl.update(vf, dt_ms, now_ms)
            status = ctrl.status
            k_now = ctrl.last_query.kappa_now
            map_snap = list(ctrl.slam.map_pts) if step % 6 == 0 else None
        else:
            res = vision.process(img, step)
            cmd = ctrl.update(res)
            status = ctrl.status
            k_now = 0.0
            map_snap = None

        if cmd_delay_frames > 0:
            cmd_queue.append(cmd)
            if len(cmd_queue) > cmd_delay_frames:
                exec_cmd = cmd_queue.pop(0)
            else:
                exec_cmd = cmd_queue[0]
        else:
            exec_cmd = cmd

        veh.step(exec_cmd.speed, exec_cmd.steer, exec_cmd.mode, dt_total=dt_s, substeps=4)
        if is_offtrack_test and (not disturbed) and step == int(0.75 * fps):
            # Forced mid-run off-track kick: 13cm sideways + 42 deg heading error!
            veh.y -= 0.13
            veh.theta -= math.radians(42.0)
            disturbed = True
        if force_hairpin_overshoot and (not overshoot_injected) and prog_idx >= 120:
            # Simulate real-car hairpin overshoot: push car 16cm straight past bend apex with bad heading!
            veh.x += 0.16 * math.cos(veh.theta)
            veh.y += 0.16 * math.sin(veh.theta)
            veh.theta -= math.radians(28.0)
            overshoot_injected = True
        SIM_CLOCK.advance(dt_ms)

        fx, fy = veh.front_axle_xy()
        new_idx, delta_idx, cte = advance_track_progress(fx, fy, pts, prog_idx, closed)
        prog_idx = new_idx
        if closed:
            total_prog += delta_idx
        else:
            # Open track: honest net progress from start_idx
            total_prog = max(total_prog, prog_idx - start_idx)
            # Also mark finished if car physically reached within 24cm of the track endpoint after passing halfway
            if total_prog > target_prog * 0.55 and math.hypot(fx - pts[-1][0], fy - pts[-1][1]) < 0.24:
                total_prog = target_prog

        if cte > max_cte:
            max_cte = cte
        cte_sum += cte
        speed_sum += veh.speed
        if cte > 0.12:
            offtrack_frames += 1
        if status.startswith("REC") or status.startswith("REV") or status == "RECOVER":
            recover_frames += 1
        if cmd.mode in (1, 2):
            diff_frames += 1

        traj.append({
            "t": step * dt_s,
            "x": veh.x,
            "y": veh.y,
            "fx": fx,
            "fy": fy,
            "th": veh.theta,
            "v": veh.speed,
            "cmd_v": cmd.speed,
            "steer": cmd.steer,
            "mode": cmd.mode,
            "cte": cte,
            "status": status,
            "k": k_now,
            "map": map_snap,
        })

        # Early abort if completely lost and stopped or flew way off course
        if cte > 0.45:
            fail_reason = "OFFTRACK(%.2fm)" % cte
            break
        if status in ("LOST_STOP",) or (step > 40 and status == "WAIT_LINE" and veh.speed < 0.01):
            fail_reason = "STOPPED(%s)" % status
            break
        if total_prog >= target_prog:
            finished = True
            finish_time_s = (step + 1) * dt_s
            break

    n_run = max(1, len(traj))
    completion = min(100.0, max(0.0, 100.0 * total_prog / float(max(1, target_prog))))
    if not finished and not fail_reason:
        fail_reason = "TIMEOUT(%.0f%%)" % completion

    mean_st_cm, max_in_cm, max_out_cm = _compute_signed_breakdown(traj, pts, closed)
    return {
        "algo": algo_name,
        "pitch": cam_pitch_deg,
        "track": track["name"],
        "finished": finished,
        "completion_pct": completion,
        "time_s": finish_time_s,
        "avg_v": speed_sum / float(n_run),
        "mean_cte_cm": (cte_sum / float(n_run)) * 100.0,
        "max_cte_cm": max_cte * 100.0,
        "straight_cte_cm": mean_st_cm,
        "max_in_cm": max_in_cm,
        "max_out_cm": max_out_cm,
        "offtrack_pct": 100.0 * offtrack_frames / float(n_run),
        "recover_pct": 100.0 * recover_frames / float(n_run),
        "diff_pct": 100.0 * diff_frames / float(n_run),
        "fail_reason": fail_reason,
        "traj": traj,
        "track_pts": pts,
        "closed": closed,
        "glare_spots": glare,
    }


def generate_html_report(results_pairs, out_path):
    """Build a crisp standalone HTML report with SVG bird's-eye trajectories & metrics."""
    cards = []
    for t3, ft in results_pairs:
        pts = ft["track_pts"]
        xs = [p[0] for p in pts] + [r["fx"] for r in ft["traj"]] + [r["fx"] for r in t3["traj"]]
        ys = [p[1] for p in pts] + [r["fy"] for r in ft["traj"]] + [r["fy"] for r in t3["traj"]]
        min_x, max_x = min(xs) - 0.15, max(xs) + 0.15
        min_y, max_y = min(ys) - 0.15, max(ys) + 0.15
        span_x = max(0.4, max_x - min_x)
        span_y = max(0.4, max_y - min_y)
        W, H = 480, 340
        scale = min((W - 30) / span_x, (H - 30) / span_y)
        ox = (W - span_x * scale) * 0.5
        oy = (H - span_y * scale) * 0.5

        def to_svg(x, y):
            sx_ = ox + (x - min_x) * scale
            sy_ = H - (oy + (y - min_y) * scale)
            return "%.1f,%.1f" % (sx_, sy_)

        track_poly = " ".join(to_svg(p[0], p[1]) for p in pts[::2])
        t3_poly = " ".join(to_svg(r["fx"], r["fy"]) for r in t3["traj"])
        ft_poly = " ".join(to_svg(r["fx"], r["fy"]) for r in ft["traj"])

        # Highlight where final_task used differential assist (orange dots)
        diff_dots = []
        for r in ft["traj"]:
            if r["mode"] in (1, 2):
                sx_s, sy_s = to_svg(r["fx"], r["fy"]).split(",")
                diff_dots.append(f'<circle cx="{sx_s}" cy="{sy_s}" r="2.6" fill="#ff9800" opacity="0.85"/>')

        glare_circles = []
        for gx, gy, gr, _ in ft["glare_spots"]:
            sx_s, sy_s = to_svg(gx, gy).split(",")
            glare_circles.append(
                f'<circle cx="{sx_s}" cy="{sy_s}" r="{gr*scale:.1f}" fill="#fff59d" opacity="0.22" stroke="#fbc02d" stroke-dasharray="3,3"/>'
            )

        t3_badge = "PASS %.2fs" % t3["time_s"] if t3["finished"] else f"FAIL ({t3['fail_reason']})"
        ft_badge = "PASS %.2fs" % ft["time_s"] if ft["finished"] else f"FAIL ({ft['fail_reason']})"
        t3_col = "#4caf50" if t3["finished"] else "#ef5350"
        ft_col = "#00e676" if ft["finished"] else "#ef5350"

        cards.append(f"""
        <div class="card">
          <h3>{ft['track']}</h3>
          <div class="stats">
            <span style="color:{t3_col}"><b>task3</b>: {t3_badge} | avgV={t3['avg_v']:.2f} | maxCTE={t3['max_cte_cm']:.1f}cm</span><br/>
            <span style="color:{ft_col}"><b>final_task</b>: {ft_badge} | avgV={ft['avg_v']:.2f} | meanCTE={ft['mean_cte_cm']:.1f}cm | maxCTE={ft['max_cte_cm']:.1f}cm | 直道={ft['straight_cte_cm']:.1f}cm | 内贴={ft['max_in_cm']:.1f}cm | 外偏={ft['max_out_cm']:.1f}cm</span>
          </div>
          <svg width="{W}" height="{H}" viewBox="0 0 {W} {H}">
            <rect width="{W}" height="{H}" fill="#151922" rx="8"/>
            {''.join(glare_circles)}
            <polyline points="{track_poly}" fill="none" stroke="#616161" stroke-width="6" stroke-linecap="round" stroke-linejoin="round"/>
            <polyline points="{t3_poly}" fill="none" stroke="#ef5350" stroke-width="2" stroke-dasharray="5,4" opacity="0.85"/>
            <polyline points="{ft_poly}" fill="none" stroke="#00e5ff" stroke-width="2.6"/>
            {''.join(diff_dots)}
          </svg>
        </div>
        """)

    html = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"/>
<title>K210 Final Task Simulation Report</title>
<style>
  body {{ background:#0d1117; color:#e6edf3; font-family:system-ui,sans-serif; margin:20px; }}
  .legend {{ margin-bottom:16px; font-size:14px; color:#9da7b3; }}
  .grid {{ display:grid; grid-template-columns:repeat(auto-fill,minmax(500px,1fr)); gap:18px; }}
  .card {{ background:#161b22; border:1px solid #30363d; border-radius:10px; padding:14px; }}
  h3 {{ margin:0 0 8px 0; color:#58a6ff; }}
  .stats {{ font-family:Consolas,monospace; font-size:12.5px; line-height:1.5; margin-bottom:10px; }}
</style></head>
<body>
  <h2>K210 Final Task vs Task3 仿真对比 · 光轴下俯 {results_pairs[0][1]["pitch"]:g}°</h2>
  <div class="legend">
    灰色粗线 = 真实黑胶带赛道 &nbsp;|&nbsp; <span style="color:#ef5350">红色虚线 = task3 轨迹</span> &nbsp;|&nbsp;
    <span style="color:#00e5ff">青色实线 = final_task 轨迹</span> &nbsp;|&nbsp; <span style="color:#ff9800">橙点 = 差速指令（包括回旋找线）</span> &nbsp;|&nbsp;
    <span style="color:#fbc02d">黄圈 = 瓷砖强反光区</span>
  </div>
  <div class="grid">{''.join(cards)}</div>
</body></html>"""
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(html)


def main():
    task3_mod = load_module("task3_vision_nav", os.path.join(SRC_DIR, "task3_vision_nav.py"))
    final_mod = load_module("final_task", os.path.join(SRC_DIR, "final_task.py"))

    pitch0 = final_mod.CAM_PITCH_DEG
    print(f"=== A/B BENCHMARK: task3_vision_nav vs final_task (pitch={pitch0:g}deg, H=0.145m, 60cm tiles + glare) ===")
    hdr = f"{'Track':<20} | {'Algo':<10} | {'Result':<16} | {'Time':>6} | {'AvgV':>5} | {'MeanCTE':>7} | {'MaxCTE':>6} | {'StrCTE':>6} | {'InMax':>6} | {'OutMax':>6}"
    print(hdr)
    print("-" * len(hdr))

    pairs = []
    for builder in ALL_TRACKS:
        track = builder()
        r3 = run_episode("task3", task3_mod, track, cam_pitch_deg=pitch0, cam_h_m=0.145)
        rf = run_episode("final_task", final_mod, track, cam_pitch_deg=pitch0, cam_h_m=0.145)
        pairs.append((r3, rf))
        for r in (r3, rf):
            res_txt = "PASS" if r["finished"] else r["fail_reason"]
            print(
                f"{r['track']:<20} | {r['algo']:<10} | {res_txt:<16} | "
                f"{r['time_s']:5.2f}s | {r['avg_v']:5.2f} | {r['mean_cte_cm']:5.1f}cm | "
                f"{r['max_cte_cm']:4.1f}cm | {r['straight_cte_cm']:4.1f}cm | "
                f"{r['max_in_cm']:4.1f}cm | {r['max_out_cm']:4.1f}cm"
            )

    report_path = os.path.join(SIM_DIR, "report.html")
    generate_html_report(pairs, report_path)
    print(f"\n[sim] Report saved to: {report_path}")

    # Robustness sweep across camera pitch, diff slip & low-grip tiles (sim-to-real test!)
    print("\n=== ROBUSTNESS SWEEP (final_task on photo_hairpin & closed_race_circuit) ===")
    photo_t = ALL_TRACKS[0]()
    circuit_t = ALL_TRACKS[4]()
    sweep_cases = (
        (pitch0 - 5, 0.60, 2.0),
        (pitch0, 0.45, 2.0),
        (pitch0, 0.60, 2.0),
        (pitch0, 0.75, 2.0),
        (pitch0, 0.60, 1.4),
        (pitch0 + 3, 0.60, 2.0),
        (pitch0 + 5, 0.60, 2.0),
    )
    for pitch, diff_eff, grip in sweep_cases:
        r_p = run_episode("final_task", final_mod, photo_t, cam_pitch_deg=pitch, diff_yaw_eff=diff_eff, max_lat_accel=grip)
        r_c = run_episode("final_task", final_mod, circuit_t, cam_pitch_deg=pitch, diff_yaw_eff=diff_eff, max_lat_accel=grip)
        p_st = f"PASS {r_p['time_s']:.2f}s (max {r_p['max_cte_cm']:.1f}cm)" if r_p["finished"] else f"FAIL {r_p['fail_reason']}"
        c_st = f"PASS {r_c['time_s']:.2f}s (max {r_c['max_cte_cm']:.1f}cm)" if r_c["finished"] else f"FAIL {r_c['fail_reason']}"
        print(f"pitch={pitch:4.1f}deg diff={diff_eff:.2f} grip={grip:.1f} | photo_hairpin: {p_st:<28} | circuit: {c_st}")

    # Real-car stress tests: low FPS + latency + forced hairpin overshoot recovery!
    print("\n=== REAL-CAR STRESS TESTS (low FPS + latency + hairpin overshoot recovery) ===")
    stress_cases = (
        ("15fps + 1f extra lag", photo_t, dict(fps=15.0, cmd_delay_frames=1, cam_pitch_deg=pitch0)),
        ("15fps + 2f extra lag", photo_t, dict(fps=15.0, cmd_delay_frames=2, cam_pitch_deg=pitch0)),
        ("15fps + 2f extra lag (circuit)", circuit_t, dict(fps=15.0, cmd_delay_frames=2, cam_pitch_deg=pitch0, max_time_s=24.0)),
        ("hairpin_overshoot_rec", photo_t, dict(fps=20.0, cmd_delay_frames=1, force_hairpin_overshoot=True, max_time_s=22.0)),
        ("pitch+5 + 15fps + 1f", photo_t, dict(fps=15.0, cmd_delay_frames=1, cam_pitch_deg=pitch0 + 5)),
    )
    for label, trk, kw in stress_cases:
        rs = run_episode("final_task", final_mod, trk, **kw)
        st = (f"PASS {rs['time_s']:.2f}s (in={rs['max_in_cm']:.1f}cm out={rs['max_out_cm']:.1f}cm rec={rs['recover_pct']:.0f}%)"
              if rs["finished"] else f"FAIL {rs['fail_reason']} (comp={rs['completion_pct']:.0f}%)")
        print(f"{label:<26} | {st}")


if __name__ == "__main__":
    main()
