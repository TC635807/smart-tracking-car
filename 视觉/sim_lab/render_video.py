# -*- coding: utf-8 -*-
"""Render a dual-panel MP4 simulation showcase video of `src/final_task.py`.

Left panel : 2D bird's-eye Ackermann vehicle + tile grid + glare + FOV + SLAM map + trail
Right panel: Live synthetic 320x240 K210 upright camera view + scan bands + blobs + SLAM reprojection

Run with system Python (PIL + numpy + ffmpeg):
    python sim_lab/render_video.py
"""

import math
import os
import shutil
import subprocess
import sys
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(SIM_DIR, "..", "src"))
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from k210_mock import SIM_CLOCK, patch_time_module
from tracks import ALL_TRACKS
from vehicle_sim import AckermannVehicle, CameraModel, TRACK_M, WHEELBASE_M
import run_benchmark as rb

patch_time_module(time)

W_OUT, H_OUT = 1280, 640
HDR_H = 54
LEFT_W = 676
RIGHT_X = LEFT_W
RIGHT_W = W_OUT - LEFT_W
FPS_OUT = 25


def load_font(size, bold=False, mono=False):
    candidates = []
    if mono:
        candidates += [r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf"]
    candidates += [
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ]
    for p in candidates:
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


FONT_TITLE = load_font(20, bold=True)
FONT_SUB = load_font(15, bold=False)
FONT_MONO_B = load_font(15, bold=True, mono=True)
FONT_MONO = load_font(13, bold=False, mono=True)
FONT_SMALL = load_font(12, bold=False)


def status_color(st):
    if st == "RACE":
        return (0, 220, 120)
    if st.startswith("DIFF") or st.startswith("MDIFF"):
        return (255, 165, 0)
    if st == "MAP_NAV":
        return (255, 215, 60)
    if st.startswith("REC") or st.startswith("REV"):
        return (255, 75, 75)
    return (160, 175, 195)


def car_to_world(cx, cy, cth, lx, ly):
    c, s = math.cos(cth), math.sin(cth)
    return cx + c * lx - s * ly, cy + s * lx + c * ly


def render_camera_rgb(mock_img, geom, vf, ctrl):
    """Convert 320x240 MockImage (LAB-L 0..100) to annotated RGB PIL image."""
    arr = np.frombuffer(mock_img.buf, dtype=np.uint8).reshape((240, 320))
    # Map CIE-L [0..100] -> realistic warm ceramic-tile RGB brightness
    gray = np.clip((arr.astype(np.float32) * 2.55), 0, 255).astype(np.uint8)
    rgb = np.stack([
        np.clip(gray.astype(np.int16) + 6, 0, 255).astype(np.uint8),
        np.clip(gray.astype(np.int16) + 4, 0, 255).astype(np.uint8),
        np.clip(gray.astype(np.int16) - 2, 0, 255).astype(np.uint8),
    ], axis=-1)
    pil_cam = Image.fromarray(rgb, mode="RGB")
    dr = ImageDraw.Draw(pil_cam)

    # 1. Scan bands (green=hit, dim gray=miss, blue=side vertical bands)
    for i, (rx, ry, rw, rh) in enumerate(geom.h_bands):
        hit = bool(vf.h_mask & (1 << i))
        col = (0, 195, 70) if hit else (95, 100, 110)
        dr.rectangle([rx, ry, rx + rw - 1, ry + rh - 1], outline=col, width=1)
    for rx, ry, rw, rh in geom.v_bands:
        dr.rectangle([rx, ry, rx + rw - 1, ry + rh - 1], outline=(70, 130, 255), width=1)

    # 2. Raw detected candidate blobs (yellow dots)
    for u, v in vf.raw_px:
        dr.ellipse([u - 2, v - 2, u + 2, v + 2], outline=(255, 225, 0), width=1)

    # 3. SLAM local map reprojected onto camera image (cyan polyline)
    prev = None
    for mx, my, _ in ctrl.slam.map_pts:
        uv = geom.ground_to_pixel(mx, my)
        if uv is not None:
            u, v = int(round(uv[0])), int(round(uv[1]))
            if 0 <= u < 320 and 0 <= v < 240:
                if prev is not None:
                    dr.line([prev[0], prev[1], u, v], fill=(0, 235, 255), width=2)
                prev = (u, v)
            else:
                prev = None
        else:
            prev = None

    # 4. Chained valid track points (bright green / orange for side)
    for u, v, is_side in vf.obs_px:
        c = (255, 145, 0) if is_side else (0, 255, 85)
        dr.ellipse([u - 4, v - 4, u + 4, v + 4], outline=c, width=2)

    # 5. Pure Pursuit inside-cut lookahead target (red cross)
    q = ctrl.last_query
    if q.valid:
        tuv = geom.ground_to_pixel(q.lookahead_xy[0], q.lookahead_xy[1])
        if tuv is not None:
            tu, tv = int(round(tuv[0])), int(round(tuv[1]))
            if 0 <= tu < 320 and 0 <= tv < 240:
                dr.line([tu - 7, tv, tu + 7, tv], fill=(255, 50, 50), width=2)
                dr.line([tu, tv - 7, tu, tv + 7], fill=(255, 50, 50), width=2)

    # Scale cleanly 1.75x -> 560x420
    return pil_cam.resize((560, 420), Image.Resampling.NEAREST)


def draw_world_panel(dr, track_pts, closed, glare_spots, veh, ctrl, trail, bounds, flash_msg=""):
    min_x, max_x, min_y, max_y = bounds
    pad = 22
    pw = LEFT_W - 2 * pad
    ph = (H_OUT - HDR_H) - 2 * pad
    span_x = max(0.5, max_x - min_x)
    span_y = max(0.5, max_y - min_y)
    scale = min(pw / span_x, ph / span_y)
    ox = pad + (pw - span_x * scale) * 0.5
    oy = HDR_H + pad + (ph - span_y * scale) * 0.5

    def w2p(wx, wy):
        return (ox + (wx - min_x) * scale, H_OUT - (oy - HDR_H + (wy - min_y) * scale))

    # Background card
    dr.rectangle([10, HDR_H + 8, LEFT_W - 8, H_OUT - 10], fill=(18, 22, 30), outline=(44, 52, 66), width=1)

    # 1. 60cm tile grid lines
    tile = 0.60
    gx0 = int(math.floor(min_x / tile))
    gx1 = int(math.ceil(max_x / tile))
    gy0 = int(math.floor(min_y / tile))
    gy1 = int(math.ceil(max_y / tile))
    for ix in range(gx0, gx1 + 1):
        wx = ix * tile
        p0, p1 = w2p(wx, min_y), w2p(wx, max_y)
        if 14 <= p0[0] <= LEFT_W - 12:
            dr.line([p0[0], max(HDR_H + 10, p1[1]), p0[0], min(H_OUT - 12, p0[1])], fill=(32, 39, 52), width=1)
    for iy in range(gy0, gy1 + 1):
        wy = iy * tile
        p0, p1 = w2p(min_x, wy), w2p(max_x, wy)
        if HDR_H + 12 <= p0[1] <= H_OUT - 12:
            dr.line([max(12, p0[0]), p0[1], min(LEFT_W - 10, p1[0]), p0[1]], fill=(32, 39, 52), width=1)

    # 2. Glare spots
    for gx, gy, gr, _ in glare_spots:
        cx, cy = w2p(gx, gy)
        r = gr * scale
        dr.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(56, 52, 26), outline=(210, 175, 45), width=1)

    # 3. Track black tape (outer light highlight + dark core so tape pops on dark bg)
    poly = [w2p(p[0], p[1]) for p in track_pts[::2]]
    if closed and len(poly) >= 2:
        poly.append(poly[0])
    if len(poly) >= 2:
        dr.line(poly, fill=(135, 145, 160), width=max(5, int(round(0.024 * scale)) + 2), joint="curve")
        dr.line(poly, fill=(28, 32, 40), width=max(3, int(round(0.020 * scale))), joint="curve")

    # 4. Camera FOV ground trapezoid (clipped neatly inside left panel)
    fov_local = [
        (0.145 + 0.18, 0.18 * math.tan(math.radians(30))),
        (0.145 + 0.72, 0.72 * math.tan(math.radians(30))),
        (0.145 + 0.72, -0.72 * math.tan(math.radians(30))),
        (0.145 + 0.18, -0.18 * math.tan(math.radians(30))),
    ]
    fov_poly = [
        (max(14, min(LEFT_W - 12, p[0])), max(HDR_H + 12, min(H_OUT - 14, p[1])))
        for p in (w2p(*car_to_world(veh.x, veh.y, veh.theta, lx, ly)) for lx, ly in fov_local)
    ]
    dr.polygon(fov_poly, outline=(55, 110, 180))

    # 5. Historical front-axle trajectory trail
    if len(trail) >= 2:
        for i in range(1, len(trail)):
            x0, y0, m0 = trail[i - 1]
            x1, y1, m1 = trail[i]
            col = (255, 155, 0) if m1 in (1, 2) else (0, 210, 255)
            dr.line([w2p(x0, y0), w2p(x1, y1)], fill=col, width=3)

    # 6. Local SLAM map points transformed to world (bright cyan dots/line)
    if len(ctrl.slam.map_pts) >= 2:
        m_poly = [w2p(*car_to_world(veh.x, veh.y, veh.theta, mx, my)) for mx, my, _ in ctrl.slam.map_pts]
        dr.line(m_poly, fill=(0, 255, 190), width=2)

    # 7. Pure Pursuit lookahead target (red cross in world)
    q = ctrl.last_query
    if q.valid:
        tx, ty = w2p(*car_to_world(veh.x, veh.y, veh.theta, q.lookahead_xy[0], q.lookahead_xy[1]))
        dr.line([tx - 6, ty, tx + 6, ty], fill=(255, 60, 60), width=2)
        dr.line([tx, ty - 6, tx, ty + 6], fill=(255, 60, 60), width=2)

    # 8. Ackermann car body + 4 wheels (front wheels visibly steer!)
    hl_back, hl_front = -0.04, WHEELBASE_M + 0.045
    hw = TRACK_M * 0.52
    body_local = [(hl_back, -hw), (hl_front, -hw), (hl_front, hw), (hl_back, hw)]
    body_poly = [w2p(*car_to_world(veh.x, veh.y, veh.theta, lx, ly)) for lx, ly in body_local]
    scol = status_color(ctrl.status)
    dr.polygon(body_poly, fill=(38, 52, 74), outline=scol)
    # Draw 4 wheels
    wheel_len = 0.044
    for wx_l, wy_l, w_ang in (
        (0.0, TRACK_M * 0.52, 0.0),
        (0.0, -TRACK_M * 0.52, 0.0),
        (WHEELBASE_M, TRACK_M * 0.52, veh.steer_rad),
        (WHEELBASE_M, -TRACK_M * 0.52, veh.steer_rad),
    ):
        cw, sw = math.cos(w_ang), math.sin(w_ang)
        p0 = w2p(*car_to_world(veh.x, veh.y, veh.theta, wx_l - wheel_len * 0.5 * cw, wy_l - wheel_len * 0.5 * sw))
        p1 = w2p(*car_to_world(veh.x, veh.y, veh.theta, wx_l + wheel_len * 0.5 * cw, wy_l + wheel_len * 0.5 * sw))
        dr.line([p0, p1], fill=(235, 240, 250), width=4)
    # Camera mount indicator dot at front
    cam_p = w2p(*car_to_world(veh.x, veh.y, veh.theta, 0.145, 0.0))
    dr.ellipse([cam_p[0] - 4, cam_p[1] - 4, cam_p[0] + 4, cam_p[1] + 4], fill=(255, 80, 80))

    # Corner label & optional flash alert
    dr.text((20, HDR_H + 14), "2D 俯视物理仿真 (Ackermann + 60cm瓷砖 + 反光 + 视野锥)", fill=(155, 175, 200), font=FONT_SUB)
    if flash_msg:
        dr.rectangle([20, H_OUT - 48, 555, H_OUT - 18], fill=(150, 28, 28), outline=(255, 110, 110), width=1)
        dr.text((30, H_OUT - 43), flash_msg, fill=(255, 240, 240), font=FONT_SUB)


def draw_bar(dr, x, y, w, h, frac, col, label, val_txt, signed=False, val_w=175):
    dr.text((x, y - 2), label, fill=(175, 188, 205), font=FONT_MONO)
    bx = x + 76
    bw = w - 76 - val_w
    dr.rectangle([bx, y + 1, bx + bw, y + h], fill=(28, 34, 46), outline=(55, 66, 84), width=1)
    if signed:
        mid = bx + bw // 2
        dr.line([mid, y + 1, mid, y + h], fill=(90, 105, 125), width=1)
        px = int(mid + max(-1.0, min(1.0, frac)) * (bw * 0.5))
        x0, x1 = (min(mid, px), max(mid, px))
        if x1 > x0:
            dr.rectangle([x0, y + 2, x1, y + h - 1], fill=col)
    else:
        px = bx + int(max(0.0, min(1.0, frac)) * bw)
        if px > bx:
            dr.rectangle([bx + 1, y + 2, px, y + h - 1], fill=col)
    dr.text((bx + bw + 8, y - 2), val_txt, fill=(230, 238, 248), font=FONT_MONO)


def render_scenario(proc, final_mod, title_cn, track, fps=25.0, cmd_delay_frames=0,
                    cam_pitch_deg=None, force_hairpin_overshoot=False, max_time_s=18.0):
    SIM_CLOCK.now_ms = 0
    dt_s = 1.0 / fps
    dt_ms = int(round(dt_s * 1000.0))

    pts = track["pts"]
    closed = track["closed"]
    n_pts = len(pts)
    sx, sy, sth = track["start_pose"]
    glare = track["glare_spots"]

    if cam_pitch_deg is None:
        cam_pitch_deg = final_mod.CAM_PITCH_DEG
    cam = CameraModel(cam_x_m=0.145, cam_h_m=0.145, pitch_deg=cam_pitch_deg)
    veh = AckermannVehicle(x=sx, y=sy, theta=sth, diff_yaw_eff=0.60, max_lat_accel=2.0)
    geom = final_mod.CameraGeometry()
    vision = final_mod.CurveVisionEngine(geom)
    ctrl = final_mod.ApexRaceController(port=None, dry_run=True)

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    bounds = (min(xs) - 0.28, max(xs) + 0.28, min(ys) - 0.28, max(ys) + 0.28)

    prog_idx = 0
    bd0 = 1e9
    for i, p in enumerate(pts):
        d = math.hypot(sx - p[0], sy - p[1])
        if d < bd0:
            bd0, prog_idx = d, i
    start_idx = prog_idx
    total_prog = 0
    target_prog = n_pts if closed else max(20, n_pts - 24 - start_idx)
    max_steps = int(max_time_s * fps)
    cmd_queue = []
    trail = []
    overshoot_injected = False
    flash_timer = 0
    frames_written = 0

    for step in range(max_steps):
        now_ms = SIM_CLOCK.now_ms
        mock_img = cam.render(veh.x, veh.y, veh.theta, pts, closed=closed, glare_spots=glare, enable_tiles=True)
        vf = vision.process(mock_img, step, ctrl.slam.map_pts)
        cmd = ctrl.update(vf, dt_ms, now_ms)

        if cmd_delay_frames > 0:
            cmd_queue.append(cmd)
            exec_cmd = cmd_queue.pop(0) if len(cmd_queue) > cmd_delay_frames else cmd_queue[0]
        else:
            exec_cmd = cmd

        veh.step(exec_cmd.speed, exec_cmd.steer, exec_cmd.mode, dt_total=dt_s, substeps=4)
        if force_hairpin_overshoot and (not overshoot_injected) and prog_idx >= 120:
            veh.x += 0.16 * math.cos(veh.theta)
            veh.y += 0.16 * math.sin(veh.theta)
            veh.theta -= math.radians(28.0)
            overshoot_injected = True
            flash_timer = 38
        SIM_CLOCK.advance(dt_ms)

        fx, fy = veh.front_axle_xy()
        new_idx, delta_idx, cte = rb.advance_track_progress(fx, fy, pts, prog_idx, closed)
        prog_idx = new_idx
        if closed:
            total_prog += delta_idx
        else:
            total_prog = max(total_prog, prog_idx - start_idx)
            if total_prog > target_prog * 0.55 and math.hypot(fx - pts[-1][0], fy - pts[-1][1]) < 0.24:
                total_prog = target_prog

        trail.append((fx, fy, exec_cmd.mode))

        # Compose 1280x640 RGB frame
        canvas = Image.new("RGB", (W_OUT, H_OUT), (12, 15, 22))
        dr = ImageDraw.Draw(canvas)

        # Header bar
        dr.rectangle([0, 0, W_OUT, HDR_H], fill=(20, 26, 38))
        dr.line([0, HDR_H, W_OUT, HDR_H], fill=(48, 60, 82), width=1)
        dr.text((16, 13), title_cn, fill=(235, 242, 252), font=FONT_TITLE)

        scol = status_color(ctrl.status)
        dr.rectangle([580, 11, 700, 42], fill=(26, 34, 48), outline=scol, width=2)
        dr.text((594, 17), "%-7s" % ctrl.status, fill=scol, font=FONT_MONO_B)

        ed = "L(+)" if ctrl.vision_exit_dir > 0 else ("R(-)" if ctrl.vision_exit_dir < 0 else " -- ")
        hdr_info = "t=%5.2fs | V=%.2fm/s | CTE=%4.1fcm | K=%+5.2f | Exit=%s" % (
            step * dt_s, veh.speed, cte * 100.0, ctrl.last_query.kappa_now, ed
        )
        dr.text((718, 17), hdr_info, fill=(210, 224, 240), font=FONT_MONO_B)

        # Left panel: 2D world view
        fmsg = ">>> 注入急弯冲出故障 (+16cm / -28deg) — 触发消失方向回旋!" if flash_timer > 0 else ""
        if flash_timer > 0:
            flash_timer -= 1
        draw_world_panel(dr, pts, closed, glare, veh, ctrl, trail, bounds, flash_msg=fmsg)

        # Right panel: live K210 synthetic camera + HUD gauges
        dr.rectangle([RIGHT_X + 6, HDR_H + 8, W_OUT - 10, H_OUT - 10], fill=(18, 22, 30), outline=(44, 52, 66), width=1)
        dr.text((RIGHT_X + 18, HDR_H + 14), f"K210 合成视角 (320x240, 下俯 {cam_pitch_deg:g}° + 扫描带/SLAM反投影)", fill=(155, 175, 200), font=FONT_SUB)
        cam_pil = render_camera_rgb(mock_img, geom, vf, ctrl)
        canvas.paste(cam_pil, (RIGHT_X + 20, HDR_H + 40))
        dr.rectangle([RIGHT_X + 20, HDR_H + 40, RIGHT_X + 580, HDR_H + 460], outline=(65, 80, 105), width=1)

        # Telemetry gauges under camera view
        gy = HDR_H + 472
        gx = RIGHT_X + 22
        gw = 556
        draw_bar(dr, gx, gy, gw, 14, veh.speed / 0.45, (0, 220, 130), "SPEED", "%.2f m/s" % veh.speed, signed=False, val_w=205)
        draw_bar(dr, gx, gy + 22, gw, 14, veh.steer_rad / 0.59, (0, 200, 255), "STEER", "%+5.1f deg" % math.degrees(veh.steer_rad), signed=True, val_w=205)
        draw_bar(dr, gx, gy + 44, gw, 14, ctrl.last_ff / 0.59, (255, 200, 50), "FF/PP/ST", "F%+.2f P%+.2f S%+.2f" % (
            ctrl.last_ff, ctrl.last_pp, ctrl.last_st), signed=True, val_w=205)

        # Legend row
        dr.text(
            (gx, gy + 70),
            "青线:轨迹/SLAM  橙线:差速辅助  绿圈:链点  黄点:候选块  红十字:内切目标",
            fill=(155, 170, 190), font=FONT_SMALL,
        )

        # Duplicate frame if sim fps < 25 so playback stays real-time
        reps = max(1, int(round(FPS_OUT / fps)))
        raw = canvas.tobytes()
        for _ in range(reps):
            proc.stdin.write(raw)
            frames_written += 1

        if total_prog >= target_prog:
            # Hold final frame briefly (0.8s)
            for _ in range(20):
                proc.stdin.write(raw)
                frames_written += 1
            break

    print(f"[video] Rendered '{title_cn}': {frames_written} frames ({frames_written / FPS_OUT:.1f}s)")


def main():
    ffmpeg = shutil.which("ffmpeg") or r"C:\Srtp\Scripts\ffmpeg.exe"
    if not os.path.exists(ffmpeg):
        raise FileNotFoundError("ffmpeg not found")

    final_mod = rb.load_module("final_task", os.path.join(SRC_DIR, "final_task.py"))
    out_mp4 = os.path.join(SIM_DIR, "sim_demo.mp4")

    cmd = [
        ffmpeg, "-y",
        "-f", "rawvideo",
        "-vcodec", "rawvideo",
        "-pix_fmt", "rgb24",
        "-s", f"{W_OUT}x{H_OUT}",
        "-r", str(FPS_OUT),
        "-i", "-",
        "-c:v", "libx264",
        "-pix_fmt", "yuv420p",
        "-preset", "fast",
        "-crf", "20",
        "-movflags", "+faststart",
        out_mp4,
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        render_scenario(proc, final_mod, "场景1: 实拍急发卡弯 (photo_hairpin)", ALL_TRACKS[0](), fps=25.0)
        render_scenario(proc, final_mod, "场景2: 综合闭环赛道 (closed_race_circuit)", ALL_TRACKS[4](), fps=25.0)
        render_scenario(proc, final_mod, "场景3: 急弯冲出故障注入 (20FPS+延迟) — 消失方向直接回旋", ALL_TRACKS[0](),
                        fps=20.0, cmd_delay_frames=1, force_hairpin_overshoot=True, max_time_s=20.0)
    finally:
        proc.stdin.close()
        stderr = proc.stderr.read().decode("utf-8", errors="ignore")
        ret = proc.wait()
        if ret != 0:
            print(stderr)
            raise RuntimeError(f"ffmpeg failed with code {ret}")
    sz_mb = os.path.getsize(out_mp4) / (1024.0 * 1024.0)
    print(f"[video] Saved: {out_mp4} ({sz_mb:.2f} MB)")


if __name__ == "__main__":
    main()
