# -*- coding: utf-8 -*-
"""High-fidelity STM32 Ackermann/Diff vehicle physics + 3D upright camera renderer.

Exact mechanical constants extracted from STM32 firmware:
  - chassis.h: L = 0.144 m, B = 0.124 m, max_steer = 34 deg, servo_slew = 180 deg/s
  - bsp_encoder.h: wheel_diameter = 0.0835 m
  - task2.h: ramp_rate = 600 RPM/s (~2.62 m/s^2), PWM 5-sample filter (~25ms lag)
  - bsp_camera.h: mode 0=NORMAL, 1=RIGHT diff, 2=LEFT diff, vx in [0, 0.70] m/s
"""

import math
from k210_mock import MockImage

WHEELBASE_M = 0.144
TRACK_M = 0.124
WHEEL_DIAMETER_M = 0.0835
WHEEL_PERIMETER_M = math.pi * WHEEL_DIAMETER_M
MAX_STEER_DEG = 34.0
MAX_STEER_RAD = math.radians(MAX_STEER_DEG)
SERVO_SLEW_RAD_S = math.radians(180.0)
MOTOR_RAMP_MPS2 = 600.0 * WHEEL_PERIMETER_M / 60.0  # 2.623 m/s^2


class CameraModel:
    """3D pinhole camera mounted upright (~80 deg board -> 10-18 deg optical pitch down)."""

    def __init__(
        self,
        width=320,
        height=240,
        cam_x_m=0.145,
        cam_h_m=0.145,
        pitch_deg=13.0,
        hfov_deg=60.0,
        max_range_m=0.72,
        tape_width_m=0.020,
    ):
        self.w = width
        self.h = height
        self.cx = width * 0.5
        self.cy = height * 0.5
        self.cam_x = cam_x_m
        self.cam_h = cam_h_m
        self.pitch_rad = math.radians(pitch_deg)
        self.cos_p = math.cos(self.pitch_rad)
        self.sin_p = math.sin(self.pitch_rad)
        self.fx = (width * 0.5) / math.tan(math.radians(hfov_deg * 0.5))
        self.fy = self.fx
        self.max_range_m = max_range_m
        self.tape_width_m = tape_width_m

    def ground_to_pixel(self, x_car, y_car):
        """Project ground point (x_car forward, y_car left, z=0) -> (u, v, depth) or None."""
        # Vector from camera (cam_x, 0, cam_h) to ground point (x_car, y_car, 0)
        dx = x_car - self.cam_x
        dy = y_car  # left is +y_car, camera +X is right -> xc = -dy
        dz_down = self.cam_h  # camera +Y is down when pitch=0

        # Rotate into pitched camera frame (pitch down by theta around +X_right)
        # World forward = dx, world down = dz_down
        zc = dx * self.cos_p + dz_down * self.sin_p
        yc = -dx * self.sin_p + dz_down * self.cos_p
        xc = -dy

        if zc <= 0.03:
            return None
        u = self.cx + self.fx * (xc / zc)
        v = self.cy + self.fy * (yc / zc)
        return (u, v, zc)

    def render(self, car_x, car_y, car_th, track_pts, closed=False, glare_spots=(), enable_tiles=True):
        """Render a realistic 320x240 LAB-L image as seen by the upright K210 camera."""
        img = MockImage(self.w, self.h, fill_l=72)
        buf = img.buf
        W, H = self.w, self.h
        cos_t = math.cos(car_th)
        sin_t = math.sin(car_th)

        # 1. Background sky/wall above horizon + floor gradient
        horizon_v = int(round(self.cy - self.fy * math.tan(self.pitch_rad)))
        horizon_v = max(0, min(H, horizon_v))
        for y in range(0, horizon_v):
            row_off = y * W
            # Slightly dimmer room wall/background above horizon
            val = 58
            for x in range(W):
                buf[row_off + x] = val

        # 2. Fast vector projection of 60cm x 60cm ceramic tile grout lines + specular glare
        if enable_tiles:
            tile_sz = 0.60
            # Find nearby tile grid lines within +-1.2m of car
            gx0 = int(math.floor((car_x - 1.2) / tile_sz))
            gx1 = int(math.ceil((car_x + 1.2) / tile_sz))
            gy0 = int(math.floor((car_y - 1.2) / tile_sz))
            gy1 = int(math.ceil((car_y + 1.2) / tile_sz))

            def draw_world_grout_line(wx0, wy0, wx1, wy1):
                # Sample 12 points along the grout segment and project visible portions
                prev = None
                for k in range(13):
                    t = k / 12.0
                    wx = wx0 + (wx1 - wx0) * t
                    wy = wy0 + (wy1 - wy0) * t
                    dxw = wx - car_x
                    dyw = wy - car_y
                    xc = dxw * cos_t + dyw * sin_t
                    yc = -dxw * sin_t + dyw * cos_t
                    if xc < self.cam_x + 0.05 or xc > self.cam_x + 1.4:
                        prev = None
                        continue
                    p = self.ground_to_pixel(xc, yc)
                    if p is None:
                        prev = None
                        continue
                    u, v, _ = p
                    if prev is not None:
                        u0, v0 = prev
                        steps = max(1, int(math.hypot(u - u0, v - v0) * 0.5))
                        for s_i in range(steps + 1):
                            tt = s_i / float(steps)
                            px = int(u0 + (u - u0) * tt)
                            py = int(v0 + (v - v0) * tt)
                            if 0 <= px < W and horizon_v <= py < H:
                                idx = py * W + px
                                if 46 < buf[idx]:
                                    buf[idx] = 46
                                if px + 1 < W and 46 < buf[idx + 1]:
                                    buf[idx + 1] = 46
                    prev = (u, v)

            for ix in range(gx0, gx1 + 1):
                wx = ix * tile_sz
                draw_world_grout_line(wx, gy0 * tile_sz, wx, gy1 * tile_sz)
            for iy in range(gy0, gy1 + 1):
                wy = iy * tile_sz
                draw_world_grout_line(gx0 * tile_sz, wy, gx1 * tile_sz, wy)

        if glare_spots:
            for gx, gy, gr, gboost in glare_spots:
                dxw = gx - car_x
                dyw = gy - car_y
                xc = dxw * cos_t + dyw * sin_t
                yc = -dxw * sin_t + dyw * cos_t
                if xc < self.cam_x + 0.04 or xc > self.cam_x + 1.3:
                    continue
                p = self.ground_to_pixel(xc, yc)
                if p is None:
                    continue
                ug, vg, zc = p
                rx_px = max(6.0, gr * self.fx / zc)
                ry_px = max(4.0, rx_px * 0.45)
                ix0 = max(0, int(ug - rx_px))
                ix1 = min(W - 1, int(ug + rx_px))
                iy0 = max(horizon_v, int(vg - ry_px))
                iy1 = min(H - 1, int(vg + ry_px))
                if ix1 <= ix0 or iy1 <= iy0:
                    continue
                inv_rx2 = 1.0 / (rx_px * rx_px)
                inv_ry2 = 1.0 / (ry_px * ry_px)
                for py in range(iy0, iy1 + 1, 2):
                    dy2 = (py - vg) * (py - vg) * inv_ry2
                    row0 = py * W
                    row1 = (py + 1) * W if (py + 1) < H else -1
                    for px in range(ix0, ix1 + 1, 2):
                        d2 = (px - ug) * (px - ug) * inv_rx2 + dy2
                        if d2 < 1.0:
                            add = int(gboost * (1.0 - math.sqrt(d2)))
                            nv = min(98, buf[row0 + px] + add)
                            buf[row0 + px] = nv
                            if px + 1 < W:
                                buf[row0 + px + 1] = nv
                            if row1 >= 0:
                                buf[row1 + px] = nv
                                if px + 1 < W:
                                    buf[row1 + px + 1] = nv

        # 3. Project and rasterize black electrical tape (width = tape_width_m)
        # Pre-transform nearby track points to car frame and project segments
        n = len(track_pts)
        # First pass: compute car-frame coords and projected pixel + half-width
        proj = [None] * n
        max_r = self.max_range_m + 0.35
        for i in range(n):
            dxw = track_pts[i][0] - car_x
            dyw = track_pts[i][1] - car_y
            # Quick bounding check
            if abs(dxw) > max_r + 0.3 or abs(dyw) > max_r + 0.3:
                continue
            xc = dxw * cos_t + dyw * sin_t
            yc = -dxw * sin_t + dyw * cos_t
            if xc < self.cam_x + 0.02 or xc > self.cam_x + max_r:
                continue
            p = self.ground_to_pixel(xc, yc)
            if p is None:
                continue
            u, v, zc = p
            if -40.0 <= u <= W + 40.0 and -30.0 <= v <= H + 30.0:
                # Tape apparent radius in pixels
                half_w_px = max(1.5, 0.5 * self.tape_width_m * self.fx / zc)
                # Glare washout on tape if inside a bright glare spot
                tape_l = 12
                if glare_spots:
                    wx, wy = track_pts[i]
                    for gx, gy, gr, gboost in glare_spots:
                        dd2 = (wx - gx) * (wx - gx) + (wy - gy) * (wy - gy)
                        if dd2 < (gr * 0.7) * (gr * 0.7):
                            factor = 1.0 - math.sqrt(dd2) / (gr * 0.7)
                            tape_l = min(44, int(tape_l + gboost * 1.15 * factor))
                proj[i] = (u, v, half_w_px, tape_l)

        # Rasterize thick capsule segments between consecutive projected points
        seg_count = n if closed else (n - 1)
        for i in range(seg_count):
            p0 = proj[i]
            p1 = proj[(i + 1) % n]
            if p0 is None or p1 is None:
                continue
            u0, v0, r0, l0 = p0
            u1, v1, r1, l1 = p1
            du = u1 - u0
            dv = v1 - v0
            dist = math.hypot(du, dv)
            steps = max(1, int(dist / 2.0) + 1)
            for k in range(steps + 1):
                t = k / float(steps)
                uc = u0 + du * t
                vc = v0 + dv * t
                rad = r0 + (r1 - r0) * t
                # Perspective vertical foreshortening of tape ellipse on ground
                rad_x = rad
                rad_y = max(1.5, rad * 0.55)
                ix0 = max(0, int(uc - rad_x))
                ix1 = min(W - 1, int(uc + rad_x + 0.99))
                iy0 = max(0, int(vc - rad_y))
                iy1 = min(H - 1, int(vc + rad_y + 0.99))
                lv = int(l0 + (l1 - l0) * t)
                inv_rx2 = 1.0 / max(1.0, rad_x * rad_x)
                inv_ry2 = 1.0 / max(1.0, rad_y * rad_y)
                for py in range(iy0, iy1 + 1):
                    dy2 = (py - vc) * (py - vc) * inv_ry2
                    row_off = py * W
                    for px in range(ix0, ix1 + 1):
                        if (px - uc) * (px - uc) * inv_rx2 + dy2 <= 1.05:
                            if lv < buf[row_off + px]:
                                buf[row_off + px] = lv

        return img


class AckermannVehicle:
    """Simulates STM32 closed-loop chassis + servo slew + tire slip + diff mode."""

    def __init__(
        self,
        x=0.0,
        y=0.0,
        theta=0.0,
        diff_yaw_eff=0.60,
        diff_fwd_creep=0.08,
        max_lat_accel=2.0,
        cmd_delay_frames=1,
    ):
        self.x = float(x)
        self.y = float(y)
        self.theta = float(theta)
        self.v_left = 0.0
        self.v_right = 0.0
        self.steer_rad = 0.0
        self.diff_yaw_eff = diff_yaw_eff
        self.diff_fwd_creep = diff_fwd_creep
        self.max_lat_accel = max_lat_accel
        self.cmd_delay_frames = max(0, int(cmd_delay_frames))
        self.cmd_queue = [(0.0, 0.0, 0)] * (self.cmd_delay_frames + 1)

    def push_command(self, speed, steer, mode):
        self.cmd_queue.append((float(speed), float(steer), int(mode)))
        if len(self.cmd_queue) > self.cmd_delay_frames + 1:
            return self.cmd_queue.pop(0)
        return self.cmd_queue[0]

    def step(self, cmd_speed, cmd_steer, cmd_mode, dt_total=0.04, substeps=4):
        """Advance vehicle dynamics in 10ms substeps (matching STM32 100Hz loop)."""
        eff_v, eff_steer, eff_mode = self.push_command(cmd_speed, cmd_steer, cmd_mode)
        dt = dt_total / float(substeps)

        for _ in range(substeps):
            # Compute target wheel speeds and steering exactly like chassis.c
            tgt_steer = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, eff_steer))
            if eff_v <= 1e-4:
                tgt_vl = 0.0
                tgt_vr = 0.0
                tgt_steer = 0.0
            elif eff_mode == 1:  # MODE_RIGHT
                tgt_steer = -MAX_STEER_RAD
                tgt_vl = eff_v
                tgt_vr = -eff_v
            elif eff_mode == 2:  # MODE_LEFT
                tgt_steer = +MAX_STEER_RAD
                tgt_vl = -eff_v
                tgt_vr = eff_v
            elif abs(tgt_steer) < 1e-4:
                tgt_vl = eff_v
                tgt_vr = eff_v
            else:
                radius = WHEELBASE_M / math.tan(tgt_steer)
                tgt_vl = eff_v * (radius - 0.5 * TRACK_M) / radius
                tgt_vr = eff_v * (radius + 0.5 * TRACK_M) / radius

            # Servo slew rate limit (180 deg/s)
            max_ds = SERVO_SLEW_RAD_S * dt
            ds = tgt_steer - self.steer_rad
            if ds > max_ds:
                ds = max_ds
            elif ds < -max_ds:
                ds = -max_ds
            self.steer_rad += ds

            # Motor ramp limit (600 RPM/s ~ 2.62 m/s^2) + mild first-order lag
            max_dv = MOTOR_RAMP_MPS2 * dt
            for attr, tgt in (("v_left", tgt_vl), ("v_right", tgt_vr)):
                cur = getattr(self, attr)
                dv = tgt - cur
                if dv > max_dv:
                    dv = max_dv
                elif dv < -max_dv:
                    dv = -max_dv
                # 5-sample PWM moving-avg lag approximation
                nxt = cur + dv * 0.72
                setattr(self, attr, nxt)

            # Integrate body kinematics
            if eff_mode in (1, 2) and (self.v_left * self.v_right < -1e-4):
                # Skid-assisted differential pivot with front wheels turned
                v_diff = 0.5 * (self.v_right - self.v_left)
                omega = (2.0 * v_diff / TRACK_M) * self.diff_yaw_eff
                # Slight forward creep due to front wheel caster/scrub
                v_body = abs(v_diff) * self.diff_fwd_creep
            else:
                v_body = 0.5 * (self.v_left + self.v_right)
                omega_kin = (v_body / WHEELBASE_M) * math.tan(self.steer_rad)
                # Understeer / lateral grip saturation on glossy tiles
                lat_a = abs(v_body * omega_kin)
                if lat_a > self.max_lat_accel and lat_a > 1e-6:
                    grip_scale = self.max_lat_accel / lat_a
                    # Smooth understeer penalty
                    omega = omega_kin * (0.45 + 0.55 * grip_scale)
                else:
                    omega = omega_kin

            if abs(omega) < 1e-5:
                self.x += v_body * math.cos(self.theta) * dt
                self.y += v_body * math.sin(self.theta) * dt
            else:
                dth = omega * dt
                r_eff = v_body / omega
                self.x += r_eff * (math.sin(self.theta + dth) - math.sin(self.theta))
                self.y += r_eff * (math.cos(self.theta) - math.cos(self.theta + dth))
                self.theta += dth
            # Normalize theta to [-pi, pi]
            while self.theta > math.pi:
                self.theta -= 2.0 * math.pi
            while self.theta < -math.pi:
                self.theta += 2.0 * math.pi

    @property
    def speed(self):
        return 0.5 * (self.v_left + self.v_right)

    def front_axle_xy(self):
        return (
            self.x + WHEELBASE_M * math.cos(self.theta),
            self.y + WHEELBASE_M * math.sin(self.theta),
        )
