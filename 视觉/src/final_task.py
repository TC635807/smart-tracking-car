# -*- coding: utf-8 -*-
"""K210 Final Task (Fast K210 Edition): 短视距中心循迹 + 轻量 Mini-SLAM + 文字 LCD"""

import math
import time

# ==================== 核心标定与速度参数 ====================
DRY_RUN_NO_CHASSIS = False   # False=发 UART2 控制帧; True=纯视觉调试
ENABLE_TEXT_LCD = True       # True=纯文字 LCD（不传图像、不占显存）
ENABLE_SD_LOG = True         # True=优先写 /sd，识别不到 SD 卡时自动降级到机身 /flash/logs
SD_LOG_ROOT = "/sd/final_logs"
ENABLE_FLASH_FALLBACK = True # True=无 SD 卡时自动记录到 /flash/logs（带容量保护）
FLASH_LOG_ROOT = "/flash/logs"
FLASH_CSV_MAX_BYTES = 180000 # Flash 日志 CSV 上限 (~180KB, 约 60 秒 25FPS 完整遥测)
FLASH_IMG_MAX_COUNT = 8      # Flash 模式下最多保存 8 张关键帧带标注 JPG
FLASH_IMG_QUALITY = 42       # Flash 模式 JPG 质量（约 5~7KB/张）
FLASH_MAX_RUNS = 2           # Flash 最多保留最近 2 次运行目录，自动清理旧日志防爆空间
SD_CSV_FLUSH_EVERY = 10      # 每 10 帧批量落盘一次 CSV（零卡顿且断电最多丢 0.4s）
SD_SAVE_IMAGES = True        # True=在启动/入弯/丢线/定时自动保存带视觉标注的 JPG 截图
SD_IMG_COOLDOWN_MS = 700     # 事件截图最小冷却间隔 (ms)
SD_IMG_PERIOD_MS = 1500      # 正常巡线定时截图间隔 (ms)
SD_IMG_MAX_COUNT = 45        # SD 卡单次运行最多保存 JPG 张数
SD_IMG_QUALITY = 55          # SD 卡 JPEG 压缩质量（约 8~12KB/张，写卡快）

# 光轴相对水平向下 45°（板面与地面约 45°）。高度以镜头中心为准。
CAM_X_M = 0.145
CAM_H_M = 0.145
CAM_PITCH_DEG = 45.0
CAM_HFOV_DEG = 60.0
MAX_LOOKAHEAD_M = 0.36       # H=14.5cm、HFOV=60° 时，顶行前视约 36.6cm
TAPE_WIDTH_M = 0.020
IMAGE_RIGHT_IS_CAR_RIGHT = True

# 车体物理参数（与 STM32 固件一致）
WHEELBASE_M = 0.144
TRACK_M = 0.124
MAX_SPEED = 1.00
MAX_STEER = 0.590
SERVO_SLEW_RAD_S = 3.1416
MOTOR_RAMP_MPS2 = 2.62

# P45-R3 (再 +50% 高速版)：45° 俯视标定 + 提前弯前制动与提前入弯。
V_STRAIGHT_MAX = 0.81
V_CORNER_MIN = 0.42
A_LAT_MAX = 2.00
A_BRAKE_PLAN = 2.25
START_LOCK_FRAMES = 2

# 加强曲率前馈与前视预瞄，并在入弯时放松横向拉回，提前入弯。
FF_LAG_S = 0.24
K_FF = 0.55
FF_PREVIEW_D = 0.36          # 地图弧长上的前馈衰减截止距离
FF_PREVIEW_W = 0.78
K_PP = 0.50
K_ST_PSI = 1.08
K_ST_Y = 6.0
ST_Y_CURVE_MIN = 0.45
ST_V_SOFT = 0.18
K_D_PSI = 0.032
LD_MIN_M = 0.12
LD_MAX_M = 0.21
LD_BASE_M = 0.095
LD_KV = 0.22
LD_KK = 0.008
MAX_STEER_STEP = 0.42

# 远端像素直驱预打舵（绕开 SLAM 滤波滞后）
FAR_PRETURN_PX = 75.0
FAR_PRETURN_MAX_RAD = 0.24

# 轻度切弯（Apex Bias）：前方大曲率时向弯内微偏 1~1.5cm，扩大入弯容错
APEX_K_DEADBAND = 0.80
APEX_BIAS_PER_K = 0.004
APEX_BIAS_MAX_M = 0.015
APEX_PREVIEW_D = 0.28

# 阿克曼底盘差速搓地效率低，正常循迹与丢线寻线均禁用差速模式
ENABLE_PROACTIVE_DIFF = False
DIFF_ENTER_KAPPA = 6.80
DIFF_ENTER_PSI_WITH_K = 0.50
DIFF_ENTER_PSI_HARD = 1.15
DIFF_EXIT_PSI = 0.34
DIFF_EXIT_KAPPA = 4.40
DIFF_MAX_INSIDE_M = 0.060
DIFF_ASSIST_SPEED = 0.19
DIFF_YAW_EFF = 0.30
DIFF_FWD_CREEP = 0.08

BLIND_MAP_CURVE_MS = 120
BLIND_MAP_STRAIGHT_MS = 80
ARC_CONT_SPEED = 0.26        # 兼容 meta.txt 日志字段
RECOVER_DIFF_SPEED = 0.20    # 兼容 meta.txt 日志字段
RECOVER_SWEEP_PRIMARY_DEG = 220.0
RECOVER_SWEEP_REVERSE_DEG = 0.0
# 丢线阿克曼揉库（K-turn）寻线参数：短前 → 停轮预打舵 → 长退，始终朝消失侧叠加转角
KTURN_SPEED = 0.50
KTURN_FIRST_FWD_MS = 750
KTURN_FWD_MS = 460
KTURN_REV_MS = 420
KTURN_PAUSE_MS = 260
RECOVER_TIMEOUT_MS = 6000
RECOVER_RELOCK_FRAMES = 2
EDGE_ASSIST = False
EDGE_COOLDOWN_MS = 240
EDGE_OFFSET_PX = 52
EDGE_PULSE_MS = 140
EDGE_TRIGGER_RAD = 0.34
EDGE_SPEED = 0.27
EDGE_STEER_MIN = 0.22

# K210 视觉与循环参数
IMG_W = 320
IMG_H = 240
VISION_FPS = 25.0
LCD_INTERVAL = 8
PRINT_INTERVAL = 10
GC_INTERVAL = 15

LAB_A_MIN = -45
LAB_A_MAX = 45
LAB_B_MIN = -45
LAB_B_MAX = 55
PRIMARY_L_RATIO = 0.56
PRIMARY_L_MIN = 14
PRIMARY_L_MAX = 46
MIN_BG_L = 18.0
GLARE_L_TRIGGER = 78
GLARE_RESCUE_RATIO = 0.72
GLARE_RESCUE_MAX = 56
GLARE_MIN_CONTRAST = 10

MODE_NORMAL = 0
MODE_RIGHT = 1
MODE_LEFT = 2


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap_angle(a):
    p = 3.141592653589793
    if a > p or a < -p:
        a = (a + p) % 6.283185307179586 - p
    return a


def raise_if_user_stop(err):
    if str(err).strip().lower() == "ide interrupt":
        raise KeyboardInterrupt()


class MotionCommand:
    __slots__ = ("speed", "steer", "mode")

    def __init__(self, speed=0.0, steer=0.0, mode=MODE_NORMAL):
        self.speed = float(clamp(speed, -MAX_SPEED, MAX_SPEED))
        self.steer = float(clamp(steer, -MAX_STEER, MAX_STEER))
        self.mode = mode if mode in (0, 1, 2) else 0


def stop_command():
    return MotionCommand(0.0, 0.0, 0)


def diff_command(d, spd):
    return MotionCommand(spd, MAX_STEER, 2) if d > 0 else (MotionCommand(spd, -MAX_STEER, 1) if d < 0 else stop_command())


class CameraGeometry:
    def __init__(self, cam_x=CAM_X_M, cam_h=CAM_H_M, pitch_deg=CAM_PITCH_DEG,
                 hfov_deg=CAM_HFOV_DEG, max_lookahead_m=MAX_LOOKAHEAD_M, tape_width_m=TAPE_WIDTH_M):
        self.cx = IMG_W * 0.5
        self.cy = IMG_H * 0.5
        self.cam_x = float(cam_x)
        self.cam_h = float(cam_h)
        pr = math.radians(pitch_deg)
        self.cos_p = math.cos(pr)
        self.sin_p = math.sin(pr)
        self.fx = (IMG_W * 0.5) / math.tan(math.radians(hfov_deg * 0.5))
        self.fy = self.fx
        self.inv_fx = 1.0 / self.fx
        self.inv_fy = 1.0 / self.fy
        self.max_lookahead_m = float(max_lookahead_m)
        self.tape_width_m = float(tape_width_m)
        # 大俯角下底行可能落在 2cm 投影截止线内。从近端扫描带中心向上找有效点。
        self.near_row = IMG_H - 12
        pb = self.pixel_to_ground(self.cx, self.near_row)
        while pb is None and self.near_row > 12:
            self.near_row -= 2
            pb = self.pixel_to_ground(self.cx, self.near_row)
        if pb is None:
            raise ValueError("No visible ground in camera calibration")
        self.min_ground_x = pb[0]
        self.h_bands, self.v_bands, self.ground_top_y = self._build_scan_bands()

    def pixel_to_ground(self, u, v):
        xn = (u - self.cx) * self.inv_fx
        yn = (v - self.cy) * self.inv_fy
        rz = self.sin_p + self.cos_p * yn
        if rz <= 0.03:
            return None
        t = self.cam_h / rz
        d_ahead = t * (self.cos_p - self.sin_p * yn)
        if d_ahead < 0.02 or d_ahead > (self.max_lookahead_m + 0.30):
            return None
        return (self.cam_x + d_ahead, -t * xn if IMAGE_RIGHT_IS_CAR_RIGHT else t * xn)

    def ground_to_pixel(self, x_rear, y_rear):
        dx = x_rear - self.cam_x
        dy = y_rear if IMAGE_RIGHT_IS_CAR_RIGHT else -y_rear
        zc = dx * self.cos_p + self.cam_h * self.sin_p
        if zc <= 0.04:
            return None
        yc = -dx * self.sin_p + self.cam_h * self.cos_p
        return (self.cx + self.fx * (-dy / zc), self.cy + self.fy * (yc / zc))

    def expected_tape_px(self, v):
        yn = (v - self.cy) * self.inv_fy
        rz = self.sin_p + self.cos_p * yn
        if rz <= 0.03:
            return 8.0
        t = self.cam_h / rz
        zc = t * ((self.cos_p - self.sin_p * yn) * self.cos_p + rz * self.sin_p)
        return 24.0 if zc <= 0.05 else clamp(self.tape_width_m * self.fx / zc, 5.0, 60.0)

    def _build_scan_bands(self):
        d_near = max(0.05, self.min_ground_x - self.cam_x)
        d_far = max(d_near + 0.02, self.max_lookahead_m)
        ycs = []
        if d_far - d_near >= 0.20:
            for i in range(9):
                f = i / 8.0
                p = self.ground_to_pixel(self.cam_x + d_near + (d_far - d_near) * (0.35 * f + 0.65 * f * f), 0.0)
                if p is not None:
                    yc = int(round(p[1]))
                    if 10 <= yc <= IMG_H - 9 and ((not ycs) or abs(yc - ycs[-1]) >= 8):
                        ycs.append(yc)
        if len(ycs) < 6:
            pt = self.ground_to_pixel(self.cam_x + d_far, 0.0)
            yt = max(12, int(round(pt[1]))) if pt is not None else 40
            # 短视距下按像素等距覆盖近端，避免扫描带挤在画面上半部。
            ycs = [int(round(self.near_row - (self.near_row - yt) * i / 7.0)) for i in range(8)]
        # 若使用较小俯角且画面上方有空间，补充 1 条更高前视带防远弯漏扫
        top_yc = min(ycs)
        if top_yc > 94:
            extra_y = max(76, top_yc - 16)
            if self.pixel_to_ground(self.cx, extra_y) is not None:
                ycs.append(extra_y)
        ycs.sort(reverse=True)
        hb = []
        ln = len(ycs)
        for i, yc in enumerate(ycs):
            gap = (ycs[0] - ycs[1]) if (i == 0 and ln > 1) else ((ycs[i - 1] - yc) if i == ln - 1 else min(ycs[i - 1] - yc, yc - ycs[i + 1]))
            bh = int(clamp(gap * 0.82, 10, 22))
            hb.append((0, int(clamp(yc - bh // 2, 0, IMG_H - bh)), IMG_W, bh))
        ty = min(b[1] for b in hb)
        vh = max(24, max(b[1] + b[3] for b in hb) - ty)
        return tuple(hb), ((0, ty, 24, vh), (IMG_W - 24, ty, 24, vh)), ty


class VisionFrame:
    __slots__ = (
        "frame_id", "obs_pts", "obs_px", "raw_px", "glare_bands",
        "h_mask", "v_cnt", "bg_l_avg", "thr_avg", "process_ms", "valid",
    )

    def __init__(self, frame_id=-1):
        self.frame_id = frame_id
        self.obs_pts = []
        self.obs_px = []
        self.raw_px = []
        self.glare_bands = 0
        self.h_mask = 0
        self.v_cnt = 0
        self.bg_l_avg = 0.0
        self.thr_avg = 0.0
        self.process_ms = 0
        self.valid = False


class CurveVisionEngine:
    def __init__(self, geom):
        self.geom = geom
        self.width_scale = 1.0

    def _extract_h(self, img, roi, thr_val, is_rescue, rh, exp_w, min_w, max_w, min_px):
        blobs = img.find_blobs(
            [(0, thr_val, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)],
            roi=roi, x_stride=2, y_stride=2, pixels_threshold=min_px,
            area_threshold=max(24, int(min_w * 3)), merge=True, margin=4,
        )
        pts = []
        ws = None
        gfn = self.geom.pixel_to_ground
        # 严格限制单带最多取 3 个有效色块，彻底杜绝复杂阴影下 O(N^2) 卡死！
        kept = 0
        for b in blobs:
            bw, bh_b, px, bx0 = b.w(), b.h(), b.pixels(), b.x()
            if (bx0 <= 3 and (bx0 + bw) >= (IMG_W - 3)) or bw < min_w:
                continue
            if float(px) / max(1, bw * bh_b) < 0.24:
                continue
            if bw <= max_w:
                if (float(px) / max(1, bh_b)) < max(4.2, exp_w * 0.35) or bh_b < rh * 0.38:
                    continue
                u, v = float(b.cx()), float(b.cy())
                g = gfn(u, v)
                if g is not None:
                    pts.append((g[0], g[1], 0.72 if is_rescue else 1.0, False, int(u + 0.5), int(v + 0.5)))
                    kept += 1
                    if (not is_rescue) and ws is None:
                        r = bw / max(4.0, self.geom.expected_tape_px(v))
                        if 0.65 <= r <= 1.55:
                            ws = r
            else:
                avt = float(px) / max(1, bw)
                if avt < 2.8 or avt > rh * 0.92:
                    continue
                v = float(b.cy())
                cf = 0.80 if not is_rescue else 0.60
                for fr in (0.16, 0.50, 0.84):
                    u = bx0 + bw * fr
                    g = gfn(u, v)
                    if g is not None:
                        pts.append((g[0], g[1], cf, True, int(u + 0.5), int(v + 0.5)))
                kept += 1
            if kept >= 3:
                break
        return pts, ws

    def _scan_h_band(self, img, roi):
        rh = roi[3]
        exp_w = self.geom.expected_tape_px(roi[1] + rh * 0.5) * self.width_scale
        st = img.get_statistics(roi=roi)
        bg_l = max(0.5 * (st.l_lq() + st.l_uq()), float(st.l_mean()))
        glare = (st.l_max() >= GLARE_L_TRIGGER)
        if bg_l < MIN_BG_L:
            return [], glare, None, bg_l, 0
        lt = int(clamp(bg_l * PRIMARY_L_RATIO, PRIMARY_L_MIN, PRIMARY_L_MAX) + 0.5)
        if (bg_l - lt) < 8.0:
            return [], glare, None, bg_l, lt
        min_w = max(5.0, exp_w * (0.58 if glare else 0.42))
        max_w = min(135.0, max(55.0, exp_w * 4.5))
        min_px = max(32, int(min_w * rh * 0.28))
        pts, ws = self._extract_h(img, roi, lt, False, rh, exp_w, min_w, max_w, min_px)
        used_thr = lt
        if (not pts) and glare and bg_l >= 28.0:
            lr = int(clamp(bg_l * GLARE_RESCUE_RATIO, lt + 4, GLARE_RESCUE_MAX) + 0.5)
            if lr > lt and (bg_l - lr) >= (GLARE_MIN_CONTRAST - 5):
                pts, ws = self._extract_h(img, roi, lr, True, rh, exp_w, min_w, max_w, min_px)
                used_thr = lr
        return pts, glare, ws, bg_l, used_thr

    def _scan_v_band(self, img, roi):
        st = img.get_statistics(roi=roi)
        bg_l = max(0.5 * (st.l_lq() + st.l_uq()), float(st.l_mean()))
        if bg_l < MIN_BG_L:
            return []
        lt = int(clamp(bg_l * PRIMARY_L_RATIO, PRIMARY_L_MIN, PRIMARY_L_MAX) + 0.5)
        if (bg_l - lt) < 8.0:
            return []
        blobs = img.find_blobs(
            [(0, lt, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)],
            roi=roi, x_stride=2, y_stride=2, pixels_threshold=36,
            area_threshold=32, merge=True, margin=3,
        )
        pts = []
        gfn = self.geom.pixel_to_ground
        for b in blobs:
            bw, bh_b = b.w(), b.h()
            if bw < 6 or bh_b < 5 or bh_b > 90 or (float(b.pixels()) / max(1, bw * bh_b) < 0.28):
                continue
            u, v = float(b.cx()), float(b.cy())
            g = gfn(u, v)
            if g is not None:
                pts.append((g[0], g[1], 0.85, True, int(u + 0.5), int(v + 0.5)))
                if len(pts) >= 3:
                    break
        return pts

    def _grow_ground_chain(self, cands, map_pts):
        n = len(cands)
        if n == 0:
            return []
        if n > 28:
            cands = cands[:28]
            n = 28
        near_map = [p for p in map_pts if p[0] >= self.geom.cam_x - 0.05] if map_pts else []
        min_gx = self.geom.min_ground_x

        # 预计算每个候选点到局部地图的最近距离 O(N*M)，把链式生长复杂度降 30 倍！
        dm_arr = [1e9] * n
        if near_map:
            for i in range(n):
                cx, cy = cands[i][0], cands[i][1]
                bd2 = 1e18
                for mp in near_map:
                    dx = cx - mp[0]
                    dy = cy - mp[1]
                    d2 = dx * dx + dy * dy
                    if d2 < bd2:
                        bd2 = d2
                dm_arr[i] = math.sqrt(bd2)

        best_seed = -1
        best_sc = 1e9
        for i in range(n):
            c = cands[i]
            cx, cy, is_side = c[0], c[1], c[3]
            dxn = cx - min_gx if cx > min_gx else 0.0
            sc = (dm_arr[i] * 3.8 + dxn * 0.9 + (0.08 if is_side else 0.0)) if near_map else (dxn * 1.4 + abs(cy) * 1.6 + (0.10 if is_side else 0.0))
            if sc < best_sc:
                best_sc = sc
                best_seed = i
        if best_seed < 0:
            return []

        used = [False] * n
        used[best_seed] = True
        chain = [cands[best_seed]]
        dir_x, dir_y = 1.0, 0.0
        has_dir_prior = False
        if len(near_map) >= 2:
            sx, sy = chain[0][0], chain[0][1]
            bi, bd2 = 0, 1e18
            for k in range(len(near_map) - 1):
                dx, dy = sx - near_map[k][0], sy - near_map[k][1]
                d2 = dx * dx + dy * dy
                if d2 < bd2:
                    bd2, bi = d2, k
            if bd2 < 0.0256:
                tx, ty = near_map[bi + 1][0] - near_map[bi][0], near_map[bi + 1][1] - near_map[bi][1]
                tn = math.sqrt(tx * tx + ty * ty)
                if tn > 1e-4:
                    dir_x, dir_y = tx / tn, ty / tn
                    has_dir_prior = True

        while len(chain) < 24:
            cx, cy = chain[-1][0], chain[-1][1]
            first_free = (len(chain) == 1) and (not has_dir_prior)
            best_j = -1
            best_cost = 1e9
            for j in range(n):
                if used[j]:
                    continue
                cj = cands[j]
                nx, ny, nside = cj[0], cj[1], cj[3]
                vx, vy = nx - cx, ny - cy
                d2 = vx * vx + vy * vy
                # 45° 相邻扫描带最远间隔约 5cm，避免将另一侧远处阴影接到近端。
                if d2 < 0.0004 or d2 > 0.0144:
                    continue
                dist = math.sqrt(d2)
                ca = (vx * dir_x + vy * dir_y) / dist
                min_ca = -0.45 if first_free else (-0.05 if nside else 0.15)
                if ca < min_ca:
                    continue
                cost = dist + ((1.0 - ca) * 0.06 if first_free else (1.0 - ca) * 0.18)
                if near_map and dm_arr[j] < 0.18:
                    cost += dm_arr[j] * 0.45
                if cost < best_cost:
                    best_cost = cost
                    best_j = j
            if best_j < 0:
                break
            nxt = cands[best_j]
            vx, vy = nxt[0] - cx, nxt[1] - cy
            d = math.sqrt(vx * vx + vy * vy)
            if d > 1e-4:
                if first_free:
                    dir_x, dir_y = vx / d, vy / d
                else:
                    tx = dir_x * 0.30 + (vx / d) * 0.70
                    ty = dir_y * 0.30 + (vy / d) * 0.70
                    tn = math.sqrt(tx * tx + ty * ty)
                    if tn > 1e-4:
                        dir_x, dir_y = tx / tn, ty / tn
            used[best_j] = True
            chain.append(nxt)
        return chain

    def process(self, img, frame_id, map_pts=None):
        t0 = time.ticks_ms()
        res = VisionFrame(frame_id)
        all_cands = []
        w_sum = 0.0
        w_cnt = 0
        bg_sum = 0.0
        thr_sum = 0.0
        b_cnt = 0
        for b_idx, roi in enumerate(self.geom.h_bands):
            pts, glr, ws, bg_l, used_thr = self._scan_h_band(img, roi)
            bg_sum += bg_l
            thr_sum += used_thr
            b_cnt += 1
            if glr:
                res.glare_bands += 1
            if ws is not None:
                w_sum += ws
                w_cnt += 1
            if pts:
                res.h_mask |= (1 << b_idx)
                all_cands.extend(pts)
        # 左右边缘仅 24px 窄带（C 层 find_blobs < 0.5ms），始终扫描保证 90°/S 弯出边点不漏检
        for vroi in self.geom.v_bands:
            vp = self._scan_v_band(img, vroi)
            if vp:
                res.v_cnt += len(vp)
                all_cands.extend(vp)
        if b_cnt > 0:
            res.bg_l_avg = bg_sum / float(b_cnt)
            res.thr_avg = thr_sum / float(b_cnt)
        if w_cnt >= 2:
            self.width_scale = clamp(self.width_scale * 0.92 + (w_sum / float(w_cnt)) * 0.08, 0.70, 1.45)
        if all_cands:
            res.raw_px = [(p[4], p[5]) for p in all_cands[:28]]
        chain = self._grow_ground_chain(all_cands, map_pts)
        if chain:
            res.valid = True
            res.obs_pts = [(p[0], p[1], p[2]) for p in chain]
            res.obs_px = [(p[4], p[5], p[3]) for p in chain]
        res.process_ms = time.ticks_diff(time.ticks_ms(), t0)
        return res


class TrackQuery:
    __slots__ = (
        "valid", "e_y", "e_psi", "kappa_now", "kappa_ff", "kappa_peak_signed",
        "kappa_peak_abs", "d_peak", "lookahead_xy", "lookahead_alpha", "lookahead_dist", "map_ahead_m",
    )

    def __init__(self):
        self.valid = False
        self.e_y = self.e_psi = self.kappa_now = self.kappa_ff = 0.0
        self.kappa_peak_signed = self.kappa_peak_abs = 0.0
        self.d_peak = 0.50
        self.lookahead_xy = (0.30, 0.0)
        self.lookahead_alpha = 0.0
        self.lookahead_dist = 0.25
        self.map_ahead_m = 0.0


class LocalTrackSLAM:
    DS = 0.030
    MAX_PTS = 40

    def __init__(self):
        self.map_pts = []
        self.est_speed = 0.0
        self.est_steer = 0.0
        self.mismatch_streak = 0
        self.last_obs_time_ms = -10000

    def reset(self):
        self.map_pts = []
        self.mismatch_streak = 0

    def _transform_map(self, dx, dy, dtheta):
        if not self.map_pts:
            return
        c, s = math.cos(dtheta), math.sin(dtheta)
        self.map_pts = [(c * (x - dx) + s * (y - dy), -s * (x - dx) + c * (y - dy), cf * 0.94)
                        for x, y, cf in self.map_pts]

    def predict(self, dt_s, cmd_v, cmd_steer, cmd_mode):
        if dt_s <= 0.0 or dt_s > 0.35:
            return 0.0
        tgt = clamp(cmd_steer, -MAX_STEER, MAX_STEER) if cmd_mode == 0 else (-MAX_STEER if cmd_mode == 1 else MAX_STEER)
        self.est_steer += clamp(tgt - self.est_steer, -SERVO_SLEW_RAD_S * dt_s, SERVO_SLEW_RAD_S * dt_s)
        self.est_speed += clamp(cmd_v - self.est_speed, -MOTOR_RAMP_MPS2 * dt_s, MOTOR_RAMP_MPS2 * dt_s)
        if cmd_mode in (1, 2) and abs(self.est_speed) > 0.01:
            v_diff = min(abs(self.est_speed), abs(cmd_v))
            omega = (1.0 if cmd_mode == 2 else -1.0) * (2.0 * v_diff / TRACK_M) * DIFF_YAW_EFF
            vb = v_diff * DIFF_FWD_CREEP
        else:
            vb = self.est_speed
            omega = (vb / WHEELBASE_M) * math.tan(self.est_steer)
        dth = omega * dt_s
        if abs(omega) < 1e-4:
            dx, dy = vb * dt_s, 0.0
        else:
            r = vb / omega
            dx, dy = r * math.sin(dth), r * (1.0 - math.cos(dth))
        self._transform_map(dx, dy, dth)
        return dth

    @classmethod
    def _resample_and_smooth(cls, pts, ds=0.030):
        if len(pts) < 2:
            return list(pts)
        clean = [pts[0]]
        for p in pts[1:]:
            dx, dy = p[0] - clean[-1][0], p[1] - clean[-1][1]
            if dx * dx + dy * dy >= 0.000036:
                clean.append(p)
        nc = len(clean)
        if nc < 2:
            return clean
        cum = [0.0] * nc
        for i in range(1, nc):
            dx, dy = clean[i][0] - clean[i - 1][0], clean[i][1] - clean[i - 1][1]
            cum[i] = cum[i - 1] + math.sqrt(dx * dx + dy * dy)
        total = cum[-1]
        if total < ds:
            return clean
        ns = min(cls.MAX_PTS, max(2, int(total / ds)))
        out = []
        seg = 0
        for k in range(ns + 1):
            s = total * k / float(ns)
            while seg + 1 < nc - 1 and cum[seg + 1] < s:
                seg += 1
            s0, s1 = cum[seg], cum[seg + 1]
            t = 0.0 if (s1 - s0) < 1e-7 else (s - s0) / (s1 - s0)
            p0, p1 = clean[seg], clean[seg + 1]
            out.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]), p0[2] + t * (p1[2] - p0[2])))
        if len(out) >= 4:
            sm = [out[0]]
            for i in range(1, len(out) - 1):
                sm.append((0.20 * out[i - 1][0] + 0.60 * out[i][0] + 0.20 * out[i + 1][0],
                           0.20 * out[i - 1][1] + 0.60 * out[i][1] + 0.20 * out[i + 1][1], out[i][2]))
            sm.append(out[-1])
            out = sm
        return out

    def _seed_from_obs(self, obs_pts):
        pts = list(obs_pts)
        if len(pts) >= 2:
            dx, dy = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
            dn = math.sqrt(dx * dx + dy * dy)
            if dn > 1e-4:
                ux, uy = dx / dn, dy / dn
                p0x, p0y = pts[0][0], pts[0][1]
                pts = [(p0x - ux * st, p0y - uy * st, 0.55) for st in (0.18, 0.12, 0.06) if p0x - ux * st >= -0.05] + pts
        self.map_pts = self._resample_and_smooth(pts, self.DS)

    def _find_nearest_idx(self, x, y):
        bi, bd2 = 0, 1e18
        for i, p in enumerate(self.map_pts):
            dx, dy = x - p[0], y - p[1]
            d2 = dx * dx + dy * dy
            if d2 < bd2:
                bd2, bi = d2, i
        return bi, math.sqrt(bd2)

    def _prune_behind(self):
        if len(self.map_pts) < 3:
            return
        ri, _ = self._find_nearest_idx(0.0, 0.0)
        if ri > 5:
            self.map_pts = self.map_pts[ri - 5:]

    def update(self, obs_pts, now_ms, allow_far_reset=False):
        if not obs_pts:
            self._prune_behind()
            return False
        if len(self.map_pts) < 3:
            if len(obs_pts) >= 2:
                self._seed_from_obs(obs_pts)
                self.last_obs_time_ms = now_ms
                return True
            return False

        fi_cur, _ = self._find_nearest_idx(WHEELBASE_M, 0.0)
        ahead_cur = max(0, len(self.map_pts) - 1 - fi_cur) * self.DS
        is_far = (obs_pts[0][0] > (CAM_X_M + 0.34))

        if len(obs_pts) == 1:
            ox, oy, _ = obs_pts[0]
            idx, d = self._find_nearest_idx(ox, oy)
            if d < 0.14:
                mx, my, _ = self.map_pts[idx]
                self._transform_map(-0.25 * (ox - mx), -0.25 * (oy - my), 0.0)
                self.last_obs_time_ms = now_ms
                self._prune_behind()
                return True
            self._prune_behind()
            return False

        matches = []
        s_err = 0.0
        for k, (ox, oy, ocf) in enumerate(obs_pts):
            mi, d = self._find_nearest_idx(ox, oy)
            if d <= 0.18:
                matches.append((k, mi, d, ocf))
                s_err += d

        if len(matches) < 2:
            if len(self.map_pts) >= 2:
                me, mp = self.map_pts[-1], self.map_pts[-2]
                gdx, gdy = obs_pts[0][0] - me[0], obs_pts[0][1] - me[1]
                gd = math.sqrt(gdx * gdx + gdy * gdy)
                if 0.02 <= gd <= 0.24:
                    tx, ty = me[0] - mp[0], me[1] - mp[1]
                    tn = math.sqrt(tx * tx + ty * ty)
                    if tn > 1e-4 and (gdx * tx + gdy * ty) / (gd * tn) > 0.25:
                        self.map_pts = self._resample_and_smooth(list(self.map_pts) + list(obs_pts), self.DS)
                        self._prune_behind()
                        self.mismatch_streak = 0
                        self.last_obs_time_ms = now_ms
                        return True
            if is_far and (not allow_far_reset) and ahead_cur >= 0.10:
                self._prune_behind()
                return False
            self.mismatch_streak += 1
            if self.mismatch_streak >= (1 if ((not is_far) and len(obs_pts) >= 3) else 2):
                self._seed_from_obs(obs_pts)
                self.mismatch_streak = 0
                self.last_obs_time_ms = now_ms
                return True
            self._prune_behind()
            return False

        if (s_err / float(len(matches))) > 0.12:
            if is_far and (not allow_far_reset) and ahead_cur >= 0.10:
                self._prune_behind()
                return False
            self.mismatch_streak += 1
            if self.mismatch_streak >= (1 if ((not is_far) and len(obs_pts) >= 3) else 2):
                self._seed_from_obs(obs_pts)
                self.mismatch_streak = 0
                self.last_obs_time_ms = now_ms
                return True
        else:
            self.mismatch_streak = 0

        self.last_obs_time_ms = now_ms
        sw = sdx = sdy = sth = th_w = 0.0
        nm, no = len(self.map_pts), len(obs_pts)
        for k, mi, d, ocf in matches:
            w = ocf / (0.04 + d)
            ox, oy, _ = obs_pts[k]
            mx, my, _ = self.map_pts[mi]
            sdx += w * (ox - mx)
            sdy += w * (oy - my)
            sw += w
            if k + 1 < no and mi + 1 < nm:
                da = wrap_angle(math.atan2(obs_pts[k + 1][1] - oy, obs_pts[k + 1][0] - ox) -
                                math.atan2(self.map_pts[mi + 1][1] - my, self.map_pts[mi + 1][0] - mx))
                if abs(da) < 0.55:
                    sth += w * da
                    th_w += w

        if sw > 1e-6:
            cx, cy = clamp((sdx / sw) * 0.55, -0.06, 0.06), clamp((sdy / sw) * 0.68, -0.08, 0.08)
            cth = clamp((sth / th_w) * 0.58, -0.26, 0.26) if th_w > 1e-6 else 0.0
            c, s = math.cos(cth), math.sin(cth)
            px0, py0 = obs_pts[0][0], obs_pts[0][1]
            self.map_pts = [(px0 + c * (mx - px0) - s * (my - py0) + cx,
                             py0 + s * (mx - px0) + c * (my - py0) + cy, mc) for mx, my, mc in self.map_pts]

        smi, sd = self._find_nearest_idx(obs_pts[0][0], obs_pts[0][1])
        emi, ed = self._find_nearest_idx(obs_pts[-1][0], obs_pts[-1][1])
        # 匹配索引倒序时拼接前后缀会让地图折返。
        if emi < smi:
            self._seed_from_obs(obs_pts)
            return True
        fused = list(self.map_pts[:smi]) if (sd < 0.14 and smi > 0) else []
        for ox, oy, ocf in obs_pts:
            mi, d = self._find_nearest_idx(ox, oy)
            if d < 0.09:
                mx, my, _ = self.map_pts[mi]
                fused.append((0.86 * ox + 0.14 * mx, 0.86 * oy + 0.14 * my, ocf))
            else:
                fused.append((ox, oy, ocf))
        if ed < 0.14 and emi + 1 < len(self.map_pts):
            rem = self.MAX_PTS - len(fused)
            if rem > 0:
                fused.extend(self.map_pts[emi + 1:emi + 1 + rem])
        self.map_pts = self._resample_and_smooth(fused, self.DS)
        self._prune_behind()
        return True

    @staticmethod
    def _menger(p0, p1, p2):
        ax, ay = p1[0] - p0[0], p1[1] - p0[1]
        bx, by = p2[0] - p1[0], p2[1] - p1[1]
        cx, cy = p2[0] - p0[0], p2[1] - p0[1]
        den = math.sqrt((ax * ax + ay * ay) * (bx * bx + by * by) * (cx * cx + cy * cy))
        return 0.0 if den < 1e-6 else clamp((2.0 * (ax * by - ay * bx)) / den, -12.0, 12.0)

    @staticmethod
    def _sxy(pts, cum, ts, sv):
        if sv <= 0.0:
            return pts[0][0], pts[0][1]
        if sv >= ts:
            return pts[-1][0], pts[-1][1]
        lo, hi = 0, len(pts) - 1
        while lo + 1 < hi:
            mid = (lo + hi) >> 1
            if cum[mid] <= sv:
                lo = mid
            else:
                hi = mid
        ds = cum[lo + 1] - cum[lo]
        t = 0.0 if ds < 1e-7 else (sv - cum[lo]) / ds
        return (pts[lo][0] + t * (pts[lo + 1][0] - pts[lo][0]), pts[lo][1] + t * (pts[lo + 1][1] - pts[lo][1]))

    @staticmethod
    def _sval(vals, cum, ts, sv):
        if sv <= 0.0:
            return vals[0]
        if sv >= ts:
            return vals[-1]
        lo, hi = 0, len(vals) - 1
        while lo + 1 < hi:
            mid = (lo + hi) >> 1
            if cum[mid] <= sv:
                lo = mid
            else:
                hi = mid
        ds = cum[lo + 1] - cum[lo]
        return vals[lo] if ds < 1e-7 else vals[lo] + ((sv - cum[lo]) / ds) * (vals[lo + 1] - vals[lo])

    def query(self, est_speed):
        q = TrackQuery()
        pts = self.map_pts
        n = len(pts)
        if n < 3:
            return q
        cum = [0.0] * n
        for i in range(1, n):
            dx, dy = pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]
            cum[i] = cum[i - 1] + math.sqrt(dx * dx + dy * dy)
        ts = cum[-1]
        if ts < 0.02:
            return q

        bd2, bi, bt, bpx, bpy = 1e18, 0, 0.0, pts[0][0], pts[0][1]
        for i in range(n - 1):
            x0, y0 = pts[i][0], pts[i][1]
            sx, sy = pts[i + 1][0] - x0, pts[i + 1][1] - y0
            l2 = sx * sx + sy * sy
            t = 0.0 if l2 < 1e-9 else clamp(((WHEELBASE_M - x0) * sx - y0 * sy) / l2, 0.0, 1.0)
            px, py = x0 + t * sx, y0 + t * sy
            d2 = (WHEELBASE_M - px) * (WHEELBASE_M - px) + py * py
            if d2 < bd2:
                bd2, bi, bt, bpx, bpy = d2, i, t, px, py

        sf = cum[bi] + bt * (cum[bi + 1] - cum[bi])
        fi = bi if bt < 0.5 else min(n - 1, bi + 1)
        xb, yb = self._sxy(pts, cum, ts, sf - 0.045)
        xf, yf = self._sxy(pts, cum, ts, sf + 0.045)
        tx, ty = xf - xb, yf - yb
        tn = math.sqrt(tx * tx + ty * ty)
        if tn < 1e-5:
            return q
        tx /= tn
        ty /= tn
        e_psi = math.atan2(ty, tx)
        e_y = -ty * (bpx - WHEELBASE_M) + tx * bpy

        sp = 3
        ks = [0.0] * n
        for i in range(sp, n - sp):
            ks[i] = self._menger(pts[i - sp], pts[i], pts[i + sp])
        kl, kh = ks[min(sp, n - 1)], ks[max(0, n - sp - 1)]
        for i in range(min(sp, n)):
            ks[i] = kl
        for i in range(max(0, n - sp), n):
            ks[i] = kh

        q.map_ahead_m = max(0.0, ts - sf)
        sv = self._sval
        k_now = (sv(ks, cum, ts, sf) + sv(ks, cum, ts, sf + 0.04) + sv(ks, cum, ts, sf + 0.08)) / 3.0
        sff = clamp(est_speed * FF_LAG_S, 0.11, 0.30)
        k_ff = (sv(ks, cum, ts, sf + sff - 0.03) + sv(ks, cum, ts, sf + sff) + sv(ks, cum, ts, sf + sff + 0.03)) / 3.0

        pk_a = pk_s = 0.0
        dp = 0.60
        hend = min(n, fi + int(round(0.75 / self.DS)))
        for i in range(fi, hend):
            ka = abs(ks[i])
            if ka > pk_a:
                pk_a, pk_s, dp = ka, ks[i], max(0.0, cum[i] - sf)
        if hend - fi >= 5:
            for i in range(fi + 3, hend - 1):
                sdx, sdy = pts[i + 1][0] - pts[i - 1][0], pts[i + 1][1] - pts[i - 1][1]
                if sdx * sdx + sdy * sdy > 1e-6:
                    da = wrap_angle(math.atan2(sdy, sdx) - e_psi)
                    if abs(da) > 0.42:
                        sh = max(0.03, cum[i] - sf)
                        kt = da / max(0.14, sh * 0.72)
                        if abs(kt) > pk_a:
                            pk_a, pk_s, dp = min(10.0, abs(kt)), clamp(kt, -10.0, 10.0), min(dp, sh * 0.80)

        ld = clamp(LD_BASE_M + LD_KV * est_speed - LD_KK * max(abs(k_now), pk_a * 0.55), LD_MIN_M, LD_MAX_M)
        sla = min(ts, sf + ld)
        lx, ly = self._sxy(pts, cum, ts, sla)
        pw = clamp((APEX_PREVIEW_D - dp) / 0.30, 0.0, 1.0)
        k_prev = pk_s * pw
        kla = 0.50 * sv(ks, cum, ts, sla) + 0.50 * k_ff
        if abs(k_prev) > abs(kla):
            kla = 0.40 * kla + 0.60 * k_prev
        if APEX_BIAS_PER_K and abs(kla) > APEX_K_DEADBAND:
            fd = clamp(1.0 - max(0.0, abs(e_y) - 0.065) / 0.055, 0.0, 1.0)
            bla = (1.0 if kla > 0.0 else -1.0) * clamp((abs(kla) - APEX_K_DEADBAND) * APEX_BIAS_PER_K, 0.0, APEX_BIAS_MAX_M) * fd
            lxb, lyb = self._sxy(pts, cum, ts, sla - 0.04)
            lxf, lyf = self._sxy(pts, cum, ts, sla + 0.04)
            ltx, lty = lxf - lxb, lyf - lyb
            ltn = math.sqrt(ltx * ltx + lty * lty)
            if ltn > 1e-5:
                lx -= bla * (lty / ltn)
                ly += bla * (ltx / ltn)

        q.valid = True
        q.e_y, q.e_psi, q.kappa_now, q.kappa_ff = e_y, e_psi, k_now, k_ff
        q.kappa_peak_signed, q.kappa_peak_abs, q.d_peak = pk_s, pk_a, dp
        q.lookahead_xy = (lx, ly)
        q.lookahead_dist = max(0.10, math.sqrt(lx * lx + ly * ly))
        q.lookahead_alpha = math.atan2(ly, lx)
        return q


class ApexRaceController:
    def __init__(self, port=None, dry_run=True):
        self.port = port
        self.dry_run = dry_run
        self.slam = LocalTrackSLAM()
        self.last_command = stop_command()
        self.status = "WAIT_LINE"
        self.running = False
        self.valid_streak = 0
        self.diff_active = False
        self.diff_dir = 0
        self.diff_swept_rad = 0.0
        self.prev_e_psi = None
        self.d_psi_filt = 0.0
        self.last_ff = self.last_pp = self.last_st = 0.0
        self.lost_start_ms = None
        self.recover_dir = 0
        self.recover_swept_rad = 0.0
        self.recover_phase = 0
        self.kturn_step = 0
        self.kturn_step_ms = None
        self.recover_relock_streak = 0
        self.last_good_dir = 0
        self.vision_exit_dir = 0
        self.vision_exit_score = 0.0
        self.prev_u_mid = None
        self.edge_dir = 0
        self.edge_streak = 0
        self.assist_ms = None
        self.relock_u = None
        self.guard = "OK"
        self.last_query = TrackQuery()
        self.last_frame = bytearray(11)

    def make_frame(self, speed, steer, mode=0):
        f = self.last_frame
        sv = int(round(speed * 1000.0)) & 0xFFFF
        zv = int(round(steer * 1000.0)) & 0xFFFF
        f[0], f[1], f[2] = 0x7B, 0xA5, mode & 0xFF
        f[3], f[4], f[5], f[6] = (sv >> 8) & 0xFF, sv & 0xFF, 0, 0
        f[7], f[8] = (zv >> 8) & 0xFF, zv & 0xFF
        f[9] = f[0] ^ f[1] ^ f[2] ^ f[3] ^ f[4] ^ f[7] ^ f[8]
        f[10] = 0x7D
        return f

    def send(self, cmd):
        # 揉库寻线阶段直接下发满舵目标（下位机自带 180°/s 舵机平滑限速）
        if cmd.mode == 0 and self.last_command.mode == 0 and self.recover_phase < 2:
            d = cmd.steer - self.last_command.steer
            if d > MAX_STEER_STEP:
                cmd = MotionCommand(cmd.speed, self.last_command.steer + MAX_STEER_STEP, 0)
            elif d < -MAX_STEER_STEP:
                cmd = MotionCommand(cmd.speed, self.last_command.steer - MAX_STEER_STEP, 0)
        # 限速器可能保留上一帧的反向舵量。确认出边时先回中，避免继续反打。
        if cmd.mode == MODE_NORMAL and cmd.speed > 0 and self.edge_dir * cmd.steer < 0:
            cmd = MotionCommand(cmd.speed, 0.0, MODE_NORMAL)
        fr = self.make_frame(cmd.speed, cmd.steer, cmd.mode)
        if (not self.dry_run) and (self.port is not None):
            if self.port.write(fr) != 11:
                raise OSError("UART short write")
        self.last_command = cmd
        return cmd

    def _check_line(self, vframe):
        # 原始像素仍写入日志。不要让孤点或画面顶角的短线更新方向、地图或丢线计时。
        px = vframe.obs_px
        if not vframe.valid or not px:
            return "EMPTY"
        if len(px) < 2:
            return "SINGLE"
        u, v, _ = px[0]
        fu, fv, _ = px[-1]
        if max(v, fv) < 96 and (max(u, fu) < 72 or min(u, fu) > IMG_W - 72):
            return "CORNER"
        # 近端从一侧跳到另一侧时，先按失线处理，让连续观测确认新位置。
        side = (160 - u) if IMAGE_RIGHT_IS_CAR_RIGHT else (u - 160)
        if self.running and self.lost_start_ms is None and self.edge_dir * side < -75:
            return "JUMP"
        if self.lost_start_ms is not None or not self.running:
            if max(v, fv) < 96 or (abs(u - fu) < 22 and abs(v - fv) < 20):
                return "SHORT"
            # 对侧边缘必须先向画面内延伸，避免旋转时锁住另一角的背景。
            if (self.recover_phase == 2 and self.recover_dir * side < -90
                    and abs(fu - 160) > 90 and (len(px) < 3 or max(v, fv) < 170)):
                return "OPPOSITE"
        return "OK"

    def _update_vision_exit_dir(self, vframe):
        """直接基于原始相机像素记录黑线偏向与消失方向（不受开环 SLAM 漂移污染）。"""
        if (not vframe.valid) or (not vframe.obs_px):
            return
        px = vframe.obs_px
        u_near = float(px[0][0])
        u_far = float(px[-1][0])
        u_mid = 0.65 * u_far + 0.35 * u_near
        du = (u_mid - self.prev_u_mid) if (self.prev_u_mid is not None) else 0.0
        self.prev_u_mid = u_mid

        # IMAGE_RIGHT_IS_CAR_RIGHT=True 时，u < 160 在画面左侧 => 赛道在左 (+1)
        sgn = -1.0 if IMAGE_RIGHT_IS_CAR_RIGHT else 1.0
        near = sgn * (u_near - 160)
        far = sgn * (u_far - 160)
        # 若近远端横跨画面对角（>200px，通常是远端误连背景阴影），不让误检覆盖消失方向
        if near * far < 0 and abs(u_far - u_near) > 200.0:
            return
        side_bonus = 0.0
        for u, _, is_side in px:
            if is_side or u <= 38 or u >= (IMG_W - 38):
                if u < 96:
                    side_bonus += 0.50 * (-sgn)
                elif u > (IMG_W - 96):
                    side_bonus += 0.50 * sgn
        pos_score = sgn * (((u_far - 160.0) / 160.0) * 0.72 + ((u_near - 160.0) / 160.0) * 0.28)
        vel_score = sgn * clamp(du / 55.0, -0.65, 0.65) * 0.45
        raw_score = clamp(pos_score + vel_score + clamp(side_bonus, -0.9, 0.9), -2.0, 2.0)
        # 近、远端同侧且向外延伸时，限制地图反打。出弯跨过画面中心就解除。
        edge = 0
        if abs(near) >= 38 and near * far > 0 and abs(far) >= max(72, abs(near) - 15):
            edge = 1 if near > 0 else -1
        if not edge or edge != self.edge_dir:
            self.edge_streak = 0
        if edge:
            self.edge_streak += 1
        self.edge_dir = edge
        self.vision_exit_score = 0.35 * self.vision_exit_score + 0.65 * raw_score
        if edge:
            self.vision_exit_dir = edge
        elif abs(raw_score) >= 0.14:
            self.vision_exit_dir = 1 if raw_score > 0.0 else -1
        elif abs(self.vision_exit_score) >= 0.12:
            self.vision_exit_dir = 1 if self.vision_exit_score > 0.0 else -1
        elif abs(near) < 18 and abs(far) < 18:
            self.vision_exit_dir = self.last_good_dir = 0

    def _compute_race_speed(self, q):
        v_now = math.sqrt(A_LAT_MAX / max(abs(q.kappa_now), 0.90 * abs(q.kappa_ff), 0.05))
        va = math.sqrt(A_LAT_MAX / max(q.kappa_peak_abs, 0.05))
        vb = math.sqrt(va * va + 2.0 * A_BRAKE_PLAN * max(0.0, q.d_peak - 0.08))
        ve = V_STRAIGHT_MAX * (1.0 - clamp(abs(q.e_y) * 1.8 + abs(q.e_psi) * 0.42, 0.0, 0.55))
        return clamp(min(V_STRAIGHT_MAX, v_now, vb, ve), V_CORNER_MIN, V_STRAIGHT_MAX)

    def _compute_lateral_steer(self, q, dt_s):
        # 利用前方局部地图中的曲率峰值补偿转向滞后。
        pw = clamp((FF_PREVIEW_D - q.d_peak) / 0.32, 0.0, 1.0)
        k_prev = q.kappa_peak_signed * pw
        k_ff_eff = q.kappa_ff
        if abs(k_prev) > abs(k_ff_eff):
            k_ff_eff = (1.0 - FF_PREVIEW_W) * k_ff_eff + FF_PREVIEW_W * k_prev
        dff = math.atan(WHEELBASE_M * k_ff_eff) * K_FF
        dpp = math.atan((2.0 * WHEELBASE_M * math.sin(q.lookahead_alpha)) / max(0.10, q.lookahead_dist))

        ke = 0.50 * q.kappa_now + 0.50 * q.kappa_ff
        if abs(k_prev) > abs(ke):
            ke = 0.40 * ke + 0.60 * k_prev
        ab = 0.0
        if APEX_BIAS_PER_K and abs(ke) > APEX_K_DEADBAND:
            fd = clamp(1.0 - max(0.0, abs(q.e_y) - 0.065) / 0.055, 0.0, 1.0)
            ab = (1.0 if ke > 0.0 else -1.0) * clamp((abs(ke) - APEX_K_DEADBAND) * APEX_BIAS_PER_K, 0.0, APEX_BIAS_MAX_M) * fd
        # 入弯明显放松横向拉回，避免与曲率前馈和切弯对抗。
        k_st_y_eff = K_ST_Y * clamp(1.0 - max(0.0, abs(ke) - 0.65) * 0.22, ST_Y_CURVE_MIN, 1.0)
        dst = K_ST_PSI * q.e_psi + math.atan((k_st_y_eff * (q.e_y + ab)) / (max(0.10, abs(self.slam.est_speed)) + ST_V_SOFT))
        if self.prev_e_psi is not None and 0.005 < dt_s < 0.25:
            self.d_psi_filt = 0.55 * self.d_psi_filt + 0.45 * clamp((q.e_psi - self.prev_e_psi) / dt_s, -5.0, 5.0)
        else:
            self.d_psi_filt = 0.0
        self.prev_e_psi = q.e_psi
        self.last_ff, self.last_pp, self.last_st = dff, K_PP * dpp, (1.0 - K_PP) * dst
        return clamp(self.last_pp + self.last_st + self.last_ff + K_D_PSI * self.d_psi_filt, -MAX_STEER, MAX_STEER)

    def _race_command(self, q, vframe, dt_s, now_ms):
        speed = self._compute_race_speed(q)
        steer = self._compute_lateral_steer(q, dt_s)
        # 远端像素直驱预打舵：顶行刚看到弯道偏移即提前减速并预打舵，补偿舵机响应滞后
        if vframe.obs_px:
            fu = float(vframe.obs_px[-1][0])
            far_off = (160.0 - fu) if IMAGE_RIGHT_IS_CAR_RIGHT else (fu - 160.0)
            if abs(far_off) >= FAR_PRETURN_PX:
                far_dir = 1.0 if far_off > 0.0 else -1.0
                far_frac = clamp((abs(far_off) - FAR_PRETURN_PX) / 85.0, 0.0, 1.0)
                speed = min(speed, V_STRAIGHT_MAX - far_frac * (V_STRAIGHT_MAX - V_CORNER_MIN))
                steer = clamp(steer + far_dir * far_frac * FAR_PRETURN_MAX_RAD, -MAX_STEER, MAX_STEER)
        side = self.edge_dir
        if side:
            # 仅在近端也偏出时加舵；远端单独出边可能是 S 弯的下一段。
            offset = abs(vframe.obs_px[0][0] - 160)
            speed = min(speed, EDGE_SPEED)
            steer = side * max(side * steer, min(MAX_STEER, EDGE_STEER_MIN + offset * 0.0035))
            elapsed = EDGE_COOLDOWN_MS if self.assist_ms is None else time.ticks_diff(now_ms, self.assist_ms)
            start = elapsed >= EDGE_COOLDOWN_MS and offset >= EDGE_OFFSET_PX
            hold = elapsed < EDGE_PULSE_MS and self.last_command.mode != MODE_NORMAL
            if (EDGE_ASSIST and self.edge_streak >= 2 and (start or hold)
                    and side * self.last_command.steer >= EDGE_TRIGGER_RAD):
                # 已大舵量仍将出界，短时差速辅助。出边条件消失则立即结束。
                if start:
                    self.assist_ms = now_ms
                self.status = "EDGE_L" if side > 0 else "EDGE_R"
                return self.send(diff_command(side, DIFF_ASSIST_SPEED))
        self.status = "RACE"
        return self.send(MotionCommand(speed, steer, 0))

    def _infer_dir(self, q, prefer_vision=True):
        # 丢线回旋时：最高优先级信任“黑线最后在相机画面哪一侧消失”，绝不被漂移 SLAM 带偏！
        if prefer_vision and self.vision_exit_dir != 0:
            return self.vision_exit_dir
        sc = (q.e_psi * 2.2 + q.e_y * 3.0 + q.kappa_now * 0.22 + q.kappa_peak_signed * 0.18) if q.valid else 0.0
        if abs(sc) > 0.14:
            return 1 if sc > 0.0 else -1
        if self.vision_exit_dir != 0:
            return self.vision_exit_dir
        if self.last_good_dir != 0:
            return self.last_good_dir
        return 1 if self.last_command.steer >= -0.05 else -1

    def _check_diff(self, q, dth, obs_pts):
        if not ENABLE_PROACTIVE_DIFF:
            return False
        nk = abs(q.kappa_now) >= DIFF_ENTER_KAPPA and abs(q.e_psi) >= DIFF_ENTER_PSI_WITH_K
        np = abs(q.e_psi) >= DIFF_ENTER_PSI_HARD
        if not self.diff_active:
            if nk or np:
                cd = 1 if (q.e_psi + 0.08 * q.kappa_now) >= 0.0 else -1
                if (-cd * q.e_y) < DIFF_MAX_INSIDE_M:
                    self.diff_active, self.diff_dir, self.diff_swept_rad = True, cd, 0.0
        else:
            self.diff_swept_rad += abs(dth)
            inside = -self.diff_dir * q.e_y
            if ((self.diff_dir * q.e_psi) < -0.10 or (inside >= DIFF_MAX_INSIDE_M and abs(q.e_psi) < 0.62)
                    or (abs(q.e_psi) <= DIFF_EXIT_PSI and abs(q.kappa_now) <= DIFF_EXIT_KAPPA)):
                self.diff_active = False
                if obs_pts and self.diff_swept_rad > 0.45 and len(obs_pts) >= 3:
                    self.slam._seed_from_obs(obs_pts)
                self.diff_swept_rad = 0.0
        return self.diff_active

    def update(self, vframe, dt_ms, now_ms):
        dt_s = max(0.005, min(0.25, dt_ms * 0.001))
        dth = self.slam.predict(dt_s, self.last_command.speed, self.last_command.steer, self.last_command.mode)
        self.guard = self._check_line(vframe)
        was_lost = self.lost_start_ms is not None
        if was_lost and time.ticks_diff(now_ms, self.lost_start_ms) >= RECOVER_TIMEOUT_MS:
            return self._stop_tracking("LOST_STOP")
        if self.recover_phase >= 2:
            self.recover_swept_rad += abs(dth)
        if self.guard == "OK" and was_lost:
            # 确认两帧的近端位置连续后再重建，候选帧不提前向前开。
            u = vframe.obs_px[0][0]
            if self.relock_u is None or abs(u - self.relock_u) > 100:
                self.recover_relock_streak = 0
            self.relock_u = u
            self.recover_relock_streak += 1
            if self.recover_relock_streak < RECOVER_RELOCK_FRAMES:
                self.status = "RELOCK"
                return self.send(stop_command())
            self.slam.reset()
            self.vision_exit_score = 0.0
            self.vision_exit_dir = self.last_good_dir = 0
        obs = vframe.obs_pts if self.guard == "OK" else []
        obs_ok = self.slam.update(obs, now_ms, allow_far_reset=not self.running or was_lost)
        q = self.slam.query(self.slam.est_speed)
        if obs_ok and q.valid and abs(q.e_psi) > 1.48 and obs[-1][0] > obs[0][0] + 0.025:
            # 可见线向前延伸，旧图却指向车后。丢弃折返段及旧微分项。
            self.slam._seed_from_obs(obs)
            self.prev_e_psi, self.d_psi_filt = None, 0.0
            q = self.slam.query(self.slam.est_speed)
            self.guard = "RESEED"
        self.last_query = q
        if obs_ok and q.valid:
            self._update_vision_exit_dir(vframe)

        if not self.running:
            if obs_ok and q.valid:
                self.valid_streak += 1
                if self.valid_streak >= START_LOCK_FRAMES:
                    self.running, self.lost_start_ms = True, None
                else:
                    self.status = "LOCKING"
                    return self.send(stop_command())
            else:
                self.valid_streak, self.status = 0, "WAIT_LINE"
                return self.send(stop_command())

        if obs_ok and q.valid:
            if self.lost_start_ms is not None:
                self.relock_u = None
                self.lost_start_ms = None
                self.recover_phase = self.recover_relock_streak = 0
                self.kturn_step = 0
                self.kturn_step_ms = None
                self.recover_swept_rad = self.d_psi_filt = 0.0
                self.prev_e_psi = q.e_psi
            if abs(q.e_psi) > 0.14 or abs(q.kappa_now) > 1.5 or abs(q.kappa_peak_signed) > 2.0:
                self.last_good_dir = self._infer_dir(q, prefer_vision=False)
            if self._check_diff(q, dth, vframe.obs_pts):
                self.status = "DIFF_L" if self.diff_dir > 0 else "DIFF_R"
                return self.send(diff_command(self.diff_dir, DIFF_ASSIST_SPEED))
            # 仅主动差速退出时可能重建地图。正常循迹复用本帧查询。
            if ENABLE_PROACTIVE_DIFF:
                q = self.slam.query(self.slam.est_speed)
                self.last_query = q
            return self._race_command(q, vframe, dt_s, now_ms)

        # ==================== 丢线保护：极短盲推后，立即朝黑线消失方向持续原地回旋 ====================
        self.recover_relock_streak = self.edge_streak = 0
        self.prev_u_mid = self.relock_u = None
        if self.lost_start_ms is None:
            self.lost_start_ms = now_ms
            self.recover_swept_rad = 0.0
            self.recover_dir = self._infer_dir(q, prefer_vision=True)
            self.recover_phase = 0

        lost_ms = max(0, time.ticks_diff(now_ms, self.lost_start_ms))
        if self.recover_phase == 0:
            is_c = q.valid and (abs(q.kappa_now) >= 1.6 or abs(q.kappa_ff) >= 1.8
                                or (q.kappa_peak_abs >= 2.4 and q.d_peak <= 0.30)
                                or abs(q.e_psi) >= 0.35)
            max_blind = BLIND_MAP_CURVE_MS if is_c else BLIND_MAP_STRAIGHT_MS
            if not self.edge_dir and q.valid and q.map_ahead_m >= 0.07 and abs(q.e_psi) < 0.85 and lost_ms <= max_blind:
                if self._check_diff(q, dth, None):
                    self.status = "MDIFF_L" if self.diff_dir > 0 else "MDIFF_R"
                    return self.send(diff_command(self.diff_dir, DIFF_ASSIST_SPEED))
                self.status = "MAP_NAV"
                return self.send(MotionCommand(clamp(self._compute_race_speed(q) * 0.88, V_CORNER_MIN, 0.75),
                                               self._compute_lateral_steer(q, dt_s), 0))
            # 超过极短盲推窗口：清空漂移 SLAM 地图，进入阿克曼揉库（短前 → 停轮换舵 → 长退）
            self.diff_active = False
            self.prev_e_psi, self.d_psi_filt = None, 0.0
            self.slam.reset()
            self.recover_phase, self.recover_swept_rad = 2, 0.0
            self.kturn_step = 0
            self.kturn_step_ms = now_ms

        self.diff_active = False
        self.prev_e_psi, self.d_psi_filt = None, 0.0
        if self.kturn_step_ms is None:
            self.kturn_step_ms = now_ms
        # 揉库状态机：0=短前 -> 1=停轮打反舵 -> 2=长退 -> 3=停轮打正舵 -> 4=常规前 -> 1...
        step_durs = (KTURN_FIRST_FWD_MS, KTURN_PAUSE_MS, KTURN_REV_MS, KTURN_PAUSE_MS, KTURN_FWD_MS)
        if time.ticks_diff(now_ms, self.kturn_step_ms) >= step_durs[self.kturn_step]:
            self.kturn_step = 1 if self.kturn_step == 4 else (self.kturn_step + 1)
            self.kturn_step_ms = now_ms
        d = self.recover_dir
        tag = "L" if d > 0 else "R"
        if self.kturn_step in (0, 4):
            self.status = "KT_FWD_" + tag
            return self.send(MotionCommand(KTURN_SPEED, d * MAX_STEER, MODE_NORMAL))
        if self.kturn_step == 1:
            self.status = "KT_SW_" + tag
            return self.send(MotionCommand(0.0, -d * MAX_STEER, MODE_NORMAL))
        if self.kturn_step == 2:
            self.status = "KT_REV_" + tag
            return self.send(MotionCommand(-KTURN_SPEED, -d * MAX_STEER, MODE_NORMAL))
        self.status = "KT_SW_" + tag
        return self.send(MotionCommand(0.0, d * MAX_STEER, MODE_NORMAL))

    def _stop_tracking(self, status):
        self.running = self.diff_active = False
        self.assist_ms = None
        self.valid_streak = self.recover_phase = self.recover_relock_streak = 0
        self.kturn_step = 0
        self.kturn_step_ms = None
        self.edge_dir = self.edge_streak = self.last_good_dir = self.vision_exit_dir = 0
        self.vision_exit_score = self.d_psi_filt = 0.0
        self.prev_u_mid = self.prev_e_psi = self.relock_u = self.lost_start_ms = None
        self.slam.reset()
        self.status = status
        return self.send(stop_command())

    def fault_stop(self):
        return self._stop_tracking("FAULT")

    def safe_stop(self, repeats=10):
        if self.dry_run or self.port is None:
            self.last_command = stop_command()
            return
        for _ in range(repeats):
            self.send(stop_command())
            time.sleep_ms(20)


# ==================== SD 卡 / Flash 自动降级黑匣子日志记录器 ====================
class SDCardFlightLogger:
    CSV_HDR = (
        "frame,t_ms,dt_ms,proc_ms,state,valid,n_raw,n_obs,n_map,edir,phase,"
        "v_cmd,str_cmd,mode,ey,psi_d,k_now,k_ff,k_pk,d_pk,"
        "bg_l,thr_l,glr,h_mask,v_cnt,near_u,near_v,far_u,far_v,near_x,near_y,far_x,far_y,guard,edge_dir,search_dir\n"
    )

    def __init__(self, root=SD_LOG_ROOT, flash_root=FLASH_LOG_ROOT, allow_flash_fallback=ENABLE_FLASH_FALLBACK):
        self.active = False
        self.storage_mode = "OFF"
        self.run_tag = "OFF"
        self.sd_diag = "NO_SD"
        self.run_dir = None
        self.csv_file = None
        self.csv_bytes = 0
        self.csv_max_bytes = 0       # 0 = 无上限（SD 卡模式）
        self.img_max_count = SD_IMG_MAX_COUNT
        self.img_quality = SD_IMG_QUALITY
        self.buf = []
        self.img_count = 0
        self.last_img_ms = -10000
        self.saved_start = False
        self.prev_status = ""
        self.t0_ms = None
        self._init_storage(root, flash_root, allow_flash_fallback)

    @staticmethod
    def _ensure_dir(os_mod, path):
        try:
            os_mod.mkdir(path)
        except Exception:
            pass

    @staticmethod
    def _rmtree_simple(os_mod, path):
        try:
            for name in os_mod.listdir(path):
                p = path + "/" + name
                try:
                    os_mod.remove(p)
                except Exception:
                    pass
            os_mod.rmdir(path)
        except Exception:
            pass

    def _probe_or_mount_sd(self, os_mod):
        # 1. 先直接探测 /sd（不要只依赖 "sd" in os.listdir("/")，部分 CanMV 固件根目录不提前列 sd）
        try:
            os_mod.listdir("/sd")
            self.sd_diag = "SD_OK"
            return True
        except Exception as e1:
            self.sd_diag = "NO_SD"
            err_msg = str(e1)
        # 2. 尝试显式调用 machine.SDCard 挂载到 /sd
        try:
            import machine
            sd_cls = getattr(machine, "SDCard", None)
            if sd_cls is not None:
                for kw in ({}, {"slot": 1}):
                    try:
                        sd_dev = sd_cls(**kw)
                        try:
                            os_mod.mount(sd_dev, "/sd")
                        except Exception:
                            import uos
                            uos.mount(sd_dev, "/sd")
                        os_mod.listdir("/sd")
                        self.sd_diag = "SD_MNT"
                        return True
                    except Exception as e2:
                        err_msg = str(e2)
        except Exception as e3:
            err_msg = str(e3)
        try:
            roots = os_mod.listdir("/")
        except Exception:
            roots = []
        print("# SD_PROBE_FAIL roots=%r err=%s (提示: K210仅支持FAT32/MBR且需上电前插卡)" % (roots, err_msg))
        return False

    def _open_run_dir(self, os_mod, root, prefix, max_keep_runs=0):
        self._ensure_dir(os_mod, root)
        runs = []
        try:
            for name in os_mod.listdir(root):
                if name.startswith("run_") and len(name) >= 7 and name[4:].isdigit():
                    runs.append((int(name[4:]), name))
        except Exception:
            pass
        runs.sort()
        # Flash 模式下自动清理更老的日志目录，防止片内 Flash 写满
        if max_keep_runs > 0 and len(runs) >= max_keep_runs:
            for _, old_name in runs[:len(runs) - max_keep_runs + 1]:
                self._rmtree_simple(os_mod, root + "/" + old_name)
        idx = (runs[-1][0] + 1) if runs else 1
        self.run_tag = "%s:r%03d" % (prefix, idx)
        self.run_dir = "%s/run_%03d" % (root, idx)
        self._ensure_dir(os_mod, self.run_dir)
        self.csv_file = open(self.run_dir + "/flight.csv", "w")
        self.csv_file.write(self.CSV_HDR)
        self.csv_file.flush()
        self.csv_bytes = len(self.CSV_HDR)
        self.active = True

    def _init_storage(self, root, flash_root, allow_flash_fallback):
        try:
            import os
        except Exception as err:
            print("# LOG_IMPORT_ERR", err)
            return

        # 优先尝试主目录（实车默认为 /sd/final_logs，单元测试可传自定义路径）
        try:
            if (not root.startswith("/sd")) or self._probe_or_mount_sd(os):
                self._open_run_dir(os, root, "SD", max_keep_runs=0)
                self.storage_mode = "SD"
                self.csv_max_bytes = 0
                self.img_max_count = SD_IMG_MAX_COUNT
                self.img_quality = SD_IMG_QUALITY
                return
        except Exception as err:
            print("# SD_OPEN_ERR", err)
            self.active = False

        # SD 卡未就绪时，自动降级写入片内 /flash/logs（带严格容量上限，随时可用 k210_tool 拉取）
        if allow_flash_fallback and root.startswith("/sd") and flash_root:
            try:
                self._open_run_dir(os, flash_root, "FL", max_keep_runs=FLASH_MAX_RUNS)
                self.storage_mode = "FL"
                self.csv_max_bytes = FLASH_CSV_MAX_BYTES
                self.img_max_count = FLASH_IMG_MAX_COUNT
                self.img_quality = FLASH_IMG_QUALITY
                print("# LOG_FALLBACK_FLASH dir=%s max_csv=%dB max_jpg=%d" % (
                    self.run_dir, self.csv_max_bytes, self.img_max_count))
                return
            except Exception as err:
                print("# FLASH_LOG_ERR", err)

        self.active = False
        self.storage_mode = "OFF"
        self.run_tag = "OFF"

    def write_meta(self, geom, free_kb):
        if not self.active:
            return
        try:
            f = open(self.run_dir + "/meta.txt", "w")
            f.write("STORAGE=%s SD_DIAG=%s DIR=%s\n" % (self.storage_mode, self.sd_diag, self.run_dir))
            f.write("CAM_X=%.3f CAM_H=%.3f PITCH=%.1f HFOV=%.1f MAX_LA=%.2f\n" % (
                CAM_X_M, CAM_H_M, CAM_PITCH_DEG, CAM_HFOV_DEG, MAX_LOOKAHEAD_M))
            f.write("V_MAX=%.2f V_MIN=%.2f A_LAT=%.2f A_BRK=%.2f BLIND=%dms DRY=%s\n" % (
                V_STRAIGHT_MAX, V_CORNER_MIN, A_LAT_MAX, A_BRAKE_PLAN, BLIND_MAP_CURVE_MS, str(DRY_RUN_NO_CHASSIS)))
            f.write("PROFILE=P45-R2 K_FF=%.2f K_PP=%.2f K_PSI=%.2f K_Y=%.2f LD=%.2f..%.2f DIFF=%s REC=%.2f\n" % (
                K_FF, K_PP, K_ST_PSI, K_ST_Y, LD_MIN_M, LD_MAX_M, str(ENABLE_PROACTIVE_DIFF), RECOVER_DIFF_SPEED))
            f.write("EDGE=%s EDGE_V=%.2f ASSIST_V=%.2f PULSE_MS=%d RELOCK=%d SWEEP=%.0f/%.0f\n" % (
                str(EDGE_ASSIST), EDGE_SPEED, DIFF_ASSIST_SPEED, EDGE_PULSE_MS,
                RECOVER_RELOCK_FRAMES, RECOVER_SWEEP_PRIMARY_DEG, RECOVER_SWEEP_REVERSE_DEG))
            f.write("MIN_GX=%.3f TOP_Y=%d MEM_KB=%d\n" % (geom.min_ground_x, geom.ground_top_y, free_kb))
            f.write("H_BANDS=%r\n" % (geom.h_bands,))
            f.write("V_BANDS=%r\n" % (geom.v_bands,))
            f.close()
        except Exception as err:
            print("# SD_META_ERR", err)

    def log_frame(self, now_ms, dt_ms, img, geom, vframe, ctrl, cmd):
        if not self.active:
            return
        if self.t0_ms is None:
            self.t0_ms = now_ms
        t_rel = max(0, time.ticks_diff(now_ms, self.t0_ms))
        q = ctrl.last_query

        if vframe.obs_px:
            nu, nv = vframe.obs_px[0][0], vframe.obs_px[0][1]
            fu, fv = vframe.obs_px[-1][0], vframe.obs_px[-1][1]
            nx, ny = vframe.obs_pts[0][0], vframe.obs_pts[0][1]
            fx, fy = vframe.obs_pts[-1][0], vframe.obs_pts[-1][1]
        else:
            nu = nv = fu = fv = -1
            nx = ny = fx = fy = 0.0

        line = (
            "%d,%d,%d,%d,%s,%d,%d,%d,%d,%d,%d,"
            "%.3f,%+.3f,%d,%+.4f,%+.1f,%+.2f,%+.2f,%+.2f,%.2f,"
            "%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%.3f,%+.3f,%.3f,%+.3f,%s,%d,%d\n"
            % (
                vframe.frame_id, t_rel, dt_ms, vframe.process_ms, ctrl.status, int(vframe.valid),
                len(vframe.raw_px), len(vframe.obs_pts), len(ctrl.slam.map_pts),
                ctrl.vision_exit_dir, ctrl.recover_phase,
                cmd.speed, cmd.steer, cmd.mode, q.e_y, math.degrees(q.e_psi),
                q.kappa_now, q.kappa_ff, q.kappa_peak_signed, q.d_peak,
                vframe.bg_l_avg, vframe.thr_avg, vframe.glare_bands, vframe.h_mask, vframe.v_cnt,
                nu, nv, fu, fv, nx, ny, fx, fy,
                ctrl.guard, ctrl.edge_dir, ctrl.recover_dir if ctrl.lost_start_ms is not None else 0,
            )
        )
        if self.csv_max_bytes == 0 or (self.csv_bytes + len(line) <= self.csv_max_bytes):
            self.buf.append(line)

        # 事件触发或定时保存带视觉调试标注的 JPG 截图（零额外显存占用！）
        should_snap = False
        if SD_SAVE_IMAGES and (img is not None) and (self.img_count < self.img_max_count):
            since_img = time.ticks_diff(now_ms, self.last_img_ms)
            st_chg = (ctrl.status != self.prev_status)
            is_event = st_chg and (ctrl.status in (
                "MAP_NAV", "EDGE_L", "EDGE_R", "DIFF_L", "DIFF_R", "MDIFF_L", "MDIFF_R",
                "REC_L", "REC_R", "REV_L", "REV_R",
                "KT_FWD_L", "KT_FWD_R", "KT_REV_L", "KT_REV_R", "LOST_STOP",
            ))
            if (not self.saved_start) and (vframe.valid or vframe.frame_id >= 10):
                should_snap = True
                self.saved_start = True
            elif (is_event or ctrl.guard in ("JUMP", "RESEED", "OPPOSITE", "CORNER")) and since_img >= SD_IMG_COOLDOWN_MS:
                should_snap = True
            elif (abs(q.kappa_peak_abs) >= 2.6 or abs(q.e_psi) >= 0.35) and since_img >= SD_IMG_COOLDOWN_MS:
                should_snap = True
            elif self.storage_mode == "SD" and since_img >= SD_IMG_PERIOD_MS:
                should_snap = True
        self.prev_status = ctrl.status

        if should_snap:
            self._save_annotated_jpg(img, geom, vframe, ctrl, cmd, now_ms)
            self.flush()
        elif len(self.buf) >= SD_CSV_FLUSH_EVERY:
            self.flush()

    def _save_annotated_jpg(self, img, geom, vframe, ctrl, cmd, now_ms):
        try:
            # 1. 画所有扫描带框（命中=暗绿，未命中=暗灰，侧带=暗蓝）
            for i, roi in enumerate(geom.h_bands):
                col = (0, 150, 0) if (vframe.h_mask & (1 << i)) else (80, 80, 80)
                img.draw_rectangle(roi, color=col, thickness=1)
            for vroi in geom.v_bands:
                img.draw_rectangle(vroi, color=(60, 80, 150), thickness=1)
            # 2. 画所有原始候选色块中心（黄点：立刻区分是“没检出”还是“被链生长过滤”）
            for u, v in vframe.raw_px:
                img.draw_circle(u, v, 2, color=(255, 220, 0), thickness=1)
            # 3. 画 SLAM 局部地图反投影（青线）
            prev_uv = None
            for mx, my, _ in ctrl.slam.map_pts:
                uv = geom.ground_to_pixel(mx, my)
                if uv is not None:
                    u, v = int(uv[0] + 0.5), int(uv[1] + 0.5)
                    if 0 <= u < IMG_W and 0 <= v < IMG_H:
                        if prev_uv is not None:
                            img.draw_line(prev_uv[0], prev_uv[1], u, v, color=(0, 230, 255), thickness=2)
                        prev_uv = (u, v)
                    else:
                        prev_uv = None
                else:
                    prev_uv = None
            # 4. 画选中链点（绿/橙大圆）与 Pure Pursuit 目标（红十字）
            for u, v, is_side in vframe.obs_px:
                img.draw_circle(u, v, 4, color=(255, 140, 0) if is_side else (0, 255, 0), thickness=2)
            q = ctrl.last_query
            if q.valid:
                tuv = geom.ground_to_pixel(q.lookahead_xy[0], q.lookahead_xy[1])
                if tuv is not None:
                    tu, tv = int(tuv[0] + 0.5), int(tuv[1] + 0.5)
                    if 0 <= tu < IMG_W and 0 <= tv < IMG_H:
                        img.draw_cross(tu, tv, color=(255, 40, 40), size=8, thickness=2)
            # 5. 顶部遥测标签
            img.draw_string(2, 2, "F%04d %s V=%.2f Z=%+.2f M=%d" % (
                vframe.frame_id, ctrl.status, cmd.speed, cmd.steer, cmd.mode), color=(255, 50, 50), scale=1)
            img.draw_string(2, 16, "RAW=%d OBS=%d MAP=%d BG=%.0f THR=%.0f K=%+.1f" % (
                len(vframe.raw_px), len(vframe.obs_pts), len(ctrl.slam.map_pts),
                vframe.bg_l_avg, vframe.thr_avg, q.kappa_now), color=(255, 220, 40), scale=1)

            path = "%s/f_%05d_%s.jpg" % (self.run_dir, vframe.frame_id, ctrl.status)
            try:
                img.save(path, quality=self.img_quality)
            except TypeError:
                img.save(path)
            self.img_count += 1
            self.last_img_ms = now_ms
        except Exception as err:
            print("# SD_IMG_ERR", err)

    def flush(self):
        if (not self.active) or (self.csv_file is None) or (not self.buf):
            return
        try:
            payload = "".join(self.buf)
            self.csv_file.write(payload)
            self.csv_file.flush()
            self.csv_bytes += len(payload)
            self.buf = []
        except Exception as err:
            print("# SD_WRITE_ERR", err)
            self.active = False

    def close(self):
        self.flush()
        if self.csv_file is not None:
            try:
                self.csv_file.close()
            except Exception:
                pass
            self.csv_file = None


# ==================== 零显存纯文字 LCD 遥测（不传图像、不建显存缓冲） ====================
def draw_text_lcd(lcd_mod, vframe, ctrl, cmd, dt_ms, free_kb, sd_tag="OFF", sd_imgs=0):
    q = ctrl.last_query
    c_blk = getattr(lcd_mod, "BLACK", 0)
    c_wht = getattr(lcd_mod, "WHITE", 0xFFFF)
    c_grn = getattr(lcd_mod, "GREEN", c_wht)
    c_red = getattr(lcd_mod, "RED", c_wht)
    c_cyn = getattr(lcd_mod, "CYAN", c_wht)
    c_yel = getattr(lcd_mod, "YELLOW", c_wht)
    mtag = "DRY" if ctrl.dry_run else "TX"
    lk = "LOCK:YES" if vframe.valid else "LOCK:NO "
    cl = c_grn if vframe.valid else c_red
    mn = ("NORM", "DIFF_R", "DIFF_L")[cmd.mode] if 0 <= cmd.mode <= 2 else "?"
    ed = "L" if ctrl.vision_exit_dir > 0 else ("R" if ctrl.vision_exit_dir < 0 else "-")
    rows = (
        ("FINAL [%s] %-7s %-7s" % (mtag, ctrl.status, sd_tag), c_cyn),
        ("%s RAW:%-2d OBS:%-2d M:%-2d" % (lk, len(vframe.raw_px), len(vframe.obs_pts), len(ctrl.slam.map_pts)), cl),
        ("EY:%+.3fm PSI:%+5.1fd E:%s" % (q.e_y, math.degrees(q.e_psi), ed), c_wht),
        ("K:%+5.2f PK:%+5.2f @%.2fm " % (q.kappa_now, q.kappa_peak_signed, q.d_peak), c_yel),
        ("SPD:%.2fm/s STR:%+.3fr  " % (cmd.speed, cmd.steer), c_grn),
        ("MODE:%-6s FF:%+.2f BG:%2.0f" % (mn, ctrl.last_ff, vframe.bg_l_avg), c_wht),
        ("PP:%+.2f ST:%+.2f JPG:%-2d  " % (ctrl.last_pp, ctrl.last_st, sd_imgs), c_wht),
        ("DT:%3dms P:%3dms MEM:%3dK" % (dt_ms, vframe.process_ms, free_kb), c_cyn),
    )
    y = 14
    for txt, col in rows:
        lcd_mod.draw_string(8, y, txt, col, c_blk)
        y += 26


def init_camera_safe():
    import sensor
    try:
        sensor.reset(freq=24000000, dual_buff=1)
    except Exception:
        sensor.reset(freq=24000000, dual_buff=0)
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=900)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    sensor.set_auto_exposure(True)
    sensor.skip_frames(time=120)


def main():
    import gc
    import sensor

    lcd_mod = None
    if ENABLE_TEXT_LCD:
        try:
            import lcd
            lcd.init()
            c_blk = getattr(lcd, "BLACK", 0)
            c_wht = getattr(lcd, "WHITE", 0xFFFF)
            lcd.clear(c_blk)
            if hasattr(lcd, "draw_string"):
                lcd_mod = lcd
                lcd.draw_string(8, 20, "FINAL APEX [TEXT LCD]", getattr(lcd, "CYAN", c_wht), c_blk)
                lcd.draw_string(8, 50, "INIT CAM, UART & SD...", getattr(lcd, "YELLOW", c_wht), c_blk)
        except Exception:
            lcd_mod = None

    port = None
    if not DRY_RUN_NO_CHASSIS:
        from fpioa_manager import fm
        from machine import UART
        fm.register(8, fm.fpioa.UART2_RX, force=True)
        fm.register(6, fm.fpioa.UART2_TX, force=True)
        port = UART(UART.UART2, 115200, 8, 0, 0, timeout=1000, read_buf_len=256)

    gc.collect()
    ctrl = ApexRaceController(port=port, dry_run=DRY_RUN_NO_CHASSIS)
    sd_log = SDCardFlightLogger(SD_LOG_ROOT) if ENABLE_SD_LOG else None
    try:
        ctrl.safe_stop(3)
        init_camera_safe()
        gc.collect()
        geom = CameraGeometry()
        vision = CurveVisionEngine(geom)
        period_ms = max(1, int(1000.0 / VISION_FPS + 0.5))
        last_ms = None
        frame_id = 0
        if lcd_mod is not None:
            lcd_mod.clear(getattr(lcd_mod, "BLACK", 0))
        fkb = gc.mem_free() // 1024 if hasattr(gc, "mem_free") else 0
        if sd_log is not None:
            sd_log.write_meta(geom, fkb)
        sd_tag = sd_log.run_tag if (sd_log is not None and sd_log.active) else "OFF"
        print("# FINAL_READY P45-R2 VMAX=%.2f BANDS=%d MEM=%dKB SD=%s DRY=%s" % (
            V_STRAIGHT_MAX, len(geom.h_bands), fkb, sd_tag, str(DRY_RUN_NO_CHASSIS)))

        while True:
            now = time.ticks_ms()
            if last_ms is not None:
                rem = period_ms - time.ticks_diff(now, last_ms)
                if rem > 0:
                    time.sleep_ms(rem)
            now = time.ticks_ms()
            dt_ms = time.ticks_diff(now, last_ms) if last_ms is not None else period_ms
            last_ms = now
            try:
                img = sensor.snapshot()
                if img is None:
                    raise OSError("empty snapshot")
                vframe = vision.process(img, frame_id, ctrl.slam.map_pts)
                cmd = ctrl.update(vframe, dt_ms, now)
            except Exception as err:
                raise_if_user_stop(err)
                print("# ERR", err)
                ctrl.fault_stop()
                time.sleep_ms(20)
                frame_id += 1
                continue

            if sd_log is not None and sd_log.active:
                sd_log.log_frame(now, dt_ms, img, geom, vframe, ctrl, cmd)

            if frame_id % PRINT_INTERVAL == 0:
                q = ctrl.last_query
                print("%d,%s,%.2f,%+.2f,%d,%+.3f,%+.1f,%+.2f,%d,%d,%d,%d" % (
                    frame_id, ctrl.status, cmd.speed, cmd.steer, cmd.mode,
                    q.e_y, math.degrees(q.e_psi), q.kappa_now,
                    len(vframe.obs_pts), len(ctrl.slam.map_pts), dt_ms, vframe.process_ms,
                ))
            if (lcd_mod is not None) and (frame_id % LCD_INTERVAL == 0):
                try:
                    draw_text_lcd(
                        lcd_mod, vframe, ctrl, cmd, dt_ms,
                        gc.mem_free() // 1024 if hasattr(gc, "mem_free") else 0,
                        sd_log.run_tag if (sd_log is not None and sd_log.active) else "OFF",
                        sd_log.img_count if sd_log is not None else 0,
                    )
                except Exception as err:
                    raise_if_user_stop(err)
            if frame_id % GC_INTERVAL == 0:
                gc.collect()
            frame_id += 1
    except KeyboardInterrupt:
        print("# USER_STOP")
    finally:
        try:
            if sd_log is not None:
                sd_log.close()
        finally:
            try:
                ctrl.safe_stop(15)
            finally:
                if port is not None:
                    port.deinit()


if __name__ == "__main__":
    main()
