"""K210 抗反光高稳定黑线识别（直道 + 弯道两段折线跟踪）
算法流水线：
  1. 3行垂直平滑 + 水平归一化差比和 (DRS) 边缘配对（免疫瓷砖反光圈与光照不均）
  2. 两段式空间 RANSAC 拟合：
     - 近端 5 行 (y=222~150) 独立拟合，锁死近处黑线
     - 远端 5 行 (y=132~60) 以近端顶部为锚点衔接拟合，自然贴合弧形弯/S弯/急弯
  3. 弯道自适应 α-β 卡尔曼滤波 + 跳变门控（直道强防抖，转弯自动提速不滞后）
"""
import gc
import lcd
import math
import sensor
import utime

# ======================== 核心参数区 ========================
IMG_W = 320
IMG_H = 240
CENTER_X = IMG_W // 2

NEAR_ROWS = (222, 204, 186, 168, 150)  # 近端 5 行
FAR_ROWS = (132, 114, 96, 78, 60)      # 远端 5 行
Y_NEAR_REF = 186.0
Y_JOIN = 141.0
Y_FAR_REF = 96.0

# 差比和边缘算子参数
DRS_STEP = 2
DRS_GAP = 5
DRS_EDGE_TH = 18

# 黑线宽度范围（320x240）
LINE_MIN_W = 10
LINE_MAX_W = 88
CROSS_MIN_W = 135

# 空间 RANSAC 参数
RANSAC_INLIER_PX = 12
MIN_NEAR_INLIERS = 2    # 近端 5 行至少 2 行共线
MIN_FAR_INLIERS = 2     # 远端 5 行至少 2 行共线
JOIN_MAX_GAP_PX = 42    # 远端与近端在衔接处允许的最大水平偏差

# 时间域自适应滤波与门控
GATE_BASE_PX = 42       # 直道门控半径
GATE_CURVE_PX = 68      # 弯道门控半径
LOST_HOLD_FRAMES = 4    # 连续丢帧保持数（抗瞬时闪动）
KF_ALPHA_STR = 0.42     # 直道平滑权重（强防抖）
KF_ALPHA_CURVE = 0.72   # 弯道响应权重（快速跟手）
KF_BETA = 0.14

CAMERA_VFLIP = False
CAMERA_HMIRROR = False
# ============================================================


def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def scan_row_candidates(img, y, x_min, x_max):
    """单行 3x1 垂直均值 + 水平差比和边缘配对，每行最多返回 3 个最强候选。"""
    get_px = img.get_pixel
    gap = DRS_GAP
    step = DRS_STEP
    th = DRS_EDGE_TH
    ym = y - 1
    yp = y + 1

    x_start = max(gap + 2, x_min)
    x_end = min(IMG_W - gap - 2, x_max)

    candidates = []
    is_cross = False

    in_dark = False
    best_fall_x = -1
    best_fall_val = 0
    best_rise_x = -1
    best_rise_val = 0

    for x in range(x_start, x_end, step):
        lx_s = x - gap
        rx_s = x + gap
        lv = (get_px(lx_s, ym) + get_px(lx_s, y) + get_px(lx_s, yp)) // 3
        rv = (get_px(rx_s, ym) + get_px(rx_s, y) + get_px(rx_s, yp)) // 3
        drs = ((lv - rv) * 100) // (lv + rv + 1)

        if not in_dark:
            if drs >= th:
                in_dark = True
                best_fall_x = x
                best_fall_val = drs
                best_rise_x = -1
                best_rise_val = 0
        else:
            if drs > best_fall_val and best_rise_x == -1:
                best_fall_x = x
                best_fall_val = drs
            elif drs <= -th:
                if drs < best_rise_val:
                    best_rise_x = x
                    best_rise_val = drs
            elif best_rise_x != -1 and drs > -(th // 2):
                w = best_rise_x - best_fall_x
                if w >= CROSS_MIN_W:
                    is_cross = True
                elif LINE_MIN_W <= w <= LINE_MAX_W:
                    cx = (best_fall_x + best_rise_x) >> 1
                    mid_g = get_px(cx, y)
                    out_l = get_px(best_fall_x - gap, y)
                    out_r = get_px(best_rise_x + gap, y)
                    side_avg = (out_l + out_r) >> 1
                    if side_avg > mid_g + 12 and ((side_avg - mid_g) * 100) // (side_avg + mid_g + 1) >= (th - 2):
                        candidates.append((cx, best_fall_x, best_rise_x, best_fall_val - best_rise_val))
                in_dark = False
                best_fall_x = -1
                best_rise_x = -1
            elif (x - best_fall_x) > CROSS_MIN_W + 40:
                in_dark = False
                best_fall_x = -1
                best_rise_x = -1

    if len(candidates) > 3:
        candidates.sort(key=lambda item: -item[3])
        candidates = candidates[:3]
    return candidates, is_cross


def fit_segment_ransac(pts, y_ref, min_inliers, anchor_x, anchor_y, max_anchor_gap, pred_x, pred_k, gate_px):
    """对单段（5行）执行轻量 RANSAC 直线拟合 + 最小二乘精修。
    模型: x = k * (y - y_ref) + b
    """
    n = len(pts)
    if n < min_inliers:
        return None, None, None

    best_score = -1e9
    best_inliers = None

    for i in range(n):
        x1, y1 = pts[i][0], pts[i][1]
        for j in range(i + 1, n):
            x2, y2 = pts[j][0], pts[j][1]
            dy = y2 - y1
            if abs(dy) < 16:
                continue
            k = (x2 - x1) / float(dy)
            # 远端急弯允许更大倾角（最大约 74°）
            if k > 3.5 or k < -3.5:
                continue
            b = x1 + k * (y_ref - y1)

            # 衔接约束（远端段必须从近端顶部平滑延展出去）
            if anchor_x is not None:
                x_at_anchor = k * (anchor_y - y_ref) + b
                if abs(x_at_anchor - anchor_x) > max_anchor_gap:
                    continue

            # 时间门控约束
            if pred_x is not None and abs(b - pred_x) > gate_px:
                continue

            used_rows = {}
            for p in pts:
                px, py = p[0], p[1]
                err = abs(px - (k * (py - y_ref) + b))
                if err <= RANSAC_INLIER_PX:
                    if py not in used_rows or err < used_rows[py][0]:
                        used_rows[py] = (err, p)

            cnt = len(used_rows)
            if cnt < min_inliers:
                continue

            err_sum = 0.0
            inliers = []
            for py in used_rows:
                err_sum += used_rows[py][0]
                inliers.append(used_rows[py][1])

            score = cnt * 28.0 - (err_sum / cnt) * 1.5
            if anchor_x is not None:
                x_at_anchor = k * (anchor_y - y_ref) + b
                score -= abs(x_at_anchor - anchor_x) * 0.65
            if pred_x is not None:
                score -= abs(b - pred_x) * 0.45
                score -= abs(k - pred_k) * 8.0
            else:
                score -= abs(b - CENTER_X) * 0.06

            if score > best_score:
                best_score = score
                best_inliers = inliers

    if best_inliers is None:
        return None, None, None

    # 最小二乘重拟合
    m = len(best_inliers)
    su = sx = suu = sux = 0.0
    for p in best_inliers:
        u = p[1] - y_ref
        x = float(p[0])
        su += u
        sx += x
        suu += u * u
        sux += u * x

    denom = m * suu - su * su
    if abs(denom) < 1e-5:
        k_fit = 0.0
        b_fit = sx / m
    else:
        k_fit = (m * sux - su * sx) / denom
        b_fit = (sx - k_fit * su) / m

    best_inliers.sort(key=lambda item: -item[1])
    return best_inliers, b_fit, k_fit


class CurveLineTracker:
    """两段折线跟踪器：直道防抖 + 弯道紧贴黑线弧度。"""

    def __init__(self):
        self.locked = False
        self.near_x = float(CENTER_X)
        self.near_vx = 0.0
        self.near_k = 0.0

        self.far_valid = False
        self.far_x = float(CENTER_X)
        self.far_k = 0.0

        self.miss_frames = 0

    def update(self, img):
        near_pts = []
        far_pts = []
        cross_hits = 0

        # 根据当前弯曲程度动态选择门控与扫描窗口
        bend_prev = abs(self.far_k - self.near_k) if self.far_valid else abs(self.near_k)
        is_curving = (bend_prev > 0.35) or (abs(self.near_k) > 0.35) or (abs(self.near_vx) > 6.0)
        gate_px = GATE_CURVE_PX if is_curving else GATE_BASE_PX
        scan_half = 105 if is_curving else 78

        pred_near_x = clamp(self.near_x + self.near_vx, 0.0, float(IMG_W - 1)) if self.locked else None

        # 1) 扫描近端 5 行
        for y in NEAR_ROWS:
            if self.locked and pred_near_x is not None:
                est = int(self.near_k * (y - Y_NEAR_REF) + pred_near_x)
                cands, is_c = scan_row_candidates(img, y, est - scan_half, est + scan_half)
            else:
                cands, is_c = scan_row_candidates(img, y, 0, IMG_W)
            if is_c:
                cross_hits += 1
            for (cx, lx, rx, st) in cands:
                near_pts.append((cx, y, lx, rx, st))

        # 拟合近端段
        near_inliers, nb, nk = fit_segment_ransac(
            near_pts, Y_NEAR_REF, MIN_NEAR_INLIERS,
            None, Y_JOIN, 0,
            pred_near_x, self.near_k, gate_px,
        )

        # 2) 以近端顶部为锚点扫描并拟合远端 5 行（弯道核心！）
        join_x = None
        if near_inliers is not None:
            join_x = clamp(nk * (Y_JOIN - Y_NEAR_REF) + nb, 0.0, float(IMG_W - 1))
        elif self.locked:
            join_x = clamp(self.near_k * (Y_JOIN - Y_NEAR_REF) + pred_near_x, 0.0, float(IMG_W - 1))

        for y in FAR_ROWS:
            if join_x is not None:
                # 远端扫描窗口放得更宽，确保大弯道/急弯能扫到
                est_f = int((self.far_k if self.far_valid else self.near_k) * (y - Y_JOIN) + join_x)
                cands, is_c = scan_row_candidates(img, y, est_f - 125, est_f + 125)
            else:
                cands, is_c = scan_row_candidates(img, y, 0, IMG_W)
            if is_c:
                cross_hits += 1
            for (cx, lx, rx, st) in cands:
                far_pts.append((cx, y, lx, rx, st))

        far_inliers, fb, fk = fit_segment_ransac(
            far_pts, Y_FAR_REF, MIN_FAR_INLIERS,
            join_x, Y_JOIN, JOIN_MAX_GAP_PX,
            None, self.far_k, 160,
        )

        # 如果近端暂时丢失但远端清晰可见，用远端反推近端位置防止弯道丢线
        if near_inliers is None and far_inliers is not None:
            nb = clamp(fk * (Y_NEAR_REF - Y_FAR_REF) + fb, 0.0, float(IMG_W - 1))
            nk = fk

        total_inliers = (near_inliers or []) + (far_inliers or [])

        if len(total_inliers) >= 3 and nb is not None:
            # 计算本帧弯曲度，动态调整平滑权重（直道稳、弯道快）
            cur_bend = abs((fk if far_inliers else nk) - nk)
            alpha = KF_ALPHA_CURVE if (cur_bend > 0.30 or abs(nk) > 0.35) else KF_ALPHA_STR

            if not self.locked:
                self.near_x = nb
                self.near_vx = 0.0
                self.near_k = nk
                self.locked = True
            else:
                res_x = clamp(nb - pred_near_x, -gate_px, gate_px)
                self.near_x = clamp(pred_near_x + alpha * res_x, 0.0, float(IMG_W - 1))
                self.near_vx = clamp(self.near_vx * 0.65 + KF_BETA * res_x, -26.0, 26.0)
                self.near_k = (1.0 - alpha) * self.near_k + alpha * nk

            if far_inliers is not None:
                if not self.far_valid:
                    self.far_x = fb
                    self.far_k = fk
                    self.far_valid = True
                else:
                    self.far_x = (1.0 - alpha) * self.far_x + alpha * fb
                    self.far_k = (1.0 - alpha) * self.far_k + alpha * fk
            else:
                self.far_valid = False

            self.miss_frames = 0
            near_err = (self.near_x - CENTER_X) / float(CENTER_X)
            far_err = ((self.far_x - CENTER_X) / float(CENTER_X)) if self.far_valid else near_err
            curve = far_err - near_err

            if cross_hits >= 2:
                state = "CROSS"
            elif abs(curve) > 0.16 or abs(self.near_k) > 0.45:
                state = "CURV_R" if (curve > 0 or self.near_k < -0.45) else "CURV_L"
            else:
                state = "TRACK"

            return {
                "state": state,
                "near_err": near_err,
                "far_err": far_err,
                "curve": curve,
                "near_x": self.near_x,
                "near_k": self.near_k,
                "far_valid": self.far_valid,
                "far_x": self.far_x,
                "far_k": self.far_k,
                "inliers": total_inliers,
                "raw_cnt": len(near_pts) + len(far_pts),
            }

        # 未命中：保持期内防瞬时闪动
        self.miss_frames += 1
        self.near_vx *= 0.5
        if self.locked and self.miss_frames <= LOST_HOLD_FRAMES:
            self.near_x = clamp(self.near_x + self.near_vx, 0.0, float(IMG_W - 1))
            state = "CROSS" if cross_hits >= 2 else "HOLD"
        else:
            self.locked = False
            self.far_valid = False
            self.near_vx = 0.0
            state = "CROSS" if cross_hits >= 2 else "LOST"

        near_err = (self.near_x - CENTER_X) / float(CENTER_X)
        return {
            "state": state,
            "near_err": near_err,
            "far_err": near_err,
            "curve": 0.0,
            "near_x": self.near_x if self.locked else None,
            "near_k": self.near_k,
            "far_valid": False,
            "far_x": None,
            "far_k": 0.0,
            "inliers": [],
            "raw_cnt": len(near_pts) + len(far_pts),
        }


def draw_debug_overlay(img, res, fps, algo_ms):
    img.draw_line(CENTER_X, 45, CENTER_X, IMG_H - 1, color=160, thickness=1)

    # 画出每条命中行的黑线区间横杠
    for (cx, y, lx, rx, _) in res["inliers"]:
        img.draw_line(lx, y, rx, y, color=255, thickness=2)

    # 画出两段自然衔接的折线（直道呈直线，弯道呈折弯贴合黑线）
    if res["near_x"] is not None:
        nb = res["near_x"]
        nk = res["near_k"]
        x_bot = int(clamp(nk * (230.0 - Y_NEAR_REF) + nb, 0, IMG_W - 1))
        x_join = int(clamp(nk * (Y_JOIN - Y_NEAR_REF) + nb, 0, IMG_W - 1))
        img.draw_line(x_bot, 230, x_join, int(Y_JOIN), color=255, thickness=3)
        img.draw_circle(int(nb), int(Y_NEAR_REF), 6, color=255, thickness=2)

        if res["far_valid"] and res["far_x"] is not None:
            fb = res["far_x"]
            fk = res["far_k"]
            x_top = int(clamp(fk * (55.0 - Y_FAR_REF) + fb, 0, IMG_W - 1))
            img.draw_line(x_join, int(Y_JOIN), x_top, 55, color=255, thickness=3)
            img.draw_circle(int(fb), int(Y_FAR_REF), 5, color=255, thickness=1)
        else:
            x_top = int(clamp(nk * (55.0 - Y_NEAR_REF) + nb, 0, IMG_W - 1))
            img.draw_line(x_join, int(Y_JOIN), x_top, 55, color=200, thickness=2)

    header = "%s N:%+.2f F:%+.2f %dms" % (
        res["state"][:6],
        res["near_err"],
        res["far_err"],
        algo_ms,
    )
    img.draw_string(4, 4, header, color=255, scale=2)


def main():
    lcd.init()
    sensor.reset()
    sensor.set_pixformat(sensor.GRAYSCALE)
    sensor.set_framesize(sensor.QVGA)
    sensor.set_vflip(CAMERA_VFLIP)
    sensor.set_hmirror(CAMERA_HMIRROR)
    sensor.skip_frames(time=500)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)

    tracker = CurveLineTracker()
    clock = utime.clock()
    last_log = utime.ticks_ms()
    frame_cnt = 0

    print("[K210] 2-Segment Curve DRS+RANSAC+Kalman tracker started (320x240)")

    while True:
        clock.tick()
        img = sensor.snapshot()

        t0 = utime.ticks_ms()
        res = tracker.update(img)
        algo_ms = utime.ticks_diff(utime.ticks_ms(), t0)

        fps = clock.fps()
        draw_debug_overlay(img, res, fps, algo_ms)
        lcd.display(img)

        frame_cnt += 1
        now = utime.ticks_ms()
        if utime.ticks_diff(now, last_log) >= 250:
            print(
                "[LINE] %-6s near=%+.2f far=%+.2f curv=%+.2f inl=%2d/%-2d algo=%2dms fps=%.1f"
                % (
                    res["state"],
                    res["near_err"],
                    res["far_err"],
                    res["curve"],
                    len(res["inliers"]),
                    res["raw_cnt"],
                    algo_ms,
                    fps,
                )
            )
            last_log = now
            if frame_cnt % 60 == 0:
                gc.collect()


if __name__ == "__main__":
    main()
