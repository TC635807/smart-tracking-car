# -*- coding: utf-8 -*-
"""K210 Final Task: 高速急弯视觉巡线与轻量级局部 SLAM 导航系统 (V1.0)

核心设计目标：
  1. 以最高安全速度攻克最急弯道（含 R=16~20cm 180° 发卡弯、90° 直角弯与连续 S 弯）。
  2. 彻底摒弃“单点像素偏移 PID”：
     - 3D 针孔稀疏逆透视投影 (Sparse IPM)：专为近似垂直放置（约 80° 竖直、前视 <= 70cm）
       的强透视摄像头设计，将赛道点精准映射至车体后轴地面坐标系 (x_m, y_m)。
     - 全视野急弯骨架追踪：9 条按真实地面距离等距分布的水平扫描带 + 左右边缘垂直扫描带，
       支持横向大拐角分段采样，且通过地面弧长链式生长避免 180° 发卡弯跳到回程线。
     - 轻量级局部滚动地图与位姿估计 (Mini-SLAM)：结合 STM32 闭环阿克曼/差速运动学预测
       （含舵机 180°/s 限速与电机 2.62 m/s² 加减速建模）+ 2D Scan-to-Map 残差修正，
       消除摄像头车头前方 ~20cm 盲区，持续给出车头相对轨道的真实横向/航向误差与曲率。
     - 物理极速控制：曲率延迟前馈 + Pure Pursuit/Stanley 复合横向控制 + 制动距离前瞻速度规划
       + 超限弯道主动后轮差速辅助 (MODE_LEFT/MODE_RIGHT)。
     - 零延迟地图引导回线：丢线后按局部地图几何立刻定向差速寻线，按累计转角闭环扫线。

兼容硬件与协议：
  - K210 (CanMV / MaixPy, GC2145 RGB565 QVGA 320x240)
  - STM32F103RCT6 WHEELTEC R1 AKM (L=0.144m, B=0.124m, max_steer=34deg)
  - UART2 (IO6=TX, IO8=RX, 115200-8-N-1) 11 字节任务三二进制帧
"""

import math
import time

# ==================== 一、安全开关与核心标定参数 ====================
# False = 实车运行模式（通过 IO6/UART2_TX 下发 11 字节协议帧给 STM32）
# True  = 仅视觉+SLAM+LCD 调试模式（绝不驱动底盘）
DRY_RUN_NO_CHASSIS = False

# --- 1. 摄像头安装几何标定（80° 近似竖直安装、前轮前视 <= 70cm）---
# 若实车画面里地面最远/最近距离有偏差，只需微调 CAM_H_M 和 CAM_PITCH_DEG：
#   - 摄像头板与地面夹角 80° => 光轴向下俯角 CAM_PITCH_DEG ≈ 10° ~ 16°
#   - CAM_PITCH_DEG 调大：视野更偏近、盲区更小；调小：看得更远、盲区更大
CAM_X_M = 0.145          # 镜头相对后轴中心的前向距离 (m)，约在前轴上方
CAM_H_M = 0.145          # 镜头中心离地高度 (m)
CAM_PITCH_DEG = 13.0     # 光轴相对水平面的向下俯角 (度，对应板面约 77°~80° 竖直放置)
CAM_HFOV_DEG = 60.0      # GC2145 QVGA 水平视场角 (度)
MAX_LOOKAHEAD_M = 0.72   # 有效前视识别距离上限 (m，前轮前方 70cm 以内)
TAPE_WIDTH_M = 0.020     # 黑色电工胶带宽度 (m，约 2cm)
IMAGE_RIGHT_IS_CAR_RIGHT = True  # 画面右侧即车体右侧；若镜头镜像改 False

# --- 2. 车体物理参数（与电控 chassis.h / bsp_encoder.h / task2.h 严格一致）---
WHEELBASE_M = 0.144      # 轴距 L (m)
TRACK_M = 0.124          # 轮距 B (m)
MAX_SPEED = 0.70         # 协议速度上限 (m/s)
MAX_STEER = 0.590        # 前轮限幅 (rad，约 33.8° <= 协议 600 mrad)
SERVO_SLEW_RAD_S = 3.1416  # STM32 舵机限速 180°/s (rad/s)
MOTOR_RAMP_MPS2 = 2.62   # STM32 轮速斜坡 600 RPM/s (m/s^2)

# --- 3. 速度规划与弯道攻弯参数（已通过离线仿真调优）---
V_STRAIGHT_MAX = 0.66    # 直道极限巡航速度 (m/s，最高可调至 0.68)
V_CORNER_MIN = 0.23      # 正常阿克曼极急弯最低速度 (m/s)
A_LAT_MAX = 0.84         # 允许最大稳态向心加速度 (m/s^2，决定过弯速度；地滑可降到 0.70)
A_BRAKE_PLAN = 1.35      # 入弯前瞻制动减速度规划 (m/s^2，须小于 MOTOR_RAMP_MPS2=2.62)
START_LOCK_FRAMES = 2    # 静止发车前需连续锁线帧数

# --- 4. 横向控制（曲率前馈 + Pure Pursuit + Stanley 复合控制）---
FF_LAG_S = 0.24          # 舵机 + 视觉总相位延迟补偿时间 (s)
K_FF = 1.15              # 曲率前馈增益
K_PP = 0.56              # Pure Pursuit 权重
K_ST_PSI = 0.74          # Stanley 航向误差增益
K_ST_Y = 2.85            # Stanley 横向误差增益
ST_V_SOFT = 0.20         # Stanley 低速防发散软化速度 (m/s)
K_D_PSI = 0.040          # 航向误差微分阻尼
LD_MIN_M = 0.16          # Pure Pursuit 最小预瞄弧长 (m)
LD_MAX_M = 0.36          # Pure Pursuit 最大预瞄弧长 (m)
LD_BASE_M = 0.14         # Pure Pursuit 基础预瞄弧长 (m)
LD_KV = 0.34             # 速度对预瞄距离的增益 (s)
LD_KK = 0.024            # 曲率增大时自动收紧预瞄距离 (m^2)
MAX_STEER_STEP = 0.24    # 单帧下发转向最大步长 (rad，电控自身已有 180°/s 平滑)

# --- 5. 主动后轮差速过急弯（榨干 STM32 MODE_LEFT/MODE_RIGHT 能力）---
ENABLE_PROACTIVE_DIFF = True
DIFF_ENTER_KAPPA = 4.85  # 超过阿克曼物理极限 (4.69 m^-1, R<21cm) 且航向差较大时主动切差速
DIFF_ENTER_PSI_WITH_K = 0.48   # 配合超限曲率触发差速的航向角门槛 (rad，约 27.5°)
DIFF_ENTER_PSI_HARD = 0.86     # 极大航向角硬触发门槛 (rad，约 49°)
DIFF_EXIT_PSI = 0.26           # 退出差速切回全速直出的航向角门槛 (rad，约 15°)
DIFF_EXIT_KAPPA = 3.60         # 退出差速的曲率滞回门槛 (m^-1)
DIFF_ASSIST_SPEED = 0.27       # 主动差速甩头轮速 (m/s)
DIFF_YAW_EFF = 0.60            # 差速原地转向有效角速度效率（给 Mini-SLAM 预测用）
DIFF_FWD_CREEP = 0.08          # 差速时车体微弱前移系数

# --- 6. 地图引导极速盲区过弯与回线参数 ---
BLIND_MAP_CURVE_MS = 1250      # 已测绘急弯进入 80° 摄像头 ~20cm 盲区时，沿 SLAM 地图精准攻弯的最长时长 (ms)
BLIND_MAP_STRAIGHT_MS = 220    # 直道上突然丢线（可能是反光或受外力撞偏），最多盲走 220ms 即立刻差速寻线！
RECOVER_DIFF_SPEED = 0.24      # 真正丢线后差速寻线轮速 (m/s)
RECOVER_SWEEP_PRIMARY_DEG = 135.0   # 主方向最大扫角 (度)
RECOVER_SWEEP_REVERSE_DEG = 240.0   # 反向回扫最大扫角 (度)
RECOVER_TIMEOUT_MS = 3500      # 彻底丢线超时保护停车 (ms)
RECOVER_RELOCK_FRAMES = 1      # 回线重锁所需连续命中帧数（迅速无缝接回）

# --- 7. 视觉抗反光与帧率配置 ---
IMG_W = 320
IMG_H = 240
VISION_FPS = 25.0              # 目标控制循环频率 (Hz)
LCD_INTERVAL = 5               # 每 N 帧刷新一次 LCD（降低显示开销，提高控制帧率）
PRINT_INTERVAL = 5             # 每 N 帧打印一次精简遥测
GC_INTERVAL = 40               # 每 N 帧回收一次垃圾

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

# 协议模式常量
MODE_NORMAL = 0
MODE_RIGHT = 1
MODE_LEFT = 2


# ==================== 二、基础数学与控制命令工具 ====================
def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def raise_if_user_stop(error):
    if str(error).strip().lower() == "ide interrupt":
        raise KeyboardInterrupt()


class MotionCommand:
    __slots__ = ("speed", "steer", "mode")

    def __init__(self, speed=0.0, steer=0.0, mode=MODE_NORMAL):
        self.speed = float(clamp(speed, 0.0, MAX_SPEED))
        self.steer = float(clamp(steer, -MAX_STEER, MAX_STEER))
        self.mode = mode if mode in (MODE_NORMAL, MODE_RIGHT, MODE_LEFT) else MODE_NORMAL


def stop_command():
    return MotionCommand(0.0, 0.0, MODE_NORMAL)


def diff_command(direction, speed):
    if direction > 0:
        return MotionCommand(speed, MAX_STEER, MODE_LEFT)
    if direction < 0:
        return MotionCommand(speed, -MAX_STEER, MODE_RIGHT)
    return stop_command()


# ==================== 三、3D 针孔相机与稀疏 IPM 几何模块 ====================
class CameraGeometry:
    """将 320x240 图像坐标精确映射至后轴地面坐标系 (+x 前向, +y 向左, 单位 m)。"""

    def __init__(
        self,
        cam_x=CAM_X_M,
        cam_h=CAM_H_M,
        pitch_deg=CAM_PITCH_DEG,
        hfov_deg=CAM_HFOV_DEG,
        max_lookahead_m=MAX_LOOKAHEAD_M,
        tape_width_m=TAPE_WIDTH_M,
    ):
        self.w = IMG_W
        self.h = IMG_H
        self.cx = IMG_W * 0.5
        self.cy = IMG_H * 0.5
        self.cam_x = float(cam_x)
        self.cam_h = float(cam_h)
        self.pitch_rad = math.radians(pitch_deg)
        self.cos_p = math.cos(self.pitch_rad)
        self.sin_p = math.sin(self.pitch_rad)
        self.fx = (IMG_W * 0.5) / math.tan(math.radians(hfov_deg * 0.5))
        self.fy = self.fx
        self.inv_fx = 1.0 / self.fx
        self.inv_fy = 1.0 / self.fy
        self.max_lookahead_m = float(max_lookahead_m)
        self.tape_width_m = float(tape_width_m)

        # 计算画面底部能看到的最近地面距离（相对前轴/摄像头前方）
        p_bot = self.pixel_to_ground(self.cx, IMG_H - 4)
        self.min_ground_x = p_bot[0] if p_bot is not None else (self.cam_x + 0.18)
        self.max_ground_x = self.cam_x + self.max_lookahead_m

        # 自动按真实地面距离生成水平扫描带 + 左右边缘垂直扫描带
        self.h_bands, self.v_bands, self.ground_top_y = self._build_scan_bands()

    def pixel_to_ground(self, u, v):
        """单点稀疏逆透视投影 (u, v) -> (x_rear_m, y_rear_m) 或 None。"""
        xn = (u - self.cx) * self.inv_fx
        yn = (v - self.cy) * self.inv_fy
        rz = self.sin_p + self.cos_p * yn
        if rz <= 0.03:
            return None
        t = self.cam_h / rz
        rx = self.cos_p - self.sin_p * yn
        d_ahead = t * rx
        if d_ahead < 0.02 or d_ahead > (self.max_lookahead_m + 0.18):
            return None
        x_rear = self.cam_x + d_ahead
        y_rear = -t * xn if IMAGE_RIGHT_IS_CAR_RIGHT else (t * xn)
        return (x_rear, y_rear)

    def ground_to_pixel(self, x_rear, y_rear):
        """逆投影地面点 (x_rear, y_rear) -> (u, v) 用于 LCD 可视化或自检。"""
        dx = x_rear - self.cam_x
        dy = y_rear if IMAGE_RIGHT_IS_CAR_RIGHT else -y_rear
        dz_down = self.cam_h
        zc = dx * self.cos_p + dz_down * self.sin_p
        yc = -dx * self.sin_p + dz_down * self.cos_p
        xc = -dy
        if zc <= 0.04:
            return None
        u = self.cx + self.fx * (xc / zc)
        v = self.cy + self.fy * (yc / zc)
        return (u, v)

    def expected_tape_px(self, v):
        """按物理透视估算第 v 行处黑胶带的理论像素宽度。"""
        yn = (v - self.cy) * self.inv_fy
        rz = self.sin_p + self.cos_p * yn
        if rz <= 0.03:
            return 8.0
        t = self.cam_h / rz
        rx = self.cos_p - self.sin_p * yn
        zc = t * (rx * self.cos_p + rz * self.sin_p)
        if zc <= 0.05:
            return 24.0
        return clamp(self.tape_width_m * self.fx / zc, 5.0, 60.0)

    def _build_scan_bands(self):
        """在 [min_ground_x, max_ground_x] 地面距离内等距生成 9 条水平扫描带 + 2 条侧边垂直带。"""
        d_near = max(0.05, self.min_ground_x - self.cam_x + 0.015)
        d_far = max(d_near + 0.20, self.max_lookahead_m)
        n_h = 9
        y_centers = []
        for i in range(n_h):
            # 近密远略疏（平方根/线性混合），兼顾近处精确定位与远处弯道提前预瞄
            frac = i / float(n_h - 1)
            d = d_near + (d_far - d_near) * (0.35 * frac + 0.65 * frac * frac)
            p = self.ground_to_pixel(self.cam_x + d, 0.0)
            if p is not None:
                yc = int(round(p[1]))
                if 10 <= yc <= IMG_H - 9:
                    if (not y_centers) or abs(yc - y_centers[-1]) >= 8:
                        y_centers.append(yc)

        # 如果视角较陡导致某些距离点过密，补足顶部/底部覆盖
        if len(y_centers) < 6:
            y_top = 40
            p_top = self.ground_to_pixel(self.cam_x + d_far, 0.0)
            if p_top is not None:
                y_top = max(12, int(round(p_top[1])))
            y_bot = IMG_H - 12
            y_centers = [int(round(y_bot - (y_bot - y_top) * i / 7.0)) for i in range(8)]

        # 从下到上排序（近 -> 远）
        y_centers.sort(reverse=True)
        h_bands = []
        for idx, yc in enumerate(y_centers):
            # 根据相邻带距自适应带高（远端窄、近端宽）
            if idx == 0:
                gap = (y_centers[0] - y_centers[1]) if len(y_centers) > 1 else 20
            elif idx == len(y_centers) - 1:
                gap = y_centers[idx - 1] - yc
            else:
                gap = min(y_centers[idx - 1] - yc, yc - y_centers[idx + 1])
            bh = int(clamp(gap * 0.82, 10, 22))
            by = int(clamp(yc - bh // 2, 0, IMG_H - bh))
            h_bands.append((0, by, IMG_W, bh))

        top_y = min(b[1] for b in h_bands)
        bot_y = max(b[1] + b[3] for b in h_bands)
        v_h = max(24, bot_y - top_y)
        # 左右边缘垂直带：专抓 90°/发卡弯横穿出屏幕左右侧边的出口点
        v_bands = (
            (0, top_y, 24, v_h),
            (IMG_W - 24, top_y, 24, v_h),
        )
        return tuple(h_bands), v_bands, top_y


# ==================== 四、全视野急弯骨架视觉引擎 ====================
class VisionFrame:
    __slots__ = ("frame_id", "obs_pts", "obs_px", "glare_bands", "process_ms", "valid")

    def __init__(self, frame_id=-1):
        self.frame_id = frame_id
        self.obs_pts = []     # 有序地面观测链: [(x_m, y_m, conf), ...] 从近到远
        self.obs_px = []      # 对应像素点 [(u, v, is_side), ...] 用于 LCD 绘制
        self.glare_bands = 0
        self.process_ms = 0
        self.valid = False


class CurveVisionEngine:
    """抗反光 + 抗瓷砖缝 + 横向急弯分段 + 地面弧长链式生长视觉引擎。"""

    def __init__(self, geom):
        self.geom = geom
        self.width_scale = 1.0

    def _scan_h_band(self, img, roi):
        """扫描单条水平带，返回候选地面点列表 [(x_m, y_m, u, v, conf, is_horiz), ...] 及是否反光。"""
        rx, ry, rw, rh = roi
        yc = ry + rh * 0.5
        exp_w = self.geom.expected_tape_px(yc) * self.width_scale

        st = img.get_statistics(roi=roi)
        bg_l = 0.5 * (st.l_lq() + st.l_uq())
        if bg_l < st.l_mean():
            bg_l = float(st.l_mean())
        has_glare = (st.l_max() >= GLARE_L_TRIGGER)
        if bg_l < MIN_BG_L:
            return [], has_glare, None

        l_thr = int(clamp(bg_l * PRIMARY_L_RATIO, PRIMARY_L_MIN, PRIMARY_L_MAX) + 0.5)
        if (bg_l - l_thr) < 8.0:
            return [], has_glare, None

        min_w = max(5.0, exp_w * (0.58 if has_glare else 0.42))
        max_w_normal = min(135.0, max(55.0, exp_w * 4.5))
        min_px = max(32, int(min_w * rh * 0.28))

        def extract(thr_val, is_rescue):
            thr = (0, thr_val, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)
            blobs = img.find_blobs(
                [thr],
                roi=roi,
                x_stride=2,
                y_stride=2,
                pixels_threshold=min_px,
                area_threshold=max(24, int(min_w * 3)),
                merge=True,
                margin=4,
            )
            pts = []
            w_sample = None
            for b in blobs:
                bw = b.w()
                bh_b = b.h()
                px = b.pixels()
                bx0 = b.x()
                if bx0 <= 3 and (bx0 + bw) >= (IMG_W - 3):
                    continue  # 横贯全屏大阴影
                if bw < min_w:
                    continue
                density = float(px) / max(1, bw * bh_b)
                if density < 0.24:
                    continue

                if bw <= max_w_normal:
                    # 常规斜/竖向黑线
                    avg_thick = float(px) / max(1, bh_b)
                    if avg_thick < max(4.2, exp_w * 0.35):
                        continue
                    if bh_b < rh * 0.38:
                        continue
                    u = float(b.cx())
                    v = float(b.cy())
                    g = self.geom.pixel_to_ground(u, v)
                    if g is not None:
                        conf = 0.72 if is_rescue else 1.0
                        pts.append((g[0], g[1], u, v, conf, False))
                        if (not is_rescue) and w_sample is None:
                            r = bw / max(4.0, self.geom.expected_tape_px(v))
                            if 0.65 <= r <= 1.55:
                                w_sample = r
                else:
                    # 急弯横向穿越黑线（w > max_w_normal）：不再误杀！
                    # 验证其平均垂直厚度像胶带而非整块黑影
                    avg_vthick = float(px) / max(1, bw)
                    if avg_vthick < 2.8 or avg_vthick > rh * 0.92:
                        continue
                    # 沿横向段采 3 个点（左、中、右），让弧长链式生长沿弯道自然追踪
                    v = float(b.cy())
                    for frac in (0.16, 0.50, 0.84):
                        u = bx0 + bw * frac
                        g = self.geom.pixel_to_ground(u, v)
                        if g is not None:
                            pts.append((g[0], g[1], u, v, 0.80 if not is_rescue else 0.60, True))
            return pts, w_sample

        pts, w_sample = extract(l_thr, False)
        if (not pts) and has_glare and bg_l >= 28.0:
            l_res = int(clamp(bg_l * GLARE_RESCUE_RATIO, l_thr + 4, GLARE_RESCUE_MAX) + 0.5)
            if l_res > l_thr and (bg_l - l_res) >= (GLARE_MIN_CONTRAST - 5):
                pts, w_sample = extract(l_res, True)
        return pts, has_glare, w_sample

    def _scan_v_band(self, img, roi):
        """扫描左右边缘垂直带，捕捉从画面侧边穿出的急弯出口点。"""
        rx, ry, rw, rh = roi
        st = img.get_statistics(roi=roi)
        bg_l = 0.5 * (st.l_lq() + st.l_uq())
        if bg_l < st.l_mean():
            bg_l = float(st.l_mean())
        if bg_l < MIN_BG_L:
            return []
        l_thr = int(clamp(bg_l * PRIMARY_L_RATIO, PRIMARY_L_MIN, PRIMARY_L_MAX) + 0.5)
        if (bg_l - l_thr) < 8.0:
            return []
        thr = (0, l_thr, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)
        blobs = img.find_blobs(
            [thr],
            roi=roi,
            x_stride=2,
            y_stride=2,
            pixels_threshold=36,
            area_threshold=32,
            merge=True,
            margin=3,
        )
        pts = []
        for b in blobs:
            bw = b.w()
            bh_b = b.h()
            px = b.pixels()
            if bw < 6 or bh_b < 5 or bh_b > 90:
                continue
            if float(px) / max(1, bw * bh_b) < 0.28:
                continue
            u = float(b.cx())
            v = float(b.cy())
            g = self.geom.pixel_to_ground(u, v)
            if g is not None:
                pts.append((g[0], g[1], u, v, 0.85, True))
        return pts

    @staticmethod
    def _dist_to_map(x, y, map_pts):
        best = 1e9
        for mp in map_pts:
            d = math.hypot(x - mp[0], y - mp[1])
            if d < best:
                best = d
        return best

    def _grow_ground_chain(self, all_cands, map_pts):
        """在真实地面坐标系 (x, y) 中从近到远做弧长链式生长，彻底防 U 型弯跳线。"""
        if not all_cands:
            return []

        n = len(all_cands)
        # 1. 选锚点：优先靠近局部 SLAM 预测地图的近端候选；无地图时取离车头最近的居中点
        best_seed = -1
        best_seed_score = 1e9
        has_map = bool(map_pts)
        # 仅在有效地图前半段做锚定
        near_map = [p for p in map_pts if p[0] >= self.geom.cam_x - 0.05] if has_map else []

        for i in range(n):
            cx, cy, u, v, conf, is_side = all_cands[i]
            # 离最近可视距离的偏移（越近越好）
            dx_near = max(0.0, cx - self.geom.min_ground_x)
            if near_map:
                dm = self._dist_to_map(cx, cy, near_map)
                # 锚点代价：贴合预测地图 + 越靠近车头越优 + 轻惩罚侧边点作首个锚点
                sc = dm * 3.8 + dx_near * 0.9 + (0.08 if is_side else 0.0)
            else:
                sc = dx_near * 1.4 + abs(cy) * 1.6 + (0.10 if is_side else 0.0)
            if sc < best_seed_score:
                best_seed_score = sc
                best_seed = i

        if best_seed < 0:
            return []
        # 如果已有强锁定地图，但所有候选离地图都特别远 (>0.26m)，也允许以最近候选重建（应对恢复重锁）
        used = [False] * n
        used[best_seed] = True
        chain = [all_cands[best_seed]]

        # 估计初始生长切向（优先从地图近处切向获取，否则默认朝前 +x）
        dir_x, dir_y = 1.0, 0.0
        if len(near_map) >= 2:
            # 找离锚点最近的地图段切向
            sx, sy = chain[0][0], chain[0][1]
            bi = 0
            bd = 1e9
            for k in range(len(near_map) - 1):
                d = math.hypot(sx - near_map[k][0], sy - near_map[k][1])
                if d < bd:
                    bd = d
                    bi = k
            if bd < 0.16:
                tx = near_map[bi + 1][0] - near_map[bi][0]
                ty = near_map[bi + 1][1] - near_map[bi][1]
                tn = math.hypot(tx, ty)
                if tn > 1e-4:
                    dir_x, dir_y = tx / tn, ty / tn

        # 2. 沿赛道弧长贪心生长（支持 90° 与 180° 发卡弯转头！）
        max_step = 0.22
        min_step = 0.020
        while True:
            cur = chain[-1]
            cx, cy = cur[0], cur[1]
            best_j = -1
            best_cost = 1e9
            for j in range(n):
                if used[j]:
                    continue
                nx, ny, nu, nv, nconf, nside = all_cands[j]
                vx = nx - cx
                vy = ny - cy
                dist = math.hypot(vx, vy)
                if dist < min_step or dist > max_step:
                    continue
                cos_ang = (vx * dir_x + vy * dir_y) / dist
                # 横向/侧边急弯点允许单步更大转角 (~93°)，常规点限制 ~78° 防跳回程线
                min_cos = -0.05 if nside else 0.20
                if cos_ang < min_cos:
                    continue
                ang_pen = (1.0 - cos_ang) * 0.18
                cost = dist + ang_pen
                if near_map:
                    dm = self._dist_to_map(nx, ny, near_map)
                    if dm < 0.18:
                        cost += dm * 0.45
                if cost < best_cost:
                    best_cost = cost
                    best_j = j
            if best_j < 0:
                break
            nxt = all_cands[best_j]
            vx = nxt[0] - cx
            vy = nxt[1] - cy
            d = math.hypot(vx, vy)
            if d > 1e-4:
                # 更新局部切向（平滑 + 实时）
                ux, uy = vx / d, vy / d
                tx = dir_x * 0.30 + ux * 0.70
                ty = dir_y * 0.30 + uy * 0.70
                tn = math.hypot(tx, ty)
                if tn > 1e-4:
                    dir_x, dir_y = tx / tn, ty / tn
            used[best_j] = True
            chain.append(nxt)

        return chain

    def process(self, img, frame_id, map_pts=None):
        t0 = time.ticks_ms()
        res = VisionFrame(frame_id)
        all_cands = []
        w_samples = []

        for roi in self.geom.h_bands:
            pts, has_glare, ws = self._scan_h_band(img, roi)
            if has_glare:
                res.glare_bands += 1
            if ws is not None:
                w_samples.append(ws)
            for p in pts:
                all_cands.append(p)

        for vroi in self.geom.v_bands:
            for p in self._scan_v_band(img, vroi):
                all_cands.append(p)

        if len(w_samples) >= 2:
            avg_r = sum(w_samples) / float(len(w_samples))
            self.width_scale = clamp(self.width_scale * 0.92 + avg_r * 0.08, 0.70, 1.45)

        chain = self._grow_ground_chain(all_cands, map_pts)
        if chain:
            res.valid = True
            for p in chain:
                res.obs_pts.append((p[0], p[1], p[4]))
                res.obs_px.append((int(p[2] + 0.5), int(p[3] + 0.5), p[5]))

        res.process_ms = time.ticks_diff(time.ticks_ms(), t0)
        return res


# ==================== 五、轻量级局部滚动地图与位姿估计 (Mini-SLAM) ====================
class TrackQuery:
    __slots__ = (
        "valid",
        "e_y",
        "e_psi",
        "kappa_now",
        "kappa_ff",
        "kappa_peak_signed",
        "kappa_peak_abs",
        "d_peak",
        "lookahead_xy",
        "lookahead_alpha",
        "lookahead_dist",
        "map_ahead_m",
    )

    def __init__(self):
        self.valid = False
        self.e_y = 0.0
        self.e_psi = 0.0
        self.kappa_now = 0.0
        self.kappa_ff = 0.0
        self.kappa_peak_signed = 0.0
        self.kappa_peak_abs = 0.0
        self.d_peak = 0.50
        self.lookahead_xy = (0.30, 0.0)
        self.lookahead_alpha = 0.0
        self.lookahead_dist = 0.25
        self.map_ahead_m = 0.0


class LocalTrackSLAM:
    """车体后轴坐标系下的 2D 滚动轨道局部地图与运动学-视觉融合定位器。"""

    DS = 0.030  # 地图弧长重采样步长 3cm

    def __init__(self):
        self.map_pts = []     # [(x, y, conf), ...] 沿赛道前进方向有序排列
        self.est_speed = 0.0
        self.est_steer = 0.0
        self.mismatch_streak = 0
        self.last_obs_time_ms = -10000

    def reset(self):
        self.map_pts = []
        self.mismatch_streak = 0

    def _transform_map(self, dx, dy, dtheta):
        """将地图点从上一帧车体系刚体反变换到当前帧车体系 (SE2 inverse)。"""
        if not self.map_pts:
            return
        c = math.cos(dtheta)
        s = math.sin(dtheta)
        out = []
        for x, y, conf in self.map_pts:
            rx = x - dx
            ry = y - dy
            nx = c * rx + s * ry
            ny = -s * rx + c * ry
            out.append((nx, ny, conf * 0.97))
        self.map_pts = out

    def predict(self, dt_s, cmd_v, cmd_steer, cmd_mode):
        """运动学预测步：结合 STM32 舵机限速与轮速斜坡更新位姿，并搬运局部地图。"""
        if dt_s <= 0.0 or dt_s > 0.35:
            return 0.0

        # 1. 估计真实舵角（跟踪 STM32 180°/s 限速）
        if cmd_v <= 1e-4:
            tgt_steer = 0.0
        elif cmd_mode == MODE_RIGHT:
            tgt_steer = -MAX_STEER
        elif cmd_mode == MODE_LEFT:
            tgt_steer = MAX_STEER
        else:
            tgt_steer = clamp(cmd_steer, -MAX_STEER, MAX_STEER)

        max_ds = SERVO_SLEW_RAD_S * dt_s
        ds = clamp(tgt_steer - self.est_steer, -max_ds, max_ds)
        self.est_steer += ds

        # 2. 估计真实车速（跟踪 STM32 2.62 m/s^2 斜坡）
        max_dv = MOTOR_RAMP_MPS2 * dt_s
        dv = clamp(cmd_v - self.est_speed, -max_dv, max_dv)
        self.est_speed += dv

        # 3. 运动学位移与偏航增量
        if cmd_mode in (MODE_LEFT, MODE_RIGHT) and self.est_speed > 0.01:
            sign = 1.0 if cmd_mode == MODE_LEFT else -1.0
            omega = sign * (2.0 * self.est_speed / TRACK_M) * DIFF_YAW_EFF
            v_body = self.est_speed * DIFF_FWD_CREEP
        else:
            v_body = self.est_speed
            omega = (v_body / WHEELBASE_M) * math.tan(self.est_steer)

        dtheta = omega * dt_s
        if abs(omega) < 1e-4:
            dx = v_body * dt_s
            dy = 0.0
        else:
            r = v_body / omega
            dx = r * math.sin(dtheta)
            dy = r * (1.0 - math.cos(dtheta))

        self._transform_map(dx, dy, dtheta)
        return dtheta

    @staticmethod
    def _resample_and_smooth(pts, ds=0.030, smooth_iters=1):
        if len(pts) < 2:
            return list(pts)
        # 去重过近点
        clean = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) >= 0.006:
                clean.append(p)
        if len(clean) < 2:
            return clean

        cum = [0.0]
        for i in range(1, len(clean)):
            cum.append(cum[-1] + math.hypot(clean[i][0] - clean[i - 1][0], clean[i][1] - clean[i - 1][1]))
        total = cum[-1]
        if total < ds:
            return clean
        n_steps = min(48, max(2, int(total / ds)))
        out = []
        seg = 0
        for k in range(n_steps + 1):
            s = total * k / float(n_steps)
            while seg + 1 < len(cum) - 1 and cum[seg + 1] < s:
                seg += 1
            s0, s1 = cum[seg], cum[seg + 1]
            t = 0.0 if (s1 - s0) < 1e-7 else (s - s0) / (s1 - s0)
            p0, p1 = clean[seg], clean[seg + 1]
            out.append((
                p0[0] + t * (p1[0] - p0[0]),
                p0[1] + t * (p1[1] - p0[1]),
                p0[2] + t * (p1[2] - p0[2]),
            ))

        # 轻度保端平滑，抑制像素量化抖动同时保持急弯曲率
        for _ in range(smooth_iters):
            if len(out) < 4:
                break
            sm = [out[0]]
            for i in range(1, len(out) - 1):
                sm.append((
                    0.20 * out[i - 1][0] + 0.60 * out[i][0] + 0.20 * out[i + 1][0],
                    0.20 * out[i - 1][1] + 0.60 * out[i][1] + 0.20 * out[i + 1][1],
                    out[i][2],
                ))
            sm.append(out[-1])
            out = sm
        return out

    def _seed_from_obs(self, obs_pts):
        """从视觉观测冷启动建图：自动向车体后轴方向温和延展盲区段。"""
        pts = list(obs_pts)
        if len(pts) >= 2:
            dx = pts[1][0] - pts[0][0]
            dy = pts[1][1] - pts[0][1]
            dn = math.hypot(dx, dy)
            if dn > 1e-4:
                ux, uy = dx / dn, dy / dn
                # 若首个观测点在盲区前方，反向延伸至车体后轴附近
                p0x, p0y = pts[0][0], pts[0][1]
                back_pts = []
                for step in (0.18, 0.12, 0.06):
                    bx = p0x - ux * step
                    by = p0y - uy * step
                    if bx >= -0.05:
                        back_pts.append((bx, by, 0.55))
                pts = back_pts + pts
        self.map_pts = self._resample_and_smooth(pts, self.DS, smooth_iters=1)

    def _find_nearest_idx(self, x, y, pts=None):
        arr = self.map_pts if pts is None else pts
        best_i = 0
        best_d = 1e9
        for i, p in enumerate(arr):
            d = math.hypot(x - p[0], y - p[1])
            if d < best_d:
                best_d = d
                best_i = i
        return best_i, best_d

    def update(self, obs_pts, now_ms):
        """视觉观测融合步：2D Scan-to-Map 位姿修正 + 盲区保留与前沿拼接。"""
        if not obs_pts:
            # 无观测时仅裁剪甩到车后过远的旧地图点
            self._prune_behind()
            return

        self.last_obs_time_ms = now_ms

        if len(self.map_pts) < 3:
            if len(obs_pts) >= 2:
                self._seed_from_obs(obs_pts)
            return

        if len(obs_pts) == 1:
            # 单点仅作轻量位姿微调，不破坏整条弧线地图
            ox, oy, _ = obs_pts[0]
            idx, d = self._find_nearest_idx(ox, oy)
            if d < 0.14:
                mx, my, _ = self.map_pts[idx]
                self._transform_map(-0.25 * (ox - mx), -0.25 * (oy - my), 0.0)
            self._prune_behind()
            return

        # 1. Scan-to-Map 2D 残差计算（轻量 ICP 定位修正）
        matches = []
        sum_err = 0.0
        for k, (ox, oy, oconf) in enumerate(obs_pts):
            mi, d = self._find_nearest_idx(ox, oy)
            if d <= 0.18:
                matches.append((k, mi, d, oconf))
                sum_err += d

        if len(matches) < 2:
            self.mismatch_streak += 1
            if self.mismatch_streak >= 2:
                # 地图与视觉严重失配（如刚回线重锁），果断用新观测重建
                self._seed_from_obs(obs_pts)
                self.mismatch_streak = 0
            return

        mean_err = sum_err / float(len(matches))
        if mean_err > 0.14:
            self.mismatch_streak += 1
            if self.mismatch_streak >= 2:
                self._seed_from_obs(obs_pts)
                self.mismatch_streak = 0
                return
        else:
            self.mismatch_streak = 0

        # 计算加权平移残差（观测点 - 地图点）与切向角残差
        sw = sdx = sdy = sth = 0.0
        th_w = 0.0
        n_map = len(self.map_pts)
        n_obs = len(obs_pts)
        for k, mi, d, oconf in matches:
            w = oconf / (0.04 + d)
            ox, oy, _ = obs_pts[k]
            mx, my, _ = self.map_pts[mi]
            sdx += w * (ox - mx)
            sdy += w * (oy - my)
            sw += w
            if k + 1 < n_obs and mi + 1 < n_map:
                o_ang = math.atan2(obs_pts[k + 1][1] - oy, obs_pts[k + 1][0] - ox)
                m_ang = math.atan2(self.map_pts[mi + 1][1] - my, self.map_pts[mi + 1][0] - mx)
                d_ang = wrap_angle(o_ang - m_ang)
                if abs(d_ang) < 0.55:
                    sth += w * d_ang
                    th_w += w

        if sw > 1e-6:
            # 注意：若观测比地图偏 +dy，说明车体相对地图偏 -dy，地图应向观测移动 +alpha*dy
            corr_x = clamp((sdx / sw) * 0.42, -0.05, 0.05)
            corr_y = clamp((sdy / sw) * 0.55, -0.06, 0.06)
            corr_th = clamp((sth / th_w) * 0.45, -0.20, 0.20) if th_w > 1e-6 else 0.0
            # 对整张地图施加刚体修正（顺带把车头盲区内的地图一起对齐！）
            c = math.cos(corr_th)
            s = math.sin(corr_th)
            # 绕首个匹配点附近旋转，避免远端甩动过大
            px0, py0 = obs_pts[0][0], obs_pts[0][1]
            aligned = []
            for mx, my, mconf in self.map_pts:
                rx = mx - px0
                ry = my - py0
                nx = px0 + c * rx - s * ry + corr_x
                ny = py0 + s * rx + c * ry + corr_y
                aligned.append((nx, ny, mconf))
            self.map_pts = aligned

        # 2. 拼接融合：保留盲区前缀（obs_pts[0] 之前的地图）+ 新观测弧段 + 保留更远端的未覆盖段
        start_mi, start_d = self._find_nearest_idx(obs_pts[0][0], obs_pts[0][1])
        end_mi, end_d = self._find_nearest_idx(obs_pts[-1][0], obs_pts[-1][1])

        fused = []
        if start_d < 0.14 and start_mi > 0:
            # 保留盲区及车下段地图！
            for i in range(0, start_mi):
                fused.append(self.map_pts[i])

        # 观测段：与地图重叠处做高权重观测融合（既消除跳变又保证新鲜度）
        for ox, oy, oconf in obs_pts:
            mi, d = self._find_nearest_idx(ox, oy)
            if d < 0.09:
                mx, my, _ = self.map_pts[mi]
                fused.append((0.76 * ox + 0.24 * mx, 0.76 * oy + 0.24 * my, oconf))
            else:
                fused.append((ox, oy, oconf))

        # 若旧地图比当前观测延伸得更远（例如反光挡住了远端），保留前方已有地图尾部
        if end_d < 0.14 and end_mi + 1 < len(self.map_pts):
            for i in range(end_mi + 1, len(self.map_pts)):
                if len(fused) >= 46:
                    break
                fused.append(self.map_pts[i])

        self.map_pts = self._resample_and_smooth(fused, self.DS, smooth_iters=1)
        self._prune_behind()

    def _prune_behind(self):
        if len(self.map_pts) < 3:
            return
        # 找到离后轴 (0, 0) 最近的索引，只保留其后方最多 5 个点 (15cm)
        rear_i, _ = self._find_nearest_idx(0.0, 0.0)
        cut = max(0, rear_i - 5)
        if cut > 0:
            self.map_pts = self.map_pts[cut:]

    @staticmethod
    def _menger_curvature(p0, p1, p2):
        """3 点外接圆有符号曲率 (m^-1)，左弯为正、右弯为负，无奇异点。"""
        ax = p1[0] - p0[0]
        ay = p1[1] - p0[1]
        bx = p2[0] - p1[0]
        by = p2[1] - p1[1]
        cx = p2[0] - p0[0]
        cy = p2[1] - p0[1]
        a = math.hypot(ax, ay)
        b = math.hypot(bx, by)
        c = math.hypot(cx, cy)
        denom = a * b * c
        if denom < 1e-6:
            return 0.0
        cross = ax * by - ay * bx
        return clamp((2.0 * cross) / denom, -12.0, 12.0)

    def query(self, est_speed):
        """查询当前车头相对局部地图的精确横向误差、航向误差、曲率前瞻与纯跟踪目标。"""
        q = TrackQuery()
        pts = self.map_pts
        n = len(pts)
        if n < 3:
            return q

        # 1. 找到离前轴 (L, 0) 最近的地图点
        fi, _ = self._find_nearest_idx(WHEELBASE_M, 0.0)
        # 确保前轴点后有足够切向计算点
        i0 = max(0, fi - 1)
        i1 = min(n - 1, fi + 2)
        if i1 == i0:
            return q

        tx = pts[i1][0] - pts[i0][0]
        ty = pts[i1][1] - pts[i0][1]
        tn = math.hypot(tx, ty)
        if tn < 1e-5:
            return q
        tx /= tn
        ty /= tn

        # 轨道切向与车体前向 (+x) 的夹角（轨道向左偏 -> +e_psi）
        e_psi = math.atan2(ty, tx)
        # 前轴到轨道的有符号横向距离（轨道在前轴左侧 -> +e_y）
        rx = pts[fi][0] - WHEELBASE_M
        ry = pts[fi][1] - 0.0
        # 法向向左为 (-ty, tx)，取投影
        e_y = -ty * rx + tx * ry

        # 2. 计算整条前方地图的曲率剖面（弦长 span=3 -> 9cm 基线，抗噪且保急弯）
        span = 3
        kappas = [0.0] * n
        for i in range(span, n - span):
            kappas[i] = self._menger_curvature(pts[i - span], pts[i], pts[i + span])
        # 边界延续
        for i in range(0, min(span, n)):
            kappas[i] = kappas[min(span, n - 1)]
        for i in range(max(0, n - span), n):
            kappas[i] = kappas[max(0, n - span - 1)]

        # 计算从前轴开始的累计弧长
        ahead_cnt = n - fi
        q.map_ahead_m = (ahead_cnt - 1) * self.DS

        # 当前曲率（前轴前方 0 ~ 12cm 均值）
        k_now_end = min(n, fi + 5)
        k_now_slice = kappas[fi:k_now_end]
        kappa_now = sum(k_now_slice) / float(len(k_now_slice)) if k_now_slice else 0.0

        # 相位延迟前馈曲率（提前 s_ff = est_speed * FF_LAG_S）
        s_ff = clamp(est_speed * FF_LAG_S, 0.06, 0.28)
        ff_idx = min(n - 1, fi + int(round(s_ff / self.DS)))
        # 在 ff_idx 附近取 3 点均值，防止单点毛刺
        f_lo = max(fi, ff_idx - 1)
        f_hi = min(n, ff_idx + 2)
        kappa_ff = sum(kappas[f_lo:f_hi]) / float(f_hi - f_lo)

        # 前方制动前瞻窗口内最大曲率与距离（融合 Menger 局部曲率 + 远端切向总转角估计，提前识别 90°/180° 发卡弯！）
        peak_abs = 0.0
        peak_signed = 0.0
        d_peak = 0.60
        horizon_end = min(n, fi + int(round(0.75 / self.DS)))
        for i in range(fi, horizon_end):
            ka = abs(kappas[i])
            if ka > peak_abs:
                peak_abs = ka
                peak_signed = kappas[i]
                d_peak = (i - fi) * self.DS

        # 补充远端折弯检测：若前方地图切向相对前轴切向快速大角度偏转，即使末端只有少数点也立刻提前制动！
        if horizon_end - fi >= 5:
            base_ang = e_psi
            for i in range(fi + 3, horizon_end - 1):
                seg_dx = pts[i + 1][0] - pts[i - 1][0]
                seg_dy = pts[i + 1][1] - pts[i - 1][1]
                if seg_dx * seg_dx + seg_dy * seg_dy > 1e-6:
                    seg_ang = math.atan2(seg_dy, seg_dx)
                    d_ang = wrap_angle(seg_ang - base_ang)
                    s_here = (i - fi) * self.DS
                    # 等效弯曲曲率：大折角强制提前拉高曲率预警
                    if abs(d_ang) > 0.42:
                        k_turn = d_ang / max(0.14, s_here * 0.72)
                        if abs(k_turn) > peak_abs:
                            peak_abs = min(10.0, abs(k_turn))
                            peak_signed = clamp(k_turn, -10.0, 10.0)
                            d_peak = min(d_peak, s_here * 0.80)

        # 3. 速度+曲率自适应 Pure Pursuit 预瞄点（沿地图弧长取点）
        ld_des = clamp(
            LD_BASE_M + LD_KV * est_speed - LD_KK * max(abs(kappa_now), peak_abs * 0.6),
            LD_MIN_M,
            LD_MAX_M,
        )
        ld_steps = max(2, int(round(ld_des / self.DS)))
        ti = min(n - 1, fi + ld_steps)
        lx, ly = pts[ti][0], pts[ti][1]
        # Pure Pursuit 相对后轴 (0, 0) 的几何角
        ld_actual = max(0.10, math.hypot(lx, ly))
        alpha = math.atan2(ly, lx)

        q.valid = True
        q.e_y = e_y
        q.e_psi = e_psi
        q.kappa_now = kappa_now
        q.kappa_ff = kappa_ff
        q.kappa_peak_signed = peak_signed
        q.kappa_peak_abs = peak_abs
        q.d_peak = d_peak
        q.lookahead_xy = (lx, ly)
        q.lookahead_alpha = alpha
        q.lookahead_dist = ld_actual
        return q


# ==================== 六、极速弯道控制器与协议打包 ====================
class ApexRaceController:
    """融合曲率前馈、Pure Pursuit/Stanley、主动差速急弯辅助与地图引导回线。"""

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

        # 丢线回线状态
        self.lost_start_ms = None
        self.recover_dir = 0
        self.recover_swept_rad = 0.0
        self.recover_phase = 0   # 0=盲区地图续航, 1=主方向扫线, 2=反向回扫
        self.recover_relock_streak = 0
        self.last_good_dir = 0
        self.last_query = TrackQuery()
        self.last_frame = None

    @staticmethod
    def make_frame(speed, steer, mode=MODE_NORMAL):
        """打包任务三 11 字节协议帧：7B A5 mode vxH vxL 00 00 vzH vzL XOR 7D"""
        speed_value = int(round(speed * 1000.0)) & 0xFFFF
        steer_value = int(round(steer * 1000.0)) & 0xFFFF
        frame = bytearray([
            0x7B,
            0xA5,
            mode & 0xFF,
            (speed_value >> 8) & 0xFF,
            speed_value & 0xFF,
            0x00,
            0x00,
            (steer_value >> 8) & 0xFF,
            steer_value & 0xFF,
            0x00,
            0x7D,
        ])
        chk = 0
        for b in frame[:9]:
            chk ^= b
        frame[9] = chk
        return frame

    def send(self, cmd):
        # 仅在 NORMAL 模式下做单帧转向变化率限幅；切差速模式需立即响应
        if cmd.mode == MODE_NORMAL and self.last_command.mode == MODE_NORMAL:
            delta = cmd.steer - self.last_command.steer
            if delta > MAX_STEER_STEP:
                cmd = MotionCommand(cmd.speed, self.last_command.steer + MAX_STEER_STEP, MODE_NORMAL)
            elif delta < -MAX_STEER_STEP:
                cmd = MotionCommand(cmd.speed, self.last_command.steer - MAX_STEER_STEP, MODE_NORMAL)
        frame = self.make_frame(cmd.speed, cmd.steer, cmd.mode)
        self.last_frame = frame
        if (not self.dry_run) and (self.port is not None):
            written = self.port.write(frame)
            if written != len(frame):
                raise OSError("UART short write")
        self.last_command = cmd
        return cmd

    def _compute_race_speed(self, q):
        """物理最优速度规划：向心加速度限速 + 制动距离前瞻限速 + 跟踪误差保护。"""
        # 1. 当前与延迟前馈曲率对应的稳态过弯速度
        k_eff = max(abs(q.kappa_now), 0.90 * abs(q.kappa_ff), 0.05)
        v_now = math.sqrt(A_LAT_MAX / k_eff)

        # 2. 前方最急弯心处的目标入弯速度与提前制动包络
        k_peak = max(q.kappa_peak_abs, 0.05)
        v_apex = math.sqrt(A_LAT_MAX / k_peak)
        d_avail = max(0.0, q.d_peak - 0.08)
        v_brake = math.sqrt(v_apex * v_apex + 2.0 * A_BRAKE_PLAN * d_avail)

        # 3. 大横向/航向偏差时主动降速保稳（例如刚回线瞬间）
        err_factor = 1.0 - clamp(abs(q.e_y) * 2.2 + abs(q.e_psi) * 0.45, 0.0, 0.58)
        v_err = V_STRAIGHT_MAX * err_factor

        v = min(V_STRAIGHT_MAX, v_now, v_brake, v_err)
        return clamp(v, V_CORNER_MIN, V_STRAIGHT_MAX)

    def _compute_lateral_steer(self, q, dt_s):
        """曲率前馈 + Pure Pursuit + Stanley 复合前轮转角解算。"""
        # 1. 曲率前馈（提前抵消舵机 180°/s 滞后）
        delta_ff = math.atan(WHEELBASE_M * q.kappa_ff) * K_FF

        # 2. 地图纯跟踪 Pure Pursuit
        sin_a = math.sin(q.lookahead_alpha)
        delta_pp = math.atan((2.0 * WHEELBASE_M * sin_a) / max(0.10, q.lookahead_dist))

        # 3. 前轴 Stanley 横向 + 航向纠偏
        v_eff = max(0.10, self.slam.est_speed)
        delta_st = K_ST_PSI * q.e_psi + math.atan((K_ST_Y * q.e_y) / (v_eff + ST_V_SOFT))

        # 4. 航向误差阻尼（抑制高速出弯摆尾）
        d_psi = 0.0
        if self.prev_e_psi is not None and 0.005 < dt_s < 0.25:
            d_psi = clamp((q.e_psi - self.prev_e_psi) / dt_s, -6.0, 6.0)
        self.prev_e_psi = q.e_psi

        # 综合融合（前馈 + 反馈，避免重复叠加导致过转）
        raw_steer = (
            K_PP * delta_pp
            + (1.0 - K_PP) * delta_st
            + 0.42 * delta_ff
            + K_D_PSI * d_psi
        )
        return clamp(raw_steer, -MAX_STEER, MAX_STEER)

    def _infer_turn_direction(self, q):
        """综合地图航向、曲率、横向偏置与历史转向，判断最可信的弯道方向 (+1左/-1右)。"""
        score = 0.0
        if q.valid:
            score += q.e_psi * 2.2
            score += q.e_y * 3.0
            score += q.kappa_now * 0.22
            score += q.kappa_peak_signed * 0.16
        if abs(score) > 0.12:
            return 1 if score > 0.0 else -1
        if self.last_good_dir != 0:
            return self.last_good_dir
        if abs(self.last_command.steer) > 0.05:
            return 1 if self.last_command.steer > 0.0 else -1
        return 1

    def update(self, vframe, dt_ms, now_ms):
        dt_s = max(0.005, min(0.25, dt_ms * 0.001))

        # 1. 运动学预测（无论本帧是否看到黑线，先按实际发出的控制更新局部地图位姿！）
        dtheta_pred = self.slam.predict(
            dt_s,
            self.last_command.speed,
            self.last_command.steer,
            self.last_command.mode,
        )

        # 2. 视觉观测融合更新局部 SLAM 地图
        if vframe.valid:
            self.slam.update(vframe.obs_pts, now_ms)
        else:
            self.slam.update([], now_ms)

        q = self.slam.query(self.slam.est_speed)
        self.last_query = q

        # 3. 静止起步保护：尚未发车时要求连续稳定看到黑线再起步
        if not self.running:
            if vframe.valid and q.valid:
                self.valid_streak += 1
                if self.valid_streak >= START_LOCK_FRAMES:
                    self.running = True
                    self.lost_start_ms = None
                else:
                    self.status = "LOCKING"
                    return self.send(stop_command())
            else:
                self.valid_streak = 0
                self.status = "WAIT_LINE"
                return self.send(stop_command())

        # 4. 正常巡线 / 主动差速攻弯（只要当前帧看到黑线，且如果刚在回线中需满足防误锁）
        if vframe.valid and q.valid:
            if self.lost_start_ms is not None:
                # 若刚刚在差速回线中大幅度旋转过，立刻用新鲜观测重置地图，防止旧地图残影反拉舵角！
                if self.recover_swept_rad > 0.35 and len(vframe.obs_pts) >= 3:
                    self.slam._seed_from_obs(vframe.obs_pts)
                    q = self.slam.query(self.slam.est_speed)
                    self.last_query = q
                self.recover_relock_streak += 1
                if self.recover_relock_streak < RECOVER_RELOCK_FRAMES:
                    # 确认重锁期间先降速对准，不猛冲
                    steer = self._compute_lateral_steer(q, dt_s)
                    self.status = "RELOCK"
                    return self.send(MotionCommand(V_CORNER_MIN, steer, MODE_NORMAL))
                # 正式恢复正常巡线
                self.lost_start_ms = None
                self.recover_phase = 0
                self.recover_swept_rad = 0.0
                self.recover_relock_streak = 0
                self.prev_e_psi = q.e_psi

            # 记忆强可信弯道方向
            d_est = self._infer_turn_direction(q)
            if abs(q.e_psi) > 0.14 or abs(q.kappa_now) > 1.5 or abs(q.kappa_peak_signed) > 2.0:
                self.last_good_dir = d_est

            # 主动差速急弯辅助（带滞回防抖动）
            if ENABLE_PROACTIVE_DIFF:
                need_diff_k = (abs(q.kappa_now) >= DIFF_ENTER_KAPPA) and (abs(q.e_psi) >= DIFF_ENTER_PSI_WITH_K)
                need_diff_psi = abs(q.e_psi) >= DIFF_ENTER_PSI_HARD
                if not self.diff_active:
                    if need_diff_k or need_diff_psi:
                        self.diff_active = True
                        self.diff_dir = 1 if (q.e_psi + 0.08 * q.kappa_now) >= 0.0 else -1
                        self.diff_swept_rad = 0.0
                else:
                    self.diff_swept_rad += abs(dtheta_pred)
                    # 车头已基本对正弯道切线且曲率回落，立刻退出差速全速出弯
                    wrong_side = (self.diff_dir * q.e_psi) < -0.10
                    if wrong_side or (abs(q.e_psi) <= DIFF_EXIT_PSI and abs(q.kappa_now) <= DIFF_EXIT_KAPPA):
                        self.diff_active = False
                        if self.diff_swept_rad > 0.45 and len(vframe.obs_pts) >= 3:
                            self.slam._seed_from_obs(vframe.obs_pts)
                            q = self.slam.query(self.slam.est_speed)
                            self.last_query = q
                        self.diff_swept_rad = 0.0

                if self.diff_active:
                    self.status = "DIFF_L" if self.diff_dir > 0 else "DIFF_R"
                    return self.send(diff_command(self.diff_dir, DIFF_ASSIST_SPEED))

            steer = self._compute_lateral_steer(q, dt_s)
            speed = self._compute_race_speed(q)
            self.status = "RACE"
            return self.send(MotionCommand(speed, steer, MODE_NORMAL))

        # 5. 视觉暂失（进入 80° 摄像头 ~20cm 盲区或急弯甩出视野）：
        #    核心理念：绝不轻易丢弃已建好的局部 SLAM 地图！
        #    只要地图前方仍有已测绘弯道 (map_ahead_m >= 0.05m 且在 BLIND_MAP_CRUISE_MS 内)，
        #    直接沿 Mini-SLAM 地图完整执行弯道跟踪与必要时的主动差速过弯，直到弯道出口重新进入视野！
        self.recover_relock_streak = 0
        if self.lost_start_ms is None:
            self.lost_start_ms = now_ms
            self.recover_swept_rad = 0.0
            self.recover_dir = self._infer_turn_direction(q)
            self.recover_phase = 0

        lost_ms = max(0, time.ticks_diff(now_ms, self.lost_start_ms))
        if lost_ms >= RECOVER_TIMEOUT_MS:
            self.running = False
            self.diff_active = False
            self.lost_start_ms = None
            self.slam.reset()
            self.status = "LOST_STOP"
            return self.send(stop_command())

        # 阶段 0：Mini-SLAM 盲区精准巡航/攻弯
        # 只有“近在车头/刚入盲区的已测绘急弯”才放行 1250ms 盲区过弯；
        # 若车头当前还是直道（弯道还远在 >26cm 外）却突然丢线，说明遭遇撞偏/严重打滑，仅允许 180ms 过反光即立刻差速寻线！
        if self.recover_phase == 0:
            is_immediate_curve = q.valid and (
                abs(q.kappa_now) >= 1.8
                or abs(q.kappa_ff) >= 2.2
                or (q.kappa_peak_abs >= 2.8 and q.d_peak <= 0.26)
                or abs(q.e_psi) >= 0.40
            )
            blind_budget_ms = BLIND_MAP_CURVE_MS if is_immediate_curve else 180
            if q.valid and q.map_ahead_m >= 0.05 and lost_ms <= blind_budget_ms:
                # 更新最可信弯向记忆（防止地图跑完后切寻线转反）
                if abs(q.e_psi) > 0.14 or abs(q.kappa_now) > 1.5:
                    self.recover_dir = self._infer_turn_direction(q)
                    self.last_good_dir = self.recover_dir

                # 盲区内同样支持主动差速辅助（专克 R=16~20cm 超限发卡弯与 90° 弯！）
                if ENABLE_PROACTIVE_DIFF:
                    need_diff_k = (abs(q.kappa_now) >= DIFF_ENTER_KAPPA) and (abs(q.e_psi) >= DIFF_ENTER_PSI_WITH_K)
                    need_diff_psi = abs(q.e_psi) >= DIFF_ENTER_PSI_HARD
                    if not self.diff_active:
                        if need_diff_k or need_diff_psi:
                            self.diff_active = True
                            self.diff_dir = 1 if (q.e_psi + 0.08 * q.kappa_now) >= 0.0 else -1
                            self.diff_swept_rad = 0.0
                    else:
                        self.diff_swept_rad += abs(dtheta_pred)
                        wrong_side = (self.diff_dir * q.e_psi) < -0.10
                        if wrong_side or (abs(q.e_psi) <= DIFF_EXIT_PSI and abs(q.kappa_now) <= DIFF_EXIT_KAPPA):
                            self.diff_active = False
                            self.diff_swept_rad = 0.0
                    if self.diff_active:
                        self.status = "MDIFF_L" if self.diff_dir > 0 else "MDIFF_R"
                        return self.send(diff_command(self.diff_dir, DIFF_ASSIST_SPEED))

                steer = self._compute_lateral_steer(q, dt_s)
                # 盲区按地图物理限速行驶（适度保守 0.88x 防止打滑漂移）
                speed = clamp(self._compute_race_speed(q) * 0.88, V_CORNER_MIN, 0.42)
                self.status = "MAP_NAV"
                return self.send(MotionCommand(speed, steer, MODE_NORMAL))

            # 地图已跑完仍未见线 -> 无缝切入定向差速寻线
            self.diff_active = False
            self.prev_e_psi = None
            self.recover_phase = 1
            self.recover_swept_rad = 0.0
            self.recover_dir = self._infer_turn_direction(q)

        # 阶段 1 & 2：基于累计偏航角闭环的定向差速寻线
        self.diff_active = False
        self.prev_e_psi = None
        self.recover_swept_rad += abs(dtheta_pred)
        if self.recover_phase == 1:
            if self.recover_swept_rad >= math.radians(RECOVER_SWEEP_PRIMARY_DEG):
                self.recover_phase = 2
                self.recover_dir = -self.recover_dir
                self.recover_swept_rad = 0.0
            self.status = "REC_L" if self.recover_dir > 0 else "REC_R"
            return self.send(diff_command(self.recover_dir, RECOVER_DIFF_SPEED))

        if self.recover_swept_rad >= math.radians(RECOVER_SWEEP_REVERSE_DEG):
            self.running = False
            self.lost_start_ms = None
            self.slam.reset()
            self.status = "LOST_STOP"
            return self.send(stop_command())

        self.status = "REV_L" if self.recover_dir > 0 else "REV_R"
        return self.send(diff_command(self.recover_dir, RECOVER_DIFF_SPEED))

    def fault_stop(self):
        self.running = False
        self.diff_active = False
        self.lost_start_ms = None
        self.slam.reset()
        self.status = "FAULT"
        return self.send(stop_command())

    def safe_stop(self, repeats=10):
        if self.dry_run or self.port is None:
            self.last_command = stop_command()
            return
        for _ in range(repeats):
            self.send(stop_command())
            time.sleep_ms(20)


# ==================== 七、LCD 实时调试叠加（含局部 SLAM 反投影）====================
def draw_hud(img, geom, vframe, ctrl, cmd, dt_ms):
    # 1. 画有效地面顶部边界线（暗灰）
    img.draw_line(0, geom.ground_top_y, IMG_W - 1, geom.ground_top_y, color=(90, 90, 90), thickness=1)

    # 2. 画局部 SLAM 地图反投影曲线（青色折线，直观看到车脑里的轨道建图！）
    mpts = ctrl.slam.map_pts
    prev_uv = None
    for mx, my, _ in mpts:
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

    # 3. 画当前帧视觉观测链（绿点 = 水平带，橙点 = 侧边/横向急弯点）
    for u, v, is_side in vframe.obs_px:
        col = (255, 160, 0) if is_side else (0, 255, 0)
        img.draw_circle(u, v, 3, color=col, thickness=2)

    # 4. 画 Pure Pursuit 预瞄目标点（红色大十字）
    q = ctrl.last_query
    if q.valid:
        t_uv = geom.ground_to_pixel(q.lookahead_xy[0], q.lookahead_xy[1])
        if t_uv is not None:
            tu, tv = int(t_uv[0] + 0.5), int(t_uv[1] + 0.5)
            if 0 <= tu < IMG_W and 0 <= tv < IMG_H:
                img.draw_cross(tu, tv, color=(255, 40, 40), size=8, thickness=2)

    # 5. 顶部遥测文字
    mode_tag = "DRY" if ctrl.dry_run else "TX"
    lines = (
        "FINAL %s [%s] %dms/%dms" % (ctrl.status, mode_tag, dt_ms, vframe.process_ms),
        "EY:%+.3fm PSI:%+.1fd K:%+.2f/%+.2f" % (
            q.e_y, math.degrees(q.e_psi), q.kappa_now, q.kappa_peak_signed
        ),
        "V:%.2f Z:%+.3f M:%d MAP:%d" % (
            cmd.speed, cmd.steer, cmd.mode, len(mpts)
        ),
    )
    for i, txt in enumerate(lines):
        img.draw_string(2, 2 + i * 14, txt, color=(255, 60, 60), scale=1)


# ==================== 八、K210 主入口 ====================
def init_camera_safe():
    """GC2145 安全初始化序列（RGB565，避开 GRAYSCALE 溢出与 AWB 彩条）。"""
    import sensor
    sensor.reset(freq=24000000, dual_buff=1)
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    sensor.set_auto_exposure(True)
    sensor.skip_frames(time=200)


def main():
    import gc
    import lcd
    import sensor

    port = None
    if not DRY_RUN_NO_CHASSIS:
        from fpioa_manager import fm
        from machine import UART

        fm.register(8, fm.fpioa.UART2_RX, force=True)
        fm.register(6, fm.fpioa.UART2_TX, force=True)
        port = UART(UART.UART2, 115200, 8, 0, 0, timeout=1000, read_buf_len=256)

    geom = CameraGeometry()
    vision = CurveVisionEngine(geom)
    ctrl = ApexRaceController(port=port, dry_run=DRY_RUN_NO_CHASSIS)

    try:
        ctrl.safe_stop(3)
        lcd.init()
        try:
            import image
            splash = image.Image(size=(lcd.width(), lcd.height()))
            splash.draw_string(18, 86, "FINAL TASK: APEX SLAM", color=(0, 255, 200), scale=2)
            splash.draw_string(18, 122, "INIT GC2145 & UART2..", color=(255, 220, 80), scale=2)
            lcd.display(splash)
        except Exception:
            pass

        init_camera_safe()

        period_ms = max(1, int(1000.0 / VISION_FPS + 0.5))
        last_ms = None
        frame_id = 0

        print(
            "# FINAL_TASK_READY PITCH=%.1f H=%.3f BANDS=%d DRY=%s"
            % (CAM_PITCH_DEG, CAM_H_M, len(geom.h_bands), str(DRY_RUN_NO_CHASSIS))
        )
        print("frame,state,v,steer,mode,e_y,e_psi_deg,k_now,k_peak,d_peak,obs,map,dt_ms,proc_ms")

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
                print("# ERROR", err)
                ctrl.fault_stop()
                time.sleep_ms(20)
                frame_id += 1
                continue

            if frame_id % PRINT_INTERVAL == 0:
                q = ctrl.last_query
                print(
                    "%d,%s,%.3f,%.3f,%d,%.3f,%.1f,%.2f,%.2f,%.2f,%d,%d,%d,%d"
                    % (
                        frame_id,
                        ctrl.status,
                        cmd.speed,
                        cmd.steer,
                        cmd.mode,
                        q.e_y,
                        math.degrees(q.e_psi),
                        q.kappa_now,
                        q.kappa_peak_signed,
                        q.d_peak,
                        len(vframe.obs_pts),
                        len(ctrl.slam.map_pts),
                        dt_ms,
                        vframe.process_ms,
                    )
                )

            if frame_id % LCD_INTERVAL == 0:
                try:
                    draw_hud(img, geom, vframe, ctrl, cmd, dt_ms)
                    lcd.display(img)
                except Exception as err:
                    raise_if_user_stop(err)

            if frame_id % GC_INTERVAL == 0:
                gc.collect()
            frame_id += 1

    except KeyboardInterrupt:
        print("# USER_STOP")
    finally:
        try:
            ctrl.safe_stop(15)
        finally:
            if port is not None:
                port.deinit()


if __name__ == "__main__":
    main()
