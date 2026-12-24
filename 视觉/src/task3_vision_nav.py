# -*- coding: utf-8 -*-
"""K210 任务三：高稳定抗反光视觉巡线与导航系统 (V2.0)

核心特性：
1. 安全开关 DRY_RUN_NO_CHASSIS：
   - 默认 True：仅执行视觉识别、PID 计算、回线决策、协议帧构建校验与日志/画面输出，
     **绝不向底盘串口发送运动指令**，确保纯视觉调试阶段物理安全。
   - 实车联调时改为 False，立即按任务三 11 字节协议通过 IO6(UART2_TX) 驱动 STM32。
2. 抗镜面反光 & 抗地板接缝视觉引擎 (AntiGlareLineVision)：
   - 严格遵循 GC2145 安全初始化序列（RGB565，规避 GRAYSCALE 像素溢出及 AWB 彩条坑）。
   - 8 条紧密水平扫描带（含任务三标准 4 ROI + 4 加密辅助带），每带独立局部中位亮度自适应阈值。
   - 两级阈值 + merge 合并，专门应对黑色电工胶带在日光灯下的镜面高光断裂。
   - 透视宽度先验 + 填充密度过滤：彻底剔除 2~4px 地板接缝与大面积阴影，并识别反光切剩的窄残片避免中心拉偏。
   - 仅当检测到强高光反光（l_max >= GLARE_L_MAX）导致局部 ROI 丢失或仅剩残片时，
     用相邻高置信带的两段式几何拟合精准补全反光断裂区；真正弯道丢线时绝不误外推。
   - 自适应低延迟时间域滤波 + 1~2 帧瞬时闪丢防抖，长期运行稳定零跳变。
3. 完整任务三导航控制框架：
   - 完全兼容 LINE_KP/KI/KD、DRIVE_SPEED、LOOK_POINT ("FAR"/"NEAR")、
     recover_line(speed, steer, direction, lost_ms)、CSV 日志格式与 11 字节二进制帧。
"""

import math
import time

# ==================== 一、安全开关与核心实验参数 ====================
# True = 纯视觉与导航调试模式（不向下位机发送任何运动控制指令）
# False = 实车联调模式（通过 IO6/UART2_TX 发送 11 字节协议帧给 STM32）
DRY_RUN_NO_CHASSIS = False

# ==================== 活动 2：巡线 PID 整定参数 ====================
# 直道低增益强阻尼 + 急弯分段增压，兼顾直道稳与急弯满舵（±34° 舵机限幅 0.59 rad）
LINE_KP = 0.0060
LINE_KI = 0.0
LINE_KD = 0.0012
ERROR_DEADBAND_DEG = 1.5    # 直道小误差死区（±1.5° 内不打舵，消除像素微抖）
CURVE_BOOST_DEG = 15.0      # 超过此偏角启用急弯增压增益
CURVE_KP_EXTRA = 0.014      # 仅作用于超出 CURVE_BOOST_DEG 的大偏角部分（约 40° 达 0.581 rad）
DRIVE_SPEED = 0.12          # 正常巡线目标速度 (m/s)；活动 3 对比时保持恒定
AUTO_CURVE_SLOWDOWN = True  # True=弯道自动减速（提高急弯循迹成功率；活动 3 严格恒速对比时可改 False）
CURVE_MIN_SPEED = 0.06      # AUTO_CURVE_SLOWDOWN=True 时的弯道最低速 (m/s)
START_LOCK_FRAMES = 3       # 静止起步前需连续稳定识别到黑线的帧数（防单帧噪点误动）

# ==================== 活动 3：远近 ROI 与预瞄对比参数 ====================
# 1) 预瞄选点模式 LOOK_POINT（支持以下写法）：
#    "FAR"  -> 从已启用的有效 ROI 中选【最远】点（提前入弯、切弯内侧、过弯平滑）
#    "NEAR" -> 从已启用的有效 ROI 中选【最近】点（延迟入弯、弯道外漂、出弯易摆动）
#    0 / 1 / 2 / 3（或 "ROI0"~"ROI3"）-> 手动锁定单个固定距离档位（0最远 -> 3最近）
LOOK_POINT = "FAR"

# 2) ROI 远近跨度模式 ROI_SPAN_MODE：
#    "WIDE"     -> 宽跨度模式（推荐活动 3 对比！最远拉至 y=32、最近拉至 y=198，提前入弯且 FAR/NEAR 差异显著）
#    "STANDARD" -> 官方默认 4 个 ROI（y=55, 100, 145, 190）
#    "CUSTOM"   -> 使用下方 CUSTOM_ROIS 手动自定义的任意坐标
ROI_SPAN_MODE = "WIDE"

# 3) 启用的主 ROI 编号（0=最远, 1=中远, 2=中近, 3=最近；默认全开，与任务三评分标准一致）
#    手动局部对比示例：只用远端=(0, 1)；只用近端=(2, 3)；单远=(0,)；单近=(3,)
ACTIVE_ROIS = (0, 1, 2, 3)

# 4) 一键整体平移全部主 ROI 的纵向位置（像素）：负数=整体更远(上移)，正数=整体更近(下移)
ROI_Y_OFFSET = 0

# 5) 固定单 ROI 档位（LOOK_POINT=0~3）失锁时是否严格不回退：
#    False -> 临时丢线时自动回退到最邻近的有效 ROI（实车更稳）
#    True  -> 严格只看指定那一个 ROI，看不到直接进入回线/停车
LOOK_ROI_STRICT = False

# 6) 仅当 ROI_SPAN_MODE = "CUSTOM" 时生效的手动 ROI 定义（320x240，格式 (x, y, 宽, 高)，从远到近）
CUSTOM_ROIS = (
    (0, 32, 320, 24),   # ROI 0 (最远)
    (0, 88, 320, 24),   # ROI 1 (中远)
    (0, 144, 320, 24),  # ROI 2 (中近)
    (0, 198, 320, 24),  # ROI 3 (最近)
)

# ==================== 活动 4：丢线回线策略参数 ====================
RECOVER_HOLD_MS = 80        # 丢线初期短时减速+满舵过渡时长 (ms)，急弯更快切入差速回线
RECOVER_TURN_MS = 2200      # 沿原方向差速急转寻线截止时间 (ms)
RECOVER_REVERSE_MS = 4200   # 反向回扫截止时间 (ms)
RECOVER_TIMEOUT_MS = 4500   # 超时彻底停车保护 (ms)
RECOVER_TURN_SPEED = 0.16   # 急转模式两后轮目标速度绝对值 (m/s)


def recover_line(speed, steer, direction, lost_ms):
    """丢线回线逻辑（全部主 ROI 无有效黑线时每帧调用一次）。

    输入：
      speed     : 刚丢线前速度命令 (m/s)
      steer     : 刚丢线前转角命令 (rad, 正左负右)
      direction : 框架记忆的原转向方向 (+1 左, -1 右, 0 无历史方向)
      lost_ms   : 本次连续丢线累计时间 (ms)
    """
    # 超时安全停车或丢线前静止：防止失控或盲目启动
    if lost_ms >= RECOVER_TIMEOUT_MS or speed <= 0.0:
        return stop()

    # 若无历史转向方向（如直道瞬断）：短时低速直爬探线，超时停车
    if direction == 0:
        if lost_ms < 250:
            crawl_v = limit(speed * 0.5, 0.04, 0.08)
            return drive(crawl_v, 0.0)
        return stop()

    # 阶段 1：刚丢线短时间内减速并立刻沿原方向打满舵角，避免冲过弯心
    if lost_ms < RECOVER_HOLD_MS:
        slow_v = limit(speed * 0.50, 0.05, 0.10)
        return drive(slow_v, direction * MAX_STEER)

    # 阶段 2：沿原转向方向执行急弯反向差速回线
    if lost_ms < RECOVER_TURN_MS:
        return turn(direction, RECOVER_TURN_SPEED)

    # 阶段 3：若朝原方向转久仍未找到，反向回扫（防入弯前误记反方向）
    if lost_ms < RECOVER_REVERSE_MS:
        return turn(-direction, RECOVER_TURN_SPEED)

    return stop()


# ==================== 二、视觉检测与抗反光参数 ====================
IMG_W = 320
IMG_H = 240

# 预设主 ROI 方案（从远到近编号 0, 1, 2, 3）
ROIS_STANDARD = (
    (0, 55, 320, 24),   # ROI 0 (远端, yc=67)
    (0, 100, 320, 24),  # ROI 1 (中远, yc=112)
    (0, 145, 320, 24),  # ROI 2 (中近, yc=157)
    (0, 190, 320, 28),  # ROI 3 (近端, yc=204)
)
ROIS_WIDE = (
    (0, 32, 320, 24),   # ROI 0 (超远预瞄, yc=44，大弯更早发现、提前入弯)
    (0, 88, 320, 24),   # ROI 1 (中远, yc=100)
    (0, 144, 320, 24),  # ROI 2 (中近, yc=156)
    (0, 198, 320, 24),  # ROI 3 (贴近车头, yc=210)
)

TARGET_ORIGIN_X = 160
TARGET_ORIGIN_Y = 239
IMAGE_RIGHT_IS_CAR_RIGHT = True   # 相机左右镜像时改 False
VISION_FPS = 20.0


def build_scan_layout():
    """根据活动 3 的 ROI_SPAN_MODE / CUSTOM_ROIS / ROI_Y_OFFSET 动态生成主 ROI 与扫描带。"""
    mode = str(ROI_SPAN_MODE).strip().upper()
    if mode == "WIDE":
        base_rois = ROIS_WIDE
    elif mode == "CUSTOM":
        base_rois = CUSTOM_ROIS
    else:
        base_rois = ROIS_STANDARD

    rois = []
    for rx, ry, rw, rh in base_rois:
        ny = int(ry + ROI_Y_OFFSET)
        max_y = min(IMG_H - rh - 1, int(TARGET_ORIGIN_Y - rh * 0.5 - 6))
        if ny < 0:
            ny = 0
        elif ny > max_y:
            ny = max_y
        rois.append((int(rx), ny, int(rw), int(rh)))
    rois = tuple(rois)

    # 动态插入最多 2 条反光辅助带（顶部锚定带 + ROI0/ROI1 过渡带），保持 6 带高帧率
    bands = []
    if rois:
        r0x, r0y, r0w, r0h = rois[0]
        if r0y >= 22:
            top_h = 20
            top_y = max(0, r0y - top_h - 1)
            bands.append((r0x, top_y, r0w, top_h, None))
        for m_idx, (rx, ry, rw, rh) in enumerate(rois):
            bands.append((rx, ry, rw, rh, m_idx))
            if m_idx == 0 and len(rois) >= 2:
                gap_start = ry + rh
                gap_end = rois[1][1]
                gap = gap_end - gap_start
                if gap >= 16:
                    aux_h = min(20, gap)
                    aux_y = gap_start + (gap - aux_h) // 2
                    bands.append((rx, aux_y, rw, aux_h, None))

    bands.sort(key=lambda b: b[1])
    bands = tuple(bands)
    main_to_band = [0] * len(rois)
    for b_idx, b in enumerate(bands):
        if b[4] is not None:
            main_to_band[b[4]] = b_idx
    return rois, bands, tuple(main_to_band)


def parse_look_point(raw_value, roi_count):
    """解析 LOOK_POINT -> (mode, fixed_idx_or_None, label)。"""
    if isinstance(raw_value, int) and not isinstance(raw_value, bool):
        idx = raw_value
        if 0 <= idx < roi_count:
            return "ROI", idx, "ROI%d" % idx
        raise ValueError("LOOK_POINT index out of range: %d" % idx)
    text = str(raw_value).strip().upper()
    if text == "FAR":
        return "FAR", None, "FAR"
    if text == "NEAR":
        return "NEAR", None, "NEAR"
    if text.startswith("ROI"):
        text = text[3:]
    if text.isdigit():
        idx = int(text)
        if 0 <= idx < roi_count:
            return "ROI", idx, "ROI%d" % idx
    raise ValueError("Unsupported LOOK_POINT: %r" % (raw_value,))


def resolve_active_rois(raw_active, roi_count):
    active = []
    for idx in raw_active:
        if isinstance(idx, int) and not isinstance(idx, bool) and 0 <= idx < roi_count:
            if idx not in active:
                active.append(idx)
    if not active:
        raise ValueError("ACTIVE_ROIS must contain at least one valid ROI index")
    active.sort()
    return tuple(active)


ROIS, SCAN_BANDS, MAIN_ROI_TO_BAND = build_scan_layout()
LOOK_MODE, LOOK_FIXED_ROI, LOOK_LABEL = parse_look_point(LOOK_POINT, len(ROIS))
ACTIVE_ROI_TUPLE = resolve_active_rois(ACTIVE_ROIS, len(ROIS))
ACTIVE_ROI_SET = set(ACTIVE_ROI_TUPLE)
if LOOK_MODE == "ROI" and LOOK_FIXED_ROI not in ACTIVE_ROI_SET:
    raise ValueError("LOOK_POINT=%s must be included in ACTIVE_ROIS=%r" % (LOOK_LABEL, ACTIVE_ROI_TUPLE))

# 局部自适应 LAB 阈值参数
LAB_A_MIN = -45
LAB_A_MAX = 45
LAB_B_MIN = -45
LAB_B_MAX = 55
PRIMARY_L_RATIO = 0.56     # 主阈值：L_max = bg_L * 0.56
PRIMARY_L_MIN = 14
PRIMARY_L_MAX = 46
MIN_BG_L = 18.0            # 低于此背景亮度判定为暗区/遮挡，拒绝误识别防乱跑
GLARE_L_TRIGGER = 78       # 带内 l_max >= 78 判定存在镜面反光
GLARE_RESCUE_RATIO = 0.72  # 反光补救阈值（适当放宽 L 上限捞回半反光黑线）
GLARE_RESCUE_MAX = 56
GLARE_MIN_CONTRAST = 10    # 反光补救模式下背景至少比线亮 10 L 单位

# 透视宽度先验（兼容 1.5~2.5cm 黑胶带与 3~6cm 较宽黑道，适配 y=36 远端变窄）
LINE_WIDTH_TOP_PX = 18.0
LINE_WIDTH_SLOPE = 0.095   # 每向下 1 像素宽增 0.095 px
MIN_WIDTH_ABS = 8          # 绝对最小宽度（2~5px 地板接缝彻底绝杀）
MIN_WIDTH_RATIO = 0.45     # 非反光区完整黑线最小宽度比例
GLARE_MIN_WIDTH_RATIO = 0.68  # 反光区内要求更严格宽度比例，剔除被高光啃掉一半的偏心残片
MAX_WIDTH_RATIO = 7.5      # 最大宽度比例（兼容急弯横切黑线，剔除大面积阴影）
MAX_WIDTH_ABS = 240
MIN_AVG_THICKNESS = 5.5    # pixels / h 最小平均水平厚度（仍可剔除 2~4px 细接缝）
MIN_FILL_DENSITY = 0.18    # pixels / (w * h) 最小实心填充率（兼容 55°~75° 大斜率急弯黑线）

# 空间连续性与时间滤波参数
MAX_ADJ_BAND_SLOPE = 3.8   # 相邻带允许最大 dx/dy（兼容更急弯道跟踪）
MAX_TEMPORAL_JUMP = 130.0  # 帧间最大中心跳变 (px)
SMOOTH_ALPHA_STILL = 0.35  # 静止/直道微小变化平滑系数（强防抖）
SMOOTH_ALPHA_MOVE = 0.78   # 快速转向时响应系数（低滞后）
GLITCH_HOLD_FRAMES = 2     # 稳定锁定后允许抗瞬时单帧闪丢帧数

# 底盘控制限幅与 PID 辅助参数
MAX_SPEED = 0.70
MAX_STEER = 0.59            # 限幅 33.8°（590 mrad <= 协议 600 mrad），兼顾大弯半径与轮胎不蹭车体
MAX_STEER_STEP = 0.12       # 普通模式单帧最大转向变化量（rad/帧，直道平顺不晃）
PID_INTEGRAL_LIMIT = 30.0
PID_D_FILTER_ALPHA = 0.30
PID_RESET_GAP_MS = 500
DIRECTION_MEMORY_STEER = 0.06

# 显示与日志频率（优化实时帧率至 15~20 FPS）
LCD_INTERVAL = 4
PRINT_INTERVAL = 4
GC_INTERVAL = 40
SHOW_BINARY_PREVIEW = False  # False 显示彩色原图+彩色拟合叠加（更清晰直观）

# ==================== 三、通用工具与控制命令封装 ====================
MODE_NORMAL = 0
MODE_RIGHT = 1
MODE_LEFT = 2


def limit(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def finite_number(value):
    return isinstance(value, (int, float)) and value == value and abs(value) < 1000000


def raise_if_user_stop(error):
    if str(error).strip().lower() == "ide interrupt":
        raise KeyboardInterrupt()


class MotionCommand:
    def __init__(self, speed=0.0, steer=0.0, mode=MODE_NORMAL):
        self.speed = speed
        self.steer = steer
        self.mode = mode


def checked_command(value):
    if isinstance(value, (tuple, list)) and len(value) == 2:
        value = MotionCommand(value[0], value[1])
    if not isinstance(value, MotionCommand):
        raise ValueError("return None, (speed, steer), or a command")
    if not finite_number(value.speed) or not finite_number(value.steer):
        raise ValueError("speed/steer must be finite numbers")
    if value.mode not in (MODE_NORMAL, MODE_RIGHT, MODE_LEFT):
        raise ValueError("invalid mode")
    return MotionCommand(
        float(limit(value.speed, 0.0, MAX_SPEED)),
        float(limit(value.steer, -MAX_STEER, MAX_STEER)),
        value.mode,
    )


def make_command(speed, steer):
    return checked_command(MotionCommand(speed, steer))


def stop_command():
    return MotionCommand(0.0, 0.0, MODE_NORMAL)


def sharp_command(direction, speed):
    if direction not in (-1, 1):
        raise ValueError("direction: +1 left, -1 right")
    return checked_command(
        MotionCommand(
            speed,
            direction * MAX_STEER,
            MODE_LEFT if direction > 0 else MODE_RIGHT,
        )
    )


def drive(speed, steer):
    return make_command(speed, steer)


def turn(direction, speed):
    if direction == 0:
        return stop_command()
    return sharp_command(direction, speed)


def stop():
    return stop_command()


# ==================== 四、抗反光多带视觉识别引擎 ====================
def expected_line_width(y):
    return LINE_WIDTH_TOP_PX + (y - 40.0) * LINE_WIDTH_SLOPE


def point_error(cx, cy):
    dy = TARGET_ORIGIN_Y - cy
    if dy <= 0:
        raise ValueError("ROI center must be above target origin")
    angle = math.atan2(cx - TARGET_ORIGIN_X, dy) * 180.0 / math.pi
    return angle if IMAGE_RIGHT_IS_CAR_RIGHT else -angle


class VisionResult:
    def __init__(self, frame_id=-1):
        self.frame_id = frame_id
        self.valid = False
        self.reason = "NO_LINE"
        # 主 ROI 有效点列表: [(roi_idx, cx, cy, rect_or_None, source_tag), ...]
        # source_tag: "MEAS" (直接高置信实测) / "GLARE_FILL" (反光带几何补全) / "HOLD" (防闪丢保持)
        self.points = []
        # 全部 8 条带原始高置信命中: [(band_idx, cx, cy, w, rect), ...]
        self.band_hits = []
        self.glare_bands = 0
        self.target_roi = None
        self.target_xy = None
        self.angle_deg = None
        self.near_valid = False
        self.far_valid = False
        self.near_error = None
        self.far_error = None
        self.near_roi = None
        self.far_roi = None
        self.curve_deg = 0.0
        self.fit_k = 0.0
        self.fit_b = 160.0
        self.has_fit = False
        self.process_ms = 0
        self.black_threshold = (0, 25, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)


def select_target(result):
    result.valid = False
    result.target_roi = None
    result.target_xy = None
    result.angle_deg = None
    result.near_valid = False
    result.far_valid = False
    result.near_error = None
    result.far_error = None
    result.near_roi = None
    result.far_roi = None
    result.curve_deg = 0.0

    if not result.points:
        result.reason = "NO_LINE"
        return

    far = min(result.points, key=lambda p: p[0])
    near = max(result.points, key=lambda p: p[0])
    result.far_valid = True
    result.near_valid = True
    result.far_roi = far[0]
    result.near_roi = near[0]
    result.far_error = point_error(far[1], far[2])
    result.near_error = point_error(near[1], near[2])
    result.curve_deg = result.far_error - result.near_error

    selected = None
    reason_prefix = "OK_"
    if LOOK_MODE == "FAR":
        selected = far
        result.angle_deg = result.far_error
    elif LOOK_MODE == "NEAR":
        selected = near
        result.angle_deg = result.near_error
    else:
        for p in result.points:
            if p[0] == LOOK_FIXED_ROI:
                selected = p
                break
        if selected is None:
            if LOOK_ROI_STRICT:
                result.reason = "MISS_ROI%d" % LOOK_FIXED_ROI
                return
            selected = min(result.points, key=lambda p: (abs(p[0] - LOOK_FIXED_ROI), p[0]))
            reason_prefix = "FB_"
        result.angle_deg = point_error(selected[1], selected[2])

    result.target_roi = selected[0]
    result.target_xy = (int(selected[1] + 0.5), int(selected[2] + 0.5))
    result.valid = True
    result.reason = reason_prefix + selected[4]


def _fit_weighted_line(pts, y_ref):
    """对 [(cx, cy, weight), ...] 做加权最小二乘直线拟合 x = k * (y - y_ref) + b。"""
    sw = su = sx = suu = sux = 0.0
    for cx, cy, w in pts:
        u = cy - y_ref
        sw += w
        su += w * u
        sx += w * cx
        suu += w * u * u
        sux += w * u * cx
    if sw <= 1e-6:
        return None, None
    denom = sw * suu - su * su
    if abs(denom) < 1e-4:
        return 0.0, sx / sw
    k = (sw * sux - su * sx) / denom
    b = (sx - k * su) / sw
    return k, b


class AntiGlareLineVision:
    """8带局部自适应 + 宽度门控 + 反光几何补全 + 低延迟滤波黑线识别器。"""

    def __init__(self):
        self.last_roi_x = [None] * len(ROIS)
        self.last_band_x = [None] * len(SCAN_BANDS)
        self.last_valid_points = []
        self.lock_streak = 0
        self.miss_streak = 0
        self.width_scale = 1.0  # 在线自适应线宽比例（适应支架高度变化）

    def _detect_band_candidates(self, img, band_idx, roi):
        """在单个水平扫描带内执行局部自适应阈值 + 透视宽度门控检测。
        返回: (candidates, has_glare, l_thr, bg_l)
          candidate = (cx, cy, w, h, pixels, rect, score, is_rescue)
        """
        bx, by, bw, bh = roi
        yc = by + bh * 0.5
        exp_w = expected_line_width(yc) * self.width_scale

        st = img.get_statistics(roi=roi)
        # 用下四分位和上四分位均值估计干净背景亮度（完全抗黑线与局部高光）
        bg_l = 0.5 * (st.l_lq() + st.l_uq())
        if bg_l < st.l_mean():
            bg_l = float(st.l_mean())
        l_max = st.l_max()
        has_glare = (l_max >= GLARE_L_TRIGGER)

        # 暗区/镜头遮挡保护：背景整体过暗时不输出任何候选，避免把阴影当黑线导致乱跑
        if bg_l < MIN_BG_L:
            return [], has_glare, PRIMARY_L_MIN, bg_l

        # 档位 1：主阈值（干净高信噪比）
        l_thr = int(limit(bg_l * PRIMARY_L_RATIO, PRIMARY_L_MIN, PRIMARY_L_MAX) + 0.5)
        if (bg_l - l_thr) < 8.0:
            return [], has_glare, l_thr, bg_l
        thr_primary = (0, l_thr, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)

        # 反光区提高宽度门槛，防止只剩半边胶带的残片拉偏中心和拟合斜率
        width_ratio_req = GLARE_MIN_WIDTH_RATIO if has_glare else MIN_WIDTH_RATIO
        min_w_full = max(MIN_WIDTH_ABS, exp_w * width_ratio_req)
        max_w_full = min(MAX_WIDTH_ABS, exp_w * MAX_WIDTH_RATIO)
        min_px = max(55, int(min_w_full * bh * MIN_FILL_DENSITY))

        def eval_blobs(thr, is_rescue):
            blobs = img.find_blobs(
                [thr],
                roi=roi,
                x_stride=3,
                y_stride=2,
                pixels_threshold=min_px,
                area_threshold=max(40, int(min_w_full * 4)),
                merge=True,
                margin=4,
            )
            good = []
            for b in blobs:
                w = b.w()
                h = b.h()
                px = b.pixels()
                bx0 = b.x()
                # 0. 拒绝横跨整幅画面或贴死左右边界的大片阴影
                if bx0 <= 4 and (bx0 + w) >= (IMG_W - 4):
                    continue
                # 1. 宽度硬门控（杀地板接缝与反光窄残片）
                if w < min_w_full or w > max_w_full:
                    continue
                # 2. 平均水平厚度门控（杀斜细线）
                avg_thick = float(px) / max(1, h)
                if avg_thick < MIN_AVG_THICKNESS:
                    continue
                # 3. 垂直覆盖率与填充密度门控（杀碎斑点/空心框，放宽以尽早捕获入弯斜线角点）
                if h < bh * 0.30:
                    continue
                density = float(px) / max(1, w * h)
                if density < MIN_FILL_DENSITY:
                    continue
                # 4. 综合得分：宽度越接近预期 + 实心度越高 + 对比度越强，得分越高
                w_err = abs(w - exp_w) / max(8.0, exp_w)
                score = (1.5 - min(1.2, w_err)) * 40.0 + density * 30.0
                if is_rescue:
                    score *= 0.80
                good.append((float(b.cx()), float(b.cy()), w, h, px, b.rect(), score, is_rescue))
            return good

        cands = eval_blobs(thr_primary, False)

        # 档位 2：仅当主阈值未检出完整黑线且该带存在强反光时，尝试放宽 L 阈值捞回半反光黑线
        if (not cands) and has_glare and (bg_l >= 28.0):
            l_res = int(limit(bg_l * GLARE_RESCUE_RATIO, l_thr + 4, GLARE_RESCUE_MAX) + 0.5)
            if l_res > l_thr and (bg_l - l_res) >= GLARE_MIN_CONTRAST - 5:
                thr_rescue = (0, l_res, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)
                cands = eval_blobs(thr_rescue, True)
                if cands:
                    l_thr = l_res

        return cands, has_glare, l_thr, bg_l

    def _select_consistent_chain(self, band_cands_list):
        """从 8 条带的所有候选中选出空间最连续的一条主链（拒绝孤立干扰与跳变）。
        返回: dict {band_idx: selected_cand}
        """
        n_bands = len(SCAN_BANDS)
        # 为每条带的每个候选计算与其它带一致的支持度（RANSAC 思想的轻量 O(N^2) 链评分）
        chosen = {}
        all_nodes = []
        for b_idx in range(n_bands):
            yc = SCAN_BANDS[b_idx][1] + SCAN_BANDS[b_idx][3] * 0.5
            for c in band_cands_list[b_idx]:
                all_nodes.append((b_idx, yc, c))

        if not all_nodes:
            return chosen

        # 如果每条带最多只有 1 个候选，直接做一致性/离群点剔除即可
        # 先找全局最佳种子对或最高支持链
        best_chain = {}
        best_chain_score = -1e9

        # 枚举每个候选作为锚点，向其余带按几何斜率+历史位置贪心吸纳一致点
        for seed_b, seed_y, seed_c in all_nodes:
            # 尝试两个方向：直接作为单点锚（适配只有1条带可见的情况）
            chain = {seed_b: seed_c}
            score = seed_c[6]
            prev_x = self.last_band_x[seed_b]
            if prev_x is not None:
                dx_t = abs(seed_c[0] - prev_x)
                if dx_t <= MAX_TEMPORAL_JUMP:
                    score += max(0.0, 25.0 - dx_t * 0.25)
                else:
                    score -= 15.0

            # 向上和向下扩展链
            for step_dir in (-1, 1):
                cur_b = seed_b
                cur_x = seed_c[0]
                cur_y = seed_y
                b = seed_b + step_dir
                while 0 <= b < n_bands:
                    cands = band_cands_list[b]
                    if cands:
                        yb = SCAN_BANDS[b][1] + SCAN_BANDS[b][3] * 0.5
                        dy = abs(yb - cur_y)
                        max_dx = max(24.0, dy * MAX_ADJ_BAND_SLOPE)
                        best_nb = None
                        best_nb_sc = -1e9
                        for c in cands:
                            dx = abs(c[0] - cur_x)
                            if dx <= max_dx:
                                nb_sc = c[6] - dx * 0.45
                                pb = self.last_band_x[b]
                                if pb is not None and abs(c[0] - pb) <= MAX_TEMPORAL_JUMP:
                                    nb_sc += max(0.0, 15.0 - abs(c[0] - pb) * 0.15)
                                if nb_sc > best_nb_sc:
                                    best_nb_sc = nb_sc
                                    best_nb = c
                        if best_nb is not None:
                            chain[b] = best_nb
                            score += best_nb_sc + 20.0  # 连续命中奖励
                            cur_b = b
                            cur_x = best_nb[0]
                            cur_y = yb
                    b += step_dir

            if score > best_chain_score:
                best_chain_score = score
                best_chain = chain

        return best_chain

    def process(self, img, frame_id):
        started = time.ticks_ms()
        result = VisionResult(frame_id)

        band_cands_list = []
        band_glare = []
        l_thrs = []

        for b_idx, b in enumerate(SCAN_BANDS):
            roi = (b[0], b[1], b[2], b[3])
            cands, has_glare, l_thr, _ = self._detect_band_candidates(img, b_idx, roi)
            band_cands_list.append(cands)
            band_glare.append(has_glare)
            l_thrs.append(l_thr)
            if has_glare:
                result.glare_bands += 1

        if l_thrs:
            avg_l = int(sum(l_thrs) / float(len(l_thrs)) + 0.5)
            result.black_threshold = (0, avg_l, LAB_A_MIN, LAB_A_MAX, LAB_B_MIN, LAB_B_MAX)

        # 选出空间最连续的黑线链
        chain = self._select_consistent_chain(band_cands_list)

        # 收集高置信命中并更新在线宽度比例
        fit_pts = []
        width_ratios = []
        for b_idx in sorted(chain.keys()):
            c = chain[b_idx]
            cx, cy, w, h, px, rect, score, is_rescue = c
            result.band_hits.append((b_idx, cx, cy, w, rect))
            weight = 0.65 if is_rescue else 1.0
            fit_pts.append((cx, cy, weight))
            exp_w0 = expected_line_width(cy)
            if not is_rescue and exp_w0 > 1.0:
                r = w / exp_w0
                if 0.65 <= r <= 1.55:
                    width_ratios.append(r)

        if len(width_ratios) >= 2:
            avg_r = sum(width_ratios) / float(len(width_ratios))
            self.width_scale = limit(self.width_scale * 0.92 + avg_r * 0.08, 0.70, 1.45)

        # 对高置信点做加权直线拟合（同时保留离群检测）
        y_ref = 135.0
        fit_k = None
        fit_b = None
        if len(fit_pts) >= 2:
            fit_k, fit_b = _fit_weighted_line(fit_pts, y_ref)
            if fit_k is not None:
                # 剔除残差过大的孤立离群带（若点数 >= 3）
                if len(fit_pts) >= 3:
                    inlier_pts = []
                    for p in fit_pts:
                        pred_x = fit_k * (p[1] - y_ref) + fit_b
                        if abs(p[0] - pred_x) <= 22.0:
                            inlier_pts.append(p)
                    if len(inlier_pts) >= 2 and len(inlier_pts) < len(fit_pts):
                        fit_k, fit_b = _fit_weighted_line(inlier_pts, y_ref)
                result.has_fit = True
                result.fit_k = fit_k
                result.fit_b = fit_b

        # 组装 4 个主 ROI 的最终结果（带反光补全 + 自适应平滑）
        measured_main = {}
        for b_idx, c in chain.items():
            m_idx = SCAN_BANDS[b_idx][4]
            if m_idx is not None:
                measured_main[m_idx] = c

        final_points = []
        for m_idx, roi in enumerate(ROIS):
            if m_idx not in ACTIVE_ROI_SET:
                self.last_roi_x[m_idx] = None
                continue
            # 找到该主 ROI 对应的 scan band 索引
            b_idx = MAIN_ROI_TO_BAND[m_idx]
            yc = roi[1] + roi[3] * 0.5
            if m_idx in measured_main:
                c = measured_main[m_idx]
                raw_cx, raw_cy, rect = c[0], c[1], c[5]
                src_tag = "RESCUE" if c[7] else "MEAS"
                # 自适应时间平滑（直道/静止强抗抖，大幅移动不滞后）
                prev_x = self.last_roi_x[m_idx]
                if prev_x is not None and abs(raw_cx - prev_x) <= MAX_TEMPORAL_JUMP:
                    diff = abs(raw_cx - prev_x)
                    alpha = SMOOTH_ALPHA_STILL if diff < 3.5 else SMOOTH_ALPHA_MOVE
                    cx = prev_x + alpha * (raw_cx - prev_x)
                else:
                    cx = raw_cx
                self.last_roi_x[m_idx] = cx
                final_points.append((m_idx, cx, raw_cy, rect, src_tag))
            elif band_glare[b_idx] and result.has_fit and len(fit_pts) >= 2:
                # 仅在确实检测到镜面高光反光的 ROI 上进行几何补全！
                pred_x = fit_k * (yc - y_ref) + fit_b
                if 10.0 <= pred_x <= (IMG_W - 10.0):
                    # 要求到最近实测点的垂直距离合理（直道允许跨过长反光带，大斜率急弯自动收窄防止过外推）
                    max_extrap_dy = 65.0 if abs(fit_k) > 0.75 else 115.0
                    nearest_dy = min(abs(p[1] - yc) for p in fit_pts)
                    if nearest_dy <= max_extrap_dy:
                        prev_x = self.last_roi_x[m_idx]
                        if prev_x is not None and abs(pred_x - prev_x) <= MAX_TEMPORAL_JUMP:
                            diff = abs(pred_x - prev_x)
                            alpha = SMOOTH_ALPHA_STILL if diff < 3.5 else SMOOTH_ALPHA_MOVE
                            cx = prev_x + alpha * (pred_x - prev_x)
                        else:
                            cx = pred_x
                        self.last_roi_x[m_idx] = cx
                        final_points.append((m_idx, cx, yc, None, "GLARE_FILL"))
                    else:
                        self.last_roi_x[m_idx] = None
                else:
                    self.last_roi_x[m_idx] = None
            else:
                self.last_roi_x[m_idx] = None

        # 更新 8 带历史位置
        for b_idx in range(len(SCAN_BANDS)):
            if b_idx in chain:
                self.last_band_x[b_idx] = chain[b_idx][0]
            else:
                self.last_band_x[b_idx] = None

        # 瞬时单帧闪丢保护（仅在先前已稳定连续锁定 >= 5 帧时生效，最多保持 GLITCH_HOLD_FRAMES 帧）
        if final_points:
            self.lock_streak += 1
            self.miss_streak = 0
            self.last_valid_points = final_points
            result.points = final_points
        else:
            self.miss_streak += 1
            if self.lock_streak >= 5 and self.miss_streak <= GLITCH_HOLD_FRAMES and self.last_valid_points:
                result.points = [
                    (p[0], p[1], p[2], None, "HOLD") for p in self.last_valid_points
                ]
            else:
                self.lock_streak = 0
                self.last_valid_points = []
                result.points = []

        select_target(result)
        result.process_ms = time.ticks_diff(time.ticks_ms(), started)
        return result


# ==================== 五、控制器与 11 字节协议打包 ====================
class RecoveryContext:
    def __init__(self, now, entry, error, direction):
        self.started_ms = now
        self.entry_speed = entry.speed
        self.entry_steer = entry.steer
        self.last_speed = entry.speed
        self.last_steer = entry.steer
        self.last_error = error
        self.last_direction = direction
        self.lost_ms = 0
        self.state = {}


class CarController:
    def __init__(self, port=None, dry_run=True):
        self.port = port
        self.dry_run = dry_run
        self.last_command = stop_command()
        self.last_tracking = stop_command()
        self.last_frame = None
        self.last_error = None
        self.last_direction = 0
        self.ctx = None
        self.status = "WAIT_LINE"
        self.error_text = ""
        self.valid_streak = 0
        self.running = False
        self.reset_pid()

    def reset_pid(self):
        self.integral = 0.0
        self.previous_error = None
        self.previous_ms = None
        self.filtered_d = 0.0
        self.pid_p = 0.0
        self.pid_i = 0.0
        self.pid_d = 0.0

    def pid_steer(self, error):
        now = time.ticks_ms()
        dt_ms = time.ticks_diff(now, self.previous_ms) if self.previous_ms is not None else 0
        if dt_ms < 0 or dt_ms > PID_RESET_GAP_MS:
            self.reset_pid()
            dt_ms = 0
        dt = dt_ms * 0.001
        integral = self.integral if LINE_KI else 0.0
        derivative = self.filtered_d if LINE_KD else 0.0
        if dt > 0 and self.previous_error is not None:
            if LINE_KI:
                integral = limit(integral + error * dt, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT)
            if LINE_KD:
                raw = (error - self.previous_error) / dt
                derivative += PID_D_FILTER_ALPHA * (raw - derivative)
        if abs(error) <= ERROR_DEADBAND_DEG:
            p_err = 0.0
        else:
            p_err = (error - ERROR_DEADBAND_DEG) if error > 0 else (error + ERROR_DEADBAND_DEG)
        p = LINE_KP * p_err
        if abs(error) > CURVE_BOOST_DEG:
            extra_err = (error - CURVE_BOOST_DEG) if error > 0 else (error + CURVE_BOOST_DEG)
            p += CURVE_KP_EXTRA * extra_err
        d = LINE_KD * derivative
        total = p + LINE_KI * integral + d
        change = LINE_KI * (integral - self.integral)
        if (total > MAX_STEER and change > 0) or (total < -MAX_STEER and change < 0):
            integral = self.integral
        self.integral = integral
        self.filtered_d = derivative
        self.previous_error = error
        self.previous_ms = now
        # 误差为正（黑线在右）-> 前轮右转（负 rad）
        self.pid_p = -p
        self.pid_i = -LINE_KI * integral
        self.pid_d = -d
        return limit(self.pid_p + self.pid_i + self.pid_d, -MAX_STEER, MAX_STEER)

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
        checksum = 0
        for value in frame[:9]:
            checksum ^= value
        frame[9] = checksum
        return frame

    def send(self, command):
        command = checked_command(command)
        # 仅在普通巡线模式下限制单帧转向变化率；急转回线模式立即满舵响应
        if command.mode == MODE_NORMAL:
            delta = command.steer - self.last_command.steer
            if delta > MAX_STEER_STEP:
                command = MotionCommand(command.speed, self.last_command.steer + MAX_STEER_STEP, command.mode)
            elif delta < -MAX_STEER_STEP:
                command = MotionCommand(command.speed, self.last_command.steer - MAX_STEER_STEP, command.mode)
        frame = self.make_frame(command.speed, command.steer, command.mode)
        self.last_frame = frame
        # DRY_RUN 模式下绝不向底盘串口发送运动帧！
        if (not self.dry_run) and (self.port is not None):
            written = self.port.write(frame)
            if written != len(frame):
                raise OSError("UART short write")
        self.last_command = command
        return command

    def fault_stop(self, message):
        self.ctx = None
        self.last_tracking = stop_command()
        self.last_error = None
        self.last_direction = 0
        self.valid_streak = 0
        self.running = False
        self.reset_pid()
        self.status = "FAULT_STOP"
        self.error_text = str(message)
        return self.send(stop_command())

    def compute_target_speed(self, result):
        if not AUTO_CURVE_SLOWDOWN:
            return DRIVE_SPEED
        low_v = min(DRIVE_SPEED, CURVE_MIN_SPEED)
        high_v = max(DRIVE_SPEED, CURVE_MIN_SPEED)
        err_abs = abs(result.angle_deg) if result.angle_deg is not None else 0.0
        # NEAR 模式下绝不偷看远端 curve_deg 提前减速，避免掩盖近预瞄特性
        if LOOK_MODE == "NEAR":
            severity = max(0.0, (err_abs - 12.0) / 30.0)
        else:
            curv_abs = abs(result.curve_deg)
            severity = max(0.0, (err_abs - 8.0) / 28.0, (curv_abs - 10.0) / 28.0)
        severity = limit(severity, 0.0, 1.0)
        v = high_v - severity * (high_v - low_v)
        return limit(v, low_v, high_v)

    def update(self, result):
        now = time.ticks_ms()
        if result.valid:
            self.valid_streak += 1
            # 静止起步保护：需连续稳定识别 START_LOCK_FRAMES 帧后再发车，避免上电噪点误动
            if (not self.running) and (self.valid_streak < START_LOCK_FRAMES):
                self.status = "LOCKING"
                return self.send(stop_command())

            self.running = True
            if self.ctx is not None:
                self.ctx.state.clear()
                self.ctx = None
                self.reset_pid()
            steer = self.pid_steer(result.angle_deg)
            target_v = self.compute_target_speed(result)
            command = self.send(make_command(target_v, steer))
            self.last_tracking = MotionCommand(command.speed, command.steer)
            self.last_error = result.angle_deg
            if abs(command.steer) >= DIRECTION_MEMORY_STEER:
                self.last_direction = 1 if command.steer > 0 else -1
            elif result.angle_deg is not None and abs(result.angle_deg) >= 6.0:
                # 误差为正（黑线在右）-> 右转(-1)；误差为负（黑线在左）-> 左转(+1)
                self.last_direction = -1 if result.angle_deg > 0 else 1
            self.status = "TRACK"
            self.error_text = ""
            return command

        self.valid_streak = 0
        self.reset_pid()
        if not self.running:
            self.status = "WAIT_LINE"
            return self.send(stop_command())
        if self.ctx is None:
            self.ctx = RecoveryContext(now, self.last_tracking, self.last_error, self.last_direction)
        ctx = self.ctx
        ctx.lost_ms = max(0, time.ticks_diff(now, ctx.started_ms))
        ctx.last_speed = self.last_command.speed
        ctx.last_steer = self.last_command.steer
        try:
            value = recover_line(ctx.entry_speed, ctx.entry_steer, ctx.last_direction, ctx.lost_ms)
            if value is None:
                value = make_command(ctx.entry_speed, ctx.entry_steer)
            command = checked_command(value)
        except Exception as error:
            raise_if_user_stop(error)
            text = str(error)
            if self.status != "RECOVERY_ERROR" or text != self.error_text:
                print("# RECOVERY_ERROR", text)
            self.status = "RECOVERY_ERROR"
            self.error_text = text
            self.running = False
            return self.send(stop_command())
        if ctx.lost_ms >= RECOVER_TIMEOUT_MS:
            # 彻底丢线超时停车后回到等待黑线状态，再次见到黑线自动发车
            self.running = False
            self.last_direction = 0
            self.ctx = None
            self.status = "WAIT_LINE"
            return self.send(stop_command())
        self.status = "RECOVER"
        self.error_text = ""
        return self.send(command)

    def safe_stop(self, repeats=10):
        if self.dry_run or self.port is None:
            self.last_command = stop_command()
            return
        for _ in range(repeats):
            self.send(stop_command())
            time.sleep_ms(20)


# ==================== 六、日志与可视化叠加 ====================
CSV_HEADER = (
    "t_ms,frame,look,state,valid,error_deg,near_error_deg,far_error_deg,"
    "p_rad,i_rad,d_rad,speed_mps,steer_rad,mode,lost_ms,dt_ms,process_ms,"
    "target_roi,near_roi,far_roi,glare_bands,reason"
)


def csv_number(value):
    return "" if value is None else "%.4f" % value


def log_frame(elapsed, result, controller, command, dt):
    lost = controller.ctx.lost_ms if controller.ctx is not None else 0
    print(
        "%d,%d,%s,%s,%d,%s,%s,%s,%.5f,%.5f,%.5f,%.3f,%.4f,%d,%d,%d,%d,%s,%s,%s,%d,%s"
        % (
            elapsed,
            result.frame_id,
            LOOK_LABEL,
            controller.status,
            int(result.valid),
            csv_number(result.angle_deg),
            csv_number(result.near_error),
            csv_number(result.far_error),
            controller.pid_p,
            controller.pid_i,
            controller.pid_d,
            command.speed,
            command.steer,
            command.mode,
            lost,
            dt,
            result.process_ms,
            "" if result.target_roi is None else str(result.target_roi),
            "" if result.near_roi is None else str(result.near_roi),
            "" if result.far_roi is None else str(result.far_roi),
            result.glare_bands,
            result.reason,
        )
    )


def draw_debug(img, result, controller, command, dt):
    if SHOW_BINARY_PREVIEW:
        img.binary([result.black_threshold], invert=True)

    # 1. 画 4 个主 ROI 框（当前命中的目标 ROI 用红框高亮，未启用的用暗灰框）
    for m_idx, roi in enumerate(ROIS):
        if result.target_roi == m_idx:
            box_col = (255, 60, 60)
            box_th = 2
        elif m_idx in ACTIVE_ROI_SET:
            box_col = (120, 120, 120)
            box_th = 1
        else:
            box_col = (45, 45, 45)
            box_th = 1
        img.draw_rectangle(roi, color=box_col, thickness=box_th)

    # 2. 画所有 8 条扫描带的实测点（浅青色小框）
    for b_idx, cx, cy, w, rect in result.band_hits:
        if rect is not None:
            img.draw_rectangle(rect, color=(0, 220, 220), thickness=1)
        img.draw_circle(int(cx + 0.5), int(cy + 0.5), 3, color=(0, 255, 0), thickness=1)

    # 3. 画全局拟合中心线（黄色）
    if result.has_fit:
        x_top = int(limit(result.fit_k * (40.0 - 135.0) + result.fit_b, 0, IMG_W - 1))
        x_bot = int(limit(result.fit_k * (225.0 - 135.0) + result.fit_b, 0, IMG_W - 1))
        img.draw_line(x_top, 40, x_bot, 225, color=(255, 255, 0), thickness=2)

    # 4. 画主 ROI 最终输出点（绿色=实测，橙色=反光几何补全）
    for m_idx, cx, cy, rect, tag in result.points:
        col = (0, 255, 0) if tag in ("MEAS", "RESCUE") else (255, 160, 0)
        img.draw_cross(int(cx + 0.5), int(cy + 0.5), color=col, size=7, thickness=2)

    # 5. 画底部参考点到目标预瞄点的导航线（蓝色+红色大十字）
    if result.target_xy is not None:
        img.draw_line(
            TARGET_ORIGIN_X,
            TARGET_ORIGIN_Y,
            result.target_xy[0],
            result.target_xy[1],
            color=(0, 160, 255),
            thickness=2,
        )
        img.draw_cross(result.target_xy[0], result.target_xy[1], color=(255, 0, 0), size=9, thickness=2)

    # 6. 顶部 HUD 信息
    mode_tag = "DRY" if controller.dry_run else "TX"
    span_tag = str(ROI_SPAN_MODE).strip().upper()[:1]
    dy_tag = "" if ROI_Y_OFFSET == 0 else (" DY:%+d" % ROI_Y_OFFSET)
    rows = [
        "%s(%s)%s %s [%s]" % (LOOK_LABEL, span_tag, dy_tag, controller.status, mode_tag),
        "ERR:%s ROI:%s GLR:%d" % (csv_number(result.angle_deg), str(result.target_roi), result.glare_bands),
        "V:%.2f Z:%+.3f M:%d" % (command.speed, command.steer, command.mode),
        "DT:%dms PROC:%dms %s" % (dt, result.process_ms, result.reason),
    ]
    for i, text in enumerate(rows):
        img.draw_string(2, 2 + i * 14, text, color=(255, 40, 40), scale=1)


# ==================== 七、主程序入口（带传感器安全初始化） ====================
def init_camera_safe():
    """GC2145 安全初始化序列（严格避开 GRAYSCALE 溢出和 AWB 彩条坑）。"""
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

    controller = CarController(port=port, dry_run=DRY_RUN_NO_CHASSIS)
    try:
        controller.safe_stop(3)
        lcd.init()
        try:
            import image
            splash = image.Image(size=(lcd.width(), lcd.height()))
            splash.draw_string(24, 90, "TASK3 AUTO LINE FOLLOW", color=(0, 255, 180), scale=2)
            splash.draw_string(24, 125, "INIT CAMERA & UART2...", color=(255, 220, 80), scale=2)
            lcd.display(splash)
        except Exception:
            pass
        init_camera_safe()

        vision = AntiGlareLineVision()
        period = max(1, int(1000.0 / VISION_FPS + 0.5))
        last_cycle = None
        elapsed = 0
        frame_id = 0

        print(
            "# TASK3_VISION_NAV_V2 READY",
            LOOK_LABEL,
            "SPAN=" + str(ROI_SPAN_MODE),
            "ACTIVE=" + str(ACTIVE_ROI_TUPLE),
            "Y_OFF=" + str(ROI_Y_OFFSET),
            "DRY_RUN=" + str(DRY_RUN_NO_CHASSIS),
        )
        print("# PID", LINE_KP, LINE_KI, LINE_KD, "SPEED", DRIVE_SPEED)
        print(CSV_HEADER)

        while True:
            now = time.ticks_ms()
            if last_cycle is not None:
                remaining = period - time.ticks_diff(now, last_cycle)
                if remaining > 0:
                    time.sleep_ms(remaining)
            now = time.ticks_ms()
            dt = time.ticks_diff(now, last_cycle) if last_cycle is not None else 0
            elapsed += max(0, dt)
            last_cycle = now

            try:
                img = sensor.snapshot()
                if img is None:
                    raise OSError("no new camera image")
                result = vision.process(img, frame_id)
                command = controller.update(result)
            except Exception as error:
                raise_if_user_stop(error)
                print("# CAMERA_CONTROL_ERROR", error)
                controller.fault_stop(error)
                time.sleep_ms(20)
                frame_id += 1
                continue

            if frame_id % PRINT_INTERVAL == 0:
                log_frame(elapsed, result, controller, command, dt)

            if frame_id % LCD_INTERVAL == 0:
                try:
                    draw_debug(img, result, controller, command, dt)
                    lcd.display(img)
                except Exception as error:
                    raise_if_user_stop(error)
                    print("# DISPLAY_ERROR", error)

            if frame_id % GC_INTERVAL == 0:
                gc.collect()
            frame_id += 1

    except KeyboardInterrupt:
        print("# USER_STOP")
    finally:
        try:
            controller.safe_stop(15)
        finally:
            if port is not None:
                port.deinit()


if __name__ == "__main__":
    main()
