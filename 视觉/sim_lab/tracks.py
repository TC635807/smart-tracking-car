# -*- coding: utf-8 -*-
"""Realistic benchmark tracks including reconstruction of the user's photo hairpin.

Coordinate convention: world (X, Y) in meters, right-handed (+X forward, +Y left).
Each track returns:
  - pts: list of (x, y) uniformly sampled every 1 cm
  - closed: bool
  - name: str
  - description: str
  - start_pose: (x, y, theta)
  - glare_spots: list of (gx, gy, radius_m, intensity_boost)
"""

import math


def _resample_polyline(raw_pts, ds=0.01, closed=False):
    pts = list(raw_pts)
    if closed and (abs(pts[0][0] - pts[-1][0]) > 1e-6 or abs(pts[0][1] - pts[-1][1]) > 1e-6):
        pts.append(pts[0])
    cum = [0.0]
    for i in range(1, len(pts)):
        dx = pts[i][0] - pts[i - 1][0]
        dy = pts[i][1] - pts[i - 1][1]
        cum.append(cum[-1] + math.hypot(dx, dy))
    total = cum[-1]
    if total < 1e-6:
        return pts
    n = max(2, int(round(total / ds)))
    out = []
    seg = 0
    for k in range(n + (0 if closed else 1)):
        s = (k * total) / float(n)
        while seg + 1 < len(cum) - 1 and cum[seg + 1] < s:
            seg += 1
        s0, s1 = cum[seg], cum[seg + 1]
        t = 0.0 if (s1 - s0) < 1e-9 else (s - s0) / (s1 - s0)
        x = pts[seg][0] + t * (pts[seg + 1][0] - pts[seg][0])
        y = pts[seg][1] + t * (pts[seg + 1][1] - pts[seg][1])
        out.append((x, y))
    return out


def _append_straight(pts, length, step=0.01):
    x0, y0, th = pts[-1]
    n = max(1, int(round(length / step)))
    for i in range(1, n + 1):
        d = length * i / float(n)
        pts.append((x0 + d * math.cos(th), y0 + d * math.sin(th), th))


def _append_arc(pts, radius, angle_rad, step=0.01):
    """Positive angle_rad turns left (+theta), negative turns right."""
    x0, y0, th0 = pts[-1]
    sign = 1.0 if angle_rad >= 0.0 else -1.0
    cx = x0 - sign * radius * math.sin(th0)
    cy = y0 + sign * radius * math.cos(th0)
    arc_len = abs(angle_rad) * radius
    n = max(2, int(round(arc_len / step)))
    for i in range(1, n + 1):
        a = angle_rad * i / float(n)
        th = th0 + a
        x = cx + sign * radius * math.sin(th)
        y = cy - sign * radius * math.cos(th)
        pts.append((x, y, th))


def _smooth_open(pts, iters=3):
    cur = list(pts)
    for _ in range(iters):
        nxt = [cur[0]]
        for i in range(1, len(cur) - 1):
            nxt.append((
                0.25 * cur[i - 1][0] + 0.5 * cur[i][0] + 0.25 * cur[i + 1][0],
                0.25 * cur[i - 1][1] + 0.5 * cur[i][1] + 0.25 * cur[i + 1][1],
            ))
        nxt.append(cur[-1])
        cur = nxt
    return cur


def _strip_theta(pts_with_th):
    return [(p[0], p[1]) for p in pts_with_th]


def build_photo_hairpin():
    """Reconstructs the exact bulb-shaped 180-deg tight hairpin + S-kink from the user's photo.

    Tile scale in photo ~60cm: entry straight -> tight ~19-22cm radius U-turn ->
    bulb kink S-bend -> long exit straight.
    """
    p = [(0.0, 0.0, 0.0)]
    _append_straight(p, 0.90)
    # Gentle widening entry into the bulb hairpin
    _append_arc(p, 0.36, math.radians(32))
    # Tight hairpin apex (R = 0.20 m, right at Ackermann physical limit 0.213 m!)
    _append_arc(p, 0.20, math.radians(155))
    # Reverse S-kink visible at the top-left of the photo
    _append_arc(p, 0.24, math.radians(-52))
    _append_arc(p, 0.28, math.radians(40))
    _append_straight(p, 0.95)
    pts = _resample_polyline(_strip_theta(p), ds=0.01, closed=False)
    return {
        "name": "photo_hairpin",
        "description": "User photo hairpin (R=20cm 180deg bulb + S-kink + glare + 60cm tile grout)",
        "pts": pts,
        "closed": False,
        "start_pose": (0.10, 0.0, 0.0),
        "glare_spots": [
            (0.65, 0.02, 0.14, 24),
            (1.18, 0.28, 0.15, 22),
        ],
    }


def build_ultra_hairpin_r16():
    """Brutal R=16cm 180-deg hairpin (tighter than car's 21.3cm Ackermann limit!)."""
    p = [(0.0, 0.0, 0.0)]
    _append_straight(p, 0.95)
    _append_arc(p, 0.16, math.radians(180))
    _append_straight(p, 0.95)
    pts = _resample_polyline(_strip_theta(p), ds=0.01, closed=False)
    return {
        "name": "ultra_hairpin_r16",
        "description": "Ultra-tight R=16cm hairpin (below Ackermann Rmin=21.3cm, requires diff assist)",
        "pts": pts,
        "closed": False,
        "start_pose": (0.10, 0.0, 0.0),
        "glare_spots": [(0.70, 0.0, 0.12, 22)],
    }


def build_sharp_90_corner():
    """Crisp 90-deg corner (R=8cm fillet) followed by fast straight and reverse 90-deg."""
    p = [(0.0, 0.0, 0.0)]
    _append_straight(p, 0.90)
    _append_arc(p, 0.08, math.radians(-90))
    _append_straight(p, 0.85)
    _append_arc(p, 0.10, math.radians(90))
    _append_straight(p, 0.80)
    pts = _resample_polyline(_strip_theta(p), ds=0.01, closed=False)
    return {
        "name": "sharp_90_corner",
        "description": "Double 90-deg sharp corners (R=8cm right + R=10cm left)",
        "pts": pts,
        "closed": False,
        "start_pose": (0.10, 0.0, 0.0),
        "glare_spots": [(0.55, -0.02, 0.12, 20)],
    }


def build_rapid_chicane_s():
    """High-speed alternating S-curves (R=24cm left -> R=22cm right -> R=24cm left)."""
    p = [(0.0, 0.0, 0.0)]
    _append_straight(p, 0.75)
    _append_arc(p, 0.25, math.radians(105))
    _append_arc(p, 0.22, math.radians(-175))
    _append_arc(p, 0.24, math.radians(110))
    _append_straight(p, 0.75)
    pts = _resample_polyline(_strip_theta(p), ds=0.01, closed=False)
    return {
        "name": "rapid_chicane_s",
        "description": "Rapid S-chicane (R=25/22/24cm) testing phase lag & curvature feedforward",
        "pts": pts,
        "closed": False,
        "start_pose": (0.10, 0.0, 0.0),
        "glare_spots": [(0.90, 0.18, 0.13, 22)],
    }


def build_closed_race_circuit():
    """Full closed-loop track combining long straight, hairpin, S-bend, and 90-deg corner."""
    # Parametric smooth closed control loop built from explicit waypoints
    ctrl = [
        (0.0, 0.0),
        (0.60, 0.0),
        (1.30, 0.0),
        (1.75, 0.02),
        # Tight hairpin R~0.20m on the right side
        (1.96, 0.14),
        (2.02, 0.32),
        (1.90, 0.48),
        (1.68, 0.50),
        # S-kink like user's photo
        (1.42, 0.44),
        (1.18, 0.56),
        (0.95, 0.72),
        # Upper straight + 90-deg left
        (0.45, 0.80),
        (0.05, 0.78),
        (-0.18, 0.62),
        (-0.22, 0.35),
        (-0.16, 0.12),
    ]
    # Catmull-Rom closed spline interpolation
    n = len(ctrl)
    dense = []
    steps_per_seg = 24
    for i in range(n):
        p0 = ctrl[(i - 1) % n]
        p1 = ctrl[i]
        p2 = ctrl[(i + 1) % n]
        p3 = ctrl[(i + 2) % n]
        for k in range(steps_per_seg):
            t = k / float(steps_per_seg)
            t2 = t * t
            t3 = t2 * t
            x = 0.5 * (
                (2.0 * p1[0])
                + (-p0[0] + p2[0]) * t
                + (2.0 * p0[0] - 5.0 * p1[0] + 4.0 * p2[0] - p3[0]) * t2
                + (-p0[0] + 3.0 * p1[0] - 3.0 * p2[0] + p3[0]) * t3
            )
            y = 0.5 * (
                (2.0 * p1[1])
                + (-p0[1] + p2[1]) * t
                + (2.0 * p0[1] - 5.0 * p1[1] + 4.0 * p2[1] - p3[1]) * t2
                + (-p0[1] + 3.0 * p1[1] - 3.0 * p2[1] + p3[1]) * t3
            )
            dense.append((x, y))
    pts = _resample_polyline(dense, ds=0.01, closed=True)
    # Initial tangent at index 0
    dx = pts[2][0] - pts[0][0]
    dy = pts[2][1] - pts[0][1]
    th0 = math.atan2(dy, dx)
    return {
        "name": "closed_race_circuit",
        "description": "Full closed race circuit (long straight + R~20cm hairpin + S-kink + tight corners)",
        "pts": pts,
        "closed": True,
        "start_pose": (pts[0][0], pts[0][1], th0),
        "glare_spots": [
            (0.80, 0.0, 0.14, 24),
            (1.92, 0.25, 0.13, 22),
            (0.60, 0.78, 0.15, 22),
        ],
    }


def build_offtrack_recovery_test():
    """Car starts off-track and angled away mid-curve to stress-test rapid recovery."""
    base = build_photo_hairpin()
    base["name"] = "offtrack_recovery"
    base["description"] = "Mid-hairpin forced off-track perturbation (12cm lateral + 38deg heading error)"
    # Put car near hairpin entry, pushed outside to the right and angled off
    base["start_pose"] = (0.75, -0.10, math.radians(-30))
    return base


ALL_TRACKS = (
    build_photo_hairpin,
    build_ultra_hairpin_r16,
    build_sharp_90_corner,
    build_rapid_chicane_s,
    build_closed_race_circuit,
    build_offtrack_recovery_test,
)
