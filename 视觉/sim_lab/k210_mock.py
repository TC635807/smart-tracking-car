# -*- coding: utf-8 -*-
"""Lightweight CanMV/MaixPy K210 runtime mock for offline simulation.

Implements pixel-accurate `image.Image` (get_statistics, find_blobs, draw_*)
and `time` (`ticks_ms`, `ticks_diff`, `sleep_ms`) so `src/final_task.py` and
`src/task3_vision_nav.py` run unmodified inside the simulator.
"""

import math
from collections import deque


class SimClock:
    def __init__(self):
        self.now_ms = 0

    def advance(self, dt_ms):
        self.now_ms += int(round(dt_ms))

    def ticks_ms(self):
        return self.now_ms

    @staticmethod
    def ticks_diff(a, b):
        return a - b

    def sleep_ms(self, ms):
        pass


SIM_CLOCK = SimClock()


def patch_time_module(mod):
    """Ensure standard Python `time` module has MicroPython ticks helpers."""
    mod.ticks_ms = SIM_CLOCK.ticks_ms
    mod.ticks_diff = SIM_CLOCK.ticks_diff
    mod.sleep_ms = SIM_CLOCK.sleep_ms


class MockStats:
    __slots__ = ("_lq", "_uq", "_mean", "_max", "_min")

    def __init__(self, lq, uq, mean, lmax, lmin):
        self._lq = lq
        self._uq = uq
        self._mean = mean
        self._max = lmax
        self._min = lmin

    def l_lq(self):
        return self._lq

    def l_uq(self):
        return self._uq

    def l_mean(self):
        return self._mean

    def l_max(self):
        return self._max

    def l_min(self):
        return self._min


class MockBlob:
    __slots__ = ("_x", "_y", "_w", "_h", "_cx", "_cy", "_pixels")

    def __init__(self, x, y, w, h, cx, cy, pixels):
        self._x = x
        self._y = y
        self._w = w
        self._h = h
        self._cx = cx
        self._cy = cy
        self._pixels = pixels

    def x(self):
        return self._x

    def y(self):
        return self._y

    def w(self):
        return self._w

    def h(self):
        return self._h

    def cx(self):
        return self._cx

    def cy(self):
        return self._cy

    def pixels(self):
        return self._pixels

    def rect(self):
        return (self._x, self._y, self._w, self._h)


class MockImage:
    """320x240 grayscale-L synthetic image with CanMV-compatible API.

    Pixel values store CIE-L luminance directly in [0, 100] (matching CanMV LAB L).
    """

    def __init__(self, width=320, height=240, fill_l=74):
        self._w = width
        self._h = height
        self.buf = bytearray([fill_l]) * (width * height)

    def width(self):
        return self._w

    def height(self):
        return self._h

    def get_pixel(self, x, y):
        if 0 <= x < self._w and 0 <= y < self._h:
            return self.buf[y * self._w + x]
        return 74

    def get_statistics(self, roi=None):
        if roi is None:
            rx, ry, rw, rh = 0, 0, self._w, self._h
        else:
            rx, ry, rw, rh = roi
        x0 = max(0, int(rx))
        y0 = max(0, int(ry))
        x1 = min(self._w, int(rx + rw))
        y1 = min(self._h, int(ry + rh))
        if x1 <= x0 or y1 <= y0:
            return MockStats(0, 0, 0, 0, 0)

        hist = [0] * 101
        buf = self.buf
        W = self._w
        total = 0
        s = 0
        lmin = 100
        lmax = 0
        # Stride-2 sampling is accurate and fast
        for y in range(y0, y1, 2):
            row_off = y * W
            for x in range(x0, x1, 2):
                v = buf[row_off + x]
                if v > 100:
                    v = 100
                hist[v] += 1
                s += v
                total += 1
                if v < lmin:
                    lmin = v
                if v > lmax:
                    lmax = v
        if total == 0:
            return MockStats(0, 0, 0, 0, 0)

        q25_t = total * 0.25
        q75_t = total * 0.75
        acc = 0
        lq = lmin
        uq = lmax
        got_lq = False
        for v in range(101):
            acc += hist[v]
            if (not got_lq) and acc >= q25_t:
                lq = v
                got_lq = True
            if acc >= q75_t:
                uq = v
                break
        mean = s / float(total)
        return MockStats(lq, uq, mean, lmax, lmin)

    def find_blobs(
        self,
        thresholds,
        roi=None,
        x_stride=2,
        y_stride=1,
        pixels_threshold=10,
        area_threshold=10,
        merge=False,
        margin=0,
    ):
        if not thresholds:
            return []
        l_lo, l_hi = thresholds[0][0], thresholds[0][1]
        if roi is None:
            rx, ry, rw, rh = 0, 0, self._w, self._h
        else:
            rx, ry, rw, rh = roi
        x0 = max(0, int(rx))
        y0 = max(0, int(ry))
        x1 = min(self._w, int(rx + rw))
        y1 = min(self._h, int(ry + rh))
        if x1 <= x0 or y1 <= y0:
            return []

        xs = max(1, int(x_stride))
        ys = max(1, int(y_stride))
        gw = (x1 - x0 + xs - 1) // xs
        gh = (y1 - y0 + ys - 1) // ys
        if gw <= 0 or gh <= 0:
            return []

        buf = self.buf
        W = self._w
        # Build binary grid
        grid = bytearray(gw * gh)
        has_any = False
        for gy in range(gh):
            py = y0 + gy * ys
            row_off = py * W
            g_off = gy * gw
            for gx in range(gw):
                v = buf[row_off + x0 + gx * xs]
                if l_lo <= v <= l_hi:
                    grid[g_off + gx] = 1
                    has_any = True
        if not has_any:
            return []

        visited = bytearray(gw * gh)
        cell_area = xs * ys
        raw_blobs = []
        q = deque()
        for gy in range(gh):
            g_off = gy * gw
            for gx in range(gw):
                idx = g_off + gx
                if grid[idx] and not visited[idx]:
                    visited[idx] = 1
                    q.append((gx, gy))
                    min_gx = max_gx = gx
                    min_gy = max_gy = gy
                    sum_gx = 0
                    sum_gy = 0
                    cnt = 0
                    while q:
                        cx_g, cy_g = q.popleft()
                        cnt += 1
                        sum_gx += cx_g
                        sum_gy += cy_g
                        if cx_g < min_gx:
                            min_gx = cx_g
                        elif cx_g > max_gx:
                            max_gx = cx_g
                        if cy_g < min_gy:
                            min_gy = cy_g
                        elif cy_g > max_gy:
                            max_gy = cy_g
                        # 8-connectivity
                        for dy_g in (-1, 0, 1):
                            ny = cy_g + dy_g
                            if 0 <= ny < gh:
                                n_off = ny * gw
                                for dx_g in (-1, 0, 1):
                                    if dx_g == 0 and dy_g == 0:
                                        continue
                                    nx = cx_g + dx_g
                                    if 0 <= nx < gw:
                                        n_idx = n_off + nx
                                        if grid[n_idx] and not visited[n_idx]:
                                            visited[n_idx] = 1
                                            q.append((nx, ny))
                    bx0 = x0 + min_gx * xs
                    bx1 = min(x1, x0 + (max_gx + 1) * xs)
                    by0 = y0 + min_gy * ys
                    by1 = min(y1, y0 + (max_gy + 1) * ys)
                    px_cnt = cnt * cell_area
                    cx_f = x0 + (sum_gx / float(cnt)) * xs + (xs - 1) * 0.5
                    cy_f = y0 + (sum_gy / float(cnt)) * ys + (ys - 1) * 0.5
                    raw_blobs.append([bx0, by0, bx1, by1, cx_f * px_cnt, cy_f * px_cnt, px_cnt])

        if merge and len(raw_blobs) > 1:
            merged = True
            m = int(margin)
            while merged:
                merged = False
                out = []
                used = [False] * len(raw_blobs)
                for i in range(len(raw_blobs)):
                    if used[i]:
                        continue
                    a = list(raw_blobs[i])
                    used[i] = True
                    for j in range(i + 1, len(raw_blobs)):
                        if used[j]:
                            continue
                        b = raw_blobs[j]
                        if (
                            a[0] - m <= b[2]
                            and b[0] - m <= a[2]
                            and a[1] - m <= b[3]
                            and b[1] - m <= a[3]
                        ):
                            a[0] = min(a[0], b[0])
                            a[1] = min(a[1], b[1])
                            a[2] = max(a[2], b[2])
                            a[3] = max(a[3], b[3])
                            a[4] += b[4]
                            a[5] += b[5]
                            a[6] += b[6]
                            used[j] = True
                            merged = True
                    out.append(a)
                raw_blobs = out

        results = []
        for b in raw_blobs:
            w = max(1, b[2] - b[0])
            h = max(1, b[3] - b[1])
            px_cnt = b[6]
            if px_cnt >= pixels_threshold and (w * h) >= area_threshold:
                results.append(
                    MockBlob(
                        b[0],
                        b[1],
                        w,
                        h,
                        int(round(b[4] / float(px_cnt))),
                        int(round(b[5] / float(px_cnt))),
                        px_cnt,
                    )
                )
        return results

    # Drawing stubs (no-ops during headless simulation)
    def draw_rectangle(self, *args, **kwargs):
        pass

    def draw_circle(self, *args, **kwargs):
        pass

    def draw_line(self, *args, **kwargs):
        pass

    def draw_cross(self, *args, **kwargs):
        pass

    def draw_string(self, *args, **kwargs):
        pass

    def binary(self, *args, **kwargs):
        pass
