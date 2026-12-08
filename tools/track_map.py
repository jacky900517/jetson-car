#!/usr/bin/env python3
"""Draw an F1-style 2D map of the track from the run logs (encoder distance + gyro heading).

Every run log in ~/Datasets/jetson-car-runs with two timing-sensor passes holds one complete lap.
Each lap is dead-reckoned (distance = mean of the two encoders × cos(pitch), direction = gyro
heading; a right turn increases the heading), the gyro gain is trimmed so the lap turns exactly
720° (the track is a double loop) and the remaining closure error is spread along the lap. The
laps are resampled by lap fraction, averaged and smoothed; corners are the stretches where the
heading changes fast, numbered from the start/finish line in driving order.

Landmarks from the log: the timing sensor (start/finish), the climb and the descent (the elevated
section between them passes over two ground stretches: the tunnels), and the figure-8 crossing
(the two ground branches cross at grade once; the camera sees it twice per lap).

    python3 tools/track_map.py                      # writes cv-drive/track-map.svg
    python3 tools/track_map.py --ticks-per-m 1000   # adds metres to the scale and the lap length
    python3 tools/track_map.py --png                # also renders a PNG with Chrome headless
    python3 tools/track_map.py --clean --png        # map + corner numbers only → cv-drive/track-map-clean.svg
    python3 tools/track_map.py --clean --lengths --png --output cv-drive/track-map-lengths.svg  # + measured lengths
"""
import argparse
import glob
import json
import math
import os
import subprocess
import sys
from pathlib import Path

RUNS = Path.home() / "Datasets" / "jetson-car-runs"
OUTPUT = Path(__file__).resolve().parent.parent / "cv-drive" / "track-map.svg"
N = 720                  # points per lap after resampling
SMOOTH = 4               # ± points averaged for the drawn path
CURV_SMOOTH = 5          # ± points averaged for the heading rate
CORNER_RATE = 1.2        # degrees per point: above this the car is in a corner
CORNER_MIN_DEG = 22      # a corner must turn at least this much
CORNER_GAP = 10          # corner stretches closer than this (points) are one corner
DIP_PEAK = 2.5           # deg per point: a peak of the rate that can bound a dip
DIP_RATIO = .45          # a dip below this × the lower neighbouring peak splits the corner
MAX_SINGLE = 110         # degrees: a corner turning more than this is numbered as several corners
# Measured section lengths (--lengths, 2026-11-18): the user's tape measurements, 67.0 m in all; the lap is ~70 m and
# the corners carry the error, so the missing 3.0 m is spread over the 12 corners (+0.25 m each). Bounds are lap-map
# positions (cv-drive/lap-map.json ticks, timing sensor at 76175 of 242878): name, from, to, measured m, corners.
LAP_TICKS, SENSOR_TICKS, LAP_METRES = 242878, 76175, 70.0
SEGMENTS = [("T12 後直道", 53720, 87860, 10.3, 0), ("T01–T02", 87860, 101780, 3.3, 2),
            ("T02–T03 直道", 101780, 143580, 11.8, 0), ("T03–T04", 143580, 160890, 4.3, 2),
            ("T04 直道", 160890, 184200, 7.4, 0), ("T05–T09", 184200, 224100, 9.8, 5),
            ("上坡段", 224100, 242260, 5.1, 0), ("T10 捷徑", 242260, 5740, 2.2, 1),
            ("虛線到下坡底", 5740, 25400, 5.4, 0), ("T11–T12", 25400, 53720, 7.4, 2)]


def segment_lengths():
    """[(name, start fraction, end fraction, metres)] with the corners' share of the missing length added."""
    measured, corners = sum(s[3] for s in SEGMENTS), sum(s[4] for s in SEGMENTS)
    per = (LAP_METRES - measured) / corners
    frac = lambda p: ((p - SENSOR_TICKS) % LAP_TICKS) / LAP_TICKS
    return [(n, frac(a), frac(b), m + c * per) for n, a, b, m, c in SEGMENTS]


SECTOR_COLORS = ["#ff2d2d", "#38b6ff", "#ffd43b"]
BG, TRACK, LABEL_BG = "#15151e", "#2a2a3a", "#0b0b14"
FONT = "'Helvetica Neue', Arial, 'PingFang TC', 'Noto Sans CJK TC', sans-serif"


def delta(value, reference):
    return ((value - reference + 2**31) & 0xffffffff) - 2**31


def load_lap(path):
    """Dead-reckon the lap between the two sensor passes; None when the log has no full lap."""
    data = json.load(open(path))
    passes = data.get("sensor_passes") or []
    rows = [x for x in data["entries"] if x.get("a") is not None and x.get("hd") is not None]
    if len(passes) < 2 or not rows:
        return None
    i0 = next(i for i, r in enumerate(rows) if r["t"] >= passes[0])
    i1 = next(i for i, r in enumerate(rows) if r["t"] >= passes[1])
    seg = rows[i0:i1 + 1]
    hd0 = seg[0]["hd"]
    gain = seg[-1]["hd"] - hd0
    k = 720.0 / gain if abs(gain) > 600 else 1.0
    pts, dist, x, y = [(0.0, 0.0)], [0.0], 0.0, 0.0
    for a, b in zip(seg, seg[1:]):
        ds = (abs(delta(b["a"], a["a"])) + abs(delta(b["b"], a["b"]))) / 2 * math.cos(math.radians(b.get("pitch") or 0.0))
        h = math.radians(-((a["hd"] + b["hd"]) / 2 - hd0) * k)   # right turn = clockwise, y up
        x += ds * math.cos(h)
        y += ds * math.sin(h)
        pts.append((x, y))
        dist.append(dist[-1] + ds)
    length = dist[-1]
    ex, ey = pts[-1]
    pts = [(px - ex * s / length, py - ey * s / length) for (px, py), s in zip(pts, dist)]

    def first(test):
        for j in range(len(seg)):
            if test(seg[j]) and (j == 0 or not test(seg[j - 1])):
                return dist[j] / length

    def last_end(test):
        ends = [j for j in range(1, len(seg)) if not test(seg[j]) and test(seg[j - 1])]
        return dist[ends[-1]] / length if ends else None

    marks = dict(shortcut=first(lambda r: r.get("mode") == "shortcut"),
                 climb=first(lambda r: r.get("slope") == "up"),
                 descent=first(lambda r: r.get("slope") == "down"),
                 descent_end=last_end(lambda r: r.get("slope") == "down"),
                 crossings=[dist[j] / length for j in range(len(seg))
                            if seg[j].get("cr") and (j == 0 or not seg[j - 1].get("cr"))])
    resampled, j = [], 0
    for i in range(N):
        target = length * i / N
        while dist[j + 1] < target:
            j += 1
        f = (target - dist[j]) / ((dist[j + 1] - dist[j]) or 1)
        resampled.append((pts[j][0] + (pts[j + 1][0] - pts[j][0]) * f, pts[j][1] + (pts[j + 1][1] - pts[j][1]) * f))
    return dict(file=os.path.basename(path), length=length, gain=gain, lap_time=passes[1] - passes[0],
                pts=resampled, marks=marks)


def mean_path(laps):
    pts = [(sum(l["pts"][i][0] for l in laps) / len(laps), sum(l["pts"][i][1] for l in laps) / len(laps)) for i in range(N)]
    spread = [max(math.hypot(l["pts"][i][0] - pts[i][0], l["pts"][i][1] - pts[i][1]) for l in laps) for i in range(N)]
    smooth = []
    for i in range(N):
        xs = [pts[(i + d) % N] for d in range(-SMOOTH, SMOOTH + 1)]
        smooth.append((sum(p[0] for p in xs) / len(xs), sum(p[1] for p in xs) / len(xs)))
    return smooth, spread


def headings(pts):
    """Heading of each point (deg, y up) and its smoothed rate of change (deg per point, + = right)."""
    head, prev = [], None
    for i in range(N):
        a, b = pts[(i - 1) % N], pts[(i + 1) % N]
        h = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        if prev is not None:
            while h - prev > 180:
                h -= 360
            while h - prev < -180:
                h += 360
        head.append(h)
        prev = h
    rate = []
    for i in range(N):
        d = head[(i + 1) % N] - head[(i - 1) % N]
        d = (d + 180) % 360 - 180   # the loop closes 720° away in the unwrapped series
        rate.append(d / 2)
    out = []
    for i in range(N):
        v = [rate[(i + d) % N] for d in range(-CURV_SMOOTH, CURV_SMOOTH + 1)]
        out.append(-sum(v) / len(v))  # + = right turn
    return head, out


def split_at_dips(rate, a, b):
    """One long stretch is several corners: cut at dips of the heading rate, and a corner that still
    turns more than MAX_SINGLE is cut into equal-turn parts (snapped to a local minimum when near)."""
    v = [abs(rate[i % N]) for i in range(a, b + 1)]
    minima = [k for k in range(1, len(v) - 1) if v[k] <= v[k - 1] and v[k] <= v[k + 1]]
    peaks = [k for k in range(1, len(v) - 1) if v[k] >= v[k - 1] and v[k] >= v[k + 1] and v[k] >= DIP_PEAK]
    cuts = []
    for p, q in zip(peaks, peaks[1:]):
        k = min(range(p, q + 1), key=lambda i: v[i])
        if v[k] < DIP_RATIO * min(v[p], v[q]) and (not cuts or k - cuts[-1] > CORNER_GAP):
            cuts.append(k)
    edges = [0] + cuts + [len(v) - 1]
    parts = []
    for lo, hi in zip(edges, edges[1:]):
        total = sum(v[lo:hi + 1])
        n = max(1, math.ceil(total / MAX_SINGLE))
        acc, cut, k = 0., [], lo
        for m in range(1, n):
            while acc < total * m / n and k < hi:
                acc += v[k]
                k += 1
            near = [j for j in minima if lo + CORNER_GAP < j < hi - CORNER_GAP and abs(j - k) <= (hi - lo) * .15]
            cut.append(min(near, key=lambda j: v[j]) if near else k)
        for x, y in zip([lo] + cut, cut + [hi]):
            parts.append((a + x, a + y))
    return parts


def find_corners(rate):
    inside = [abs(r) > CORNER_RATE for r in rate]
    # stretches on the circular index
    start = next((i for i in range(N) if not inside[i]), None)
    if start is None:
        return []
    stretches, i = [], start
    for step in range(N):
        j = (start + step) % N
        if inside[j] and not inside[(j - 1) % N]:
            k = j
            while inside[(k + 1) % N]:
                k += 1
            stretches.append([j, k])
    merged = []
    for s in stretches:
        if merged and s[0] - merged[-1][1] <= CORNER_GAP:
            merged[-1][1] = s[1]
        else:
            merged.append(s)
    corners = []
    for a, b in merged:
        for lo, hi in split_at_dips(rate, a, b):
            total = sum(rate[i % N] for i in range(lo, hi + 1))
            if abs(total) >= CORNER_MIN_DEG:
                apex = max(range(lo, hi + 1), key=lambda i: abs(rate[i % N])) % N
                corners.append(dict(start=lo % N, end=hi % N, apex=apex, turn=total))
    corners.sort(key=lambda c: c["start"])
    return corners


def intersections(pts, range_a, range_b):
    """Crossings between two index ranges of the closed path (fraction pairs)."""
    def seg(i):
        return pts[i % N], pts[(i + 1) % N]

    def cross(p, q):
        (x1, y1), (x2, y2) = p
        (x3, y3), (x4, y4) = q
        den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
        if abs(den) < 1e-9:
            return None
        t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den
        u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / den
        if 0 <= t <= 1 and 0 <= u <= 1:
            return (x1 + t * (x2 - x1), y1 + t * (y2 - y1))
    found = []
    for i in range(*range_a):
        for j in range(*range_b):
            if abs((i - j) % N) < 3 or abs((j - i) % N) < 3:
                continue
            p = cross(seg(i), seg(j))
            if p:
                found.append((i % N, j % N, p))
    return found


def fmt(v):
    return f"{v:.1f}"


class Placer:
    """Puts labels in free space near their anchor: away from the track and from other labels."""

    def __init__(self, track_px, W, H):
        self.track, self.W, self.H, self.boxes = track_px, W, H, []

    def clearance(self, x, y, w, h):
        best = 1e9
        for px, py in self.track:
            dx = max(x - w / 2 - px, 0, px - x - w / 2)
            dy = max(y - h / 2 - py, 0, py - y - h / 2)
            best = min(best, dx * dx + dy * dy)
            if best == 0:
                return 0
        best = math.sqrt(best)
        for bx, by, bw, bh in self.boxes:
            dx = max(x - w / 2 - (bx + bw / 2), 0, bx - bw / 2 - x - w / 2)
            dy = max(y - h / 2 - (by + bh / 2), 0, by - bh / 2 - y - h / 2)
            best = min(best, math.hypot(dx, dy))
        return best

    def place(self, ax, ay, w, h, dists=(58, 84, 112, 144), prefer=None, want=14):
        """Centre of the label box; `prefer` = (ux, uy) unit vector the label should lie towards."""
        best = None
        for d in dists:
            for k in range(16):
                ang = k * math.pi / 8
                ux, uy = math.cos(ang), math.sin(ang)
                if prefer and ux * prefer[0] + uy * prefer[1] < .25:
                    continue
                x, y = ax + ux * d, ay + uy * d
                if not (w / 2 + 6 < x < self.W - w / 2 - 6 and h / 2 + 6 < y < self.H - h / 2 - 6):
                    continue
                c = min(self.clearance(x, y, w, h), want) - d * .02
                if best is None or c > best[0]:
                    best = (c, x, y, d)
            if best and best[0] >= want - dists[0] * .02:
                break
        if best is None:
            best = (0, ax + (prefer[0] if prefer else 0) * dists[0], ay + (prefer[1] if prefer else 1) * dists[0], dists[0])
        self.boxes.append((best[1], best[2], w, h))
        return best[1], best[2], best[3]


def build_svg(pts, spread, laps, corners, rate, marks, ticks_per_m=None, clean=False, lengths=None):
    W, H, M = 1800, 1150, 120
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    sc = min((W - 2 * M) / (x1 - x0), (H - 2 * M - 60) / (y1 - y0))
    ox, oy = (W - (x1 - x0) * sc) / 2, 50 + (H - 50 - (y1 - y0) * sc) / 2

    def T(p):
        return (ox + (p[0] - x0) * sc, H - oy - (p[1] - y0) * sc)

    def path(a, b, closed=False):
        idx = range(a, b + 1) if b >= a else list(range(a, N)) + list(range(0, b + 1))
        d = "M" + " L".join(f"{T(pts[i % N])[0]:.1f},{T(pts[i % N])[1]:.1f}" for i in idx)
        return d + (" Z" if closed else "")

    def along(i):  # unit travel direction in screen space (y down)
        a, b = T(pts[(i - 2) % N]), T(pts[(i + 2) % N])
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy) or 1
        return (dx / n, dy / n)

    def left(i):  # unit vector to the left of travel, screen space
        dx, dy = along(i)
        return (dy, -dx)

    def frac_idx(f):
        return int(round(f * N)) % N

    track_px = [T(p) for p in pts]
    placer = Placer(track_px, W, H)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="{FONT}">',
           f'<rect width="{W}" height="{H}" fill="{BG}"/>']
    labels = []  # drawn last, over the track

    def label(ax, ay, text, size=19, fill="#ffffff", prefer=None, weight=700, box=False, leader=True):
        if clean:
            return
        w, h = size * .62 * sum(1.6 if ord(c) > 255 else 1 for c in text) + 12, size + 12
        x, y, d = placer.place(ax, ay, w, h, prefer=prefer)
        if leader and d > 60:
            ex, ey = x - (x - ax) * (w / 2) / max(abs(x - ax), 1e-6) if abs(x - ax) * h > abs(y - ay) * w else x - (x - ax) * (h / 2) / max(abs(y - ay), 1e-6), \
                     y - (y - ay) * (h / 2) / max(abs(y - ay), 1e-6) if abs(x - ax) * h <= abs(y - ay) * w else y - (y - ay) * (w / 2) / max(abs(x - ax), 1e-6)
            labels.append(f'<line x1="{ax:.1f}" y1="{ay:.1f}" x2="{ex:.1f}" y2="{ey:.1f}" stroke="{fill}" stroke-width="2" opacity=".8"/>')
        if box:
            labels.append(f'<rect x="{x - w / 2:.1f}" y="{y - h / 2:.1f}" width="{w:.1f}" height="{h:.1f}" rx="6" fill="{LABEL_BG}" stroke="{fill}" stroke-width="1.5"/>')
        labels.append(f'<text x="{x:.1f}" y="{y + size * .36:.1f}" fill="{fill}" font-size="{size}" font-weight="{weight}" text-anchor="middle">{text}</text>')

    lap_len = sum(l["length"] for l in laps) / len(laps)
    climb, descent_end = frac_idx(marks["climb"]), frac_idx(marks["descent_end"])
    tunnels = sorted((t for t in intersections(pts, (climb, descent_end), (descent_end, climb + N)) if not (climb <= t[1] <= descent_end)),
                     key=lambda t: t[1])
    # sectors: start → under tunnel 2 → the shortcut turn (entry) → finish
    shortcut = next((c["start"] for c in corners if c["start"] <= frac_idx(marks["shortcut"]) <= c["end"]), frac_idx(marks["shortcut"]))
    s1 = tunnels[1][1] if len(tunnels) > 1 else N // 3
    sectors = [(0, s1), (s1, shortcut), (shortcut, N)]
    track_w = 26
    # ground track: wide dark band + sector colours
    out.append(f'<path d="{path(0, N - 1, True)}" fill="none" stroke="{TRACK}" stroke-width="{track_w}" stroke-linejoin="round" stroke-linecap="round"/>')
    for (a, b), col in zip(sectors, SECTOR_COLORS):
        out.append(f'<path d="{path(a, b % N)}" fill="none" stroke="{col}" stroke-width="6" stroke-linejoin="round" stroke-linecap="round"/>')
    # the elevated section, drawn over the ground with a light edge
    out.append(f'<path d="{path(climb, descent_end)}" fill="none" stroke="#e8e8f0" stroke-width="{track_w + 8}" stroke-linejoin="round" stroke-linecap="round"/>')
    out.append(f'<path d="{path(climb, descent_end)}" fill="none" stroke="{TRACK}" stroke-width="{track_w}" stroke-linejoin="round" stroke-linecap="round"/>')
    for (a, b), col in zip(sectors, SECTOR_COLORS):
        lo, hi = max(a, climb), min(b, descent_end)
        if lo < hi:
            out.append(f'<path d="{path(lo, hi % N)}" fill="none" stroke="{col}" stroke-width="6" stroke-linejoin="round" stroke-linecap="round"/>')
    # the shortcut turn is a dashed line
    cut = next((c for c in corners if c["start"] <= frac_idx(marks["shortcut"]) <= c["end"]), None)
    if cut:
        col = next(col for (a, b), col in zip(sectors, SECTOR_COLORS) if a <= cut["apex"] < b)
        out.append(f'<path d="{path(cut["start"], cut["end"])}" fill="none" stroke="{TRACK}" stroke-width="8" stroke-linecap="butt"/>')
        out.append(f'<path d="{path(cut["start"], cut["end"])}" fill="none" stroke="{col}" stroke-width="6" stroke-dasharray="12 10" stroke-linecap="butt"/>')
    # start / finish line, flag and direction arrow
    lx, ly = left(0)
    p = T(pts[0])
    out.append(f'<line x1="{p[0] + lx * 22:.1f}" y1="{p[1] + ly * 22:.1f}" x2="{p[0] - lx * 22:.1f}" y2="{p[1] - ly * 22:.1f}" stroke="#ffffff" stroke-width="6"/>')
    fx, fy = p[0] + lx * 46, p[1] + ly * 46
    out.append(flag(fx - 18, fy - 12, 36, 24))
    placer.boxes.append((fx, fy, 40, 28))
    label(fx, fy, "起點／終點 · 計時感測器", prefer=(lx, ly))
    dx, dy = along(16)
    ax, ay = T(pts[16])
    ax, ay = ax - lx * 30, ay - ly * 30
    ang = math.degrees(math.atan2(dy, dx))
    out.append(f'<g transform="translate({ax:.1f},{ay:.1f}) rotate({ang:.1f})"><path d="M-14,-9 L4,0 L-14,9 Z" fill="#ffffff"/><path d="M0,-9 L18,0 L0,9 Z" fill="#ffffff"/></g>')
    placer.boxes.append((ax, ay, 36, 20))
    # corner numbers, outside of the turn
    for n, c in enumerate(corners, 1):
        lx, ly = left(c["apex"])
        side = 1 if c["turn"] > 0 else -1   # right turn: the outside is to the left of travel
        ax, ay = T(pts[c["apex"]])
        x, y, d = placer.place(ax, ay, 40, 40, dists=(50, 70, 92), prefer=(lx * side, ly * side))
        if d > 60:
            out.append(f'<line x1="{ax:.1f}" y1="{ay:.1f}" x2="{x:.1f}" y2="{y:.1f}" stroke="#ffffff" stroke-width="2" opacity=".8"/>')
        out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="19" fill="{LABEL_BG}" stroke="#ffffff" stroke-width="2"/>')
        out.append(f'<text x="{x:.1f}" y="{y + 7:.1f}" fill="#ffffff" font-size="20" font-weight="700" text-anchor="middle">{n:02d}</text>')
        if cut and c is cut:  # the shortcut corner carries a tag whatever the mode
            tx, ty = x + 36, y
            out.append(f'<rect x="{tx - 2:.1f}" y="{ty - 13:.1f}" width="54" height="26" rx="6" fill="{LABEL_BG}" stroke="#ffffff" stroke-width="1.5"/>')
            out.append(f'<text x="{tx + 25:.1f}" y="{ty + 7:.1f}" fill="#ffffff" font-size="18" font-weight="700" text-anchor="middle">捷徑</text>')
            placer.boxes.append((tx + 25, ty, 54, 26))
    # tunnel portals
    for n, (i_bridge, j_ground, pt) in enumerate(tunnels, 1):
        lx, ly = left(j_ground)
        dx, dy = along(j_ground)
        c = T(pt)
        for s in (-1, 1):
            cx, cy = c[0] + dx * s * (track_w / 2 + 12), c[1] + dy * s * (track_w / 2 + 12)
            out.append(f'<line x1="{cx + lx * 20:.1f}" y1="{cy + ly * 20:.1f}" x2="{cx - lx * 20:.1f}" y2="{cy - ly * 20:.1f}" stroke="#ffffff" stroke-width="5" stroke-linecap="round"/>')
        label(c[0], c[1], f"隧道 {n}", box=True)
    # the figure-8 crossing on the ground
    cr = [c for c in intersections(pts, (0, N), (0, N)) if c[0] < c[1] and not (climb <= c[0] <= descent_end or climb <= c[1] <= descent_end)]
    if cr:
        c = T(cr[0][2])
        out.append(f'<circle cx="{c[0]:.1f}" cy="{c[1]:.1f}" r="11" fill="none" stroke="#ffffff" stroke-width="4"/>')
        label(c[0], c[1], "平面交叉", box=True)
    # slopes and the elevated section
    for key, text in (("climb", "爬坡 ▲"), ("descent", "下坡 ▼")):
        i = frac_idx(marks[key])
        p = T(pts[i])
        lx, ly = left(i)
        label(p[0], p[1], text, fill="#e8e8f0", prefer=(-lx, -ly))
    i = frac_idx((marks["shortcut"] + marks["descent"]) / 2)
    p = T(pts[i])
    label(p[0], p[1], "高架路段", fill="#e8e8f0", leader=False)
    for n, ((a, b), col) in enumerate(zip(sectors, SECTOR_COLORS), 1):
        if clean:
            break
        i = (a + b) // 2
        p = T(pts[i])
        lx, ly = left(i)
        x, y, d = placer.place(p[0], p[1], 120, 30, dists=(56, 80, 110), prefer=(-lx, -ly))
        out.append(f'<text x="{x:.1f}" y="{y + 8:.1f}" fill="{col}" font-size="22" font-weight="800" font-style="italic" text-anchor="middle">SECTOR {n}</text>')
    for a, _ in sectors[1:]:  # sector boundary marks
        lx, ly = left(a)
        p = T(pts[a])
        out.append(f'<line x1="{p[0] + lx * 18:.1f}" y1="{p[1] + ly * 18:.1f}" x2="{p[0] - lx * 18:.1f}" y2="{p[1] - ly * 18:.1f}" stroke="#ffffff" stroke-width="4" opacity=".9"/>')
    if lengths:  # measured section lengths (SEGMENTS): a tick at each bound and a tag in the middle
        for name, fa, fb, metres in lengths:
            a = frac_idx(fa)
            lx, ly = left(a)
            p = T(pts[a])
            out.append(f'<line x1="{p[0] + lx * 20:.1f}" y1="{p[1] + ly * 20:.1f}" x2="{p[0] - lx * 20:.1f}" y2="{p[1] - ly * 20:.1f}" stroke="#7CFC9A" stroke-width="4" stroke-linecap="round"/>')
        for name, fa, fb, metres in lengths:
            a, b = frac_idx(fa), frac_idx(fb)
            mid = (a + ((b - a) % N) // 2) % N
            p = T(pts[mid])
            text = f"{name} {metres:.1f} m"
            size = 18
            w, h = size * .62 * sum(1.6 if ord(c) > 255 else 1 for c in text) + 14, size + 14
            x, y, d = placer.place(p[0], p[1], w, h, dists=(60, 86, 116, 150, 190))
            labels.append(f'<line x1="{p[0]:.1f}" y1="{p[1]:.1f}" x2="{x:.1f}" y2="{y:.1f}" stroke="#7CFC9A" stroke-width="2" opacity=".7"/>')
            labels.append(f'<rect x="{x - w / 2:.1f}" y="{y - h / 2:.1f}" width="{w:.1f}" height="{h:.1f}" rx="6" fill="{LABEL_BG}" stroke="#7CFC9A" stroke-width="1.5"/>')
            labels.append(f'<text x="{x:.1f}" y="{y + size * .36:.1f}" fill="#7CFC9A" font-size="{size}" font-weight="700" text-anchor="middle">{text}</text>')
        total = sum(m for *_, m in lengths)
        labels.append(f'<text x="40" y="{H - 30}" fill="#7CFC9A" font-size="18" font-weight="700">分段長度（捲尺量測，差額平均分給 12 個彎）· 全長 {total:.1f} m</text>')
    out.extend(labels)
    if clean:
        out.append("</svg>")
        return "\n".join(out), tunnels, cr, sectors
    # title, legend, scale
    out.append(f'<text x="40" y="46" fill="#ffffff" font-size="30" font-weight="800">JETSON CAR CIRCUIT</text>')
    sub = f"由 {len(laps)} 圈 run 紀錄航位推算（編碼器里程＋陀螺儀航向） · 一圈 {lap_len / 1000:.1f}k ticks"
    if ticks_per_m:
        sub += f" ≈ {lap_len / ticks_per_m:.1f} m"
    sub += f" · 最佳圈 {min(l['lap_time'] for l in laps):.1f} s · 各圈軌跡最大偏差 {max(spread) / 1000:.1f}k ticks"
    out.append(f'<text x="40" y="76" fill="#9a9ab0" font-size="17">{sub}</text>')
    unit = 20000 if not ticks_per_m else ticks_per_m * 5
    bx, by = W - 40 - unit * sc, H - 40
    out.append(f'<line x1="{bx:.1f}" y1="{by}" x2="{bx + unit * sc:.1f}" y2="{by}" stroke="#ffffff" stroke-width="4"/>')
    out.append(f'<line x1="{bx:.1f}" y1="{by - 8}" x2="{bx:.1f}" y2="{by + 8}" stroke="#ffffff" stroke-width="3"/>')
    out.append(f'<line x1="{bx + unit * sc:.1f}" y1="{by - 8}" x2="{bx + unit * sc:.1f}" y2="{by + 8}" stroke="#ffffff" stroke-width="3"/>')
    out.append(f'<text x="{bx + unit * sc / 2:.1f}" y="{by - 14}" fill="#ffffff" font-size="16" text-anchor="middle">{"5 m" if ticks_per_m else "20k ticks"}</text>')
    lx, ly = 40, H - 70
    out.append(f'<rect x="{lx}" y="{ly - 10}" width="46" height="20" rx="4" fill="{TRACK}" stroke="#e8e8f0" stroke-width="3"/>')
    out.append(f'<text x="{lx + 58}" y="{ly + 6}" fill="#9a9ab0" font-size="16">高架路段（跨越兩個隧道）</text>')
    out.append(f'<rect x="{lx}" y="{ly + 22}" width="46" height="20" rx="4" fill="{TRACK}"/>')
    out.append(f'<text x="{lx + 58}" y="{ly + 38}" fill="#9a9ab0" font-size="16">地面路段 · 行駛方向順時針（整圈右轉 720°）</text>')
    out.append("</svg>")
    return "\n".join(out), tunnels, cr, sectors


def flag(x, y, w, h):
    cells = []
    cw, ch = w / 6, h / 4
    for r in range(4):
        for c in range(6):
            fill = "#ffffff" if (r + c) % 2 == 0 else "#000000"
            cells.append(f'<rect x="{x + c * cw:.1f}" y="{y + r * ch:.1f}" width="{cw:.1f}" height="{ch:.1f}" fill="{fill}"/>')
    return "".join(cells)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", default=str(RUNS))
    parser.add_argument("--output", default=None)
    parser.add_argument("--ticks-per-m", type=float, default=None)
    parser.add_argument("--png", action="store_true", help="also render <output>.png with Chrome headless")
    parser.add_argument("--clean", action="store_true", help="map and corner numbers only: no title, labels, legend or scale (default output cv-drive/track-map-clean.svg)")
    parser.add_argument("--lengths", action="store_true", help="add the measured section lengths (SEGMENTS)")
    args = parser.parse_args()
    if args.output is None:
        args.output = str(OUTPUT.with_name("track-map-clean.svg") if args.clean else OUTPUT)
    laps = [l for l in (load_lap(f) for f in sorted(glob.glob(os.path.join(args.runs, "*.json")))) if l]
    if not laps:
        sys.exit("no run log with two sensor passes in " + args.runs)
    for l in laps:
        print(f"{l['file']}: {l['length'] / 1000:.1f}k ticks, {l['lap_time']:.1f} s, gyro {l['gain']:.1f}°")
    pts, spread = mean_path(laps)
    head, rate = headings(pts)
    corners = find_corners(rate)
    marks = {}
    for key in ("climb", "descent", "descent_end", "shortcut"):
        vals = [l["marks"][key] for l in laps if l["marks"].get(key) is not None]
        marks[key] = sum(vals) / len(vals)
    svg, tunnels, crossings, sectors = build_svg(pts, spread, laps, corners, rate, marks, args.ticks_per_m, args.clean,
                                                 segment_lengths() if args.lengths else None)
    Path(args.output).write_text(svg)
    print(f"\n{len(corners)} corners (from the start line, + = right):")
    for n, c in enumerate(corners, 1):
        print(f"  {n:02d}: lap {c['start'] / N:.3f}-{c['end'] / N:.3f}  {c['turn']:+.0f}°")
    print(f"elevated: lap {marks['climb']:.3f} (climb) → {marks['shortcut']:.3f} (shortcut turn) → {marks['descent_end']:.3f} (foot of the descent)")
    print("sectors: " + ", ".join(f"S{n} {a / N:.3f}-{b / N:.3f}" for n, (a, b) in enumerate(sectors, 1)))
    print(f"tunnels under the elevated section: {len(tunnels)}; ground crossings: {len(crossings)}")
    print(f"max lap-to-lap spread: {max(spread) / 1000:.1f}k ticks; wrote {args.output}")
    if args.png:
        png = Path(args.output).with_suffix(".png")
        chrome = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
        subprocess.run([chrome, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--window-size=1800,1150",
                        f"--screenshot={png}", f"file://{Path(args.output).resolve()}"], capture_output=True)
        print("wrote", png)


if __name__ == "__main__":
    main()
