#!/usr/bin/env python3
"""Section times of cv-drive run logs, by the corner numbers of cv-drive/track-map-clean.png.

The map (tools/track_map.py, 2026-11-04 12:36, seven laps 87.3-79.1 s) numbers the corners 01-12 from
the timing sensor in driving order and splits the lap into three sectors; the user refers to sections
by these numbers, a corner as T + its number (Turn 11 = T11, the map's circle "11"). They are frozen here
as lap fractions, so redrawing the map from newer logs cannot renumber them. A section is a corner (its
start to end on the map) or the stretch between two corners ("T02→T03"). As on the map, the lap runs from one timing-sensor pass to the next and the position is the
fraction of the lap's encoder distance × cos(pitch).

    python3 tools/lap_sections.py RUN.json [RUN.json ...]     # every lap between two sensor passes
    python3 tools/lap_sections.py RUN.json@5.196-79.814       # a lap given by its run times (s)

A bare file name is looked up in ~/Datasets/jetson-car-runs. With two or more laps the time column of
each later lap shows the difference to the first one.
"""
import json
import math
import sys
from pathlib import Path

RUNS = Path.home() / "Datasets" / "jetson-car-runs"
# number, start, end (lap fraction from the sensor), turn (degrees, + = right) — from the map
CORNERS = [("T01", .0472, .0764, 76), ("T02", .0764, .1042, 73), ("T03", .2736, .3083, 101),
           ("T04", .3083, .3444, 103), ("T05", .4444, .4597, -23), ("T06", .4833, .5111, 54),
           ("T07", .5111, .5417, 60), ("T08", .5417, .5806, 95), ("T09", .5806, .6028, 60),
           ("T10", .6764, .7056, -87), ("T11", .7819, .8347, 87), ("T12", .8347, .9000, 107)]
SECTORS = [("S1", 0., .4653), ("S2", .4653, .6764), ("S3", .6764, 1.)]
# also on the map: tunnel 1 at .154 and tunnel 2 at .465 (under the elevated section), the at-grade
# figure-8 crossing between T02→T03 and T04→T05, the climb at .594 (T09), the shortcut turn (T10, .683),
# the descent .749-.786 (T10→T11, its foot just before T11)
FULL_LOCK = 116


def sections():
    out, at = [], 0.
    for name, lo, hi, _ in CORNERS:
        if lo - at > 1e-6:
            out.append((f"{out[-1][0] if out else '起點'}→{name}", at, lo))
        out.append((name, lo, hi))
        at = hi
    out.append((f"{out[-1][0]}→終點", at, 1.))
    return out


def delta(value, reference):
    return ((value - reference + 2**31) & 0xffffffff) - 2**31


def laps(arg):
    """[(label, rows with 'f' = lap fraction)] for one command-line argument."""
    name, _, window = arg.partition("@")
    path = Path(name) if Path(name).exists() else RUNS / name
    data = json.load(open(path))
    rows = [r for r in data["entries"] if r.get("a") is not None]
    if window:
        t0, t1 = (float(v) for v in window.split("-"))
        windows = [(t0, t1)]
    else:
        passes = data.get("sensor_passes") or []
        windows = list(zip(passes, passes[1:]))
        if not windows:
            sys.exit(f"{path.name}: fewer than two sensor passes (sensor_passes {passes}); give the lap as {path.name}@t0-t1")
    out = []
    for t0, t1 in windows:
        i0 = next(i for i, r in enumerate(rows) if r["t"] >= t0)
        i1 = next((i for i, r in enumerate(rows) if r["t"] >= t1), len(rows) - 1)
        seg, dist = rows[i0:i1 + 1], [0.]
        for a, b in zip(seg, seg[1:]):
            ds = (abs(delta(b["a"], a["a"])) + abs(delta(b["b"], a["b"]))) / 2
            dist.append(dist[-1] + ds * math.cos(math.radians(b.get("pitch") or 0.)))
        lap = [dict(r, f=s / dist[-1]) for r, s in zip(seg, dist)]
        out.append((f"{path.stem[:16]} {t1 - t0:.2f}s", lap))
    return out


def time_at(lap, f):
    for a, b in zip(lap, lap[1:]):
        if b["f"] >= f:
            k = (f - a["f"]) / ((b["f"] - a["f"]) or 1)
            return a["t"] + k * (b["t"] - a["t"])
    return lap[-1]["t"]


def stats(lap, lo, hi):
    part = [r for r in lap if lo <= r["f"] <= hi and r.get("speed") is not None]
    if not part:
        return None
    turns = sorted(abs(r["turn"] - (r.get("tr") or 0)) for r in part)
    return dict(t=time_at(lap, hi) - time_at(lap, lo), v_in=part[0]["speed"], v_min=min(r["speed"] for r in part),
                p90=turns[int(.9 * (len(turns) - 1))], lock=sum(abs(r["turn"]) >= FULL_LOCK for r in part) / len(part))


def main():
    runs = [lap for arg in sys.argv[1:] for lap in laps(arg)]
    if not runs:
        sys.exit(__doc__)
    print("區段          " + " | ".join(f"{label:>26}" for label, _ in runs))
    print("             " + " | ".join(f"{'時間':>5}{'進入':>6}{'最低':>6}{'轉向p90':>7}{'打滿':>5}" for _ in runs))
    for name, lo, hi in sections() + [("", 0., 0.)] + SECTORS:
        if not name:
            print("-" * (13 + 29 * len(runs)))
            continue
        row, first = f"{name:12} ", None
        for k, (_, lap) in enumerate(runs):
            s = stats(lap, lo, hi)
            if s is None:
                row += f"{'—':>26} | "
                continue
            first = s["t"] if first is None else first
            t = f"{s['t']:5.2f}" if k == 0 else f"{s['t'] - first:+5.2f}"
            row += f"{t:>5}{s['v_in']:6}{s['v_min']:6}{s['p90']:7.0f}{s['lock'] * 100:4.0f}% | "
        print(row.rstrip(" |"))


if __name__ == "__main__":
    main()
