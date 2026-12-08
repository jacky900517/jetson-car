"""OpenCV white-line lane estimate for development driving; no vehicle commands.

Both lines: target is their midpoint. One line: target is offset by the last
measured lane width (or a default fraction of the image). No line: no new
correction, so the controller keeps its previous steering.
"""
from collections import deque
import importlib.util
import math
from pathlib import Path
import time

import cv2
import numpy as np

_source = Path(__file__).resolve().parents[1] / "lane-preview" / "detector.py"
_spec = importlib.util.spec_from_file_location("lane_preview_detector", _source)
_detector = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_detector)

DEFAULTS = _detector.DEFAULTS
validate_settings = _detector.validate_settings
_tracks = _detector.LaneDetector._tracks

DEFAULT_WIDTH = .6  # lane width as a fraction of image width before any pair is seen
# Shortest usable line, as a fraction of image height. 8081 uses .17; with the region of
# interest starting at 20% a line seen only near the top spans ~16% and was dropped.
MIN_LINE_SPAN = .12
SIDE_MEMORY = .6    # seconds a line keeps its left/right identity across frames/dropouts
# SIDE_RECHECK (2026-11-20, 104149Z lap 2, stopped in tunnel 2): after the crossing-2 hold (to 182.1k) the left line
# stayed near where a "right" line had just been seen, so the memory called it right and re-learnt it every frame:
# 182.4-188.1k at −100, the car went left over that line into the tunnel. That line leant right going up (a left edge)
# and lay left of the car by more than SIDE_PLACE of the width; when both say the other side, the memory gives way.
# (In a long curve the outer line sweeping past the centre still leans its own way, so it keeps its identity.)
# Only where the drive asks for it (settings "side_recheck", crossing 2 → tunnel 2): 112313Z ran with it everywhere and
# in T07/T08, with the car on the inside of the right-handers, the inner (right) line lay left of the car and leant
# right going up like a left edge; relabelled left (+50…+66) it took the car further in until it hit the ramp's side.
SIDE_PLACE = .1
# Figure-8 crossing: the two lines cross and swap sides, so following one line turns the
# car into the other lane. An island apex seen within ARM_WINDOW arms the crossing logic;
# while armed, anything but a clean, normal-perspective pair makes the car hold its
# heading, and the hold only ends after a clean pair has persisted for CLEAN_RELEASE
# seconds (or HOLD_MAX as a safety limit).
ARM_WINDOW = 4.0
CLEAN_RELEASE = .4
HOLD_MAX = 4.0
# Holding the entry heading is not enough: 2026-11-02 run (video 52.8–56.9 s) entered the
# crossing a few degrees left and drove straight over the island V between the outgoing
# lanes. The V's apex starts the car's own lane edge, so while it is visible the car keeps
# it at least ISLAND_CLEARANCE of half a lane width (scaled to the apex row by perspective)
# to the side it first appeared on, and otherwise keeps the straight hold. In that run the
# apex stayed on one side throughout (left: 298→222 px, right: 420→600 px of 640); the
# clean crossing kept about 0.6–0.8 of the estimated half width (the remembered width and
# vanishing point overestimate it far ahead), the failed one started at 0.14.
# The far end of the arm on the car's side is checked the same way (2026-11-02 run, video
# 14–19 s and 64–68 s: a heading slightly towards the arm kept the apex clear but brought the
# arm close); replayed, both of that run's crossings steer away from the V (−9…−20 %, +16…+27 %).
ISLAND_CLEARANCE = .6
ISLAND_LIMIT = 45.   # most % correction the island guide may ask for
# A V first seen almost straight ahead does not tell the side: 2026-11-02 (3000 / 1.15 run) the
# second V of crossing 2 appeared 11 px right of the car column, the guide took "pass on the
# left" and steered −45 % while the lane lines asked +12…+22 % (right); the car crossed the
# island's arm into the other lane. Within ISLAND_AMBIGUOUS of the column the side follows the
# lane-line correction of that frame (right correction = pass the V on its right).
ISLAND_AMBIGUOUS = .08
ISLAND_MEMORY = .25  # s the last guide value bridges frames that miss the V
# Lateral offset alone says "go straight" on the way into a hairpin; how far a line leans
# beyond the lean of a straight line at the same spot is the early curve signal.
# A straight line's lean depends on where it is (perspective: it points at the vanishing
# point), so the reference is per position, not per side; otherwise a line drifting to the
# image centre reads as a curve and steers further into it. % correction per degree.
HEADING_GAIN = 1.2   # default; the page can change it (settings["heading_gain"])
HEADING_LIMIT = 30.  # the curve term alone never adds more than this many % of correction
STRAIGHT_LEAN = 35.  # lean of a straight edge at the image border, seeds the vanishing point
CONTRAST_WIDTH = .22  # local window (fraction of image width), wider than the tape's horizontal run
MIN_CONTRAST = 60     # tape is 90-170 brighter than its surroundings; light wood/floor is under 30
# A centre dashed line is at most CENTRE_DASH_OFFSET of the width from the car's column at the lookahead
# row. At .35 the car driving the right half of the shortcut lane parallel to the line (2026-11-03, 99.8 s:
# the line 0.35-0.45 of the width to the left) saw it in 16 of 107 frames and never came back to it;
# at .5, 54 of 107 there and no other lines in the last three runs' shortcut lanes.
# (left, right) of the column: the shortcut turn comes out right of the line, where the junction's dashed
# lane edge shows on the right; 2026-11-04 02:47 the line stayed 0.5-0.75 of the width to the left (near
# −183…−205 %, in view only at the top left), the car drifted over the right edge and off the downhill.
CENTRE_DASH_OFFSET = (.75, .5)
CENTRE_DASH_LEAN = 40.    # ... and at most this many degrees off the lean of a line parallel to the car
CENTRE_DASH_FILL = .45    # a dash fills at least this much of its bounding box (dashes 0.8–0.9, a line across the view 0.1)# Lap-timing sensor on the straight before crossing 1 (the user's timer): a box with a white frame and
# dull red print (HSV hue 4-8, saturation 50-80) and a blue holder on its left. The lap runs from the
# first frame in which the bumper hides it to that frame on the next lap. 2026-11-03 recordings: seen in
# every frame from 0.21 to 0.80 of the height at the start and from 0.40 to 0.86 at 2900 tick/s, at x
# 0.50-0.57, gone in the next frame; the only other match in two laps was a red car with blue wheels
# parked beside the track (x 0.77-0.93, y 0.09-0.26), outside SENSOR_COLUMNS and never low.
SENSOR_COLUMNS = (.2, .8)  # where the box can be: the car drives over it (.3 until 2026-11-18, SENSOR_LOW comment)
# Last seen at least this far down: it went under the bumper. 2026-11-04 02:47 the car came at ~3500
# tick/s and the box showed in two frames only (0.45, 0.54 of the height; blurred after that): at .6 the
# pass was missed. The lap tracker's SENSOR_ZONE keeps other red-and-blue things out.
# .4 → .33 and SENSOR_COLUMNS' left edge .3 → .2 (2026-11-18 07:48, 074824Z missed the start): the box was last seen
# at x .31, y .39 (the car passing it on its left at ~4750 tick/s, 13 fps) and the next frame had it outside the
# columns, so the pass did not count; without it the lap position stayed on the assumed start (START_SLACK).
SENSOR_LOW = .33
SENSOR_BLUE_SAT = 35  # least saturation of the blue holder (timing_sensor)
# 2026-11-05 the box is wrapped in blue tape: no red left, and the two runs that afternoon saw no pass at all. Without
# a red box, a blue blob of at least SENSOR_TAPE_AREA px (320×240 image, saturation SENSOR_TAPE_SAT) in
# SENSOR_COLUMNS is the sensor: the taped box at 90-1988 px from y .17 to .90 on both passes of 092737Z (saturation
# 48-61, hue 103-105), the holder alone at 41-363 px in 073407Z, 055953Z and 042839Z (two laps); in those five laps no
# other blue blob of that size came up anywhere in the columns.
SENSOR_TAPE_AREA = 40
# 45 → 35 (2026-11-18; 050320Z and 043214Z missed the start pass and went off at T01, 050346Z and 051006Z missed the
# finish): at ~5000 tick/s the motion-blurred tape read saturation 35-45, at 45 the finish frames of 051006Z kept only
# 23 / 17 px (< SENSOR_TAPE_AREA), at 35 84 / 199 px at y .46 / .70. Replayed over the 11 clean recordings of 11/18:
# every pass found (the two finishes added, starts seen in 2-5 frames instead of 1-3); 045953Z gives 63.05 s as timed
# live. The extra matches at 35 were mid-lap (~33 s, T05-T06), all but one too high to count (y .05-.09), that one
# (043251Z, y .82) far outside SENSOR_ZONE.
SENSOR_TAPE_SAT = 35
# SENSOR_BOTTOM (2026-11-18 07:1x, 071148Z): a breadboard with blue wires now shows below the bumper (bumper top at
# ~.83 of the height) and read as the tape in 846 of 912 frames at y .91-.98 (x .52-.69); every frame it dropped out
# counted as a pass (six "passes" in one lap, the lap position thrown ±7-14k). The real box was last seen at .70 / .52
# that run (.86-.90 on 11/03-11/05 recordings, with the old camera angle). Blobs centred below this are ignored.
SENSOR_BOTTOM = .88


def white_mask(frame, settings):
    """HSV white threshold + local-contrast filter + cleanup; shared with draft labelling."""
    w = frame.shape[1]
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, settings["white_min"]), (180, settings["saturation_max"], 255))
    # Light wood/floor has the tape's colour; only the tape is much brighter than
    # its neighbourhood. Top-hat = brightness above the local horizontal minimum.
    contrast = cv2.morphologyEx(hsv[..., 2], cv2.MORPH_TOPHAT,
                                np.ones((1, max(3, round(w*CONTRAST_WIDTH))), np.uint8))
    mask[contrast < MIN_CONTRAST] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 3), np.uint8))


def island_folds(mask, min_area=500, min_arm=30, grow=.7):
    """Sharp V / Λ folds in the white lines: the apex of a figure-8 island, which points at
    the crossing. Two arms (rows with two runs of one component) joined at a vertex row
    inside the image, with the gap between the arms growing fast (a real vertex, not two
    far lines meeting near the vanishing point)."""
    h, w = mask.shape
    # Close small horizontal gaps first so a row's run count is not split by noise.
    closed = cv2.morphologyEx((mask > 0).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((1, 9), np.uint8))
    num, labels, stats, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
    found = []
    for c in range(1, num):
        x, y, cw, ch, area = stats[c]
        if area < min_area or ch < min_arm:
            continue
        comp = np.zeros((ch, cw+2), np.int8)
        comp[:, 1:-1] = labels[y:y+ch, x:x+cw] == c
        edges = np.diff(comp, axis=1)              # +1 at a run start, -1 after its end
        runs = (edges == 1).sum(axis=1)            # runs per row, all rows at once

        def gap(row):
            starts, ends = np.where(edges[row] == 1)[0], np.where(edges[row] == -1)[0]
            return int(starts[1]-ends[0])
        i = 0
        while i < ch:
            if runs[i] != 2:
                i += 1
                continue
            j = i
            while j+1 < ch and runs[j+1] == 2:
                j += 1
            span = j-i
            if span >= min_arm:
                g0, g1 = gap(i), gap(j)
                # the vertex is the single-run row just beyond the narrow end of the arms
                vertex = i-1 if g0 < g1 else j+1
                if (0 <= vertex < ch and runs[vertex] == 1 and abs(g1-g0)/span >= grow
                        and max(g0, g1) >= 24 and 24 <= y+vertex < h-6):
                    starts, ends = np.where(edges[vertex] == 1)[0], np.where(edges[vertex] == -1)[0]
                    far = j if vertex < i else i  # the arms' far end, away from the vertex
                    s, e = np.where(edges[far] == 1)[0], np.where(edges[far] == -1)[0]
                    found.append(dict(x=int(x+(starts[0]+ends[0])/2), y=int(y+vertex),
                                      arm=int(span), down=bool(g0 >= g1),
                                      ends=[(int(x+(s[k]+e[k])/2), int(y+far)) for k in (0, 1)]))
            i = j+1
    return found


def stripe_chains(mask, top=0, min_area=120, max_area=8000):
    """Dashed lines: short separate stripes lined up along their own long axis. Returns
    chains (lists of stripes with centre x/y, long/short size, unit axis d, component pixels)
    of at least two stripes. Stripes above `top` are ignored: beyond the platform the HSV
    mask picks up walls and tables that line up the same way."""
    h, w = mask.shape
    num, labels, stats, cents = cv2.connectedComponentsWithStats((mask > 0).astype(np.uint8), connectivity=8)
    marks = []
    for c in range(1, num):
        x, y, cw, ch, area = stats[c]
        if not min_area <= area <= max_area or x <= 1 or x+cw >= w-1 or cents[c][1] < top:
            continue
        ys, xs = np.nonzero(labels[y:y+ch, x:x+cw] == c)
        (cx, cy), (a, b), angle = cv2.minAreaRect(np.column_stack((xs+x, ys+y)).astype(np.float32))
        long, short = max(a, b), min(a, b)
        if short < 3 or long/short < 1.8 or long > .35*w:
            continue
        axis = math.radians(angle if a >= b else angle+90)
        marks.append(dict(x=cx, y=cy, long=long, short=short, d=(math.cos(axis), math.sin(axis)),
                          pixels=(ys+y, xs+x)))
    chains = []
    for i, m in enumerate(marks):
        chain = [m]
        for n in marks[i+1:]:
            dx, dy = n["x"]-m["x"], n["y"]-m["y"]
            gap = math.hypot(dx, dy)
            if gap < .6*(m["long"]+n["long"])/2:
                continue
            # the step between stripes follows both stripes' own axis
            if all(abs(dx*k["d"][1]-dy*k["d"][0])/gap < math.sin(math.radians(20)) for k in (m, n)):
                chain.append(n)
        if len(chain) >= 2:
            chains.append(chain)
    return chains


def _across(chain):
    """Stripes lying across the image (the junction's crossing line), not along the road."""
    return abs(np.mean([k["d"][1] for k in chain])) <= math.sin(math.radians(45))


def dash_line(chains, car_x, w, h):
    """The dashed line lying across the road at the ramp-top junction: the image row where
    the nearest such chain crosses the car's column (larger = closer) and its stripe count,
    or None."""
    across = [c for c in chains if _across(c) and all(abs(k["d"][1]) <= math.sin(math.radians(45)) for k in c)]
    # the nearest line counts: it is the one the car reaches first
    best = max(across, key=lambda c: np.mean([k["y"] for k in c]), default=None)
    if best is None:
        return None
    xs, ys = np.array([k["x"] for k in best]), np.array([k["y"] for k in best])
    # It must lie across the car's path: papers and tables beside the platform line up
    # too, but off to one side, and would need a long extrapolation to the car's column.
    if not xs.min()-.1*w <= car_x <= xs.max()+.1*w:
        return None
    slope, offset = np.polyfit(xs, ys, 1) if np.ptp(xs) > 1 else (0., float(ys.mean()))
    return dict(y=float(min(h, max(0., slope*car_x+offset))), count=len(best),
                ends=((float(xs.min()), float(slope*xs.min()+offset)), (float(xs.max()), float(slope*xs.max()+offset))))


def fill_dashed(mask, source, top, min_area=60, max_area=8000):
    """Join dashed lane lines (stripes running along the road) into solid lines in `mask`,
    so line tracking sees them like any lane line. The shortcut's centre line is dashed,
    and the lane model keeps few of its stripes (2026-10-30 run9/run10: mostly no line).
    Seen in perspective these stripes are foreshortened (often wider than tall), so they
    are found as blobs in `source` whose centres lie on one straight line and grow toward
    the car, not by their own axis. A chain whose stripes lie along it is the junction's
    crossing line instead and is left alone. Returns the joined lines: x = coeff[0]*y + coeff[1]
    through the stripe centres (pixels), the rows y0..y1 they span and the stripe count n."""
    h, w = mask.shape
    num, labels, stats, cents = cv2.connectedComponentsWithStats((source > 0).astype(np.uint8), connectivity=8)
    blobs = []
    for c in range(1, num):
        x, y, cw, ch, area = stats[c]
        if (min_area <= area <= max_area and cw <= .25*w and ch <= .3*h and cents[c][1] >= top
                and x > 1 and x+cw < w-1):
            blobs.append(dict(c=c, x=float(cents[c][0]), y=float(cents[c][1]), size=math.sqrt(area),
                              box=(slice(y, y+ch), slice(x, x+cw))))
    blobs.sort(key=lambda b: b["y"])
    chains, used = [], set()
    for i, a in enumerate(blobs):
        for b in blobs[i+1:]:
            dx, dy = b["x"]-a["x"], b["y"]-a["y"]
            length = math.hypot(dx, dy)
            if length < a["size"]+b["size"]:
                continue
            members = [k for k in blobs if abs((k["x"]-a["x"])*dy-(k["y"]-a["y"])*dx)/length < 3+.25*k["size"]]
            members.sort(key=lambda k: k["y"])
            sizes = [k["size"] for k in members]
            # three or more, separate, growing toward the car (allowing a little noise)
            if (len(members) < 3 or any(n["size"] < .8*m["size"] for m, n in zip(members, members[1:]))
                    or any(math.hypot(n["x"]-m["x"], n["y"]-m["y"]) < .5*(m["size"]+n["size"])
                           for m, n in zip(members, members[1:]))):
                continue
            key = frozenset(k["c"] for k in members)
            if key in used:
                continue
            used.add(key)
            chains.append((members, (dx/length, dy/length), max(sizes)))
    lines = []
    for members, (ux, uy), _ in sorted(chains, key=lambda c: -len(c[0])):
        along = 0
        for k in members:
            ys, xs = np.nonzero(labels[k["box"]] == k["c"])
            (_, _), (ra, rb), angle = cv2.minAreaRect(np.column_stack((xs, ys)).astype(np.float32))
            axis = math.radians(angle if ra >= rb else angle+90)
            if max(ra, rb)/max(1., min(ra, rb)) >= 1.8 and abs(math.cos(axis)*uy-math.sin(axis)*ux) < math.sin(math.radians(20)):
                along += 1
        if along >= .6*len(members):  # stripes lie along the chain: the crossing line
            continue
        for k in members:
            mask[k["box"]][labels[k["box"]] == k["c"]] = 255
        for m, n in zip(members, members[1:]):
            cv2.line(mask, (round(m["x"]), round(m["y"])), (round(n["x"]), round(n["y"])), 255,
                     int(max(4, min(20, .5*min(m["size"], n["size"])))))
        ys, xs = np.array([k["y"] for k in members]), np.array([k["x"] for k in members])
        coeff = tuple(np.polyfit(ys, xs, 1)) if np.ptp(ys) > 1 else (0., float(xs.mean()))
        lines.append(dict(coeff=coeff, y0=float(ys.min()), y1=float(ys.max()), n=len(members)))
    return lines


def timing_sensor(frame):
    """(x, y) of the lap-timing sensor's box as fractions of the image, or None (see SENSOR_COLUMNS)."""
    small = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    hh, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]

    def blobs(mask):
        num, _, stats, cents = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        return [(int(stats[c][4]), float(cents[c][0]), float(cents[c][1]), int(stats[c][2]), int(stats[c][3]))
                for c in range(1, num) if stats[c][4] >= 6]
    # 2026-11-04 05:11 (the user's timer switched on, its display lit red): at the start the holder read
    # saturation 36-42 (median, max 48-63) and the pass went unseen; one lap later 48-55. At 55 it was too tight.
    blues = [b for b in blobs((hh >= 95) & (hh <= 125) & (s >= SENSOR_BLUE_SAT) & (v >= 60))
             if b[2] <= SENSOR_BOTTOM*240]  # not the car's own parts below the bumper (SENSOR_BOTTOM)
    best = None
    for a, x, y, w, h in blobs(((hh <= 12) | (hh >= 170)) & (s >= 45) & (v >= 80)):
        if (not SENSOR_COLUMNS[0]*320 <= x <= SENSOR_COLUMNS[1]*320 or y > SENSOR_BOTTOM*240
                or (best and a <= best[0])):
            continue
        # the blue holder: left of the box, about the same row, within 2.5 widths of the box or of the
        # holder. 2026-11-04 04:23 at ~4000 tick/s motion blur broke the red print into specks 3-7 px wide
        # 19-26 px right of a clear holder (14-19 px wide): the whole second pass (y .44-.75) went unseen,
        # and on the first the box still showing at y .72 was taken for the bumper's frame.
        if any(0 < x-bx < 2.5*max(w, bw, 6) and abs(by-y) < max(h, bh, 4) and b >= .3*a for b, bx, by, bw, bh in blues):
            best = (a, x/320, y/240)
    if best is None:  # the blue-taped box, or the holder alone (SENSOR_TAPE_AREA)
        tape = [b for b in blobs((hh >= 95) & (hh <= 125) & (s >= SENSOR_TAPE_SAT) & (v >= 60))
                if b[0] >= SENSOR_TAPE_AREA and SENSOR_COLUMNS[0]*320 <= b[1] <= SENSOR_COLUMNS[1]*320
                and b[2] <= SENSOR_BOTTOM*240]
        if tape:
            a, x, y, _, _ = max(tape)
            best = (a, x/320, y/240)
    return None if best is None else best[1:]


def _nearer(a, b, h, sign):
    """Is line a nearer the car than line b on the same side (sign 1: left, -1: right)?

    Compared on the lowest row both lines reach, not each at its own lower end: 2026-11-04 (3700/1.60)
    at the end of the big right corner the lane's left line left the image through its side (lower
    end x ≈ 0) and a stretch of another part of the track showed in the top-left corner (y .12–.28,
    x ≈ 0.01). By lower ends the two tied and the far line often won: the correction fell from about
    +30 to −15 while the corner went on, the car ran wide, then steered full right lock, swung past
    and counter-steered −74 on the straight to crossing 2. A line wholly below the other is nearer.
    Used only while no line is seen on the other side: at crossing 1 the same far stretch, picked as
    the left line of a pair, starts the crossing hold (a lap-map landmark) in most runs; picking the
    lane's line there started it 0-0.84 s later from run to run (replays of four runs)."""
    lo, hi = max(a["y0"], b["y0"]), min(a["y1"], b["y1"])
    if lo > hi:
        return a["y1"] > b["y1"]
    return sign*(float(np.polyval(a["coeff"], hi/h))-float(np.polyval(b["coeff"], hi/h))) > 0


def centre_dash(source, top, car_x, look_y, vanish):
    """The dashed centre line the car drives on after the shortcut turn: two or more compact white
    blobs on one straight line, within CENTRE_DASH_OFFSET of the car's column at the lookahead row
    and CENTRE_DASH_LEAN of a line parallel to the car. fill_dashed wants three stripes growing
    towards the car, which this camera rarely shows there: 2026-11-03 the car on the line saw two
    or three, the nearest over fill_dashed's area limit (9091 px) or cut short by the bumper (69×36 px),
    and the line was lost for seconds. Returns dict(coeff: x = coeff[0]*y + coeff[1] in pixels, x at
    look_y, dev: lean minus that of a parallel line in degrees, n stripes, y0 the farthest) or None."""
    h, w = source.shape
    num, _, stats, cents = cv2.connectedComponentsWithStats((source > 0).astype(np.uint8), connectivity=8)
    blobs = [(float(cents[c][0]), float(cents[c][1]), math.sqrt(stats[c][4])) for c in range(1, num)
             if 150 <= stats[c][4] <= 25000 and stats[c][2] <= .25*w and stats[c][3] <= .4*h
             and stats[c][4] >= CENTRE_DASH_FILL*stats[c][2]*stats[c][3]
             and stats[c][0] > 1 and stats[c][0]+stats[c][2] < w-1 and cents[c][1] >= top]
    blobs = sorted(blobs, key=lambda b: -b[2])[:12]  # the pair search is cubic: the largest dozen
    vx, vy = vanish

    def lean(slope, x):  # degrees off a line parallel to the car (pointing at the vanishing point)
        return math.degrees(math.atan(-slope))-math.degrees(math.atan((vx-x)/max(1., look_y-vy)))

    best = None
    for i, a in enumerate(blobs):
        for b in blobs[i+1:]:
            (x0, y0, s0), (x1, y1, s1) = sorted((a, b), key=lambda k: k[1])
            if y1-y0 < .5*(s0+s1):
                continue  # side by side or touching: not two dashes of one line
            slope = (x1-x0)/(y1-y0)
            x = x0+slope*(look_y-y0)
            if (not -CENTRE_DASH_OFFSET[0]*w <= x-car_x <= CENTRE_DASH_OFFSET[1]*w
                    or abs(lean(slope, x)) > CENTRE_DASH_LEAN):
                continue
            members = [m for m in blobs if abs(x0+slope*(m[1]-y0)-m[0]) < 3+.25*m[2]]
            score = (len(members), -abs(x-car_x))
            if best is None or score > best[0]:
                best = (score, members)
    if best is None:
        return None
    ys, xs = np.array([m[1] for m in best[1]]), np.array([m[0] for m in best[1]])
    coeff = tuple(float(v) for v in np.polyfit(ys, xs, 1))
    x = float(np.polyval(coeff, look_y))
    return dict(coeff=coeff, x=x, dev=lean(coeff[0], x), n=len(ys), y0=float(ys.min()))


class CvLane:
    def __init__(self):
        self.target = None
        self.last_update = 0.
        self.lane_width = None
        self.signature = None
        self.seen = {}  # side -> (near_x, time) of the last frame that assigned it
        self.odd_since = None  # first frame of a run of pairs that disagree with the remembered width
        self.history = deque()  # recent (time, correction) for the crossing hold value
        self.fold_seen = None   # time of the last island-apex sighting
        self.clean_since = None  # start of the current run of clean pairs
        self.hold_since = None  # None = not holding
        self.hold = 0.
        self.hold_width = None  # lane width when the hold started (the crossing widens the pair)
        self.island_side = None  # side the car passes the island V on during this hold
        self.island_guide = None  # (time, correction) of the last island-guided frame
        self.vanish = None  # (x, y) where straight lane edges meet; learned on straights
        self.dash_target, self.dash_update = None, 0.  # smoothed centre-dash x (fraction) at the lookahead row
        self.sensor_seen = None    # (frame time, y) of the last frame that showed the timing sensor
        self.sensor_passes = 0     # times the bumper has hidden it (SENSOR_LOW)
        self.sensor_passed_at = None  # frame time of the latest: the first frame without it

    def _single_side(self, item, w, car_x, now, recheck=False):
        lean = item["far_x"]-item["near_x"]  # left edges lean right going up the image, right edges left
        by_lean = None if abs(lean) <= .05*w else "left" if lean > 0 else "right"
        by_place = ("left" if item["near_x"] < car_x-SIDE_PLACE*w else "right" if item["near_x"] > car_x+SIDE_PLACE*w
                    else None)
        recent = {side: x for side, (x, t) in self.seen.items() if 0 <= now-t <= SIDE_MEMORY}
        if recent:
            side, x = min(recent.items(), key=lambda kv: abs(kv[1]-item["near_x"]))
            # SIDE_RECHECK: the remembered side is kept unless both the lean and the place say the other side
            if abs(x-item["near_x"]) < .3*w and not (recheck and by_lean is not None and by_lean == by_place != side):
                return side
        if by_lean is not None:
            return by_lean
        return "left" if item["near_x"] < car_x else "right"

    def process(self, frame, settings, now=None, line_mask=None):
        """line_mask: optional external lane-line mask (e.g. YOLO) replacing HSV + contrast."""
        started = time.perf_counter()
        now = time.monotonic() if now is None else now
        h, w = frame.shape[:2]
        signature = tuple(settings[k] for k in DEFAULTS if not k.startswith("focus"))
        if signature != self.signature:
            self.target, self.lane_width, self.signature, self.seen = None, None, signature, {}
            self.vanish = None
        top = round(h*settings["roi_top"]/100)
        look_y = round(h*settings["lookahead"]/100)
        car_x = w*settings["camera_center"]/100
        if line_mask is not None:
            mask = np.where(line_mask, 255, 0).astype(np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 3), np.uint8))
        else:
            mask = white_mask(frame, settings)
        folds = island_folds(mask)
        # The lane model was not trained on dashes and keeps only fragments of them; plain
        # white tape is what the HSV + contrast mask finds best.
        white = mask if line_mask is None else white_mask(frame, settings)
        sensor = timing_sensor(frame)
        if sensor is not None:
            self.sensor_seen = (now, sensor[1])
        elif self.sensor_seen is not None:
            if self.sensor_seen[1] >= SENSOR_LOW and 0 <= now-self.sensor_seen[0] <= .5:
                self.sensor_passes += 1  # the first frame without it after it was seen low: under the bumper
                self.sensor_passed_at = now
            self.sensor_seen = None
        dash_source = white.copy()  # before fill_dashed draws into the mask (the same array without YOLO)
        dashes = dash_line(stripe_chains(white, top), car_x, w, h)
        dash_lines = fill_dashed(mask, dash_source, top)
        mask[:top] = 0
        white = float(np.count_nonzero(mask[top:])/mask[top:].size)
        candidates = _tracks(mask, top, MIN_LINE_SPAN) if white < .48 else []

        # Side is decided where the line is nearest the car; target uses the lookahead row.
        items = []
        for c in candidates:
            near_x = float(np.polyval(c["coeff"], c["y1"]/h))
            y = min(max(look_y, c["y0"]), c["y1"])
            x = float(np.polyval(c["coeff"], y/h))
            slope = (2*c["coeff"][0]*y/h + c["coeff"][1])/h  # dx per pixel down, at the lookahead row
            lean = lambda yy: float(np.degrees(np.arctan(-(2*c["coeff"][0]*yy/h + c["coeff"][1])/h)))
            items.append(dict(c, x=x, near_x=near_x, far_x=float(np.polyval(c["coeff"], c["y0"]/h)),
                              slope=float(slope), angle=lean(y), bend=lean(c["y0"])-lean(c["y1"])))  # + = leans right going up
        lefts = [item for item in items if item["near_x"] < car_x]
        rights = [item for item in items if item["near_x"] >= car_x]

        def inner(group, sign):
            # With lines on both sides: by each line's lower end (the pair checks below catch a wrong
            # pick, and the figure-8 crossing hold starts from them). One side only: _nearer.
            best = None
            for item in group:
                if best is None or (sign*(item["near_x"]-best["near_x"]) > 0 if lefts and rights
                                    else _nearer(item, best, h, sign)):
                    best = item
            return best
        left, right = inner(lefts, 1), inner(rights, -1)
        if left and right:
            # Pieces of one line (the outer line crossing the image) can pass as a pair;
            # so can a pair far narrower/wider than the remembered lane. Keep one line then.
            y_mid = (right["y0"]+right["y1"])/2/h
            collinear = abs(np.polyval(left["coeff"], y_mid)-np.polyval(right["coeff"], y_mid)) < .06*w
            gap = right["x"]-left["x"]
            odd_width = self.lane_width is not None and not .7*self.lane_width <= gap <= 1.3*self.lane_width
            if odd_width and not collinear and gap >= w*.12:
                # A wrong remembered width must not lock out every real pair: if the
                # disagreement lasts, trust the pair and re-learn the width from it.
                self.odd_since = now if self.odd_since is None else self.odd_since
                if now-self.odd_since > .5:
                    self.lane_width, odd_width, self.odd_since = gap, False, None
            else:
                self.odd_since = None
            if gap < w*.12 or collinear or odd_width:
                if left["n"] >= right["n"]:
                    right = None
                else:
                    left = None
        if left and right:
            # A line that ends inside the image above the lookahead row is extrapolated there
            # and drags the midpoint: steer from the other. (A line leaving through the image
            # side before that row is normal on straights and extrapolates fine.)
            def clipped(c):
                return look_y > c["y1"] and .03*w < c["near_x"] < .97*w
            if clipped(left) != clipped(right):
                left, right = (None, right) if clipped(left) else (left, None)

        if (left is None) != (right is None):
            # One visible line: in a long curve the outer line sweeps past the image centre.
            # Deciding its side by position alone flips left→right there and steers the car
            # off the track, so keep the identity it had, else use which way it leans.
            only = left or right
            side = self._single_side(only, w, car_x, now, bool(settings.get("side_recheck")))
            left, right = (only, None) if side == "left" else (None, only)
        for side, item in (("left", left), ("right", right)):
            if item is not None:
                self.seen[side] = (item["near_x"], now)

        width = self.lane_width or w*DEFAULT_WIDTH
        center, state = None, "none"
        if left and right:
            center, state = (left["x"]+right["x"])/2, "both"
            measured = right["x"]-left["x"]
            self.lane_width = measured if self.lane_width is None else .8*self.lane_width+.2*measured
            reason = "左右白線都已辨識；目標為兩線中點。"
        elif left:
            center, state = left["x"]+width/2, "left"
            reason = "只看到左線；依路寬推估中心。"
        elif right:
            center, state = right["x"]-width/2, "right"
            reason = "只看到右線；依路寬推估中心。"
        elif white >= .48:
            reason = "白色區域過多：請提高亮度門檻或調整辨識區域。"
        else:
            reason = "沒有辨識到白線；控制保持上一次轉向。"

        if self.vanish is None:
            self.vanish = (w/2, look_y-(w/2)/math.tan(math.radians(STRAIGHT_LEAN)))
        heading = None
        lines = [item for item in (left, right) if item is not None]
        if lines:
            vx, vy = self.vanish
            # Straight-line lean at this line's own position = pointing at the vanishing point.
            for item in lines:
                item["dev"] = item["angle"]-math.degrees(math.atan((vx-item["x"])/max(1., look_y-vy)))
            heading = sum(item["dev"] for item in lines)/len(lines)
            if left and right and abs(left["angle"]+right["angle"]) < 8 and left["slope"] != right["slope"]:
                # Symmetric pair = straight road: where the two edges meet is the vanishing point.
                d = (right["x"]-left["x"])/(left["slope"]-right["slope"])  # rows below lookahead (<0 = above)
                if -4*h < d < -.2*h:
                    vx, vy = left["x"]+left["slope"]*d, look_y+d
                    self.vanish = (self.vanish[0]+.05*(vx-self.vanish[0]), self.vanish[1]+.05*(vy-self.vanish[1]))

        # The shortcut's dashed centre line as a target of its own. Above, it is one edge of a
        # half-width lane: right after the shortcut turn (2026-11-03, video 70.1 s) the car was on
        # it, it read as the right edge and the target went half a lane to the left (turn −114,
        # heading −107°). Between the turn and the descent the drive controller keeps the car on it
        # instead (the line leads onto the ramp): dash_near is its offset at the bottom row (the
        # bumper), dash_dev its lean against a line parallel to the car, dash_correction the
        # lane-style correction (offset at the lookahead row plus the lean term).
        dash_correction = dash_near = None
        dash = centre_dash(dash_source, top, car_x, look_y, self.vanish)
        if dash:
            x, dev = dash["x"], dash["dev"]
            dash_near = (float(np.polyval(dash["coeff"], h-1))-car_x)/(w/2)*100
            if self.dash_target is None or now-self.dash_update > .4:
                self.dash_target = x/w
            else:
                self.dash_target += (1-math.exp(-max(.001, now-self.dash_update)/.12))*(x/w-self.dash_target)
            self.dash_update = now
            ahead = settings.get("heading_gain", HEADING_GAIN)*dev
            dash_correction = max(-100., min(100., (self.dash_target*w-car_x)/(w/2)*100
                                             + max(-HEADING_LIMIT, min(HEADING_LIMIT, ahead))))

        correction = None
        if center is not None:
            if self.target is None or now-self.last_update > .4:
                self.target = center/w
            else:
                alpha = 1-math.exp(-max(.001, now-self.last_update)/.12)
                self.target += alpha*(center/w-self.target)
            self.last_update = now
            offset = (self.target*w-car_x)/(w/2)*100
            ahead = settings.get("heading_gain", HEADING_GAIN)*(heading or 0.)
            correction = max(-100., min(100., offset + max(-HEADING_LIMIT, min(HEADING_LIMIT, ahead))))
        else:
            self.target = None

        # Crossing cue: an island apex ahead. (A single straight line running across the
        # centre was tried as a cue too, but a curve's outer line looks the same.)
        if correction is not None:
            self.history.append((now, correction))
        while self.history and now-self.history[0][0] > .5:
            self.history.popleft()
        cue = "island" if folds else None
        if cue:
            self.fold_seen = now
        armed = self.fold_seen is not None and 0 <= now-self.fold_seen <= ARM_WINDOW
        meet = None
        if left and right and left["slope"] != right["slope"]:
            meet = (right["x"]-left["x"])/(left["slope"]-right["slope"])
        # Clean = a normal pair: both lines, usual width, not converging close ahead.
        # (A curve right after the crossing is still a clean pair and must steer.)
        clean = (left is not None and right is not None and meet is not None and not -300 < meet < 0
                 and (self.lane_width is None
                      or .7*self.lane_width <= right["x"]-left["x"] <= 1.3*self.lane_width))
        self.clean_since = (self.clean_since or now) if clean else None
        if self.hold_since is None and armed and not clean:
            values = [value for _, value in self.history] or [0.]
            # Recent steering was probably a reaction to the converging lines: start near straight.
            self.hold, self.hold_since = max(-8., min(8., sum(values)/len(values))), now
            self.hold_width, self.island_side, self.island_guide = self.lane_width or width, None, None
        elif self.hold_since is not None and (now-self.hold_since > HOLD_MAX or (
                self.clean_since is not None and now-self.clean_since >= CLEAN_RELEASE
                and (self.fold_seen is None or now-self.fold_seen > .3))):
            # Released by a clean pair: the crossing is behind us. Disarm so a later
            # single-line frame (a normal curve) is not mistaken for the crossing again.
            self.hold_since, self.fold_seen = None, None
        crossing = self.hold_since is not None
        # Line following as if there were no crossing hold: the drive controller uses it
        # where it knows there is no figure-8 crossing (right after the ramp-top shortcut).
        line_correction, line_state = correction, state
        guide = None
        if crossing:
            islands = [f for f in folds if f["down"]]  # V: apex toward the car
            if islands:
                apex = max(islands, key=lambda f: f["y"])  # the nearest one
                if settings.get("island_force") in ("left", "right"):
                    # ISLAND_FORCE: the drive knows from the lap position which side this crossing's V is
                    # passed on (development_drive ISLAND_RIGHT), whatever side it first appears on
                    self.island_side = settings["island_force"]
                elif self.island_side is None:
                    if abs(apex["x"]-car_x) < ISLAND_AMBIGUOUS*w and line_correction is not None:
                        self.island_side = "right" if line_correction > 0 else "left"
                    else:
                        self.island_side = "right" if apex["x"] < car_x else "left"
                vy = self.vanish[1]
                sign = 1 if self.island_side == "right" else -1
                # The apex and the far end of the arm on the car's side (the car's own lane
                # edge): a heading towards the arm shows at its far end before the apex.
                arm = apex["ends"][1 if self.island_side == "right" else 0]
                short = max(ISLAND_CLEARANCE*.5*self.hold_width*max(0., py-vy)/max(1., look_y-vy)
                            - sign*(car_x-px) for px, py in ((apex["x"], apex["y"]), arm))
                if short > 0:
                    guide = max(-ISLAND_LIMIT, min(ISLAND_LIMIT, sign*short/(w/2)*100))
                    self.island_guide = (now, guide)
                else:
                    self.island_guide = None  # clear of the V: the encoder hold keeps the heading
            elif self.island_guide is not None and 0 <= now-self.island_guide[0] <= ISLAND_MEMORY:
                guide = self.island_guide[1]
        if guide is not None:
            self.hold *= .9
            correction, state = guide, "island"
            reason = f"路口：從島區尖角{'右' if self.island_side == 'right' else '左'}側通過。"
            self.target = None
        elif crossing:
            self.hold *= .9
            correction, state = self.hold, "crossing"
            reason = "路口：直行通過，暫不依白線轉向。"
            self.target = None

        raw, binary = frame.copy(), cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        for canvas in (raw, binary):
            cv2.line(canvas, (0, top), (w-1, top), (120, 120, 120), 1)
            for x in range(0, w, 24):
                cv2.line(canvas, (x, look_y), (min(x+10, w-1), look_y), (150, 150, 150), 1)
            cv2.line(canvas, (round(car_x), top), (round(car_x), h-1), (140, 140, 140), 1)
            for c, color in ((left, (255, 190, 45)), (right, (30, 155, 255))):
                if c and canvas is binary:  # fitted lines only on the mask; camera view stays readable
                    ys = np.linspace(c["y0"], c["y1"], 50)
                    pts = np.column_stack((np.polyval(c["coeff"], ys/h), ys)).round().astype(np.int32)
                    cv2.polylines(canvas, [pts], False, color, 3, cv2.LINE_AA)
            if sensor is not None and canvas is binary:  # lap-timing sensor
                cv2.rectangle(canvas, (round(sensor[0]*w)-14, round(sensor[1]*h)-10),
                              (round(sensor[0]*w)+14, round(sensor[1]*h)+10), (0, 220, 255), 2)
            if dash_correction is not None and canvas is binary:  # centre dashed line + its target
                ys = np.array([dash["y0"], h-1])
                xs = np.polyval(dash["coeff"], ys)
                cv2.line(canvas, (round(xs[0]), round(ys[0])), (round(xs[1]), round(ys[1])), (40, 40, 255), 2, cv2.LINE_AA)
                cv2.circle(canvas, (round(self.dash_target*w), look_y), 6, (40, 40, 255), -1)
            if dashes and canvas is binary:
                (x0, y0), (x1, y1) = dashes["ends"]
                cv2.line(canvas, (round(x0), round(y0)), (round(x1), round(y1)), (255, 80, 255), 2, cv2.LINE_AA)
                cv2.circle(canvas, (round(car_x), round(dashes["y"])), 6, (255, 80, 255), -1)
            if correction is not None:
                tx = round(car_x + correction*(w/2)/100)  # includes the heading term
                color = ((90, 240, 130) if state == "both" else (0, 230, 255) if state == "crossing"
                         else (255, 120, 255) if state == "island" else (40, 170, 255))
                cv2.arrowedLine(canvas, (round(car_x), h-12), (tx, look_y), color, 3, cv2.LINE_AA, tipLength=.12)
                cv2.circle(canvas, (tx, look_y), 7, color, -1)

        deadband = settings["deadband"]
        direction = ("unknown" if correction is None else "left" if correction < -deadband
                     else "right" if correction > deadband else "straight")
        result = dict(state=state, direction=direction, reason=reason,
                      correction=None if correction is None else round(correction, 1),
                      preview_correction=None if correction is None else round(correction, 1),
                      # "tracked" tells the development controller this is a single-line estimate.
                      geometry_state="tracked" if state in ("left", "right") else state,
                      heading_deg=None if heading is None else round(heading, 1),
                      crossing=crossing, crossing_cue=cue, folds=len(folds),
                      island_side=self.island_side if guide is not None else None,
                      line_correction=None if line_correction is None else round(line_correction, 1),
                      line_state=line_state,
                      # row (fraction of height) where the crossing dashed line meets the car's column
                      dash_row=None if dashes is None else round(dashes["y"]/h, 3),
                      dashes=0 if dashes is None else dashes["count"],
                      dashed_lines=len(dash_lines),
                      # correction that centres the car on the nearest joined dashed line (see above)
                      dash_correction=None if dash_correction is None else round(dash_correction, 1),
                      dash_x=None if dash_correction is None else round(self.dash_target, 3),
                      dash_near=None if dash_near is None else round(dash_near, 1),
                      dash_dev=None if dash is None else round(dash["dev"], 1),
                      # lap-timing sensor: position in this frame, passes so far, frame time of the latest
                      sensor=None if sensor is None else [round(sensor[0], 3), round(sensor[1], 3)],
                      sensor_passes=self.sensor_passes, sensor_passed_at=self.sensor_passed_at,
                      lane_width_percent=round(width/w*100, 1) if state != "both" else round(self.lane_width/w*100, 1),
                      candidates=len(candidates), white_percent=round(white*100, 1),
                      width=w, height=h, processing_ms=round((time.perf_counter()-started)*1000, 2))
        return raw, binary, result
