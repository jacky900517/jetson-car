"""White tape lane geometry and image-space correction; no vehicle commands."""
import math
import time
from itertools import combinations

import cv2
import numpy as np


DEFAULTS = dict(white_min=180, saturation_max=90, roi_top=35,
                lookahead=65, camera_center=50, deadband=3,
                focus_mode="keep", focus_position=240)
LIMITS = dict(white_min=(50, 250), saturation_max=(0, 255),
              roi_top=(10, 75), lookahead=(25, 92), camera_center=(30, 70),
              deadband=(1, 15), focus_position=(0, 1023))


def validate_settings(values, base=None):
    result = dict(DEFAULTS if base is None else base)
    if not isinstance(values, dict) or set(values) - set(DEFAULTS):
        raise ValueError("辨識參數格式不正確。")
    for key, value in values.items():
        if key == "focus_mode":
            if value not in ("keep", "auto", "manual"):
                raise ValueError("不支援的對焦模式。")
        else:
            lo, hi = LIMITS[key]
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or not lo <= value <= hi):
                raise ValueError(f"{key} 必須介於 {lo} 與 {hi}。")
            value = int(round(value))
        result[key] = value
    if result["lookahead"] < result["roi_top"] + 8:
        raise ValueError("前視位置必須在辨識區域起點下方至少 8%。")
    return result


class LaneDetector:
    def __init__(self):
        self.target = None
        self.last_pair = 0.0
        self.settings_signature = None

    @staticmethod
    def _fit(points, height):
        p = np.asarray(points, dtype=float)
        yy, xx = p[:, 1] / height, p[:, 0]
        keep = np.ones(len(p), dtype=bool)
        for _ in range(3):
            if np.count_nonzero(keep) < 5:
                return None
            coeff = np.polyfit(yy[keep], xx[keep], 2)
            residual = np.abs(np.polyval(coeff, yy) - xx)
            scale = max(4.0, float(np.median(residual[keep])) * 3.5)
            keep = residual <= scale
        if np.count_nonzero(keep) < 5:
            return None
        return dict(coeff=coeff, y0=float(p[keep, 1].min()),
                    y1=float(p[keep, 1].max()), n=int(keep.sum()),
                    rmse=float(np.sqrt(np.mean(residual[keep] ** 2))))

    @staticmethod
    def _tracks(mask, top, min_span=.17):
        h, w = mask.shape
        step = max(6, h // 36)
        tracks = []
        for y in range(h - step // 2 - 1, top + 1, -step):
            band = mask[max(top, y-2):min(h, y+3)]
            occupied = np.mean(band > 0, axis=0) >= .5
            edges = np.diff(np.r_[False, occupied, False].astype(np.int8))
            starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0]
            runs = [(float((a+b-1)/2), int(b-a)) for a, b in zip(starts, ends)
                    if max(2, w*.004) <= b-a <= w*.14]
            runs = sorted(runs, key=lambda r: r[1], reverse=True)[:16]
            matches = []
            for ti, track in enumerate(tracks):
                lastx, lasty = track[-1]
                gap = lasty-y
                if gap > step*4:
                    continue
                slope = 0.0
                if len(track) >= 2:
                    oldx, oldy = track[max(0, len(track)-4)]
                    slope = np.clip((lastx-oldx)/(lasty-oldy), -3, 3)
                predicted = lastx + slope*(y-lasty)
                tolerance = max(w*.045, gap*1.2)
                for ri, (x, _) in enumerate(runs):
                    distance = abs(x-predicted)
                    if distance < tolerance:
                        matches.append((distance, ti, ri))
            used_tracks, used_runs = set(), set()
            for _, ti, ri in sorted(matches):
                if ti not in used_tracks and ri not in used_runs:
                    tracks[ti].append((runs[ri][0], y))
                    used_tracks.add(ti)
                    used_runs.add(ri)
            for ri, (x, _) in enumerate(runs):
                if ri not in used_runs:
                    tracks.append([(x, y)])
        candidates = []
        for points in tracks:
            if len(points) < 6 or points[0][1]-points[-1][1] < h*min_span:
                continue
            fit = LaneDetector._fit(points, h)
            if fit and fit["rmse"] < w*.025:
                candidates.append(fit)
        return sorted(candidates, key=lambda c: c["n"], reverse=True)[:10]

    def process(self, frame, settings, now=None):
        started = time.perf_counter()
        now = time.monotonic() if now is None else now
        h, w = frame.shape[:2]
        signature = tuple(settings[k] for k in DEFAULTS if not k.startswith("focus"))
        if signature != self.settings_signature:
            self.target = None
            self.settings_signature = signature
        top = round(h*settings["roi_top"]/100)
        look_y = round(h*settings["lookahead"]/100)
        car_x = w*settings["camera_center"]/100
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 0, settings["white_min"]),
                           (180, settings["saturation_max"], 255))
        mask[:top] = 0
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 3), np.uint8))
        mask[:top] = 0
        white_fraction = float(np.count_nonzero(mask[top:]) / mask[top:].size)
        candidates = self._tracks(mask, top) if white_fraction < .48 else []
        best = None
        for a, b in combinations(candidates, 2):
            y0, y1 = max(a["y0"], b["y0"]), min(a["y1"], b["y1"])
            if y1-y0 < h*.15:
                continue
            ys = np.linspace(y0, y1, 7)/h
            ax, bx = np.polyval(a["coeff"], ys), np.polyval(b["coeff"], ys)
            if ax[-1] > bx[-1]:
                a, b, ax, bx = b, a, bx, ax
            widths = bx-ax
            if (np.min(widths) < w*.12 or np.max(widths) > w*1.10
                    or widths[-1] < widths[0]*.65):
                continue
            # Move the preview point into the observed overlap, never invent a missing near boundary.
            effective_y = int(np.clip(look_y, y0, y1))
            lx, rx = (float(np.polyval(c["coeff"], effective_y/h)) for c in (a, b))
            if not -w*.05 <= lx < rx <= w*1.05 or rx-lx < w*.12:
                continue
            quality = min(1, (y1-y0)/(h*.42))*max(0, 1-(a["rmse"]+b["rmse"])/(w*.04))
            if quality < .2:
                continue
            center = (lx+rx)/2
            score = ((y1-y0)/h + (a["n"]+b["n"])/80
                     - (a["rmse"]+b["rmse"])/w*8 - abs(effective_y-look_y)/h*.5)
            if self.target is not None and now-self.last_pair < .4:
                score -= abs(center/w-self.target)*.7
            if best is None or score > best[0]:
                best = (score, a, b, center, y0, y1, effective_y)
        result = dict(direction="unknown", state="lost", correction=None,
                      confidence=0, candidates=len(candidates), white_percent=round(white_fraction*100, 1),
                      reason="找不到兩條可靠白線，請確認鏡頭與白色門檻。",
                      width=w, height=h, target=None)
        raw, binary = frame.copy(), cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        requested_y = look_y
        if best:
            look_y = best[-1]
        for canvas in (raw, binary):
            cv2.line(canvas, (0, top), (w-1, top), (120, 120, 120), 1)
            for x in range(0, w, 24):
                cv2.line(canvas, (x, look_y), (min(x+10, w-1), look_y), (150, 150, 150), 1)
            cv2.line(canvas, (round(car_x), top), (round(car_x), h-1), (140, 140, 140), 1)
        if best:
            _, left, right, center, y0, y1, look_y = best
            if self.target is None or now-self.last_pair > .4:
                self.target = center/w
            else:
                alpha = 1-math.exp(-max(.001, now-self.last_pair)/.12)
                self.target += alpha*(center/w-self.target)
            self.last_pair = now
            target_x = self.target*w
            correction = (target_x-car_x)/(w/2)*100
            direction = ("left" if correction < -settings["deadband"] else
                         "right" if correction > settings["deadband"] else "straight")
            quality = min(1, (y1-y0)/(h*.42))*max(0, 1-(left["rmse"]+right["rmse"])/(w*.04))
            result.update(direction=direction, state="both", correction=round(correction, 1),
                          confidence=round(quality*100), reason="左右白線已配對；方向依前視點相對車頭中心計算。",
                          target=[round(target_x), look_y], lookahead_used=round(look_y/h*100, 1))
            if abs(look_y-requested_y) > h*.03:
                result["reason"] = f"雙線已配對；前視點移至共同可見範圍（畫面 {result['lookahead_used']}%）。"
            ys = np.linspace(y0, y1, 60)
            lx, rx = np.polyval(left["coeff"], ys/h), np.polyval(right["coeff"], ys/h)
            for canvas in (raw, binary):
                for xs, color, thick in ((lx, (255, 190, 45), 3), (rx, (30, 155, 255), 3),
                                         ((lx+rx)/2, (110, 240, 70), 2)):
                    pts = np.column_stack((xs, ys)).round().astype(np.int32)
                    cv2.polylines(canvas, [pts], False, color, thick, cv2.LINE_AA)
                cv2.arrowedLine(canvas, (round(car_x), h-12), (round(target_x), look_y),
                                (90, 240, 130), 3, cv2.LINE_AA, tipLength=.12)
                cv2.circle(canvas, (round(target_x), look_y), 7, (90, 240, 130), -1)
        else:
            self.target = None
            if white_fraction >= .48:
                result["reason"] = "白色區域過多：請提高亮度門檻，或調整辨識範圍。"
            elif candidates:
                result.update(state="partial", reason="白線不足或無法可靠配對，暫不提供修正方向。")
                for candidate in candidates[:2]:
                    ys = np.linspace(candidate["y0"], candidate["y1"], 40)
                    xs = np.polyval(candidate["coeff"], ys/h)
                    pts = np.column_stack((xs, ys)).round().astype(np.int32)
                    for canvas in (raw, binary):
                        cv2.polylines(canvas, [pts], False, (100, 170, 190), 2, cv2.LINE_AA)
        result["processing_ms"] = round((time.perf_counter()-started)*1000, 2)
        return raw, binary, result
