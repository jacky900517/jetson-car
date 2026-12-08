"""Conservative image-space lane guidance from the current YOLO union mask.

This module has no vehicle I/O and retains no previous-frame path. Positive
correction means right. Confidence describes geometry, not YOLO confidence or
the probability that driving is safe. Camera centre and a level, forward-facing
view are assumed; this is not a metric road or vehicle dynamics model.
"""
from itertools import combinations

import cv2
import numpy as np


class LaneGuidance:
    """Fit observed paired boundaries; never infer a missing driving boundary."""

    # Fraction of the observed interval, measured from its far end. This is
    # never a fraction of the full image and never extrapolates below a lane.
    LOOKAHEAD = .60
    MIN_SPAN = .20
    LOWER_SUPPORT = .86
    DEADBAND = .03

    @staticmethod
    def _fit(points, h, w, step):
        if len(points) < 6:
            return None
        points = np.asarray(points, dtype=np.float64)
        yy, xx = points[:, 1] / h, points[:, 0]
        if np.ptp(yy) < .12:
            return None
        keep = np.ones(len(points), dtype=bool)
        for _ in range(3):
            if keep.sum() < 6:
                return None
            coeff = np.polyfit(yy[keep], xx[keep], 2)
            residual = np.abs(np.polyval(coeff, yy) - xx)
            keep = residual <= max(2.0, float(np.median(residual[keep])) * 3.5)
        if keep.sum() < 6 or keep.mean() < .82:
            return None
        coeff = np.polyfit(yy[keep], xx[keep], 2)
        residual = np.abs(np.polyval(coeff, yy[keep]) - xx[keep])
        rmse = float(np.sqrt(np.mean(residual ** 2)))
        observed = points[keep]
        y0, y1 = float(observed[:, 1].min()), float(observed[:, 1].max())
        if y1 - y0 < h * .12 or rmse > w * .012:
            return None
        gaps = np.diff(np.sort(observed[:, 1]))
        return dict(coeff=coeff, y0=y0, y1=y1, points=observed, raw_points=points,
                    n=int(keep.sum()), inliers=float(keep.mean()), rmse=rmse,
                    coverage=float(keep.sum() / (1 + (y1-y0)/step)),
                    max_gap=float(gaps.max()) if len(gaps) else h)

    @classmethod
    def _tracks(cls, mask):
        h, w = mask.shape
        step = max(3, round(h / 48))
        top = round(h * .08)
        tracks = []
        for y in range(h - step // 2 - 1, top, -step):
            band = mask[max(0, y-1):min(h, y+2)]
            occupied = np.count_nonzero(band, axis=0) >= 2
            edges = np.diff(np.r_[False, occupied, False].astype(np.int8))
            starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0]
            runs = [(float((a+b-1)/2), int(b-a)) for a, b in zip(starts, ends)
                    if max(2, w * .002) <= b-a <= w * .12]
            # Bound work on fragmented/noisy masks without manufacturing tracks.
            if len(runs) > 16:
                continue
            matches = []
            for ti, track in enumerate(tracks):
                lastx, lasty = track[-1]
                gap = lasty - y
                if gap > step * 3:
                    continue
                slope = 0.0
                if len(track) >= 2:
                    oldx, oldy = track[max(0, len(track)-4)]
                    slope = np.clip((lastx-oldx)/(lasty-oldy), -5, 5)
                predicted = lastx + slope * (y-lasty)
                for ri, (x, _) in enumerate(runs):
                    distance = abs(x-predicted)
                    if distance <= max(w * .04, gap * 2):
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
        fitted = [cls._fit(points, h, w, step) for points in tracks]
        return sorted((fit for fit in fitted if fit), key=lambda t: t["n"], reverse=True)[:12]

    @staticmethod
    def _pair(a, b, h, w):
        y0, y1 = max(a["y0"], b["y0"]), min(a["y1"], b["y1"])
        if y1-y0 < h * .12:
            return None
        ys = np.linspace(y0, y1, 32)
        ax, bx = np.polyval(a["coeff"], ys/h), np.polyval(b["coeff"], ys/h)
        if ax[-1] > bx[-1]:
            a, b, ax, bx = b, a, bx, ax
        widths = bx-ax
        # A crossing, merged marking, or duplicate same-side fragment is not a
        # usable pair. Reject a reversed perspective taper as well.
        if (np.min(widths) < w*.14 or np.max(widths) > w*1.01
                or widths[-1] < widths[0]*.75
                or np.any(np.diff(widths) < -w*.012)
                or np.min(ax) < -w*.01 or np.max(bx) > w*1.01):
            return None
        # Pair identity must straddle the camera axis in its nearest observed
        # section. Two detected pieces on the same side cannot become a lane.
        if not ax[-1] + w*.035 < w/2 < bx[-1] - w*.035:
            return None
        # Highly bending fitted traces are not a reliable road boundary.
        slopes = [np.polyval(np.polyder(t["coeff"]), ys/h)/h for t in (a, b)]
        if any(np.max(np.abs(slope)) > 5 for slope in slopes):
            return None
        # Count actual paired scan rows, not the 32 interpolated display points.
        shared = np.intersect1d(a["points"][:, 1], b["points"][:, 1])
        shared = shared[(shared >= y0) & (shared <= y1)]
        step = max(3, round(h / 48))
        coverage = len(shared) / (1 + (y1-y0)/step)
        residuals, inliers = [], []
        for track in (a, b):
            points = track["points"]
            points = points[(points[:, 1] >= y0) & (points[:, 1] <= y1)]
            error = points[:, 0] - np.polyval(track["coeff"], points[:, 1]/h)
            residuals.append(float(np.sqrt(np.mean(error**2))))
            raw = track["raw_points"]
            observed_count = np.count_nonzero((raw[:, 1] >= y0) & (raw[:, 1] <= y1))
            inliers.append(len(points) / observed_count)
        # Span is an explicit evidence gate below. A lane leaving the image
        # sides must not lose quality merely for not reaching its bottom.
        quality = (min(1.0, coverage)
                   * min(inliers)
                   * max(0.0, 1-sum(residuals)/(w*.035)))
        return dict(left=a, right=b, y0=y0, y1=y1, ys=ys,
                    lx=ax, rx=bx, quality=quality, shared=shared, coverage=coverage,
                    inliers=inliers)

    @classmethod
    def _end_support(cls, track, side, h, w):
        """Distinguish supported lower/side exits from an interior truncation."""
        if track["y1"] >= h*cls.LOWER_SUPPORT:
            return "lower"
        # Require observed endpoint samples AND an outward fitted tangent.
        # Looking only at the polynomial would accept an extrapolated exit.
        points = track["points"]
        nearest = points[np.argsort(points[:, 1])[-2:], 0]
        slope = float(np.polyval(np.polyder(track["coeff"]), track["y1"]/h)/h)
        if side == "left" and np.max(nearest) <= w*.04 and slope < -.15:
            return "edge"
        if side == "right" and np.min(nearest) >= w*.96 and slope > .15:
            return "edge"
        return "incomplete"

    def process(self, mask, now=None):
        """Return JSON-safe geometry in source pixels, from this mask only.

        ``both`` is eligible for an external controller's further checks;
        ``preview`` is observed paired geometry with insufficient control
        support. All other states have no path, target or correction. ``now``
        is accepted for API compatibility; freshness belongs to the caller.
        """
        source = np.asarray(mask)
        if source.ndim != 2 or min(source.shape, default=0) < 16:
            raise ValueError("車道遮罩必須是至少 16×16 的二維影像。")
        height, width = source.shape
        result = dict(state="none", confidence=0, correction=None, preview_correction=None,
                      control_eligible=False,
                      direction="unknown", reason="未辨識到可用車道線。",
                      path=[], target=None, car=[width/2, height-1],
                      boundaries={"left": [], "right": []}, width=width, height=height,
                      candidates=0)
        # Finite positive values only; NaN/Inf must never become foreground.
        binary = (np.isfinite(source) & (source > 0)).astype(np.uint8)
        w = min(width, 640)
        h = max(16, round(height * w / width))
        if (w, h) != (width, height):
            binary = cv2.resize(binary, (w, h), interpolation=cv2.INTER_NEAREST)
        if binary.mean() > .42:
            result["reason"] = "遮罩範圍過大，無法確認左右車道線。"
            result["control_reason"] = result["reason"]
            return result
        tracks = self._tracks(binary)
        result["candidates"] = len(tracks)
        if tracks:
            result.update(state="single", reason="只有單側或無法可靠配對的車道線，本幀不符合自走條件。")
        pairs = []
        for a, b in combinations(tracks, 2):
            pair = self._pair(a, b, h, w)
            if pair is None:
                continue
            # Reject an outer pair when another sustained marking lies inside
            # it. Picking the outermost pair can centre on a neighbouring lane.
            intruder = False
            for other in tracks:
                if other is a or other is b:
                    continue
                lo, hi = max(pair["y0"], other["y0"]), min(pair["y1"], other["y1"])
                if hi-lo < h*.12:
                    continue
                ys = np.linspace(lo, hi, 12)/h
                xx = np.polyval(other["coeff"], ys)
                lx = np.polyval(pair["left"]["coeff"], ys)
                rx = np.polyval(pair["right"]["coeff"], ys)
                if np.mean((xx > lx+w*.025) & (xx < rx-w*.025)) >= .75:
                    intruder = True
                    break
            if not intruder:
                pairs.append(pair)
        if not pairs:
            result["control_reason"] = result["reason"]
            return result
        pairs.sort(key=lambda pair: (pair["y1"]-pair["y0"])/h + pair["quality"], reverse=True)
        pair = pairs[0]
        left, right = pair["left"], pair["right"]
        y0, y1 = pair["y0"], pair["y1"]
        look_y = float(y0 + self.LOOKAHEAD*(y1-y0))
        target_left = float(np.polyval(left["coeff"], look_y/h))
        target_right = float(np.polyval(right["coeff"], look_y/h))
        target_x = (target_left + target_right)/2
        confidence = round(float(np.clip(pair["quality"]*100, 0, 100)))
        support = {side: self._end_support(track, side, h, w)
                   for side, track in (("left", left), ("right", right))}
        shared = pair["shared"]
        step = max(3, round(h / 48))
        enough = y1-y0 >= h*self.MIN_SPAN and len(shared) >= 10
        continuous = (pair["coverage"] >= .85 and len(shared) >= 2
                      and np.max(np.diff(shared)) <= h*.065
                      and np.min(np.abs(shared-look_y)) <= step
                      and min(pair["inliers"]) >= .90)
        target_supported = (w*.015 <= target_left < w/2-w*.035
                            and w/2+w*.035 < target_right <= w*.985
                            and target_right-target_left <= w*.94)
        eligible = (enough and continuous and confidence >= 60 and target_supported
                    and "incomplete" not in support.values() and len(pairs) == 1)
        if len(pairs) > 1:
            reason = "存在多組可能車道，僅顯示預估路徑。"
        elif not enough:
            reason = "雙線共同可見範圍太短，僅供方向預覽。"
        elif "incomplete" in support.values():
            reason = "標線在畫面內提早中斷，尚未確認延伸至下方或左右邊緣，僅供方向預覽。"
        elif not target_supported:
            reason = "前視位置的左右邊界不足或未包住車輛中心，僅供方向預覽。"
        elif not eligible:
            reason = "車道線連續性或幾何品質不足，僅顯示路徑。"
        else:
            reason = "可見雙線幾何通過；前視點位於共同可見範圍內，仍須 UART 與影像時效通過才能啟動。"
        sx, sy = width/w, height/h
        def pixels(xs, ys):
            return [[round(float(np.clip(x*sx, 0, width-1))),
                     round(float(np.clip(y*sy, 0, height-1)))] for x, y in zip(xs, ys)]
        # Near-to-far order lets renderers put an arrow at the path's far end.
        ys = pair["ys"][::-1]
        lx, rx = pair["lx"][::-1], pair["rx"][::-1]
        correction = float(np.clip((target_x-w/2)/(w/2), -1, 1))
        result.update(state="both" if eligible else "preview", confidence=confidence,
                      correction=round(correction, 4) if eligible else None,
                      preview_correction=round(correction, 4),
                      control_eligible=bool(eligible), control_reason=reason,
                      direction=("left" if correction < -self.DEADBAND else
                                 "right" if correction > self.DEADBAND else "straight"),
                      reason=reason, path=pixels((lx+rx)/2, ys),
                      target=pixels([target_x], [look_y])[0],
                      boundaries={"left": pixels(lx, ys), "right": pixels(rx, ys)},
                      observed_y=[round(y0*sy), round(y1*sy)],
                      paired_rows=len(shared), end_support=support)
        return result
