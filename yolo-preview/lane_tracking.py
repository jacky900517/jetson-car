"""Single-boundary estimation using current observed pixels and prior lane width.

This is image-space estimation, not calibrated road geometry. The default
reference expires after two seconds; development mode explicitly disables that
expiry. Motor start/stop policy belongs to the controller, not this estimator.
"""
import math
import time

import cv2
import numpy as np

from lane_guidance import LaneGuidance


class LaneTracking:
    MAX_SINGLE_SECONDS = 2.0
    PAIR_CONFIRM_SECONDS = .3

    def __init__(self, max_single_seconds=MAX_SINGLE_SECONDS):
        self.geometry = LaneGuidance()
        self.max_single_seconds = max_single_seconds
        self.reset()

    def reset(self):
        self.reference = self.previous = None
        self.pair_since = self.last_at = None
        self.side = None
        self.shape = None

    @staticmethod
    def _curve(points, height):
        points = np.asarray(points, dtype=float)
        return dict(coeff=np.polyfit(points[:, 1]/height, points[:, 0], 2),
                    y0=float(points[:, 1].min()), y1=float(points[:, 1].max()))

    def _reject(self, result, reason):
        # An ambiguous/absent boundary breaks continuity; only stable real
        # paired observations can seed another single-line interval.
        self.reference = self.previous = None
        self.pair_since = None
        self.side = None
        result.update(control_reason=reason, reason=reason)
        return result

    def process(self, mask, now=None):
        now = time.monotonic() if now is None else now
        result = self.geometry.process(mask)
        height, width = result["height"], result["width"]
        shape = (height, width)
        if (type(now) not in (int, float) or not math.isfinite(now)
                or (self.last_at is not None and now <= self.last_at)):
            self.reset()
            result.update(state="none", control_eligible=False, correction=None,
                          preview_correction=None, path=[], target=None, direction="unknown")
            return self._reject(result, "影格時間未更新，不能延續單線循跡。")
        if (self.shape != shape or
                (self.last_at is not None and now-self.last_at > .3)):
            self.reset()
        self.last_at, self.shape = now, shape
        if result["state"] == "both" and result["control_eligible"]:
            curves = {side: self._curve(points, height)
                      for side, points in result["boundaries"].items()}
            # One good frame between repeated misses cannot renew a 2s lease.
            if self.pair_since is None:
                self.pair_since = now
            if now-self.pair_since >= self.PAIR_CONFIRM_SECONDS:
                self.reference = dict(at=now, curves=curves)
            self.previous, self.side = curves, None
            result["tracking_mode"] = "paired"
            return result

        self.pair_since = None
        if result["state"] != "single":
            return self._reject(result, result["control_reason"])
        ref = self.reference
        if ref is None or self.previous is None:
            return self._reject(result, "單線尚無穩定雙線寬度參考，需先看到雙線才能循跡。")
        if self.max_single_seconds is not None and now-ref["at"] >= self.max_single_seconds:
            return self._reject(result, "單線估計已達 2 秒，需重新看到穩定雙線。")

        binary = (np.isfinite(mask) & (np.asarray(mask) > 0)).astype(np.uint8)
        w, h = min(width, 640), max(16, round(height*min(width, 640)/width))
        if (w, h) != (width, height):
            binary = cv2.resize(binary, (w, h), interpolation=cv2.INTER_NEAREST)
        tracks = self.geometry._tracks(binary)
        if len(tracks) != 1:
            return self._reject(result, "可見標線不只一條且無法配對，不能選定單線身份。")
        track = tracks[0]
        observed = dict(coeff=track["coeff"]*(width/w),
                        y0=track["y0"]*height/h, y1=track["y1"]*height/h)
        distances = {}
        for side, previous in self.previous.items():
            lo, hi = max(previous["y0"], observed["y0"]), min(previous["y1"], observed["y1"])
            if hi-lo < height*.12:
                distances[side] = math.inf
            else:
                rows = np.linspace(lo, hi, 16)/height
                delta = np.polyval(observed["coeff"], rows)-np.polyval(previous["coeff"], rows)
                distances[side] = float(np.sqrt(np.mean(delta**2)))
        side = min(distances, key=distances.get)
        other = "right" if side == "left" else "left"
        if (distances[side] > width*.10 or distances[other]-distances[side] < width*.08
                or (self.side is not None and self.side != side)):
            return self._reject(result, "單線位置跳變或左右身份不明，不能延續循跡。")
        if self.geometry._end_support(track, side, h, w) == "incomplete":
            return self._reject(result, "單線在畫面內中斷，缺少近端或邊緣支撐。")

        left, right = ref["curves"]["left"], ref["curves"]["right"]
        lo = max(observed["y0"], left["y0"], right["y0"])
        hi = min(observed["y1"], left["y1"], right["y1"])
        if hi-lo < height*.18:
            return self._reject(result, "單線與寬度參考的共同範圍不足，不能外推路線。")
        # Evaluate inliers within the shared observed interval, just like the
        # paired geometry. Clipped endpoints outside it are not missing rows.
        points, raw = track["points"], track["raw_points"]
        points = points[(points[:, 1]*height/h >= lo) & (points[:, 1]*height/h <= hi)]
        raw_count = np.count_nonzero((raw[:, 1]*height/h >= lo) & (raw[:, 1]*height/h <= hi))
        coverage = len(points)/(1+(hi-lo)*h/height/max(3, round(h/48)))
        inliers = len(points)/max(1, raw_count)
        if (len(points) < 8 or coverage < .85 or inliers < .9
                or np.max(np.diff(np.sort(points[:, 1]))) > h*.065):
            return self._reject(result, "單線不連續或品質不足，不能延續循跡。")
        look_y = lo+self.geometry.LOOKAHEAD*(hi-lo)
        if np.min(np.abs(track["points"][:, 1]*height/h-look_y)) > height/40:
            return self._reject(result, "前視點附近缺少單線觀測。")
        ys = np.linspace(hi, lo, 32)
        width_coeff = right["coeff"]-left["coeff"]
        widths = np.polyval(width_coeff, ys/height)
        centre_coeff = observed["coeff"]+(width_coeff/2 if side == "left" else -width_coeff/2)
        centres = np.polyval(centre_coeff, ys/height)
        target_x = float(np.polyval(centre_coeff, look_y/height))
        previous_centre = (self.previous["left"]["coeff"]+self.previous["right"]["coeff"])/2
        jump = abs(target_x-float(np.polyval(previous_centre, look_y/height)))/(width/2)
        quality = round(float(100*min(1., coverage)*inliers
                              *max(0., 1-track["rmse"]/(w*.035))))
        correction = (target_x-width/2)/(width/2)
        if (quality < 60 or jump > .12 or abs(correction) > .6
                or np.min(widths) < width*.14 or np.max(widths) > width*1.01
                or np.min(centres) < width*.05 or np.max(centres) > width*.95
                or not centres[0]-widths[0]/2 < width/2 < centres[0]+widths[0]/2):
            return self._reject(result, "單線推估的路寬、中心或轉向變化不合理。")

        def pixels(xs, rows):
            return [[round(float(x)), round(float(y))] for x, y in zip(xs, rows)]
        observed_x = np.polyval(observed["coeff"], ys/height)
        # Only real observed boundary pixels are exposed as boundaries. The
        # estimated centre path is explicitly marked for the amber renderer.
        boundaries = {"left": [], "right": []}
        boundaries[side] = pixels(observed_x, ys)
        timing = (f"參考已使用 {now-ref['at']:.1f} 秒，研發模式不設單線時限。"
                  if self.max_single_seconds is None else
                  f"參考已使用 {now-ref['at']:.1f}／{self.max_single_seconds:.1f} 秒。")
        reason = f"單線推估：依可見{'左' if side == 'left' else '右'}線與最近雙線寬度計算；"+timing
        result.update(state="tracked", confidence=min(quality, 75), control_eligible=True,
                      correction=round(correction, 4), preview_correction=round(correction, 4),
                      direction=("left" if correction < -.03 else "right" if correction > .03 else "straight"),
                      path=pixels(centres, ys), target=[round(target_x), round(look_y)],
                      boundaries=boundaries, observed_y=[round(lo), round(hi)],
                      reason=reason, control_reason=reason, tracking_mode="single",
                      observed_side=side, reference_captured_at=ref["at"],
                      tracking_until=(ref["at"]+self.max_single_seconds
                                      if self.max_single_seconds is not None else None))
        inferred = dict(coeff=observed["coeff"]+(width_coeff if side == "left" else -width_coeff),
                        y0=lo, y1=hi)
        self.previous = {side: observed, other: inferred}
        self.side = side
        return result
