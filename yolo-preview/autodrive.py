"""Reuse the tested C2 UART coordinator; this module never connects on startup."""
from copy import deepcopy
from datetime import datetime, timezone
import importlib.util
import math
from pathlib import Path
import secrets

_source = Path(__file__).resolve().parents[1] / "lane-preview" / "vehicle.py"
_spec = importlib.util.spec_from_file_location("lane_uart_vehicle", _source)
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)


def _json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_safe(item) for item in value]
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    return str(value)


class AutoDrive(_module.Vehicle):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.config["pwm"] = 60
        # A page from before a service restart cannot submit an old arm request.
        self.stop_epoch = secrets.randbits(48)
        self.run_id = 0
        self.last_stop = None
        self._last_vision = None
        self._last_good_vision = None
        self._vision_wait = None
        self._wait_credit = False
        self._recovery_valid_since = None
        self._policy_reason = None
        self._source_vision = self.vision
        self.vision = self._remember_vision
        self.message = "尚未連接 UART；連接後將確認車輛韌體與中立狀態。"

    def _remember_vision(self):
        value = self._source_vision()
        self._last_vision = value
        return value

    def _vision_ok(self, vision):
        if vision.get("state") != "tracked":
            return super()._vision_ok(vision)
        reference, until = vision.get("reference_captured_at"), vision.get("tracking_until")
        if not (self.active and type(reference) in (int, float) and math.isfinite(reference)
                and type(until) in (int, float) and math.isfinite(until)
                and until == reference+2.0 and self.clock() < until
                and vision.get("observed_side") in ("left", "right")):
            return False
        return super()._vision_ok(dict(vision, state="both"))

    def _drive_pwm(self, vision, turn):
        # PWM is duty, not measured speed. The previous 30% corner reduction
        # could drop below breakaway torque; do not silently reduce it again.
        limit = 60 if vision.get("state") == "tracked" else 80
        return min(limit, round(self.config["pwm"]))

    @staticmethod
    def _stop_reason(reason, vision):
        if reason.startswith("道路辨識不足或影像超過 300 毫秒"):
            code, detail = vision.get("failure_code"), vision.get("failure_reason")
            if not code:
                age = vision.get("frame_age_ms")
                if vision.get("camera_state") != "running":
                    code, detail = "camera_unavailable", "相機目前沒有有效即時影像。"
                elif (type(age) not in (int, float) or not math.isfinite(age)
                      or not 0 <= age <= 300):
                    code, detail = "frame_stale", "相機影像已超過 300 毫秒或時間無效。"
                else:
                    code = "lane_geometry"
                    detail = vision.get("geometry_reason") or "車道幾何未符合自走條件。"
            return str(code), "自走停止：" + (str(detail) if detail else "車道辨識未符合自走條件。")
        if reason.startswith("單幀漏檢等待已超過"):
            return "vision_wait_timeout", reason
        if reason.startswith("連續兩張影像"):
            return "lane_missing", reason
        if reason.startswith("恢復影格"):
            return "lane_recovery_unstable", reason
        if reason.startswith("目前前進 PWM") or reason.startswith("單幀等待尚未"):
            return "vision_wait_unavailable", reason
        if "UART" in reason and "逾時" in reason:
            return "uart_timeout", reason
        if "操作網頁" in reason:
            return "browser_timeout", reason
        if "控制迴圈延遲" in reason:
            return "control_loop_stall", reason
        if "車輛已鎖定" in reason or "未維持就緒" in reason:
            return "vehicle_locked", reason
        if "相機已停止" in reason:
            return "camera_stopped", reason
        if reason.startswith("已停止") or reason == "UART 已中斷。":
            return "manual_stop", reason
        return "control_error", reason

    def _halt(self, reason):
        self.stop_epoch += 1
        was_active = self.active
        # An idle disconnect/rearm must not erase the event that stopped a run.
        remember = was_active or self.last_stop is None
        event = None
        resolved_reason = reason
        if remember:
            try:
                # The base step already sampled the failing frame. Re-reading
                # here could capture a recovered frame and report a false cause.
                vision = (self._last_vision if (reason.startswith("道路辨識不足或影像超過 300 毫秒")
                          or reason == self._policy_reason)
                          and self._last_vision is not None else self.vision())
            except Exception:
                vision = {}
            try:
                code, resolved_reason = self._stop_reason(reason, vision)
                now = self.clock()
                received = self.received or {}
                event = dict(
                    at=datetime.now(timezone.utc).isoformat(), code=code, reason=resolved_reason,
                    run_id=self.run_id, stop_epoch=self.stop_epoch, was_active=was_active,
                    vision=_json_safe({key: vision.get(key) for key in (
                        "seq", "captured_at", "frame_age_ms", "confidence", "geometry_state",
                        "geometry_reason", "detections", "failure_code", "failure_reason", "camera_state",
                        "reference_captured_at", "tracking_until", "observed_side")}),
                    uart=dict(link=self.link,
                              status_age_ms=round((now-self.last_status)*1000) if self.received else None,
                              ack_age_ms=round((now-self.last_ack)*1000) if self.last_ack else None,
                              vehicle_state=received.get("state"), vehicle_reason=received.get("reason"),
                              vehicle_reason_name=received.get("reason_name"), vehicle_pwm=received.get("pwm")),
                    commanded=dict(self.commanded),
                )
            except Exception:
                # Diagnostic collection must never prevent the immediate !.
                event = dict(at=datetime.now(timezone.utc).isoformat(), code="control_error",
                             reason=reason, run_id=self.run_id, stop_epoch=self.stop_epoch,
                             was_active=was_active, vision={}, uart={}, commanded=dict(self.commanded))
        try:
            super()._halt(resolved_reason)
        finally:
            self._vision_wait = self._last_good_vision = self._policy_reason = None
            self._wait_credit = False
            self._recovery_valid_since = None
            if event is not None:
                self.last_stop = event

    def _stop_action(self, reason):
        self._policy_reason = reason
        return "stop", reason

    def _vision_action(self, vision, now):
        default_action, default_reason = super()._vision_action(vision, now)
        if not self.active:
            return default_action, default_reason
        waiting = self._vision_wait
        good = self._last_good_vision
        if waiting and now >= waiting["deadline"]:
            return self._stop_action("單幀漏檢等待已超過最後有效影格起算 400 毫秒，已停止。")
        if default_action == "drive":
            if vision.get("state") == "tracked":
                self.message = "單線循跡中：持續依可見標線更新轉向，PWM 上限 60。"
            elif good and good.get("state") == "tracked":
                self.message = "雙線已恢復，繼續本次自走。"
            if waiting:
                fresh = (type(vision.get("seq")) is int and vision["seq"] > waiting["seq"]
                         and type(vision.get("captured_at")) in (int, float)
                         and vision["captured_at"] > waiting["captured_at"])
                if not fresh or abs(vision["correction"]-good["correction"]) > 12:
                    return self._stop_action("恢復影格未更新或車道修正量變化超過 12 個百分點，已停止。")
                self._vision_wait = None
                self._wait_credit = False
                self._recovery_valid_since = vision["captured_at"]
                self.message = "單幀漏檢已恢復，繼續本次自走。"
            if (good is None or (vision.get("seq", 0) > good.get("seq", 0)
                                 and vision.get("captured_at", 0) > good.get("captured_at", 0))):
                self._last_good_vision = dict(vision)
                if (self._recovery_valid_since is not None and
                        vision["captured_at"]-self._recovery_valid_since >= .6):
                    self._wait_credit = True
            return "drive", default_reason
        age, captured, seq = vision.get("frame_age_ms"), vision.get("captured_at"), vision.get("seq")
        single = (vision.get("source_mode") == "camera" and vision.get("camera_state") == "running"
                  and type(age) in (int, float) and math.isfinite(age) and 0 <= age <= 300
                  and vision.get("failure_code") == "lane_missing"
                  and vision.get("geometry_state") == "single"
                  and type(vision.get("detections")) is int and vision["detections"] == 1
                  and type(seq) is int and type(captured) in (int, float) and math.isfinite(captured))
        if not single or good is None:
            return self._stop_action(default_reason)
        if self.config["pwm"] > 40:
            return self._stop_action("目前前進 PWM 大於 40，不啟用單幀減速等待，已停止。")
        if not waiting and not self._wait_credit:
            return self._stop_action("單幀等待尚未重新取得額度：恢復後需連續有效影像至少 0.6 秒，已停止。")
        if waiting:
            if seq != waiting["seq"] or captured != waiting["captured_at"]:
                return self._stop_action("連續兩張影像只辨識到一側車道線，已停止。")
        else:
            good_capture = good.get("captured_at")
            if (type(good_capture) not in (int, float) or not math.isfinite(good_capture)
                    or seq <= good.get("seq", -1) or captured <= good_capture):
                return self._stop_action(default_reason)
            deadline = good_capture + .400
            if now >= deadline:
                return self._stop_action("單幀漏檢等待已超過最後有效影格起算 400 毫秒，已停止。")
            self._vision_wait = dict(seq=seq, captured_at=captured, deadline=deadline)
            self.previous_error = self.previous_time = None
            self.filtered_derivative = 0.
        self.message = "單幀漏檢，減速等待下一張影像"
        return "wait", default_reason

    def stop(self, reason="已停止：手動停車。"):
        super().stop(reason)

    def rearm(self):
        """Explicitly renew a stopped session; never restore autonomous motion."""
        with self.lock:
            if self.active:
                raise ValueError("請先停止自走，再重新準備 UART。")
            if self.link != "connected" or not self.received or self.received["state"] != 0:
                raise ValueError("只有 UART 已連接且車輛已鎖定時，才能重新準備。")
            self.disconnect()
            self.connect()

    def start_auto(self, owner, stop_epoch=None):
        with self.lock:
            if type(stop_epoch) is not int or stop_epoch != self.stop_epoch:
                raise ValueError("停止狀態已變更，請確認目前畫面後重新按開始。")
            try:
                super().start_auto(owner)
            except ValueError as exc:
                raise ValueError(str(exc).replace("請中斷再連接 UART", "請按「重新就緒」")) from None
            self._last_good_vision = dict(self._last_vision)
            self._vision_wait = None
            self._wait_credit = True
            self._recovery_valid_since = None
            self.run_id += 1

    def snapshot(self):
        with self.lock:
            result = super().snapshot()
            waiting = self._vision_wait
            result.update(stop_epoch=self.stop_epoch, run_id=self.run_id,
                          control_mode=("waiting" if waiting else "single" if
                                        (self._last_good_vision or {}).get("state") == "tracked"
                                        else "paired") if self.active else "stopped",
                          last_stop=deepcopy(self.last_stop), vision_waiting=waiting is not None,
                          vision_wait_reason="單幀漏檢，減速等待下一張影像" if waiting else "",
                          vision_wait_deadline_ms=max(0, round((waiting["deadline"]-self.clock())*1000))
                          if waiting else None)
            return result
