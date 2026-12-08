#!/usr/bin/env python3
"""YOLO lane preview, recording and explicitly armed UART lane following."""
import argparse
from collections import deque
from contextlib import nullcontext
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hashlib
import json
import multiprocessing as mp
import math
from pathlib import Path
import queue
import re
import signal
import threading
import time
from urllib.parse import urlsplit

import cv2
import numpy as np

from inference import Engine, process
from camera_controls import Focus
from development_drive import DevelopmentDrive
from lane_tracking import LaneTracking
from recording import MAX_SECONDS, Recorder

ROOT = Path(__file__).resolve().parent
STALE_SECONDS = 2.0
OUTPUT_WIDTH, OUTPUT_HEIGHT = 1600, 640
MODEL_NAME = "YOLO26n-seg · 自訓練 lane · TensorRT FP16"
DEFAULT_ENGINE = ROOT.parent / ".runtime/lane-benchmark/models/yolo26n-lane-v1/best.fp16.engine"


def trained_model_info(path):
    """Do not silently run the previous zero-shot model under the new label."""
    path = Path(path)
    info = json.loads(path.with_suffix(".build.json").read_text())
    if info.get("model") != "YOLO26n-seg lane v1":
        raise ValueError("請使用已驗證的 YOLO26n-seg lane v1 自訓練模型。")
    if hashlib.sha256(path.read_bytes()).hexdigest() != info.get("engine_sha256"):
        raise ValueError("模型與建置紀錄的 SHA-256 不符，請重新確認 engine。")
    return info


def view_frame(frame, mode="crop", width=OUTPUT_WIDTH, height=OUTPUT_HEIGHT):
    """One geometry transform shared by inference and clean recordings."""
    h, w = frame.shape[:2]
    geometry = dict(source_width=w, source_height=h, mode=mode,
                    output_width=width, output_height=height)
    if mode == "crop":
        cw, ch = (w, round(w * height / width)) if w / h < width / height else (round(h * width / height), h)
        x, y = (w - cw) // 2, (h - ch) // 2
        geometry["crop_xywh"] = [x, y, cw, ch]
        result = cv2.resize(frame[y:y + ch, x:x + cw], (width, height),
                            interpolation=cv2.INTER_AREA if cw >= width else cv2.INTER_LINEAR)
    elif mode == "letterbox":
        ratio = min(width / w, height / h)
        nw, nh = round(w * ratio), round(h * ratio)
        x, y = (width - nw) // 2, (height - nh) // 2
        result = np.full((height, width, 3), 114, dtype=np.uint8)
        result[y:y + nh, x:x + nw] = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_AREA)
        geometry["content_xywh"] = [x, y, nw, nh]
    else:
        raise ValueError("不支援的取景方式。")
    return result, geometry


def latest(output, item):
    try:
        output.put_nowait(item)
    except queue.Full:
        try:
            output.get_nowait()
        except queue.Empty:
            pass
        try:
            output.put_nowait(item)
        except queue.Full:
            pass


class Camera:
    """Continuously drain USB frames, retaining only the newest decoded image."""
    def __init__(self, device, stop, options, recording_queue, record_token, offered, dropped):
        self.stop = stop
        self.recording_queue, self.record_token = recording_queue, record_token
        self.offered, self.dropped = offered, dropped
        self.frame_mode = options.get("frame_mode", "crop")
        self.lock = threading.Lock()
        self.frame, self.error, self.sequence = None, "", 0
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError("無法開啟相機；請先停止其他相機服務。")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, options.get("width", 1920))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, options.get("height", 1080))
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        self.capture_mode = dict(fourcc=fourcc.to_bytes(4, "little").decode("ascii", errors="replace"),
                                requested_fps=30, driver_fps=self.cap.get(cv2.CAP_PROP_FPS))
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        times = deque()
        try:
            while not self.stop.is_set():
                ok, frame = self.cap.read()
                captured = time.monotonic()
                if ok and frame is not None:
                    frame, geometry = view_frame(frame, self.frame_mode)
                    geometry.update(self.capture_mode)
                    times.append(captured)
                    while len(times) > 2 and captured - times[0] > 2:
                        times.popleft()
                    geometry["camera_fps"] = round((len(times) - 1) / (times[-1] - times[0]), 1) if len(times) > 1 else 0
                with self.lock:
                    if not ok or frame is None:
                        self.error = "USB 相機讀取中斷，請重新開始預覽。"
                        break
                    self.sequence += 1
                    self.frame = (self.sequence, captured, frame, geometry)
                # Independent of YOLO. A bounded queue limits memory if disk/encoding slows.
                with self.record_token.get_lock():
                    if self.record_token.value:
                        try:
                            self.recording_queue.put_nowait(
                                (self.record_token.value, self.sequence, captured, frame))
                            self.offered.value += 1
                        except queue.Full:
                            self.dropped.value += 1
        except Exception as exc:
            with self.lock:
                self.error = "相機影像處理失敗：" + str(exc)
        finally:
            self.cap.release()

    def get(self):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            return self.frame


def worker(options, output, controls, stop, recording_queue, record_token, offered, dropped):
    engine = camera = None
    try:
        cv2.setNumThreads(2)
        recording_queue.cancel_join_thread()
        model_info = trained_model_info(options["engine"])
        engine = Engine(options["engine"])
        engine.predict(np.zeros((1, 3, 640, 640), np.float32))
        camera = Camera(options["device"], stop, options, recording_queue, record_token, offered, dropped)
        guidance = LaneTracking(max_single_seconds=None)
        confidence, seen, times = options["confidence"], 0, deque()
        while not stop.is_set():
            try:
                while True:
                    confidence = controls.get_nowait()
                    guidance.reset()
            except queue.Empty:
                pass
            item = camera.get()
            if item is None or item[0] == seen:
                stop.wait(.005)
                continue
            seen, captured, frame, geometry = item
            result, metrics = process(engine, frame, confidence, guidance=guidance, captured_at=captured)
            begin = time.perf_counter()
            ok, jpeg = cv2.imencode(".jpg", result, [cv2.IMWRITE_JPEG_QUALITY, 83])
            if not ok:
                raise RuntimeError("預覽 JPEG 編碼失敗。")
            completed = time.monotonic()
            times.append(completed)
            while len(times) > 2 and completed - times[0] > 2:
                times.popleft()
            metrics.update(
                fps=round((len(times) - 1) / (times[-1] - times[0]), 1) if len(times) > 1 else 0,
                captured_at=captured, completed_at=completed, seq=seen,
                encode_ms=round((time.perf_counter() - begin) * 1000, 2),
                confidence=confidence, width=frame.shape[1], height=frame.shape[0],
                source_width=geometry["source_width"], source_height=geometry["source_height"],
                camera_fps=geometry["camera_fps"],
                capture=geometry, model_sha256=model_info["engine_sha256"],
                model_source_sha256=model_info["source_onnx_sha256"],
            )
            latest(output, {"jpeg": jpeg.tobytes(), "metrics": metrics})
    except Exception as exc:
        latest(output, {"error": str(exc)})
    finally:
        stop.set()
        if camera:
            camera.thread.join(1)
        if engine:
            engine.close()


class Preview:
    def __init__(self, options):
        self.options = options
        self.focus = Focus(options.get("device", "/dev/video0"))
        self.lock, self.lifecycle = threading.RLock(), threading.Lock()
        self.ctx = mp.get_context("spawn")
        self.process = self.stop_event = self.output = self.controls = self.reader = None
        self.state, self.error, self.jpeg, self.metrics = "stopped", "", None, {}
        self.generation = 0
        self.vision_valid_after = 0.0
        self.recorder = Recorder(Path(options.get("recording_root", ROOT)))
        self.record_token = self.ctx.Value("q", 0)
        self.offered, self.dropped = self.ctx.Value("q", 0), self.ctx.Value("q", 0)
        self.record_condition = threading.Condition()
        self.active_record_token, self.delivered = 0, 0
        self.last_record_received = 0.0
        self.recording_queue = self.record_reader = None

    def start(self):
        with self.lifecycle:
            if self.process and self.process.is_alive() and self.state != "error":
                return
            self._stop()
            with self.lock:
                self.state, self.error, self.jpeg, self.metrics = "starting", "", None, {}
                self.output, self.controls = self.ctx.Queue(2), self.ctx.Queue(2)
                self.recording_queue = self.ctx.Queue(6)
                self.stop_event = self.ctx.Event()
                self.process = self.ctx.Process(target=worker, args=(
                    dict(self.options), self.output, self.controls, self.stop_event,
                    self.recording_queue, self.record_token, self.offered, self.dropped), daemon=True)
                self.process.start()
                self.record_reader = threading.Thread(target=self.read_recording,
                    args=(self.recording_queue, self.generation), daemon=True)
                self.record_reader.start()
                self.reader = threading.Thread(target=self.read, args=(
                    self.process, self.output, self.generation), daemon=True)
                self.reader.start()

    def read(self, process_handle, output, generation):
        while True:
            try:
                item = output.get(timeout=.25)
            except queue.Empty:
                if process_handle.is_alive():
                    self.recording_health(generation)
                    continue
                with self.lock:
                    if generation != self.generation:
                        return
                    if self.state != "error":
                        self.state, self.error, self.jpeg = "error", "預覽程序已停止，請重新開始。", None
                self.stop_recording("camera_error", generation)
                return
            with self.lock:
                if generation != self.generation:
                    return
                if "error" in item:
                    self.state, self.error, self.jpeg, self.metrics = "error", item["error"], None, {}
                else:
                    self.state, self.jpeg, self.metrics = "running", item["jpeg"], item["metrics"]
            if "error" in item:
                self.stop_recording("camera_error", generation)
                return
            self.recording_health(generation)

    def recording_health(self, generation):
        state = self.recorder.status()
        if state["state"] != "recording":
            return
        with self.record_condition:
            stalled = time.monotonic() - self.last_record_received > 3
        if state["elapsed"] >= MAX_SECONDS or stalled:
            self.stop_recording("max_duration" if state["elapsed"] >= MAX_SECONDS else "camera_stale",
                                generation, state["token"])

    def read_recording(self, channel, generation):
        while generation == self.generation:
            try:
                token, seq, captured, frame = channel.get(timeout=.25)
            except queue.Empty:
                continue
            except (EOFError, OSError, ValueError):
                return
            with self.record_condition:
                if token != self.active_record_token:
                    continue
                self.last_record_received = time.monotonic()
            self.recorder.status(dropped=self.dropped.value)
            self.recorder.submit(token, seq, captured, frame)
            with self.record_condition:
                if token == self.active_record_token:
                    self.delivered += 1
                    self.record_condition.notify_all()
            if self.recorder.status()["state"] != "recording":
                with self.record_token.get_lock():
                    if self.record_token.value == token:
                        self.record_token.value = 0

    def start_recording(self):
        with self.lifecycle:
            if self.snapshot()[0]["state"] != "running" or not self.process or not self.process.is_alive():
                raise ValueError("請先開始預覽，確認相機畫面正常後再錄影。")
            capture = dict(self.snapshot()[0]["metrics"].get("capture", {}))
            capture["focus_at_start"] = self.focus.status(force=True)
            token = self.recorder.start(capture_info=capture)
            with self.record_condition:
                self.active_record_token, self.delivered = token, 0
                self.last_record_received = time.monotonic()
            with self.record_token.get_lock():
                self.offered.value, self.dropped.value = 0, 0
                self.record_token.value = token

    def _stop_recording(self, reason):
        with self.record_token.get_lock():
            self.record_token.value = 0
            expected = self.offered.value
        if self.recorder.status()["state"] == "recording":
            deadline = time.monotonic() + 5
            with self.record_condition:
                while self.delivered < expected and time.monotonic() < deadline:
                    self.record_condition.wait(max(.01, deadline - time.monotonic()))
                pending = max(0, expected - self.delivered)
            self.recorder.stop(reason=reason, dropped=self.dropped.value + pending)

    def stop_recording(self, reason="user", generation=None, expected_token=None):
        with self.lifecycle:
            if generation is not None and generation != self.generation:
                return
            if expected_token is not None and expected_token != self.active_record_token:
                return
            self._stop_recording(reason)

    def _stop(self):
        self._stop_recording("camera_stopped")
        with self.lock:
            self.generation += 1
            self.state, self.error, self.jpeg, self.metrics = "stopped", "", None, {}
        if self.process:
            self.stop_event.set()
            self.process.join(2)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(2)
            if self.process.is_alive():
                self.process.kill()
                self.process.join()
            if self.reader:
                self.reader.join(1)
            if self.record_reader:
                self.record_reader.join(1)
            self.process = None
            for channel in (self.output, self.controls, self.recording_queue):
                channel.cancel_join_thread()
                channel.close()

    def stop(self):
        with self.lifecycle:
            self._stop()

    def configure(self, value):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not .05 <= value <= .9:
            raise ValueError("信心門檻必須介於 0.05 與 0.90。")
        with self.lifecycle:
            self.options["confidence"] = float(value)
            self.invalidate_guidance()
            if self.process and self.process.is_alive():
                latest(self.controls, float(value))

    def invalidate_guidance(self):
        with self.lock:
            self.vision_valid_after = time.monotonic()

    def vision_snapshot(self):
        """Bounded, in-memory callback for UART: no focus, disk, or recorder locks."""
        with self.lock:
            m = self.metrics
            lane = m.get("guidance", {})
            captured = m.get("captured_at")
            age = (time.monotonic() - captured) * 1000 if captured is not None else None
            correction = lane.get("correction")
            suggestion = lane.get("preview_correction")
            code = reason = None
            if self.state != "running":
                code, reason = "camera_unavailable", "相機未提供可用影像，已停止。"
            elif age is None or not 0 <= age <= 300:
                code, reason = "frame_stale", "取像超過 300 毫秒或時間無效，已停止。"
            elif (captured < self.vision_valid_after or
                  m.get("confidence") != self.options["confidence"]):
                code, reason = "settings_changed", "辨識設定已變更，等待新設定的影像。"
            elif lane.get("state") in ("none", "single"):
                code, reason = "lane_missing", lane.get("control_reason") or "未取得可用車道線或單線估計，已停止。"
            elif lane.get("state") not in ("both", "tracked") or lane.get("control_eligible") is not True:
                code, reason = "lane_geometry", "車道幾何條件未通過，已停止。"
            elif lane.get("state") == "tracked" and not (
                    type(lane.get("reference_captured_at")) in (int, float)
                    and type(lane.get("tracking_until")) in (int, float)
                    and math.isfinite(lane["reference_captured_at"])
                    and math.isfinite(lane["tracking_until"])
                    and self.vision_valid_after <= lane["reference_captured_at"] <= captured
                    and lane["tracking_until"] == lane["reference_captured_at"]+LaneTracking.MAX_SINGLE_SECONDS
                    and time.monotonic() < lane["tracking_until"]):
                code, reason = "tracking_expired", "單線寬度參考已過期或設定已改變，已停止。"
            elif type(correction) not in (int, float) or not math.isfinite(correction) or not -1 <= correction <= 1:
                code, reason = "invalid_correction", "轉向計算結果無效，已停止。"
            valid = code is None
            return dict(source_mode="camera", camera_state=self.state,
                        state=lane["state"] if valid else "lost", frame_age_ms=age,
                        confidence=lane.get("confidence", 0),
                        correction=correction * 100 if valid else None,
                        preview_correction=(suggestion*100 if type(suggestion) in (int, float)
                                            and math.isfinite(suggestion) and -1 <= suggestion <= 1 else None),
                        captured_at=captured, seq=m.get("seq"), settings={"deadband": 3},
                        failure_code=code, failure_reason=reason,
                        geometry_state=lane.get("state"),
                        geometry_reason=lane.get("control_reason", lane.get("reason")),
                        detections=m.get("count", 0),
                        reference_captured_at=lane.get("reference_captured_at"),
                        tracking_until=lane.get("tracking_until"), observed_side=lane.get("observed_side"))

    def snapshot(self):
        # Never hold the vision lock across device ioctls or recording I/O.
        focus = self.focus.status()
        recording = self.recorder.status(dropped=self.dropped.value)
        with self.lock:
            state, metrics = self.state, dict(self.metrics)
            age = time.monotonic() - metrics["captured_at"] if metrics else None
            if state == "running" and (age is None or age > STALE_SECONDS):
                state, metrics = "stale", {}
            return {
                "state": state, "error": self.error, "metrics": metrics,
                "age_ms": round(age * 1000) if age is not None else None,
                "confidence": self.options["confidence"],
                "model": MODEL_NAME, "class_name": "lane",
                "frame_mode": self.options.get("frame_mode", "crop"),
                "output_width": OUTPUT_WIDTH, "output_height": OUTPUT_HEIGHT,
                "focus": focus,
                "recording": recording,
            }, self.jpeg if state == "running" else None


class Handler(BaseHTTPRequestHandler):
    def status_snapshot(self):
        result = self.server.preview.snapshot()[0]
        vehicle = getattr(self.server, "vehicle", None)
        if vehicle:
            result["drive"] = vehicle.snapshot()
        return result

    def reply(self, code, body, content="application/json; charset=utf-8", headers=None):
        if isinstance(body, dict):
            body = json.dumps(body, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", content)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for key, value in (headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            self.reply(200, (ROOT / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/api/status":
            self.reply(200, self.status_snapshot())
        elif path == "/api/drive/startup-trace":
            snapshot = getattr(getattr(self.server, "vehicle", None), "startup_snapshot", None)
            self.reply(200, snapshot()) if snapshot else self.reply(404, {"error": "目前控制器不提供起步紀錄。"})
        elif path == "/frame.jpg":
            state, jpeg = self.server.preview.snapshot()
            if jpeg:
                m = state["metrics"]
                metadata = {key: m.get(key) for key in ("seq", "width", "height", "guidance")}
                metadata["age_ms"] = state["age_ms"]
                self.reply(200, jpeg, "image/jpeg", {"X-Frame-Metadata": json.dumps(metadata, ensure_ascii=True)})
            else:
                self.reply(503, {"error": "目前沒有新鮮畫面。"})
        elif path == "/api/recordings":
            items = self.server.preview.recorder.list_recordings()
            for item in items:
                item["url"] = f'/recordings/{item["name"]}.mp4'
                item["metadata_url"] = f'/recordings/{item["name"]}.json'
            self.reply(200, {"recordings": items})
        elif path.startswith("/recordings/"):
            match = re.fullmatch(r"/recordings/([A-Za-z0-9_-]+)\.(mp4|json)", path)
            if not match:
                self.reply(404, {"error": "找不到錄影。"})
                return
            name, extension = match.groups()
            try:
                filename = self.server.preview.recorder.resolve_download(
                    name, "video" if extension == "mp4" else "metadata")
                with filename.open("rb") as stream:
                    size = filename.stat().st_size
                    self.send_response(200)
                    self.send_header("Content-Type", "video/mp4" if extension == "mp4" else "application/json")
                    self.send_header("Content-Length", str(size))
                    self.send_header("Content-Disposition", f'attachment; filename="{name}.{extension}"')
                    self.send_header("X-Content-Type-Options", "nosniff")
                    self.end_headers()
                    while chunk := stream.read(256 * 1024):
                        self.wfile.write(chunk)
            except (FileNotFoundError, ValueError):
                self.reply(404, {"error": "錄影尚未完成或找不到檔案。"})
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.reply(404, {"error": "找不到頁面。"})

    def do_POST(self):
        origin = self.headers.get("Origin")
        if (self.headers.get("Sec-Fetch-Site") == "cross-site" or
                (origin and urlsplit(origin).netloc != self.headers.get("Host"))):
            self.reply(403, {"error": "請從同一個預覽頁操作。"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 <= size <= 1024:
                raise ValueError("請求過大。")
            data = json.loads(self.rfile.read(size) or b"{}")
            if not isinstance(data, dict):
                raise ValueError("請求必須為 JSON object。")
            vehicle = getattr(self.server, "vehicle", None)
            if self.path.startswith("/api/drive/") and vehicle:
                actions = {
                    "/api/drive/connect": vehicle.connect,
                    "/api/drive/rearm": vehicle.rearm,
                    "/api/drive/disconnect": vehicle.disconnect,
                    "/api/drive/stop": vehicle.stop,
                    "/api/drive/start": lambda: vehicle.start_auto(data.get("owner"), data.get("stop_epoch")),
                    "/api/drive/heartbeat": lambda: vehicle.heartbeat(data.get("owner")),
                    "/api/drive/settings": lambda: vehicle.configure(data),
                }
                if self.path not in actions:
                    self.reply(404, {"error": "找不到行車操作。"})
                    return
                actions[self.path]()
            elif self.path == "/api/start":
                with vehicle.lock if vehicle else nullcontext():
                    if vehicle and vehicle.active:
                        raise ValueError("請先停止自走，再重新啟動相機。")
                    self.server.preview.start()
            elif self.path == "/api/stop":
                if vehicle:
                    vehicle.stop("相機已停止，自走已停止。")
                self.server.preview.stop()
            elif self.path == "/api/settings":
                with vehicle.lock if vehicle else nullcontext():
                    if vehicle and vehicle.active:
                        raise ValueError("請先停止自走，再調整辨識參數。")
                    self.server.preview.configure(data.get("confidence"))
                    if vehicle:
                        vehicle.good_since = None
            elif self.path == "/api/focus":
                with vehicle.lock if vehicle else nullcontext():
                    if vehicle and vehicle.active:
                        raise ValueError("請先停止自走，再調整鏡頭對焦。")
                    self.server.preview.invalidate_guidance()
                    if vehicle:
                        vehicle.good_since = None
                    self.server.preview.focus.configure(data.get("mode"), data.get("position"))
                    self.server.preview.invalidate_guidance()
            elif self.path == "/api/record/start":
                self.server.preview.start_recording()
            elif self.path == "/api/record/stop":
                self.server.preview.stop_recording()
            else:
                self.reply(404, {"error": "找不到操作。"})
                return
            result = self.status_snapshot()
            if self.path == "/api/drive/start" and vehicle:
                with vehicle.lock:
                    result["drive"]["owner_confirmed"] = vehicle.active and vehicle.owner == data.get("owner")
            self.reply(200, result)
        except (ValueError, TypeError, RuntimeError, OSError) as exc:
            self.reply(400, {"error": str(exc)})

    def log_message(self, fmt, *args):
        if args and str(args[0]).startswith("POST") and not str(args[0]).startswith("POST /api/drive/heartbeat"):
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8082)
    parser.add_argument("--device", default="/dev/video0")
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--frame-mode", choices=("crop", "letterbox"), default="crop",
                        help="1600×640 中央裁切（crop）或保留完整視野並補邊（letterbox）")
    parser.add_argument("--engine", default=str(DEFAULT_ENGINE))
    parser.add_argument("--confidence", type=float, default=.25)
    parser.add_argument("--uart", default="/dev/ttyTHS1", help="只在網頁按連接後開啟 UART")
    parser.add_argument("--autostart", action="store_true")
    args = parser.parse_args()
    preview = Preview(vars(args))
    preview.configure(args.confidence)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.preview = preview
    server.vehicle = DevelopmentDrive(preview.vision_snapshot, args.uart)
    server.vehicle.start_thread()
    def shutdown(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        if args.autostart:
            preview.start()
        print(f"YOLO 車道線預覽：http://100.101.163.127:{args.port}", flush=True)
        server.serve_forever()
    finally:
        server.vehicle.close()
        preview.stop()
        preview.recorder.wait(timeout=120)
        server.server_close()


if __name__ == "__main__":
    main()
