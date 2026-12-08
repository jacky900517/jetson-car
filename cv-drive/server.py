#!/usr/bin/env python3
"""OpenCV white-line development drive: lane quality never blocks start or stops the car."""
import argparse
from collections import deque
from datetime import datetime, timezone
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import multiprocessing as mp
from pathlib import Path
import queue
import re
import signal
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np

from imu import Imu
from lap_map import LapTracker
from lane_cv import CvLane, DEFAULTS, validate_settings
from race_start import RaceStart
from recorder import DualRecorder

ROOT = Path(__file__).resolve().parent
sys.path.insert(1, str(ROOT.parent / "yolo-preview"))
from development_drive import DevelopmentDrive  # noqa: E402  (reuses lane-preview/vehicle.py UART)

SETTINGS_FILE = ROOT / "settings.json"
DETECTOR_FILE = ROOT / "detector.json"
MODELS = ROOT.parent / ".runtime/lane-benchmark/models"
# v3 = v2 plus the wooden plank beside the ramp as a hard negative (2026-11-02); v2 is trained
# on this page's 640×480 view; v1 (8082 wide view) is the last fallback.
ENGINES = {"YOLO26n-seg lane v3": MODELS / "yolo26n-lane-v3/best.fp16.engine",
           "YOLO26n-seg lane v2": MODELS / "yolo26n-lane-v2/best.fp16.engine",
           "YOLO26n-seg lane v1": MODELS / "yolo26n-lane-v1/best.fp16.engine"}
DEFAULT_ENGINE = next((path for path in ENGINES.values() if path.exists()), ENGINES["YOLO26n-seg lane v1"])
DETECTOR_DEFAULTS = dict(detector="hsv", confidence=.25, heading_gain=1.2)
SEED_SETTINGS = ROOT.parent / "lane-preview" / "settings.json"
DRIVE_FILE = ROOT / "drive-settings.json"
LAP_MAP_FILE = ROOT / "lap-map.json"  # built by lap_map.py from a two-lap run log
IMU_FILE = ROOT / "imu.json"
RACE_FILE = ROOT / "race-start.json"  # start-signal flag URL and options (device-specific)
# Finished run logs, saved at UART disconnect so they survive a restart and can be pulled by the
# Mac (tools/mac-run-sync.py) together with the recordings. Not part of the source sync.
RUNS_DIR = ROOT.parent / ".runtime/cv-drive-runs"
RUN_NAME = re.compile(r"[0-9]{8}T[0-9]{6}Z-run[0-9]+")  # MPU6050 mounting calibration (device-specific)


def publish(output, item):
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


def load_yolo(path):
    """Same verified model as 8082/8083; refuses an engine that does not match its build record."""
    from inference import Engine
    path = Path(path)
    info = json.loads(path.with_suffix(".build.json").read_text())
    if info.get("model") not in ENGINES:
        raise ValueError("請使用已驗證的 YOLO26n-seg lane 自訓練模型（v1 或 v2）。")
    if hashlib.sha256(path.read_bytes()).hexdigest() != info.get("engine_sha256"):
        raise ValueError("模型與建置紀錄的 SHA-256 不符，請重新確認 engine。")
    engine = Engine(path)
    engine.predict(np.zeros((1, 3, 640, 640), np.float32))
    engine.model_name = info["model"]
    return engine


def yolo_mask(engine, frame, confidence):
    from inference import decode, prepare
    tensor, transform = prepare(frame)
    begin = time.perf_counter()
    pred, proto = engine.predict(tensor)
    inference_ms = (time.perf_counter()-begin)*1000
    mask, detections = decode(pred, proto, frame.shape, transform, confidence)
    return mask, dict(inference_ms=round(inference_ms, 2), detections=len(detections))


def camera_worker(options, settings, output, controls, stop, record_token, records, dropped):
    # Separate process: a blocked USB read can still be terminated.
    cv2.setNumThreads(2)
    cap = engine = None
    engine_error = ""
    try:
        cap = cv2.VideoCapture(str(Path(options["device"]).resolve()), cv2.CAP_V4L2)  # by-id link → /dev/videoN
        if not cap.isOpened():
            raise RuntimeError("無法開啟 USB 相機；請先停止 8081／8082 等其他使用相機的服務。")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, options["width"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, options["height"])
        cap.set(cv2.CAP_PROP_FPS, options["fps"])
        # A single V4L2 buffer makes the camera drop every other frame (15 FPS).
        # Keep 4 buffers; the grab thread below always hands over the newest frame.
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 4)
        if options["exposure"]:
            # Auto exposure stretches frames to ~60-120 ms indoors; fixed exposure
            # plus digital brightness/gamma keeps the camera at 30 FPS.
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
            cap.set(cv2.CAP_PROP_EXPOSURE, options["exposure"])
            cap.set(cv2.CAP_PROP_BRIGHTNESS, options["brightness"])
            cap.set(cv2.CAP_PROP_GAMMA, options["gamma"])
        latest = dict(frame=None, captured=0., seq=0, error="", times=deque())
        ready = threading.Condition()

        def grab():
            # Drains the driver queue continuously so processing never sees a stale frame.
            failed_since = None
            while not stop.is_set():
                ok, image = cap.read()
                now = time.monotonic()
                if not ok or image is None:
                    # Right after boot the camera can fail a few reads before it settles.
                    failed_since = failed_since or now
                    if now-failed_since < 3:
                        stop.wait(.05)
                        continue
                    with ready:
                        latest["error"] = "USB 相機讀取中斷；請檢查連接後重新開始。"
                        ready.notify_all()
                    return
                failed_since = None
                with ready:
                    latest.update(frame=image, captured=now, seq=latest["seq"]+1)
                    stamps = latest["times"]
                    stamps.append(now)
                    while len(stamps) > 2 and now-stamps[0] > 2:
                        stamps.popleft()
                    ready.notify_all()
        grabber = threading.Thread(target=grab, daemon=True)
        grabber.start()
        lane, times, sequence, focus, seen = CvLane(), deque(), 0, None, 0
        focus_now, focus_read_at = {}, 0.
        while not stop.is_set():
            while True:
                try:
                    settings = controls.get_nowait()
                except queue.Empty:
                    break
            desired = (settings["focus_mode"], settings["focus_position"])
            if desired != focus:
                if desired[0] == "auto":
                    cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
                elif desired[0] == "manual":
                    # Fixed focus: dark areas (tunnels) can no longer make continuous AF hunt.
                    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
                    cap.set(cv2.CAP_PROP_FOCUS, desired[1])
                focus, focus_read_at = desired, 0.
            if time.monotonic()-focus_read_at > .5:
                # Hardware readback, so "lock current focus" uses what AF actually chose.
                focus_now = dict(focus_auto=bool(cap.get(cv2.CAP_PROP_AUTOFOCUS)),
                                 focus_now=int(cap.get(cv2.CAP_PROP_FOCUS)))
                focus_read_at = time.monotonic()
            with ready:
                ready.wait_for(lambda: latest["seq"] != seen or latest["error"] or stop.is_set(), timeout=1)
                if latest["error"]:
                    raise RuntimeError(latest["error"])
                if latest["seq"] == seen:
                    if grabber.is_alive():
                        continue
                    raise RuntimeError("相機擷取執行緒已停止。")
                frame, captured, seen = latest["frame"], latest["captured"], latest["seq"]
                stamps = latest["times"]
                camera_fps = (len(stamps)-1)/(stamps[-1]-stamps[0]) if len(stamps) > 1 else 0
            if frame.shape[1] > options["process_width"]:
                size = (options["process_width"], round(frame.shape[0]*options["process_width"]/frame.shape[1]))
                frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
            detector, extra = settings.get("detector", "hsv"), {}
            if detector == "yolo" and engine is None and not engine_error:
                try:
                    engine = load_yolo(options["engine"])
                except Exception as exc:  # keep the camera alive; the page shows why
                    engine_error = f"YOLO 載入失敗：{exc}"
            if detector == "yolo" and engine is not None:
                line_mask, extra = yolo_mask(engine, frame, settings.get("confidence", .25))
                raw, binary, metrics = lane.process(frame, settings, captured, line_mask=line_mask)
            else:
                raw, binary, metrics = lane.process(frame, settings, captured)
            metrics.update(focus_now)
            if engine is not None:
                extra["model"] = engine.model_name
            metrics.update(extra, detector=detector if detector != "yolo" or engine else "hsv",
                           detector_error=engine_error if detector == "yolo" else "")
            times.append(captured)
            while len(times) > 2 and captured-times[0] > 2:
                times.popleft()
            fps = (len(times)-1)/(times[-1]-times[0]) if len(times) > 1 else 0
            sequence += 1
            metrics.update(fps=round(fps, 1), camera_fps=round(camera_fps, 1), seq=sequence, captured_at=captured)
            label = (f'{fps:.1f}/{camera_fps:.0f} FPS | {metrics["detector"].upper()} {metrics["processing_ms"]:.1f} ms'
                     + (f' (TRT {metrics["inference_ms"]:.0f})' if "inference_ms" in metrics else "")
                     + f' | {metrics["state"]}')
            for canvas in (raw, binary):
                cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 28), (20, 25, 30), -1)
                cv2.putText(canvas, label, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, .52,
                            (220, 240, 240), 1, cv2.LINE_AA)
            ok, jpeg = cv2.imencode(".jpg", np.hstack((raw, binary)), [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                raise RuntimeError("預覽影像編碼失敗。")
            publish(output, dict(jpeg=jpeg.tobytes(), metrics=metrics))
            token = record_token.value
            if token:
                # Clean = camera frame before any overlay (dataset); compare = the preview as shown.
                ok, clean = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
                try:
                    records.put_nowait((token, sequence, captured, clean.tobytes(),
                                        (frame.shape[1], frame.shape[0]), jpeg.tobytes(),
                                        (raw.shape[1]*2, raw.shape[0])))
                except queue.Full:
                    with dropped.get_lock():
                        dropped.value += 1
    except Exception as exc:
        publish(output, dict(error=str(exc)))
    finally:
        stop.set()
        if "grabber" in locals():
            grabber.join(timeout=1)
        if engine is not None:
            engine.close()
        if cap is not None:
            if options["exposure"]:
                # Controls outlive the process; give other camera services the defaults back.
                cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)
                cap.set(cv2.CAP_PROP_BRIGHTNESS, 0)
                cap.set(cv2.CAP_PROP_GAMMA, 100)
            cap.release()


def save_drive(vehicle, values):
    vehicle.configure(values)
    temporary = DRIVE_FILE.with_suffix(".tmp")
    temporary.write_text(json.dumps(vehicle.config, ensure_ascii=False, indent=2)+"\n")
    temporary.replace(DRIVE_FILE)


def save_runs(vehicle, imu):
    """Write every finished run log still in memory (current + PAST_LOGS) that is not saved yet."""
    RUNS_DIR.mkdir(parents=True, exist_ok=True)
    saved = []
    for back in range(0, 4):
        run = vehicle.run_log(back)
        if not run.get("entries") or run.get("active") or not run.get("started"):
            continue
        stamp = datetime.fromtimestamp(run["started"], timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        target = RUNS_DIR / f"{stamp}-run{run['run_id']}.json"
        if target.exists():
            continue
        data = dict(run, saved=datetime.now(timezone.utc).isoformat(), config=dict(vehicle.config),
                    imu=imu.snapshot(), lap_map=None if vehicle.lap_map is None else
                    dict(lap=vehicle.lap_map.lap, sha256=hashlib.sha256(LAP_MAP_FILE.read_bytes()).hexdigest()))
        temporary = target.with_suffix(".tmp")
        temporary.write_text(json.dumps(data, ensure_ascii=False))
        temporary.replace(target)
        saved.append(target.name)
    return saved


def list_runs():
    if not RUNS_DIR.is_dir():
        return []
    return [dict(name=p.stem, bytes=p.stat().st_size) for p in sorted(RUNS_DIR.glob("*.json"), reverse=True)
            if RUN_NAME.fullmatch(p.stem)]


def disconnect_and_save(vehicle, imu):
    vehicle.disconnect()
    try:
        save_runs(vehicle, imu)
    except OSError as exc:  # never fail the disconnect itself
        print(f"行車紀錄儲存失敗：{exc}", flush=True)


def placeholder(message):
    canvas = np.full((480, 1280, 3), (25, 24, 20), np.uint8)
    cv2.putText(canvas, message, (65, 245), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (180, 195, 195), 2, cv2.LINE_AA)
    return cv2.imencode(".jpg", canvas)[1].tobytes()


class Preview:
    def __init__(self, options):
        self.options = options
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.settings = dict(DEFAULTS)
        for source in (SETTINGS_FILE, SEED_SETTINGS):
            if source.exists():
                try:
                    self.settings = validate_settings(json.loads(source.read_text()))
                    break
                except (ValueError, TypeError):
                    pass
        self.island_force = None  # ISLAND_FORCE: side of the island V the drive asks for (not saved)
        self.side_recheck = False  # SIDE_RECHECK: the drive is where lane_cv may overrule a remembered side (not saved)
        self.detector = dict(DETECTOR_DEFAULTS)
        if DETECTOR_FILE.exists():
            try:
                self.detector = self.validate_detector(json.loads(DETECTOR_FILE.read_text()))
            except (ValueError, TypeError):
                pass
        self.ctx = mp.get_context("spawn")
        self.process = self.output = self.controls = self.stop_event = self.reader = None
        self.records = self.record_reader = None
        self.recorder = DualRecorder(ROOT)
        self.record_token, self.dropped = self.ctx.Value("q", 0), self.ctx.Value("q", 0)
        self.state, self.error, self.metrics, self.jpeg = "stopped", "", {}, None
        self.generation = 0
        self.placeholders = {key: placeholder(label) for key, label in (
            ("stopped", "CAMERA STOPPED"), ("starting", "OPENING CAMERA..."),
            ("stale", "WAITING FOR A FRESH FRAME..."), ("error", "CAMERA UNAVAILABLE"))}

    def start(self):
        with self.lifecycle:
            if self.process and self.process.is_alive():
                return
            self._stop()
            with self.lock:
                self.state, self.error, self.metrics, self.jpeg = "starting", "", {}, None
                self.generation += 1
                self.output, self.controls = self.ctx.Queue(2), self.ctx.Queue(2)
                self.records = self.ctx.Queue(30)
                self.stop_event = self.ctx.Event()
                self.process = self.ctx.Process(target=camera_worker, args=(
                    self.options, dict(self.settings, **self.detector, island_force=self.island_force, side_recheck=self.side_recheck), self.output, self.controls,
                    self.stop_event, self.record_token, self.records, self.dropped), daemon=True)
                self.process.start()
                self.record_reader = threading.Thread(target=self._read_records, args=(
                    self.records, self.generation), daemon=True)
                self.record_reader.start()
                self.reader = threading.Thread(target=self._read, args=(
                    self.process, self.output, self.generation), daemon=True)
                self.reader.start()

    def _read(self, process, output, generation):
        while True:
            with self.lock:
                if generation != self.generation:
                    return
            try:
                item = output.get(timeout=.25)
            except queue.Empty:
                if process.is_alive():
                    continue
                with self.lock:
                    if generation == self.generation and self.state != "error":
                        self.state, self.error = "error", "相機程序已結束，請重新開始。"
                return
            with self.lock:
                if generation != self.generation:
                    return
                if "error" in item:
                    self.state, self.error, self.jpeg = "error", item["error"], None
                else:
                    self.metrics, self.jpeg, self.state = item["metrics"], item["jpeg"], "running"

    def _read_records(self, records, generation):
        # Disk writes happen here, never in the camera/processing process.
        while self.generation == generation:
            try:
                item = records.get(timeout=.25)
            except (queue.Empty, OSError, ValueError, EOFError):
                continue
            self.recorder.dropped = self.dropped.value
            self.recorder.submit(*item)

    def start_recording(self):
        with self.lock:
            if self.state != "running":
                raise ValueError("請先開始相機預覽再錄影。")
            info = dict(source=self.options["device"], detector=self.metrics.get("detector"),
                        settings=dict(self.settings), exposure=self.options["exposure"])
        self.dropped.value = 0
        self.record_token.value = self.recorder.start(info)

    def stop_recording(self, reason="user"):
        self.record_token.value = 0
        self.recorder.stop(reason)

    def _stop(self):
        self.stop_recording("camera_stopped")
        with self.lock:
            self.generation += 1
            self.state, self.jpeg, self.metrics, self.error = "stopped", None, {}, ""
        if self.stop_event:
            self.stop_event.set()
        if self.process:
            self.process.join(timeout=2)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=2)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(timeout=1)
        if self.reader:
            self.reader.join(timeout=1)
        if self.record_reader:
            self.record_reader.join(timeout=1)
        for channel in (self.output, self.controls, self.records):
            if channel:
                channel.cancel_join_thread()
                channel.close()
        self.process = self.output = self.controls = self.stop_event = self.reader = None
        self.records = self.record_reader = None

    def stop(self):
        with self.lifecycle:
            self._stop()

    def configure(self, values, save=False):
        with self.lifecycle, self.lock:
            updated = validate_settings(values, self.settings)
            if save:
                temporary = SETTINGS_FILE.with_suffix(".tmp")
                temporary.write_text(json.dumps(updated, ensure_ascii=False, indent=2)+"\n")
                temporary.replace(SETTINGS_FILE)
            self.settings = updated
            if self.controls:
                publish(self.controls, dict(updated, **self.detector, island_force=self.island_force, side_recheck=self.side_recheck))

    @staticmethod
    def validate_detector(values, base=DETECTOR_DEFAULTS):
        if not isinstance(values, dict) or set(values) - set(DETECTOR_DEFAULTS):
            raise ValueError("辨識方式格式不正確。")
        result = dict(base, **values)
        if result["detector"] not in ("hsv", "yolo"):
            raise ValueError("辨識方式須為 hsv 或 yolo。")
        c = result["confidence"]
        if isinstance(c, bool) or not isinstance(c, (int, float)) or not .05 <= c <= .9:
            raise ValueError("YOLO 信心門檻須介於 0.05–0.90。")
        result["confidence"] = round(float(c), 2)
        g = result["heading_gain"]
        if isinstance(g, bool) or not isinstance(g, (int, float)) or not 0 <= g <= 3:
            raise ValueError("彎道前饋須介於 0–3（每度 %）。")
        result["heading_gain"] = round(float(g), 2)
        return result

    def set_detector(self, values):
        with self.lifecycle, self.lock:
            self.detector = self.validate_detector(values, self.detector)
            temporary = DETECTOR_FILE.with_suffix(".tmp")
            temporary.write_text(json.dumps(self.detector, ensure_ascii=False, indent=2)+"\n")
            temporary.replace(DETECTOR_FILE)
            if self.controls:
                publish(self.controls, dict(self.settings, **self.detector, island_force=self.island_force, side_recheck=self.side_recheck))

    def set_island_force(self, side):
        """ISLAND_FORCE: tell the camera worker's lane detector which side to pass the island V on (None = its own)."""
        with self.lock:
            if side == self.island_force:
                return
            self.island_force = side
            if self.controls:
                publish(self.controls, dict(self.settings, **self.detector, island_force=side,
                                            side_recheck=self.side_recheck))

    def set_side_recheck(self, on):
        """SIDE_RECHECK: tell the camera worker's lane detector whether the drive is between crossing 2 and tunnel 2."""
        with self.lock:
            on = bool(on)
            if on == self.side_recheck:
                return
            self.side_recheck = on
            if self.controls:
                publish(self.controls, dict(self.settings, **self.detector, island_force=self.island_force,
                                            side_recheck=on))

    def snapshot(self):
        with self.lock:
            result = dict(self.metrics)
            age = time.monotonic()-result["captured_at"] if "captured_at" in result else None
            state = self.state
            if state == "running" and (age is None or age > .8):
                state = "stale"
            result.update(camera_state=state, error=self.error, settings=dict(self.settings),
                          detector_config=dict(self.detector), recording=self.recorder.status(),
                          frame_age_ms=round(age*1000) if age is not None else None, source_mode="camera")
            if state != "running":
                result.update(direction="unknown", correction=None, preview_correction=None, state="none")
            return result

    def frame(self):
        with self.lock:
            status = self.snapshot()
            state = status["camera_state"]
            if state == "running" and self.jpeg:
                return (self.generation, status["seq"]), self.jpeg
            return (self.generation, state), self.placeholders.get(state, self.placeholders["error"])


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        if args and str(args[0]).startswith(("GET /api/status", "GET /stream")):
            return
        super().log_message(fmt, *args)

    def send(self, code, payload, content_type):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json(self, code, data):
        self.send(code, json.dumps(data, ensure_ascii=False).encode(), "application/json; charset=utf-8")

    def snapshot(self):
        result = self.server.preview.snapshot()
        result["drive"] = self.server.vehicle.snapshot()
        result["imu"] = self.server.imu.snapshot()
        result["race"] = self.server.race.snapshot()
        return result

    def do_GET(self):
        path = urlsplit(self.path).path
        if path in ("/", "/computer"):
            self.send(200, (ROOT/"index.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/phone":
            self.send(200, (ROOT/"phone.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/api/status":
            self.json(200, self.snapshot())
        elif path == "/api/recordings":
            self.json(200, dict(recordings=self.server.preview.recorder.list()))
        elif path == "/api/exports":
            self.json(200, dict(runs=list_runs(), recordings=self.server.preview.recorder.list()))
        elif re.fullmatch(r"/runs/[0-9]{8}T[0-9]{6}Z-run[0-9]+\.json", path):
            target = RUNS_DIR / path[6:]
            if not target.is_file():
                self.json(404, dict(error="找不到行車紀錄。"))
                return
            self.send(200, target.read_bytes(), "application/json; charset=utf-8")
        elif re.fullmatch(r"/recordings/[0-9]{8}T[0-9]{6}Z-[a-f0-9]{8}\.mp4", path):
            try:
                video = self.server.preview.recorder.resolve(path[12:-4])
            except FileNotFoundError:
                self.json(404, dict(error="找不到錄影或尚未轉檔完成。"))
                return
            self.send_response(200)
            self.send_header("Content-Type", "video/mp4")
            self.send_header("Content-Length", str(video.stat().st_size))
            self.send_header("Content-Disposition", f'attachment; filename="{video.name}"')
            self.end_headers()
            try:
                with video.open("rb") as stream:
                    while chunk := stream.read(256*1024):
                        self.wfile.write(chunk)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif path == "/api/drive/startup-trace":
            self.json(200, self.server.vehicle.startup_snapshot())
        elif path == "/api/drive/log":
            back = parse_qs(urlsplit(self.path).query).get("back", ["0"])[0]
            self.json(200, self.server.vehicle.run_log(int(back) if back.isdigit() else 0))
        elif path == "/stream.mjpg":
            self.connection.settimeout(5)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            last, sent = None, 0
            try:
                while not self.server.closing.is_set():
                    token, jpeg = self.server.preview.frame()
                    if token != last or time.monotonic()-sent > 1:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode()+b"\r\n\r\n"+jpeg+b"\r\n")
                        self.wfile.flush()
                        last, sent = token, time.monotonic()
                    self.server.closing.wait(.01)
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass
            self.close_connection = True
        else:
            self.json(404, dict(error="找不到此頁面。"))

    def do_POST(self):
        origin = self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            self.json(403, dict(error="不接受跨網站操作。"))
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 <= length <= 4096:
                raise ValueError("請求大小不正確。")
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("請求內容須為物件。")
            path = urlsplit(self.path).path
            vehicle, preview, race = self.server.vehicle, self.server.preview, self.server.race
            actions = {
                "/api/drive/connect": vehicle.connect,
                "/api/drive/rearm": vehicle.rearm,
                "/api/drive/disconnect": lambda: (race.disarm(), disconnect_and_save(vehicle, self.server.imu)),
                "/api/drive/stop": lambda: (race.disarm(), vehicle.stop()),
                "/api/race/arm": lambda: race.arm(body),
                "/api/race/disarm": race.disarm,
                "/api/race/settings": lambda: race.configure(body),
                "/api/drive/start": lambda: vehicle.start_auto(body.get("owner"), body.get("stop_epoch")),
                "/api/drive/resume": lambda: vehicle.resume_auto(body.get("owner"), body.get("stop_epoch")),
                "/api/drive/settings": lambda: save_drive(vehicle, body),
                "/api/start": preview.start,
            }
            if path in actions:
                actions[path]()
            elif path in ("/api/imu/flat", "/api/imu/nose"):
                with vehicle.lock:
                    if vehicle.active:
                        raise ValueError("請先停車，再校正陀螺儀。")
                (self.server.imu.calibrate_flat if path == "/api/imu/flat" else self.server.imu.calibrate_nose_up)()
            elif path == "/api/record/start":
                preview.start_recording()
            elif path == "/api/record/stop":
                preview.stop_recording()
            elif path == "/api/stop":
                race.disarm()
                vehicle.stop("相機已停止，車輛已停止。")
                preview.stop()
            elif path in ("/api/settings", "/api/save"):
                with vehicle.lock:
                    if vehicle.active:
                        raise ValueError("請先停車，再調整辨識參數。")
                    preview.configure(body, save=path == "/api/save")
            elif path == "/api/detector":
                with vehicle.lock:
                    if vehicle.active:
                        raise ValueError("請先停車，再切換辨識方式。")
                    preview.set_detector(body)
            elif path == "/api/reset":
                with vehicle.lock:
                    if vehicle.active:
                        raise ValueError("請先停車，再重設辨識。")
                    preview.configure({k: v for k, v in DEFAULTS.items() if not k.startswith("focus")})
            else:
                self.json(404, dict(error="找不到此操作。"))
                return
            self.json(200, self.snapshot())
        except (ValueError, TypeError, OSError) as exc:
            self.json(400, dict(error=str(exc)))
        except Exception as exc:
            self.json(500, dict(error=str(exc)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8084)
    # 2026-11-05 the camera came back as /dev/video1 after a replug (the service had video0 open): the stable
    # /dev/v4l/by-id link follows the camera; /dev/video0 only without one.
    parser.add_argument("--device", default=None, help="相機裝置；預設 /dev/v4l/by-id 的第一個 video-index0，沒有時 /dev/video0。")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--process-width", type=int, default=640)
    parser.add_argument("--exposure", type=int, default=330,
                        help="固定曝光（100 µs 單位，330≈33 ms）；0 = 相機自動曝光。")
    parser.add_argument("--brightness", type=int, default=30, help="固定曝光時的亮度補償（-64–64）。")
    parser.add_argument("--gamma", type=int, default=200, help="固定曝光時的 gamma（100–300）。")
    parser.add_argument("--engine", default=str(DEFAULT_ENGINE),
                        help="YOLO TensorRT engine；預設優先使用 v2（8084 視角），沒有時用 v1。")
    parser.add_argument("--uart", default="/dev/ttyTHS1", help="服務啟動時自動連接（不輸出 PWM）。")
    parser.add_argument("--autostart", action="store_true", help="啟動時開相機（不連 UART、不行駛）。")
    args = parser.parse_args()
    if args.device is None:
        stable = sorted(Path("/dev/v4l/by-id").glob("*-video-index0"))
        args.device = str(stable[0]) if stable else "/dev/video0"
    preview = Preview(vars(args))
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.preview, server.closing = preview, threading.Event()
    server.vehicle = DevelopmentDrive(preview.snapshot, args.uart)
    server.vehicle.island_force = preview.set_island_force  # ISLAND_FORCE
    server.vehicle.side_recheck = preview.set_side_recheck  # SIDE_RECHECK
    server.imu = server.vehicle.imu = Imu(IMU_FILE)
    server.race = RaceStart(server.vehicle, RACE_FILE)
    if LAP_MAP_FILE.exists():  # position-based speed; off until map_speed is set on the page
        server.vehicle.lap_map = LapTracker(json.loads(LAP_MAP_FILE.read_text()))
    server.imu.start()
    if DRIVE_FILE.exists():
        try:
            server.vehicle.configure(json.loads(DRIVE_FILE.read_text()))
        except (ValueError, TypeError) as exc:
            print(f"忽略無效的 {DRIVE_FILE.name}：{exc}", flush=True)
    server.vehicle.start_thread()
    try:  # AUTO_CONNECT (2026-11-23): the UART is connected at start-up; no PWM until 開始 / 繼續
        server.vehicle.connect()
    except Exception as exc:
        print(f"UART 自動連接失敗：{exc}", flush=True)

    def shutdown(*_):
        server.closing.set()
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    if args.autostart:
        preview.start()
    print(f"OpenCV 研發自走：http://100.101.163.127:{args.port}（UART 自動連接）", flush=True)
    try:
        server.serve_forever(poll_interval=.2)
    finally:
        server.closing.set()
        server.vehicle.close()
        server.imu.close()
        preview.stop()
        preview.recorder.wait(timeout=120)
        server.server_close()


if __name__ == "__main__":
    main()
