#!/usr/bin/env python3
"""OpenCV lane preview with explicit, interlocked wired UART autonomous control."""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import multiprocessing as mp
from pathlib import Path
import queue
import signal
import threading
import time
from urllib.parse import urlsplit

import cv2
import numpy as np

from detector import DEFAULTS, LaneDetector, validate_settings
from vehicle import Vehicle, FIRMWARE

ROOT = Path(__file__).resolve().parent
SETTINGS_FILE = ROOT / "settings.json"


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


def camera_worker(options, settings, output, controls, stop):
    # A separate process makes even a blocked USB read stoppable without racing release().
    cv2.setNumThreads(2)
    cap = None
    try:
        source = options.get("image")
        if source:
            still = cv2.imread(source)
            if still is None:
                raise RuntimeError("無法讀取測試圖片。")
            info = dict(device=source, mode="image", source_width=still.shape[1],
                        source_height=still.shape[0], requested_fps=options["fps"])
        else:
            cap = cv2.VideoCapture(options["device"], cv2.CAP_V4L2)
            if not cap.isOpened():
                raise RuntimeError("無法開啟 USB 相機；請確認連接，並停止其他錄影程式。")
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, options["width"])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, options["height"])
            cap.set(cv2.CAP_PROP_FPS, options["fps"])
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            info = dict(device=options["device"], mode="camera",
                        source_width=int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                        source_height=int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                        requested_fps=options["fps"], negotiated_fps=cap.get(cv2.CAP_PROP_FPS))
        detector, times = LaneDetector(), deque()
        focus_signature = None
        warning = ""
        sequence = 0
        while not stop.is_set():
            while True:
                try:
                    settings = controls.get_nowait()
                except queue.Empty:
                    break
            desired_focus = (settings["focus_mode"], settings["focus_position"])
            if cap is not None and desired_focus != focus_signature:
                warning = ""
                mode, position = desired_focus
                if mode == "auto":
                    accepted = cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
                    if not accepted or cap.get(cv2.CAP_PROP_AUTOFOCUS) != 1:
                        warning = "相機未確認接受自動對焦，請檢查畫面。"
                elif mode == "manual":
                    accepted = cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
                    accepted = cap.set(cv2.CAP_PROP_FOCUS, position) and accepted
                    if not accepted or abs(cap.get(cv2.CAP_PROP_FOCUS)-position) > 1:
                        warning = "相機未確認接受手動焦距，請檢查畫面。"
                focus_signature = desired_focus
                info.update(focus_auto=cap.get(cv2.CAP_PROP_AUTOFOCUS),
                            focus_position=cap.get(cv2.CAP_PROP_FOCUS))
            if source:
                if stop.wait(1/options["fps"]):
                    break
                frame = still.copy()
            else:
                ok, frame = cap.read()
                if not ok or frame is None:
                    raise RuntimeError("USB 相機讀取中斷；請檢查連接後重新開始。")
            captured = time.monotonic()
            if frame.shape[1] > options["process_width"]:
                size = (options["process_width"], round(frame.shape[0]*options["process_width"]/frame.shape[1]))
                frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
            raw, binary, metrics = detector.process(frame, settings, captured)
            times.append(captured)
            while len(times) > 2 and captured-times[0] > 2:
                times.popleft()
            fps = (len(times)-1)/(times[-1]-times[0]) if len(times) > 1 else 0
            sequence += 1
            metrics.update(fps=round(fps, 1), seq=sequence, captured_at=captured,
                           camera=info, warning=warning)
            label = f'{fps:.1f} FPS  |  CV {metrics["processing_ms"]:.1f} ms'
            for canvas in (raw, binary):
                cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 30), (20, 25, 30), -1)
                cv2.putText(canvas, label, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, .52,
                            (220, 240, 240), 1, cv2.LINE_AA)
            before_encode = time.perf_counter()
            ok, jpeg = cv2.imencode(".jpg", np.hstack((raw, binary)), [cv2.IMWRITE_JPEG_QUALITY, 82])
            if not ok:
                raise RuntimeError("預覽影像編碼失敗。")
            metrics["encode_ms"] = round((time.perf_counter()-before_encode)*1000, 2)
            publish(output, dict(jpeg=jpeg.tobytes(), metrics=metrics))
    except Exception as exc:
        publish(output, dict(error=str(exc)))
    finally:
        if cap is not None:
            cap.release()


def placeholder(message):
    canvas = np.full((480, 1280, 3), (25, 24, 20), np.uint8)
    cv2.putText(canvas, message, (65, 225), cv2.FONT_HERSHEY_SIMPLEX, 1.1,
                (180, 195, 195), 2, cv2.LINE_AA)
    cv2.putText(canvas, "No steering suggestion", (65, 275), cv2.FONT_HERSHEY_SIMPLEX,
                .65, (130, 145, 145), 1, cv2.LINE_AA)
    return cv2.imencode(".jpg", canvas)[1].tobytes()


class Preview:
    def __init__(self, options):
        self.options = options
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.settings = dict(DEFAULTS)
        if SETTINGS_FILE.exists():
            self.settings = validate_settings(json.loads(SETTINGS_FILE.read_text()))
        self.ctx = mp.get_context("spawn")
        self.process = self.output = self.controls = self.stop_event = None
        self.reader = None
        self.state, self.error = "stopped", ""
        self.metrics, self.jpeg = {}, None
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
                generation = self.generation
                self.output, self.controls = self.ctx.Queue(2), self.ctx.Queue(2)
                self.stop_event = self.ctx.Event()
                self.process = self.ctx.Process(target=camera_worker, args=(self.options,
                    dict(self.settings), self.output, self.controls, self.stop_event), daemon=True)
                self.process.start()
                self.reader = threading.Thread(target=self._read,
                    args=(self.process, self.output, generation), daemon=True)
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

    def _stop(self):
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
        for channel in (self.output, self.controls):
            if channel:
                channel.cancel_join_thread()
                channel.close()
        self.process = self.output = self.controls = self.stop_event = self.reader = None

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
                publish(self.controls, dict(updated))

    def snapshot(self):
        with self.lock:
            result = dict(self.metrics)
            age = time.monotonic()-result["captured_at"] if "captured_at" in result else None
            state = self.state
            if state == "running" and (age is None or age > .8):
                state = "stale"
            result.update(camera_state=state, error=self.error, settings=dict(self.settings),
                          frame_age_ms=round(age*1000) if age is not None else None,
                          preview_only=True, source_mode="image" if self.options.get("image") else "camera")
            if state != "running":
                result.update(direction="unknown", correction=None, confidence=0, fps=0,
                              state="lost", target=None)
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
        if args and (str(args[0]).startswith("GET /api/status") or str(args[0]).startswith("POST /api/drive/heartbeat")):
            return
        super().log_message(fmt, *args)

    def send(self, code, payload, content_type):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(payload)

    def json(self, code, data):
        self.send(code, json.dumps(data, ensure_ascii=False, allow_nan=False).encode(),
                  "application/json; charset=utf-8")

    def snapshot(self):
        result = self.server.preview.snapshot()
        result.update(preview_only=False, drive=self.server.vehicle.snapshot())
        return result

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            self.send(200, (ROOT/"index.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/api/status":
            self.json(200, self.snapshot())
        elif path == "/firmware/"+FIRMWARE+".ino":
            self.send(200, (ROOT/"firmware"/FIRMWARE/(FIRMWARE+".ino")).read_bytes(), "application/octet-stream")
        elif path == "/snapshot.jpg":
            self.send(200, self.server.preview.frame()[1], "image/jpeg")
        elif path == "/stream.mjpg":
            self.connection.settimeout(5)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Connection", "close")
            self.end_headers()
            last, sent = None, 0
            try:
                while not self.server.closing.is_set():
                    token, jpeg = self.server.preview.frame()
                    if token != last or time.monotonic()-sent > 1:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         +str(len(jpeg)).encode()+b"\r\n\r\n"+jpeg+b"\r\n")
                        self.wfile.flush()
                        last, sent = token, time.monotonic()
                    self.server.closing.wait(.01)
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass
            self.close_connection = True
        else:
            self.json(404, dict(error="找不到此頁面。"))

    def do_POST(self):
        # Reject cross-origin writes; the page is intended for a trusted LAN.
        origin = self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            self.json(403, dict(error="不接受跨網站操作。"))
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 <= length <= 8192:
                raise ValueError("請求大小不正確。")
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("請求內容須為物件。")
            path = urlsplit(self.path).path
            if path.startswith("/api/drive/"):
                actions = {
                    "/api/drive/connect": self.server.vehicle.connect,
                    "/api/drive/disconnect": self.server.vehicle.disconnect,
                    "/api/drive/stop": self.server.vehicle.stop,
                    "/api/drive/start": lambda: self.server.vehicle.start_auto(body.get("owner")),
                    "/api/drive/heartbeat": lambda: self.server.vehicle.heartbeat(body.get("owner")),
                    "/api/drive/settings": lambda: self.server.vehicle.configure(body),
                }
                if path not in actions:
                    self.json(404, dict(error="找不到此行車操作。"))
                    return
                actions[path]()
            elif path == "/api/start":
                self.server.preview.start()
            elif path == "/api/stop":
                with self.server.vehicle.lock:
                    self.server.vehicle.stop("相機已停止，車輛已停止。")
                    self.server.preview.stop()
            elif path in ("/api/settings", "/api/save"):
                with self.server.vehicle.lock:
                    if self.server.vehicle.active:
                        raise ValueError("請先停止自走，再調整辨識參數。")
                    self.server.preview.configure(body, save=path == "/api/save")
                    self.server.vehicle.good_since = None
            elif path == "/api/reset":
                with self.server.vehicle.lock:
                    if self.server.vehicle.active:
                        raise ValueError("請先停止自走，再重設辨識。")
                    self.server.preview.configure({k: v for k, v in DEFAULTS.items() if not k.startswith("focus")})
                    self.server.vehicle.good_since = None
            else:
                self.json(404, dict(error="找不到此操作。"))
                return
            self.json(200, self.snapshot())
        except (ValueError, TypeError) as exc:
            self.json(400, dict(error=str(exc)))
        except Exception as exc:
            self.json(500, dict(error=str(exc)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--device", default="/dev/video0")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--process-width", type=int, default=640)
    parser.add_argument("--image", help="靜態圖片測試；不開啟攝影機，FPS 不代表相機輸出。")
    parser.add_argument("--uart", default="/dev/ttyTHS1", help="車輛 UART；只在網頁按連接後開啟。")
    parser.add_argument("--autostart", action="store_true")
    args = parser.parse_args()
    if not (160 <= args.width <= 4096 and 120 <= args.height <= 2160
            and 160 <= args.process_width <= 1280 and 1 <= args.fps <= 60):
        parser.error("影像尺寸或 FPS 超出支援範圍。")
    preview = Preview(vars(args))
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.preview, server.closing = preview, threading.Event()
    server.vehicle = Vehicle(preview.snapshot, args.uart)
    server.vehicle.start_thread()
    def shutdown(*_):
        server.closing.set()
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    if args.autostart:
        preview.start()
    print(f"OpenCV + UART: http://100.101.163.127:{args.port}; vehicle starts disconnected", flush=True)
    try:
        server.serve_forever(poll_interval=.2)
    finally:
        server.closing.set()
        server.vehicle.close()
        preview.stop()
        server.server_close()


if __name__ == "__main__":
    main()
