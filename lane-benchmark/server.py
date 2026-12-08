#!/usr/bin/env python3
"""Local video segmentation benchmark; no camera or vehicle controls."""
import argparse
import csv
from datetime import datetime, timezone
from fractions import Fraction
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.metadata import PackageNotFoundError, version
import importlib.util
import io
import json
import os
from pathlib import Path
import platform
import signal
import shutil
import subprocess
import threading
import time
from urllib.parse import parse_qs, urlsplit
import uuid

import cv2
import numpy as np
import psutil

from backends import create_backend, prepare, decode

ROOT = Path(__file__).resolve().parent
ACTIVE = {"loading", "warming", "running", "paused", "stopping"}
STAGES = ("decode_ms", "preprocess_ms", "inference_ms", "postprocess_ms", "render_ms", "encode_ms", "pipeline_ms")


def digest(path):
    result = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def summarize(samples):
    if not samples:
        return {"frames": 0, "inference_fps": None, "pipeline_fps": None, "stages": {}}
    stages = {}
    for key in STAGES:
        values = np.array([s[key] for s in samples])
        stages[key] = {"mean": float(values.mean()), "p50": float(np.median(values)),
                       "p95": float(np.percentile(values, 95))}
    return dict(frames=len(samples), inference_fps=1000 / stages["inference_ms"]["mean"],
                pipeline_fps=1000 / stages["pipeline_ms"]["mean"], stages=stages)


def environment():
    device = platform.machine()
    if platform.system() == "Darwin":
        device = subprocess.check_output(["sysctl", "-n", "machdep.cpu.brand_string"], text=True).strip()
    elif Path("/proc/device-tree/model").exists():
        device = Path("/proc/device-tree/model").read_text().strip("\0\n")
    packages = {}
    for name in ("torch", "ultralytics", "onnxruntime", "opencv-python", "tensorrt"):
        try:
            packages[name] = version(name)
        except PackageNotFoundError:
            pass
    return dict(device=device, os=platform.platform(), python=platform.python_version(), packages=packages)


def video_timing(path, fps, frames):
    """Older OpenCV reports nominal FPS for VFR; prefer container timestamps."""
    bundled = ROOT.parent / ".runtime/ffmpeg/usr"
    probe = shutil.which("ffprobe") or str(bundled / "bin/ffprobe")
    env = os.environ.copy()
    if probe == str(bundled / "bin/ffprobe"):
        existing = env.get("LD_LIBRARY_PATH")
        env["LD_LIBRARY_PATH"] = str(bundled / "lib/aarch64-linux-gnu") + (os.pathsep + existing if existing else "")
    try:
        output = subprocess.check_output(
            [probe, "-v", "error", "-select_streams", "v:0", "-show_entries",
             "stream=avg_frame_rate,duration", "-of", "json", str(path)],
            env=env, stderr=subprocess.DEVNULL, text=True, timeout=10)
        stream = json.loads(output)["streams"][0]
        average, duration = float(Fraction(stream["avg_frame_rate"])), float(stream["duration"])
        if np.isfinite(average) and np.isfinite(duration) and average > 0 and duration > 0:
            return average, duration
    except (OSError, subprocess.SubprocessError, ValueError, KeyError, IndexError, ZeroDivisionError):
        pass
    return fps, frames / fps


def videos_in(folder):
    videos = {}
    for path in sorted(Path(folder).iterdir()):
        if path.suffix.lower() not in {".mp4", ".mov", ".mkv", ".avi"} or not path.is_file():
            continue
        cap = cv2.VideoCapture(str(path))
        try:
            fps, frames = cap.get(cv2.CAP_PROP_FPS), int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
            if not cap.isOpened() or not np.isfinite(fps) or fps <= 0 or frames <= 0:
                continue
            fps, duration = video_timing(path, fps, frames)
            key = hashlib.sha256(path.name.encode()).hexdigest()[:16]
            videos[key] = dict(id=key, name=path.name, path=str(path.resolve()), fps=fps, frames=frames,
                               duration=duration, width=int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                               height=int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        finally:
            cap.release()
    return videos


def render(frame, mask, detections):
    overlay = frame.copy()
    overlay[mask] = (overlay[mask] * .48 + np.array([170, 235, 67]) * .52).astype(np.uint8)
    h, w = frame.shape[:2]
    size = (640, round(h * 640 / w))
    original, overlay = cv2.resize(frame, size), cv2.resize(overlay, size)
    for item in detections:
        x, y = item["box"][:2]
        cv2.putText(overlay, f'lane {item["score"]:.2f}',
                    (min(550, int(x * 640 / w)), max(18, int(y * 640 / w))),
                    cv2.FONT_HERSHEY_SIMPLEX, .5, (185, 255, 100), 1, cv2.LINE_AA)
    return np.hstack((original, overlay))


class Benchmark:
    def __init__(self, videos, paths, report_dir, backends, env, factory=create_backend, warmup=10):
        self.videos, self.paths, self.report_dir = videos, paths, Path(report_dir)
        self.backends, self.env, self.factory, self.warmup = backends, env, factory, warmup
        self.lock, self.lifecycle = threading.RLock(), threading.Lock()
        self.stop_event, self.play_event = threading.Event(), threading.Event()
        self.thread = None
        self.state, self.error, self.run_id = "idle", "", None
        self.samples, self.jpeg, self.config, self.latest = [], None, {}, {}
        self.report = None
        self.sequence, self.rss_mb, self.warmup_done = 0, 0, 0
        self.report_dir.mkdir(parents=True, exist_ok=True)

    def start(self, settings):
        if not isinstance(settings, dict):
            raise ValueError("設定格式錯誤。")
        video, backend, mode = settings.get("video"), settings.get("backend"), settings.get("mode")
        confidence = settings.get("confidence", .25)
        if video not in self.videos or backend not in self.backends or mode not in {"playback", "benchmark"}:
            raise ValueError("請選擇有效的影片、後端與模式。")
        if isinstance(confidence, bool) or not isinstance(confidence, (int, float)) or not .05 <= confidence <= .9:
            raise ValueError("信心門檻必須介於 0.05–0.90。")
        with self.lifecycle, self.lock:
            if self.thread and self.thread.is_alive():
                raise RuntimeError("前一輪仍在執行，請先停止。")
            self.run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-") + uuid.uuid4().hex[:8]
            self.config = dict(video=video, backend=backend, mode=mode, confidence=float(confidence),
                               input_shape=[1, 3, 640, 640], nms_free=True, warmup_frames=self.warmup,
                               precision="FP32" if backend != "tensorrt" else "engine build dependent",
                               preview_width_per_panel=640, jpeg_quality=85, cpu_threads=2)
            self.samples, self.latest, self.jpeg, self.report = [], {}, None, None
            self.sequence, self.warmup_done, self.rss_mb = 0, 0, 0
            self.state, self.error = "loading", ""
            self.stop_event.clear()
            self.play_event.set()
            self.thread = threading.Thread(target=self.run, name="lane-benchmark", daemon=True)
            self.thread.start()

    def pause(self):
        with self.lock:
            if self.state != "running":
                raise ValueError("目前無法暫停。")
            self.play_event.clear()
            self.state = "paused"

    def resume(self):
        with self.lock:
            if self.state != "paused":
                raise ValueError("目前沒有暫停的測試。")
            self.state = "running"
            self.play_event.set()

    def stop(self):
        with self.lock:
            if self.thread and self.thread.is_alive():
                self.state = "stopping"
                self.stop_event.set()
                self.play_event.set()

    def run(self):
        engine, cap, final = None, None, "stopped"
        config = dict(self.config)
        video = self.videos[config["video"]]
        run_info = dict(id=self.run_id, created=datetime.now(timezone.utc).isoformat(), config=config,
                        video={k: v for k, v in video.items() if k != "path"}, environment=self.env)
        try:
            cv2.setNumThreads(2)
            model_path = self.paths[{"mps": "pt", "cpu": "pt", "onnx": "onnx", "tensorrt": "engine"}[config["backend"]]]
            run_info.update(video_sha256=digest(video["path"]), model_sha256=digest(model_path), model_file=Path(model_path).name)
            begin = time.perf_counter()
            engine = self.factory(config["backend"], self.paths)
            run_info["backend_name"] = getattr(engine, "name", config["backend"])
            run_info["model_load_ms"] = (time.perf_counter() - begin) * 1000
            if getattr(engine, "build_info", None):
                run_info["engine_build"] = engine.build_info
                config["precision"] = engine.precision
                with self.lock:
                    self.config["precision"] = engine.precision
            if Path("/usr/sbin/nvpmodel").is_file():
                try:
                    power_mode = subprocess.run(["/usr/sbin/nvpmodel", "-q"], capture_output=True,
                                                text=True, timeout=5)
                    run_info["power_mode"] = power_mode.stdout.strip() if power_mode.returncode == 0 else "unavailable"
                except (OSError, subprocess.TimeoutExpired):
                    run_info["power_mode"] = "unavailable"
            cap = cv2.VideoCapture(video["path"])
            if not cap.isOpened():
                raise RuntimeError("影片無法開啟。")
            ok, first = cap.read()
            if not ok:
                raise RuntimeError("影片沒有可解碼的影格。")
            tensor, _ = prepare(first)
            with self.lock:
                if not self.stop_event.is_set():
                    self.state = "warming"
            for i in range(self.warmup):
                if self.stop_event.is_set():
                    break
                engine.predict(tensor)
                with self.lock:
                    self.warmup_done = i + 1
            cap.release()
            cap = cv2.VideoCapture(video["path"])
            with self.lock:
                if not self.stop_event.is_set():
                    self.state = "running"
            index, active_seconds = 0, 0.0
            last_published, last_source_ms = None, None
            process = psutil.Process()
            while not self.stop_event.is_set():
                if not self.play_event.wait(.1):
                    continue
                if self.stop_event.is_set():
                    break
                frame_start = time.perf_counter()
                ok, frame = cap.read()
                decoded = time.perf_counter()
                if not ok:
                    # Never call an early decoder failure a completed benchmark.
                    if index < video["frames"]:
                        raise RuntimeError(f"影片提早停止解碼：已處理 {index} / {video['frames']} 幀。")
                    final = "completed"
                    break
                source_ms = cap.get(cv2.CAP_PROP_POS_MSEC)
                if not np.isfinite(source_ms) or (last_source_ms is not None and source_ms <= last_source_ms):
                    source_ms = index / video["fps"] * 1000
                tensor, transform = prepare(frame)
                preprocessed = time.perf_counter()
                pred, proto, infer_ms = engine.predict(tensor)
                inferred = time.perf_counter()
                if not np.isfinite(pred).all() or not np.isfinite(proto).all():
                    raise RuntimeError("模型輸出包含非有限數值。")
                mask, detections = decode(pred, proto, frame.shape, transform, config["confidence"])
                postprocessed = time.perf_counter()
                display = render(frame, mask, detections)
                rendered = time.perf_counter()
                ok, jpeg = cv2.imencode(".jpg", display, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    raise RuntimeError("預覽影像編碼失敗。")
                encoded = time.perf_counter()
                index += 1
                sample = dict(frame=index, video_ms=float(source_ms), instances=len(detections),
                              decode_ms=(decoded - frame_start) * 1000,
                              preprocess_ms=(preprocessed - decoded) * 1000, inference_ms=infer_ms,
                              postprocess_ms=(postprocessed - inferred) * 1000,
                              render_ms=(rendered - postprocessed) * 1000, encode_ms=(encoded - rendered) * 1000,
                              pipeline_ms=(encoded - frame_start) * 1000)
                # Preserve variable-frame-rate presentation timestamps; never skip source frames.
                if config["mode"] == "playback" and last_published is not None:
                    interval = max(0, (source_ms - last_source_ms) / 1000)
                    self.stop_event.wait(max(0, interval - (time.perf_counter() - last_published)))
                with self.lock:
                    self.samples.append(sample)
                    self.sequence, self.jpeg = index, jpeg.tobytes()
                    self.latest = dict(sample, mask_percent=float(mask.mean() * 100))
                    self.rss_mb = process.memory_info().rss / 1024**2
                last_published, last_source_ms = time.perf_counter(), source_ms
                active_seconds += time.perf_counter() - frame_start
            run_info["active_wall_seconds"] = active_seconds
        except Exception as exc:
            final = "error"
            with self.lock:
                self.error = str(exc)
        finally:
            if cap is not None:
                cap.release()
            if engine is not None:
                try:
                    engine.close()
                except Exception as exc:
                    final, self.error = "error", str(exc)
            with self.lock:
                run_info.update(state=final, error=self.error, summary=summarize(self.samples), samples=list(self.samples),
                                timing_note="Warm-up, model loading, pause time, playback pacing and network/browser rendering are excluded from pipeline_fps. Inference includes device transfers and synchronization.")
                try:
                    temporary = self.report_dir / (self.run_id + ".tmp")
                    temporary.write_text(json.dumps(run_info, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
                    temporary.replace(self.report_dir / (self.run_id + ".json"))
                    self.report = self.run_id
                except Exception as exc:
                    final, self.error = "error", f"無法儲存測試報告：{exc}"
                self.state = final

    def status(self):
        with self.lock:
            return dict(state=self.state, error=self.error, run_id=self.run_id, config=dict(self.config),
                        sequence=self.sequence, latest=dict(self.latest), summary=summarize(self.samples),
                        rss_mb=self.rss_mb, warmup_done=self.warmup_done, report=self.report)

    def history(self):
        items = []
        for path in sorted(self.report_dir.glob("*.json"), reverse=True)[:20]:
            try:
                data = json.loads(path.read_text())
                items.append({k: data[k] for k in ("id", "created", "config", "video", "environment", "state", "summary")})
            except (ValueError, KeyError, OSError):
                continue
        return items


class Handler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        if args and str(args[1] if len(args) > 1 else "") not in {"200", "204"}:
            super().log_message(format, *args)

    def send(self, status, body=b"", content_type="application/json", headers=None):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for key, value in (headers or {}).items():
            self.send_header(key, str(value))
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json(self, value, status=200):
        self.send(status, json.dumps(value, ensure_ascii=False, allow_nan=False).encode())

    def do_GET(self):
        parsed = urlsplit(self.path)
        app = self.server.app
        if parsed.path in ("/", "/app.js", "/styles.css"):
            name = "index.html" if parsed.path == "/" else parsed.path[1:]
            mime = {"index.html": "text/html; charset=utf-8", "app.js": "text/javascript; charset=utf-8", "styles.css": "text/css; charset=utf-8"}[name]
            return self.send(200, (ROOT / name).read_bytes(), mime)
        if parsed.path == "/api/catalog":
            return self.json(dict(videos=[{k: v for k, v in item.items() if k != "path"} for item in app.videos.values()],
                                  backends=app.backends, environment=app.env, model="YOLO26n-seg · lane · NMS-free", warmup=app.warmup))
        if parsed.path == "/api/status":
            return self.json(app.status())
        if parsed.path == "/api/history":
            return self.json(app.history())
        if parsed.path == "/api/frame":
            query = parse_qs(parsed.query)
            with app.lock:
                if query.get("run", [None])[0] != app.run_id:
                    return self.json({"error": "測試已切換"}, 409)
                if app.jpeg is None or query.get("after", [""])[0] == str(app.sequence):
                    return self.send(204)
                jpeg, run_id, sequence = app.jpeg, app.run_id, app.sequence
            return self.send(200, jpeg, "image/jpeg", {"X-Run-ID": run_id, "X-Frame-Sequence": sequence})
        if parsed.path.startswith("/api/reports/"):
            name = parsed.path.removeprefix("/api/reports/")
            stem, suffix = Path(name).stem, Path(name).suffix
            if "/" in name or not stem or any(c not in "0123456789TZ-abcdef" for c in stem) or suffix not in {".json", ".csv"}:
                return self.json({"error": "報告不存在"}, 404)
            path = app.report_dir / (stem + ".json")
            if not path.is_file():
                return self.json({"error": "報告不存在"}, 404)
            if suffix == ".json":
                content, mime = path.read_bytes(), "application/json"
            else:
                rows = json.loads(path.read_text())["samples"]
                output = io.StringIO()
                writer = csv.DictWriter(output, fieldnames=["frame", "video_ms", "instances", *STAGES])
                writer.writeheader()
                writer.writerows(rows)
                content, mime = output.getvalue().encode(), "text/csv; charset=utf-8"
            return self.send(200, content, mime, {"Content-Disposition": f'attachment; filename="{name}"'})
        self.json({"error": "找不到頁面"}, 404)

    def do_POST(self):
        origin = self.headers.get("Origin")
        if origin and origin != "http://" + self.headers.get("Host", ""):
            return self.json({"error": "不接受跨來源操作"}, 403)
        if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            return self.json({"error": "需要 JSON"}, 415)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 4096:
                raise ValueError("請求大小不正確")
            data = json.loads(self.rfile.read(size))
            actions = {"/api/start": lambda: self.server.app.start(data), "/api/pause": self.server.app.pause,
                       "/api/resume": self.server.app.resume, "/api/stop": self.server.app.stop}
            action = actions.get(self.path)
            if action is None:
                return self.json({"error": "不支援的操作"}, 404)
            action()
            self.json(self.server.app.status())
        except (ValueError, TypeError) as exc:
            self.json({"error": str(exc)}, 400)
        except RuntimeError as exc:
            self.json({"error": str(exc)}, 409)


def main():
    dataset = Path.home() / "Datasets/jetson-car-lane"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8083)
    parser.add_argument("--video-dir", type=Path, default=dataset / "sources")
    parser.add_argument("--model", type=Path, default=dataset / "training/yolo26n-lane-v1/weights/best.pt")
    parser.add_argument("--onnx", type=Path, default=dataset / "training/yolo26n-lane-v1/weights/best.onnx")
    parser.add_argument("--engine", type=Path)
    parser.add_argument("--report-dir", type=Path, default=ROOT.parent / ".runtime/lane-benchmark/reports")
    args = parser.parse_args()
    if not args.video_dir.is_dir():
        parser.error("找不到影片資料夾；請指定 --video-dir。")
    paths = {"pt": args.model, "onnx": args.onnx, "engine": args.engine}
    choices = {}
    if args.model.is_file() and importlib.util.find_spec("torch") and importlib.util.find_spec("ultralytics"):
        import torch
        if torch.backends.mps.is_available():
            choices["mps"] = "Mac GPU · PyTorch MPS"
        choices["cpu"] = "CPU · PyTorch"
    if args.onnx.is_file() and importlib.util.find_spec("onnxruntime"):
        choices["onnx"] = "CPU · ONNX Runtime"
    if args.engine and args.engine.is_file() and importlib.util.find_spec("tensorrt"):
        choices["tensorrt"] = "Orin GPU · TensorRT"
    if not choices:
        parser.error("沒有可用的模型與推論後端。")
    videos = videos_in(args.video_dir)
    if not videos:
        parser.error("資料夾內沒有可讀取的影片。")
    app = Benchmark(videos, paths, args.report_dir, choices, environment())
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.app = app
    def shutdown(signum, frame):
        app.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    address = "100.101.163.127" if platform.system() == "Linux" else "127.0.0.1"
    print(f"Lane Benchmark: http://{address}:{args.port}", flush=True)
    try:
        server.serve_forever()
    finally:
        app.stop()
        if app.thread:
            app.thread.join(30)
        server.server_close()


if __name__ == "__main__":
    main()
