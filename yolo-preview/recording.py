"""Save clean camera frames and make a timestamped MP4 without touching the camera."""
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import threading
import time
import uuid

import cv2


MAX_SECONDS = 600
RESERVE_BYTES = 1024 ** 3
NAME = re.compile(r"[0-9]{8}T[0-9]{6}Z-[a-f0-9]{8}")


class Recorder:
    def __init__(self, root, ffmpeg=None, ffprobe=None):
        self.root = Path(root).resolve()
        self.directory = self.root / "recordings"
        if self.directory.is_symlink():
            raise ValueError("錄影資料夾不能是符號連結。")
        self.directory.mkdir(parents=True, exist_ok=True)
        runtime = self.root.parent / "usb-cam" / ".runtime" / "usr"
        self.ffmpeg = str(ffmpeg or self._executable(runtime, "ffmpeg"))
        self.ffprobe = str(ffprobe or self._executable(runtime, "ffprobe"))
        self.environment = os.environ.copy()
        library = runtime / "lib" / "aarch64-linux-gnu"
        if library.is_dir():
            self.environment["LD_LIBRARY_PATH"] = str(library) + (
                ":" + self.environment["LD_LIBRARY_PATH"]
                if self.environment.get("LD_LIBRARY_PATH") else "")
        self.lock = threading.RLock()
        self.state, self.error, self.token = "idle", "", 0
        self.name = self.latest = None
        self.started = self.ended = 0.0
        self.created = None
        self.width = self.height = self.dropped = 0
        self.samples = []
        self.reason = ""
        self.capture_info = None
        self.csv_file = self.csv_writer = self.thread = None

    @staticmethod
    def _executable(runtime, name):
        candidate = runtime / "bin" / name
        return candidate if candidate.is_file() else (shutil.which(name) or name)

    def status(self, dropped=None):
        with self.lock:
            if dropped is not None:
                self.dropped = max(self.dropped, int(dropped))
            elapsed = (time.monotonic() if self.state == "recording" else self.ended) - self.started
            return dict(state=self.state, token=self.token, name=self.name, latest=self.latest,
                        elapsed=round(max(0, elapsed), 2), frames=len(self.samples),
                        dropped=self.dropped, error=self.error, width=self.width,
                        height=self.height, max_seconds=MAX_SECONDS, reason=self.reason)

    def start(self, capture_info=None):
        with self.lock:
            if self.state in ("recording", "processing") or (self.thread and self.thread.is_alive()):
                raise ValueError("已有錄影或影片處理作業，請先等待完成。")
            if not shutil.which(self.ffmpeg) or not shutil.which(self.ffprobe):
                raise ValueError("找不到 FFmpeg／FFprobe，尚未開始錄影。")
            if shutil.disk_usage(self.directory).free < RESERVE_BYTES:
                raise ValueError("可用空間不足 1 GiB，尚未開始錄影。")
            self.name = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-") + uuid.uuid4().hex[:8]
            self.session = self.directory / self.name
            (self.session / "frames").mkdir(parents=True, exist_ok=False)
            self.samples = []
            self.capture_info = dict(capture_info) if capture_info else None
            self.width = self.height = self.dropped = 0
            self.created = datetime.now(timezone.utc).isoformat()
            self.started, self.ended = time.monotonic(), 0.0
            self.token = max(time.time_ns(), self.token + 1)
            self.state, self.error, self.reason = "recording", "", ""
            try:
                self.csv_file = (self.session / "timestamps.csv").open("x", newline="")
                self.csv_writer = csv.writer(self.csv_file)
                self.csv_writer.writerow(["file", "capture_sequence", "captured_monotonic_seconds",
                                          "relative_seconds"])
                self.csv_file.flush()
                self._metadata("recording")
            except Exception as exc:
                self._fail("無法建立錄影資料：" + str(exc))
                raise ValueError(self.error) from exc
            return self.token

    def submit(self, token, seq, captured_monotonic, frame):
        """Called by a dedicated reader; return False for old/stopped sessions."""
        with self.lock:
            if self.state != "recording" or token != self.token:
                return False
            now = time.monotonic()
            if now - self.started >= MAX_SECONDS:
                self.stop("max_duration")
                return False
            try:
                if not math.isfinite(captured_monotonic):
                    return False
                if self.samples and (seq <= self.samples[-1][1] or
                                     captured_monotonic <= self.samples[-1][2]):
                    return False
                if shutil.disk_usage(self.directory).free < RESERVE_BYTES:
                    self.stop("low_disk")
                    return False
                if frame is None or len(frame.shape) != 3 or frame.shape[2] != 3:
                    raise ValueError("相機影像格式不是 BGR。")
                height, width = frame.shape[:2]
                if self.samples and (width, height) != (self.width, self.height):
                    raise ValueError("錄影期間相機解析度改變。")
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if not ok:
                    raise ValueError("原始影像 JPEG 編碼失敗。")
                filename = f"{len(self.samples):06d}.jpg"
                with (self.session / "frames" / filename).open("xb") as target:
                    target.write(jpeg.tobytes())
                relative = captured_monotonic - (self.samples[0][2] if self.samples else captured_monotonic)
                self.csv_writer.writerow([filename, seq, f"{captured_monotonic:.9f}", f"{relative:.9f}"])
                self.csv_file.flush()
                self.samples.append((filename, int(seq), float(captured_monotonic)))
                self.width, self.height = width, height
                return True
            except Exception as exc:
                self._fail("錄影寫入失敗，已保留現有影像：" + str(exc))
                return False

    def _close_csv(self):
        if self.csv_file:
            try:
                self.csv_file.close()
            finally:
                self.csv_file = self.csv_writer = None

    def _fail(self, message):
        self.state, self.error = "error", message
        self.ended = self.ended or time.monotonic()
        try:
            self._close_csv()
        except OSError:
            pass
        try:
            self._metadata("error")
        except OSError:
            pass

    def stop(self, reason="user", dropped=0):
        with self.lock:
            self.dropped = max(self.dropped, int(dropped))
            if self.state != "recording":
                return self.status()
            self.reason, self.ended = reason, time.monotonic()
            try:
                self._close_csv()
                if not self.samples:
                    self._fail("未收到可錄影的相機畫面。")
                else:
                    self.state = "processing"
                    self._metadata("processing")
                    # Keep the process alive during a normal shutdown until files are finalized.
                    self.thread = threading.Thread(target=self._finish, name="recording-finish",
                                                   daemon=False)
                    self.thread.start()
            except Exception as exc:
                self._fail("無法完成錄影，已保留現有影像：" + str(exc))
            return self.status()

    def wait(self, timeout=None):
        with self.lock:
            thread = self.thread
        if thread:
            thread.join(timeout)
            return not thread.is_alive()
        return True

    def _timing(self):
        deltas = [b[2] - a[2] for a, b in zip(self.samples, self.samples[1:])]
        final = statistics.median(deltas[-30:]) if deltas else 1 / 30
        duration = (self.samples[-1][2] - self.samples[0][2] + final) if self.samples else 0.0
        return deltas, final, duration

    def _metadata(self, state, extra=None):
        _, _, duration = self._timing()
        gaps = sum(max(0, b[1] - a[1] - 1) for a, b in zip(self.samples, self.samples[1:]))
        value = dict(
            version=1, state=state, name=self.name, filename=f"{self.name}.mp4",
            created=self.created, width=self.width, height=self.height, frames=len(self.samples),
            dropped=self.dropped, sequence_gaps=gaps, duration=round(duration, 6),
            average_fps=round(len(self.samples) / duration, 3) if duration else 0,
            wall_seconds=round(max(0, (self.ended or time.monotonic()) - self.started), 6),
            first_capture_monotonic=self.samples[0][2] if self.samples else None,
            last_capture_monotonic=self.samples[-1][2] if self.samples else None,
            timestamp_csv="timestamps.csv", source="camera_bgr", jpeg_quality=95,
            overlays=False, reason=self.reason, error=self.error,
            capture=self.capture_info,
        )
        if extra:
            value.update(extra)
        temporary = self.session / f"metadata-{uuid.uuid4().hex}.tmp"
        with temporary.open("x") as output:
            json.dump(value, output, ensure_ascii=False, indent=2)
            output.write("\n")
        temporary.replace(self.session / "metadata.json")
        return value

    def _finish(self):
        try:
            deltas, final_duration, duration = self._timing()
            concat = self.session / "frames.ffconcat"
            with concat.open("x") as output:
                output.write("ffconcat version 1.0\n")
                for sample, interval in zip(self.samples, deltas + [final_duration]):
                    # Older Jetson FFmpeg lacks per-file "option framerate".
                    # JPEG's default time base is 1/25s. Stretch by 40 before
                    # demuxing, then restore in a 1ms filter time base below.
                    output.write(f"file 'frames/{sample[0]}'\n"
                                 f"duration {interval * 40:.9f}\n")
                # Concat applies the last duration only when another frame follows.
                output.write(f"file 'frames/{self.samples[-1][0]}'\n")
            temporary = self.session / f"{self.name}.partial.mp4"
            final = self.session / f"{self.name}.mp4"
            with (self.session / "conversion.log").open("xb") as log:
                result = subprocess.run([
                    self.ffmpeg, "-hide_banner", "-loglevel", "warning", "-nostdin",
                    "-f", "concat", "-safe", "0", "-i", str(concat), "-an",
                    # ultrafast / 3 threads (2026-11-18, cv-drive pair of 975 frames, 640×480 + 1280×480,
                    # both at once beside the running camera): 49 s with veryfast / 2 → 15 s; the files grow
                    # 41 → 69 MB at the same CRF. The JPEG frames stay next to the MP4 for the dataset.
                    "-c:v", "libx264", "-preset", "ultrafast", "-crf", "18",
                    "-threads", "3", "-pix_fmt", "yuv420p",
                    "-vf", "settb=1/1000,setpts=PTS/40,pad=ceil(iw/2)*2:ceil(ih/2)*2",
                    "-vsync", "vfr", "-enc_time_base", "1:1000",
                    "-r", f"{1 / final_duration:.9f}",
                    "-video_track_timescale", "1000000", "-t", f"{duration:.9f}",
                    "-movflags", "+faststart", "-n", str(temporary),
                ], env=self.environment, stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL, stderr=log, timeout=1800)
            if result.returncode:
                raise RuntimeError("MP4 轉換失敗；原始 JPEG 與時間戳已保留。")
            probe = subprocess.run([
                self.ffprobe, "-v", "error", "-select_streams", "v:0",
                # packets, not decoded frames: one H.264 packet per frame, and counting them takes 0.2 s
                # instead of decoding the whole video (6.7 s for 975 frames at 1280×480)
                "-count_packets", "-show_entries",
                "format=duration:stream=codec_name,width,height,nb_read_packets",
                "-of", "json", str(temporary),
            ], env=self.environment, stdin=subprocess.DEVNULL, capture_output=True,
                text=True, check=True, timeout=60)
            info = json.loads(probe.stdout)
            video = info["streams"][0]
            actual_duration = float(info["format"]["duration"])
            if (video["codec_name"] != "h264" or int(video["width"]) < self.width or
                    int(video["height"]) < self.height or
                    int(video["nb_read_packets"]) < len(self.samples) or
                    not math.isfinite(actual_duration) or actual_duration <= 0 or
                    abs(actual_duration - duration) > max(.12, final_duration * 2) or
                    not temporary.is_file() or temporary.stat().st_size == 0):
                raise RuntimeError("MP4 驗證失敗；原始 JPEG 與時間戳已保留。")
            temporary.replace(final)
            with self.lock:
                self._metadata("ready", dict(video_duration=actual_duration,
                                             bytes=final.stat().st_size))
                self.latest, self.state, self.error = self.name, "idle", ""
        except Exception as exc:
            with self.lock:
                self._fail("影片處理失敗，原始影像已保留：" + str(exc))

    def _finished(self, name):
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise FileNotFoundError("找不到已完成的錄影。")
        session = self.directory / name
        metadata = session / "metadata.json"
        video = session / f"{name}.mp4"
        if (self.directory.is_symlink() or session.is_symlink() or
                not session.is_dir() or metadata.is_symlink() or video.is_symlink()):
            raise FileNotFoundError("找不到已完成的錄影。")
        try:
            value = json.loads(metadata.read_text())
            if (value["state"] != "ready" or value["name"] != name or
                    value["filename"] != video.name or not video.is_file() or
                    video.stat().st_size <= 0):
                raise ValueError()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise FileNotFoundError("找不到已完成的錄影。") from exc
        return value, video, metadata

    def list_recordings(self):
        results = []
        for session in sorted(self.directory.iterdir(), reverse=True):
            try:
                value, video, _ = self._finished(session.name)
                results.append(dict(value, bytes=video.stat().st_size))
            except (OSError, ValueError):
                continue
        return results

    def resolve_download(self, name, kind="video"):
        if kind not in ("video", "metadata"):
            raise FileNotFoundError("找不到檔案。")
        _, video, metadata = self._finished(name)
        return video if kind == "video" else metadata
