"""Two synchronized recordings: clean camera frames (dataset) and the comparison view.

Reuses yolo-preview's Recorder (frames/ + timestamps.csv + verified H.264 MP4 with the
project FFmpeg). Frames arrive here already JPEG-encoded by the camera process.
"""
import importlib.util
import math
from pathlib import Path
import shutil
import threading
import time

_source = Path(__file__).resolve().parents[1] / "yolo-preview" / "recording.py"
_spec = importlib.util.spec_from_file_location("yolo_preview_recording", _source)
_recording = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_recording)
MAX_SECONDS, RESERVE_BYTES = _recording.MAX_SECONDS, _recording.RESERVE_BYTES


class JpegRecorder(_recording.Recorder):
    def submit_jpeg(self, token, seq, captured_monotonic, jpeg, width, height):
        """Same checks as Recorder.submit, but writes the given JPEG bytes as-is."""
        with self.lock:
            if self.state != "recording" or token != self.token:
                return False
            if time.monotonic() - self.started >= MAX_SECONDS:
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
                if self.samples and (width, height) != (self.width, self.height):
                    raise ValueError("錄影期間影像尺寸改變。")
                filename = f"{len(self.samples):06d}.jpg"
                with (self.session / "frames" / filename).open("xb") as target:
                    target.write(jpeg)
                relative = captured_monotonic - (self.samples[0][2] if self.samples else captured_monotonic)
                self.csv_writer.writerow([filename, seq, f"{captured_monotonic:.9f}", f"{relative:.9f}"])
                self.csv_file.flush()
                self.samples.append((filename, int(seq), float(captured_monotonic)))
                self.width, self.height = width, height
                return True
            except Exception as exc:
                self._fail("錄影寫入失敗，已保留現有影像：" + str(exc))
                return False


class DualRecorder:
    """clean: raw camera frames, quality 95. compare: the preview (camera | mask) as shown."""
    def __init__(self, root):
        # Both live in <root>/recordings; metadata "capture.kind" tells them apart.
        self.clean, self.compare = JpegRecorder(root), JpegRecorder(root)
        self.lock = threading.Lock()
        self.pair = None
        self.dropped = 0

    def start(self, info):
        with self.lock:
            if self.pair:
                raise ValueError("已在錄影中。")
            clean = self.clean.start(dict(info, kind="clean", overlays=False))
            try:
                compare = self.compare.start(dict(info, kind="compare", overlays=True,
                                                  pair=self.clean.name))
            except Exception:
                self.clean.stop("pair_failed")
                raise
            self.pair, self.dropped = (clean, compare), 0
            return clean

    def submit(self, token, seq, captured, clean_jpeg, clean_size, compare_jpeg, compare_size):
        with self.lock:
            if not self.pair or token != self.pair[0]:
                return
            ok = self.clean.submit_jpeg(token, seq, captured, clean_jpeg, *clean_size)
            ok = self.compare.submit_jpeg(self.pair[1], seq, captured, compare_jpeg, *compare_size) and ok
            if self.clean.state != "recording" or self.compare.state != "recording":
                # Duration/disk limit or an error on either side ends both.
                self._stop("limit_or_error")

    def _stop(self, reason):
        if self.pair:
            self.pair = None
            self.clean.stop(reason, self.dropped)
            self.compare.stop(reason, self.dropped)

    def stop(self, reason="user"):
        with self.lock:
            self._stop(reason)

    def token(self):
        with self.lock:
            return self.pair[0] if self.pair else 0

    def status(self):
        with self.lock:
            c, p = self.clean.status(self.dropped), self.compare.status()
            state = ("recording" if self.pair else
                     "processing" if "processing" in (c["state"], p["state"]) else
                     "error" if "error" in (c["state"], p["state"]) else "idle")
            return dict(state=state, elapsed=c["elapsed"], frames=c["frames"], dropped=self.dropped,
                        max_seconds=MAX_SECONDS, error=c["error"] or p["error"],
                        clean=c["name"], compare=p["name"])

    def list(self):
        items = self.clean.list_recordings()
        result = []
        for item in items:
            capture = item.get("capture") or {}
            if capture.get("kind") != "clean":
                continue
            partner = next((x for x in items if (x.get("capture") or {}).get("pair") == item["name"]), None)
            result.append(dict(name=item["name"], created=item["created"], frames=item["frames"],
                               duration=item["duration"], average_fps=item["average_fps"],
                               width=item["width"], height=item["height"], clean_bytes=item["bytes"],
                               compare=partner["name"] if partner else None,
                               compare_bytes=partner["bytes"] if partner else None))
        return result

    def resolve(self, name):
        return self.clean.resolve_download(name, "video")

    def wait(self, timeout=None):
        self.clean.wait(timeout)
        self.compare.wait(timeout)
