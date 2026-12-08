import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import cv2
import numpy as np

from server import Benchmark, Handler, STAGES, ThreadingHTTPServer, summarize, video_timing, videos_in
from backends import TensorRTBackend


class FakeBackend:
    def __init__(self):
        self.calls, self.closed = 0, False

    def predict(self, tensor):
        self.calls += 1
        time.sleep(.01)
        return np.zeros((1, 1, 38), np.float32), np.zeros((1, 32, 160, 160), np.float32), 10.0

    def close(self):
        self.closed = True


class BenchmarkTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        path = self.root / "clip.avi"
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 20, (64, 48))
        self.assertTrue(writer.isOpened())
        for i in range(12):
            writer.write(np.full((48, 64, 3), i * 15, dtype=np.uint8))
        writer.release()
        checkpoint = self.root / "fake.pt"
        checkpoint.write_bytes(b"test fixture only")
        self.backend = FakeBackend()
        self.app = Benchmark(videos_in(self.root), {"pt": checkpoint}, self.root / "reports",
                             {"cpu": "test"}, {"device": "test"},
                             factory=lambda *args: self.backend, warmup=2)
        self.settings = dict(video=next(iter(self.app.videos)), backend="cpu", mode="benchmark", confidence=.25)

    def tearDown(self):
        self.app.stop()
        if self.app.thread:
            self.app.thread.join(5)
        self.temp.cleanup()

    def wait_frames(self, n):
        deadline = time.monotonic() + 5
        while self.app.status()["summary"]["frames"] < n and time.monotonic() < deadline:
            time.sleep(.005)
        self.assertGreaterEqual(self.app.status()["summary"]["frames"], n)

    def test_every_frame_warmup_excluded_report_and_decoder_failure(self):
        self.app.start(self.settings)
        self.app.thread.join(5)
        s = self.app.status()
        self.assertEqual(s["state"], "completed", s)
        self.assertEqual(s["summary"]["frames"], 12)
        self.assertEqual(self.backend.calls, 14)
        self.assertEqual(s["summary"]["inference_fps"], 100)
        self.assertTrue(self.backend.closed)
        report = json.loads((self.app.report_dir / (s["report"] + ".json")).read_text())
        self.assertEqual([r["frame"] for r in report["samples"]], list(range(1, 13)))
        self.assertEqual(len(report["model_sha256"]), 64)
        # An early decode failure must not become a successful complete run.
        self.app.videos[self.settings["video"]]["frames"] = 20
        self.app.start(self.settings)
        self.app.thread.join(5)
        self.assertEqual(self.app.status()["state"], "error")

    def test_pause_resume_and_single_worker(self):
        self.app.start(self.settings)
        with self.assertRaises(RuntimeError):
            self.app.start(self.settings)
        self.wait_frames(2)
        self.app.pause()
        time.sleep(.06)  # permit the already in-flight frame to finish
        count = self.app.status()["summary"]["frames"]
        time.sleep(.06)
        self.assertEqual(self.app.status()["summary"]["frames"], count)
        self.assertEqual(self.app.status()["state"], "paused")
        self.app.resume()
        self.app.thread.join(5)
        self.assertEqual(self.app.status()["summary"]["frames"], 12)

    def test_stop_partial_and_bad_settings(self):
        for extra in ({"confidence": float("nan")}, {"confidence": True}, {"video": "/etc/passwd"}, {"backend": "bad"}):
            with self.assertRaises(ValueError):
                self.app.start({**self.settings, **extra})
        self.app.start(self.settings)
        self.wait_frames(1)
        self.app.stop()
        self.app.thread.join(5)
        self.assertEqual(self.app.status()["state"], "stopped")
        self.assertLess(self.app.status()["summary"]["frames"], 12)

    def test_latency_statistics_are_ratio_of_totals(self):
        rows = [{key: float(v * (2 if key == "pipeline_ms" else 1)) for key in STAGES} for v in (10, 20, 30)]
        result = summarize(rows)
        self.assertEqual(result["inference_fps"], 50)
        self.assertEqual(result["pipeline_fps"], 25)
        self.assertEqual(result["stages"]["inference_ms"]["p95"], 29)
        self.assertIsNone(summarize([])["inference_fps"])

    def test_reject_mismatched_engine_build_before_loading_cuda(self):
        engine = self.root / "model.engine"
        engine.write_bytes(b"new engine")
        engine.with_suffix(".build.json").write_text(json.dumps({"engine_sha256": "old", "precision": "FP16"}))
        with patch("backends.shared.Engine") as loader:
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                TensorRTBackend(engine)
            loader.assert_not_called()

    def test_vfr_timing_uses_container_duration_with_probe_fallback(self):
        output = json.dumps({"streams": [{"avg_frame_rate": "90/10", "duration": "23.534"}]})
        with patch("server.subprocess.check_output", return_value=output):
            self.assertEqual(video_timing("clip.mp4", 8.33, 214), (9.0, 23.534))
        with patch("server.subprocess.check_output", side_effect=FileNotFoundError):
            self.assertEqual(video_timing("clip.mp4", 8, 200), (8, 25))

    def test_http_rejects_cross_origin_and_stale_frames(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        server.app = self.app
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f"http://127.0.0.1:{server.server_port}"
        try:
            request = Request(base + "/api/start", data=json.dumps(self.settings).encode(),
                              headers={"Content-Type": "application/json", "Origin": "https://example.org"})
            with self.assertRaises(HTTPError) as error:
                urlopen(request)
            self.assertEqual(error.exception.code, 403)
            with self.assertRaises(HTTPError) as error:
                urlopen(base + "/api/frame?run=old")
            self.assertEqual(error.exception.code, 409)
            with self.assertRaises(HTTPError) as error:
                urlopen(base + "/api/reports/../../server.py")
            self.assertEqual(error.exception.code, 404)
        finally:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    unittest.main()
