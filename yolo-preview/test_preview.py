import json
import hashlib
from pathlib import Path
import queue
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from http.server import ThreadingHTTPServer

import numpy as np

from inference import prepare, decode
from server import Preview, Handler, Camera, view_frame, trained_model_info


class SegmentationTests(unittest.TestCase):
    def test_wide_crop_keeps_both_edges_and_model_letterboxes(self):
        frame = np.zeros((1080, 1920, 3), np.uint8)
        frame[:, :120] = [10, 20, 30]
        frame[:, -120:] = [40, 50, 60]
        wide, geometry = view_frame(frame)
        self.assertEqual(wide.shape, (640, 1600, 3))
        self.assertEqual(geometry["crop_xywh"], [0, 156, 1920, 768])
        np.testing.assert_array_equal(wide[:, :100], np.broadcast_to([10, 20, 30], (640, 100, 3)))
        np.testing.assert_array_equal(wide[:, -100:], np.broadcast_to([40, 50, 60], (640, 100, 3)))
        tensor, transform = prepare(wide)
        self.assertEqual(transform, (.4, 0, 192, 640, 256))
        pred = np.zeros((1, 1, 7), np.float32)
        pred[0, 0] = [600, 192, 640, 448, .9, 0, 1]
        mask, detections = decode(pred, np.ones((1, 1, 160, 160), np.float32), wide.shape, transform)
        self.assertEqual(detections[0]["box"], [1500, 0, 1600, 640])
        self.assertTrue(mask[:, 1500:].all())
        self.assertFalse(mask[:, :1500].any())

    def test_square_crop_preserves_center_and_excludes_sides(self):
        frame = np.zeros((720, 1280, 3), np.uint8)
        frame[:, :280] = 255
        frame[:, 1000:] = 255
        frame[180:540, 460:820] = [10, 20, 30]
        square, geometry = view_frame(frame, width=640, height=640)
        self.assertEqual(square.shape, (640, 640, 3))
        self.assertEqual(geometry["crop_xywh"], [280, 0, 720, 720])
        self.assertEqual(geometry["source_width"], 1280)
        self.assertTrue(np.all(square[:100] == 0))
        np.testing.assert_array_equal(square[160:480, 160:480], np.broadcast_to([10, 20, 30], (320, 320, 3)))
        portrait, crop = view_frame(np.zeros((800, 400, 3), np.uint8), width=640, height=640)
        self.assertEqual(portrait.shape, (640, 640, 3))
        self.assertEqual(crop["crop_xywh"], [0, 200, 400, 400])

    def test_square_letterbox_preserves_full_view(self):
        square, geometry = view_frame(np.zeros((720, 1280, 3), np.uint8), "letterbox", width=640, height=640)
        self.assertEqual(geometry["content_xywh"], [0, 140, 640, 360])
        self.assertTrue(np.all(square[:140] == 114))
        self.assertTrue(np.all(square[140:500] == 0))

    def test_only_matching_trained_engine_manifest_is_accepted(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "best.engine"
            path.write_bytes(b"engine fixture")
            info = dict(model="YOLO26n-seg lane v1", engine_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
            path.with_suffix(".build.json").write_text(json.dumps(info))
            self.assertEqual(trained_model_info(path), info)
            path.write_bytes(b"different engine")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                trained_model_info(path)
            info["model"] = "YOLOE26s"
            path.with_suffix(".build.json").write_text(json.dumps(info))
            with self.assertRaisesRegex(ValueError, "自訓練"):
                trained_model_info(path)

    def test_rgb_letterbox_and_normalization(self):
        frame = np.zeros((480, 640, 3), np.uint8)
        frame[:] = [10, 20, 30]
        tensor, transform = prepare(frame)
        self.assertEqual(tensor.shape, (1, 3, 640, 640))
        self.assertEqual(transform, (1, 0, 80, 640, 480))
        np.testing.assert_allclose(tensor[0, :, 0, 0], 114 / 255)
        np.testing.assert_allclose(tensor[0, :, 100, 100], np.array([30, 20, 10]) / 255)

    def test_mask_coordinates_remove_padding(self):
        proto = np.ones((1, 2, 160, 160), np.float32)
        pred = np.array([[[100, 180, 200, 280, .8, 0, 1, 0]]], np.float32)
        mask, items = decode(pred, proto, (480, 640, 3), (1, 0, 80, 640, 480))
        self.assertEqual(items[0]["box"], [100, 100, 200, 200])
        self.assertTrue(mask[150, 150])
        self.assertFalse(mask[50, 150])
        self.assertFalse(mask[250, 150])
        self.assertFalse(mask[150, 250])

    def test_empty_low_confidence_wrong_class_and_nan_are_not_drawn(self):
        proto = np.ones((1, 2, 160, 160), np.float32)
        pred = np.array([[
            [0, 0, 640, 640, .1, 0, 1, 0],
            [0, 0, 640, 640, .9, 1, 1, 0],
            [0, 0, 640, 640, float("nan"), 0, 1, 0],
        ]], np.float32)
        mask, items = decode(pred, proto, (480, 640, 3), (1, 0, 80, 640, 480))
        self.assertFalse(mask.any())
        self.assertEqual(items, [])
        with self.assertRaises(ValueError):
            decode(np.zeros((1, 37, 8400)), proto, (480, 640), (1, 0, 80, 640, 480))

    def test_no_upside_down_mask_for_portrait(self):
        frame = np.zeros((800, 400, 3), np.uint8)
        _, transform = prepare(frame)
        self.assertEqual(transform, (.8, 160, 0, 320, 640))
        pred = np.array([[[200, 80, 280, 240, .8, 0, 1, 0]]], np.float32)
        mask, items = decode(pred, np.ones((1, 2, 160, 160), np.float32), frame.shape, transform)
        np.testing.assert_allclose(items[0]["box"], [50, 100, 150, 300])
        self.assertTrue(mask[200, 100])
        self.assertFalse(mask[600, 100])


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.preview = Preview({"confidence": .25, "recording_root": self.directory.name})

    def test_stale_stopped_and_error_never_return_old_image(self):
        self.preview.state = "running"
        self.preview.jpeg = b"old"
        self.preview.metrics = {"captured_at": time.monotonic() - 3, "count": 3}
        status, jpeg = self.preview.snapshot()
        self.assertEqual(status["state"], "stale")
        self.assertEqual(status["metrics"], {})
        self.assertIsNone(jpeg)
        for state in ("stopped", "error", "starting"):
            self.preview.state = state
            self.assertIsNone(self.preview.snapshot()[1])

    def test_bad_confidence_rejected(self):
        for value in (True, None, "0.2", float("nan"), float("inf"), 0, 1):
            with self.assertRaises(ValueError):
                self.preview.configure(value)
        self.preview.configure(.4)
        self.assertEqual(self.preview.snapshot()[0]["confidence"], .4)

    def test_recording_requires_fresh_camera(self):
        with self.assertRaises(ValueError):
            self.preview.start_recording()
        self.preview.state = "running"
        self.preview.metrics = {"captured_at": time.monotonic() - 3}
        with self.assertRaises(ValueError):
            self.preview.start_recording()
        self.assertEqual(self.preview.recorder.status()["state"], "idle")

    def test_camera_and_recording_share_view_frames_and_count_overflow(self):
        class Capture:
            def __init__(self):
                self.calls, self.released = 0, False
            def read(self):
                self.calls += 1
                return (True, np.full((720, 1280, 3), self.calls, np.uint8)) if self.calls <= 3 else (False, None)
            def release(self):
                self.released = True
        camera = Camera.__new__(Camera)
        camera.stop, camera.lock = threading.Event(), threading.Lock()
        camera.frame, camera.error, camera.sequence = None, "", 0
        camera.frame_mode = "crop"
        camera.capture_mode = {"fourcc": "MJPG", "driver_fps": 30}
        camera.recording_queue = queue.Queue(1)
        camera.record_token = self.preview.ctx.Value("q", 42)
        camera.offered, camera.dropped = self.preview.ctx.Value("q", 0), self.preview.ctx.Value("q", 0)
        camera.cap = Capture()
        camera.read()
        token, seq, captured, frame = camera.recording_queue.get_nowait()
        self.assertEqual((token, seq), (42, 1))
        self.assertEqual(frame.shape, (640, 1600, 3))
        self.assertTrue(np.all(frame == 1))
        self.assertEqual(camera.frame[2].shape, frame.shape)
        self.assertEqual(camera.frame[3]["crop_xywh"], [0, 104, 1280, 512])
        self.assertEqual(camera.offered.value, 1)
        self.assertEqual(camera.dropped.value, 2)
        self.assertTrue(camera.cap.released)

    def test_watchdog_stops_recording_without_new_frames_or_model_results(self):
        recorder = self.preview.recorder = Mock()
        recorder.status.return_value = {"state": "recording", "elapsed": 5, "token": 0}
        self.preview.last_record_received = time.monotonic() - 4
        self.preview.recording_health(self.preview.generation)
        recorder.stop.assert_called_once_with(reason="camera_stale", dropped=0)
        recorder.reset_mock()
        recorder.status.return_value = {"state": "recording", "elapsed": 601, "token": 0}
        self.preview.last_record_received = time.monotonic()
        self.preview.recording_health(self.preview.generation)
        recorder.stop.assert_called_once_with(reason="max_duration", dropped=0)
        recorder.reset_mock()
        self.preview.recording_health(self.preview.generation - 1)
        recorder.stop.assert_not_called()
        self.preview.active_record_token = 1
        self.preview.recording_health(self.preview.generation)
        recorder.stop.assert_not_called()

    def test_http_preview_only_and_cross_origin_settings_blocked(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        server.preview = self.preview
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f"http://127.0.0.1:{server.server_port}"
        try:
            with urlopen(base + "/api/status") as response:
                self.assertEqual(json.load(response)["state"], "stopped")
            for path in ("/api/drive/start", "/api/drive/connect"):
                with self.assertRaises(HTTPError) as caught:
                    urlopen(Request(base + path, data=b"{}", method="POST"))
                self.assertEqual(caught.exception.code, 404)
            with self.assertRaises(HTTPError) as caught:
                urlopen(Request(base + "/api/record/start", data=b"{}", method="POST"))
            self.assertEqual(caught.exception.code, 400)
            for path in ("/recordings/not-ready.mp4", "/recordings/../../AGENTS.md",
                         "/recordings/%2e%2e%2fAGENTS.md"):
                with self.assertRaises(HTTPError) as caught:
                    urlopen(base + path)
                self.assertEqual(caught.exception.code, 404)
            with urlopen(base + "/api/recordings") as response:
                self.assertEqual(json.load(response), {"recordings": []})
            request = Request(base + "/api/settings", data=b'{"confidence":0.1}',
                              headers={"Origin": "https://elsewhere.invalid"}, method="POST")
            with self.assertRaises(HTTPError) as caught:
                urlopen(request)
            self.assertEqual(caught.exception.code, 403)
            self.assertEqual(self.preview.options["confidence"], .25)
        finally:
            server.shutdown()
            server.server_close()
            thread.join()


if __name__ == "__main__":
    unittest.main()
