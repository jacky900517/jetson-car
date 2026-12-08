import csv
import errno
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from recording import Recorder, RESERVE_BYTES


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        # These real executable paths let start() check availability without a converter.
        self.recorder = Recorder(self.root, ffmpeg=shutil.which("false"),
                                 ffprobe=shutil.which("false"))
        self.frame = np.zeros((48, 64, 3), np.uint8)
        self.frame[:, :32] = (16, 64, 192)

    def tearDown(self):
        if self.recorder.state == "recording":
            self.recorder.stop()
        self.recorder.wait(5)
        self.temporary.cleanup()

    def add_frames(self, token, intervals=(0, .033, .1)):
        start = time.monotonic()
        for seq, offset in enumerate(intervals, 10):
            self.assertTrue(self.recorder.submit(token, seq, start + offset, self.frame))

    def fake_conversion(self, command, **kwargs):
        if "-count_packets" not in command:
            Path(command[-1]).write_bytes(b"fake-mp4-for-unit-test")
            return subprocess.CompletedProcess(command, 0)
        duration = self.recorder._timing()[2]
        payload = dict(format=dict(duration=str(duration)), streams=[dict(
            codec_name="h264", width=64, height=48,
            nb_read_packets=str(len(self.recorder.samples)))])
        return subprocess.CompletedProcess(command, 0, stdout=json.dumps(payload))

    def finish_fake(self):
        with patch("recording.subprocess.run", side_effect=self.fake_conversion):
            self.recorder.stop(dropped=2)
            self.assertTrue(self.recorder.wait(5))
        self.assertEqual(self.recorder.status()["state"], "idle")

    def test_raw_frames_timestamps_and_finished_metadata(self):
        capture = dict(mode="crop", source_width=1280, source_height=720, crop_xywh=[280, 0, 720, 720])
        token = self.recorder.start(capture_info=capture)
        self.assertGreater(token, 0)
        self.assertLess(token, 2 ** 63)
        self.add_frames(token)
        self.assertFalse(self.recorder.submit(token, 10, time.monotonic(), self.frame))
        self.finish_fake()
        recordings = self.recorder.list_recordings()
        self.assertEqual(len(recordings), 1)
        item = recordings[0]
        self.assertEqual(item["frames"], 3)
        self.assertEqual(item["dropped"], 2)
        self.assertEqual(item["source"], "camera_bgr")
        self.assertEqual(item["capture"], capture)
        self.assertFalse(item["overlays"])
        self.assertAlmostEqual(item["duration"], .15, places=5)
        self.assertAlmostEqual(item["average_fps"], 20, places=2)
        session = self.root / "recordings" / item["name"]
        raw = cv2.imread(str(session / "frames/000000.jpg"))
        np.testing.assert_allclose(raw[20, 10], self.frame[20, 10], atol=3)
        with (session / "timestamps.csv").open() as source:
            rows = list(csv.DictReader(source))
        self.assertEqual([row["capture_sequence"] for row in rows], ["10", "11", "12"])
        self.assertAlmostEqual(float(rows[-1]["relative_seconds"]), .1)
        concat = (session / "frames.ffconcat").read_text()
        self.assertNotIn("option ", concat)
        self.assertIn("duration 2.680", concat)
        self.assertTrue(self.recorder.resolve_download(item["name"]).is_file())
        self.assertEqual(self.recorder.resolve_download(item["name"], "metadata").name,
                         "metadata.json")

    def test_processing_is_async_and_stale_tokens_cannot_write_next_session(self):
        token = self.recorder.start()
        self.add_frames(token)
        entered, release = threading.Event(), threading.Event()

        def delayed(command, **kwargs):
            entered.set()
            release.wait(3)
            return self.fake_conversion(command, **kwargs)

        with patch("recording.subprocess.run", side_effect=delayed):
            caller = threading.Thread(target=self.recorder.stop, daemon=True)
            caller.start()
            caller.join(1)
            self.assertEqual(self.recorder.state, "processing")
            self.assertTrue(entered.wait(1))
            self.assertFalse(self.recorder.thread.daemon)
            with self.assertRaises(ValueError):
                self.recorder.start()
            self.assertEqual(self.recorder.list_recordings(), [])
            self.assertFalse(self.recorder.submit(token, 99, time.monotonic(), self.frame))
            release.set()
            self.assertTrue(self.recorder.wait(5))
        next_token = self.recorder.start()
        self.assertGreater(next_token, token)
        self.assertFalse(self.recorder.submit(token, 100, time.monotonic(), self.frame))
        self.assertEqual(self.recorder.status()["frames"], 0)

    def test_converter_failure_preserves_training_images_and_is_not_downloadable(self):
        token = self.recorder.start()
        self.add_frames(token)
        self.recorder.stop()
        self.assertTrue(self.recorder.wait(5))
        self.assertEqual(self.recorder.status()["state"], "error")
        self.assertIn("已保留", self.recorder.status()["error"])
        self.assertEqual(len(list(self.recorder.session.glob("frames/*.jpg"))), 3)
        self.assertEqual(self.recorder.list_recordings(), [])
        with self.assertRaises(FileNotFoundError):
            self.recorder.resolve_download(self.recorder.name)

    def test_invalid_output_probe_never_publishes_a_saved_video(self):
        token = self.recorder.start()
        self.add_frames(token)

        def invalid(command, **kwargs):
            result = self.fake_conversion(command, **kwargs)
            if "-count_packets" in command:
                payload = json.loads(result.stdout)
                payload["streams"][0]["nb_read_packets"] = "1"
                result.stdout = json.dumps(payload)
            return result

        with patch("recording.subprocess.run", side_effect=invalid):
            self.recorder.stop()
            self.assertTrue(self.recorder.wait(5))
        self.assertEqual(self.recorder.state, "error")
        self.assertEqual(self.recorder.list_recordings(), [])

    def test_disk_and_duration_limits_stop_preserving_frames(self):
        disk = shutil.disk_usage(self.root)
        with patch("recording.shutil.disk_usage", return_value=disk._replace(free=RESERVE_BYTES - 1)):
            with self.assertRaises(ValueError):
                self.recorder.start()
        token = self.recorder.start()
        self.add_frames(token)
        with patch("recording.shutil.disk_usage", return_value=disk._replace(free=RESERVE_BYTES - 1)):
            with patch("recording.subprocess.run", side_effect=self.fake_conversion):
                self.assertFalse(self.recorder.submit(
                    token, 100, self.recorder.samples[-1][2] + .1, self.frame))
                self.assertTrue(self.recorder.wait(5))
        self.assertEqual(self.recorder.status()["reason"], "low_disk")
        token = self.recorder.start()
        self.add_frames(token)
        self.recorder.started -= 601
        with patch("recording.subprocess.run", side_effect=self.fake_conversion):
            self.assertFalse(self.recorder.submit(token, 100, time.monotonic(), self.frame))
            self.assertTrue(self.recorder.wait(5))
        self.assertEqual(self.recorder.status()["reason"], "max_duration")

    def test_path_traversal_symlinks_and_incomplete_files_are_hidden(self):
        token = self.recorder.start()
        self.add_frames(token)
        self.finish_fake()
        name = self.recorder.name
        for attack in ("../secret", name + "/../" + name, name + ".mp4", "/tmp/data", ""):
            with self.assertRaises(FileNotFoundError):
                self.recorder.resolve_download(attack)
        with self.assertRaises(FileNotFoundError):
            self.recorder.resolve_download(name, "frames")
        video = self.recorder.resolve_download(name)
        original = self.root / "outside.mp4"
        video.rename(original)
        video.symlink_to(original)
        self.assertEqual(self.recorder.list_recordings(), [])
        with self.assertRaises(FileNotFoundError):
            self.recorder.resolve_download(name)

    def test_write_failure_and_changed_shape_preserve_earlier_images(self):
        token = self.recorder.start()
        self.add_frames(token)
        later = self.recorder.samples[-1][2] + .1
        self.assertFalse(self.recorder.submit(token, 20, later, self.frame[:24]))
        self.assertEqual(self.recorder.state, "error")
        self.assertEqual(len(list(self.recorder.session.glob("frames/*.jpg"))), 3)
        self.assertEqual(self.recorder.list_recordings(), [])
        token = self.recorder.start()
        with patch("recording.cv2.imencode", side_effect=OSError("disk")):
            self.assertFalse(self.recorder.submit(token, 1, time.monotonic(), self.frame))
        self.assertEqual(self.recorder.state, "error")

    def test_real_converter_preserves_capture_timing(self):
        runtime = Path(__file__).resolve().parent.parent / "usb-cam" / ".runtime" / "usr"
        recorder = Recorder(self.root, ffmpeg=Recorder._executable(runtime, "ffmpeg"),
                            ffprobe=Recorder._executable(runtime, "ffprobe"))
        if (runtime / "lib/aarch64-linux-gnu").is_dir():
            recorder.environment["LD_LIBRARY_PATH"] = str(runtime / "lib/aarch64-linux-gnu")
        if not shutil.which(recorder.ffmpeg) or not shutil.which(recorder.ffprobe):
            self.skipTest("FFmpeg/FFprobe are not installed in this test environment")
        try:
            subprocess.run([recorder.ffmpeg, "-version"], env=recorder.environment,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                           check=True, timeout=10)
        except OSError as exc:
            if exc.errno == errno.ENOEXEC:
                self.skipTest("The bundled FFmpeg targets Jetson/Linux, not this test host")
            raise
        self.recorder = recorder
        token = self.recorder.start()
        self.add_frames(token, (0, .033, .11, .143, .26))
        self.recorder.stop()
        self.assertTrue(self.recorder.wait(30))
        self.assertEqual(self.recorder.state, "idle", self.recorder.error)
        item = self.recorder.list_recordings()[0]
        self.assertAlmostEqual(item["video_duration"], item["duration"], delta=.003)
        frames = subprocess.run([
            self.recorder.ffprobe, "-v", "error", "-select_streams", "v:0",
            "-show_entries", "frame=best_effort_timestamp_time", "-of", "json",
            str(self.recorder.resolve_download(item["name"])),
        ], capture_output=True, text=True, check=True, env=self.recorder.environment)
        pts = [float(row["best_effort_timestamp_time"])
               for row in json.loads(frames.stdout)["frames"]]
        self.assertEqual(len(pts), 5)
        np.testing.assert_allclose(pts, [0, .033, .11, .143, .26], atol=.002)


if __name__ == "__main__":
    unittest.main()
