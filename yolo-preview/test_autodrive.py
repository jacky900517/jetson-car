"""YOLO-to-UART and HTTP interlocks; all camera/serial devices are simulated."""
import importlib.util
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import autodrive
from autodrive import AutoDrive
from server import Handler, Preview


OWNER = "test-browser-owner-0123456789"


def install_frame(preview, correction=.2, **overrides):
    """Publish the immutable metrics/JPEG pair just as Preview.read does."""
    metrics = dict(captured_at=time.monotonic(), completed_at=time.monotonic(),
                   seq=41, width=1600, height=640, confidence=.25,
                   guidance=dict(state="both", control_eligible=True, confidence=80, correction=correction,
                                 direction="right", path=[[.5, .9], [.6, .6]]))
    metrics.update(overrides)
    with preview.lock:
        preview.state, preview.metrics, preview.jpeg = "running", metrics, b"jpeg-seq-41"


def ready_without_uart(vehicle):
    """Represent a received, acknowledged neutral handshake, without a device."""
    now = vehicle.clock()
    vehicle.link = "connected"
    vehicle.received = dict(state=2, flags=5)
    vehicle.last_status = vehicle.last_ack = now
    vehicle.good_since = now - 1


class PreviewFixture(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.preview = Preview(dict(confidence=.25, recording_root=temporary.name,
                                    device="/definitely-not-a-camera"))
        self.preview.focus.status = Mock(return_value={"available": False})
        self.preview.recorder.status = Mock(return_value={"state": "idle"})
        install_frame(self.preview)
        self.serial_factory = Mock(side_effect=AssertionError("Physical UART must not open"))
        self.vehicle = AutoDrive(self.preview.vision_snapshot, serial_factory=self.serial_factory)


class GuidanceAdapterTests(PreviewFixture):
    def tracked_frame(self, **changes):
        now = time.monotonic()
        install_frame(self.preview, .14, captured_at=now-.1)
        self.preview.metrics["guidance"].update(state="tracked", observed_side="left",
                                                reference_captured_at=now-.5, tracking_until=now+1.5)
        self.preview.metrics["guidance"].update(changes)

    def test_tracked_geometry_can_continue_but_cannot_start(self):
        self.tracked_frame()
        value = self.preview.vision_snapshot()
        self.assertEqual(value["state"], "tracked")
        self.assertAlmostEqual(value["correction"], 14)
        ready_without_uart(self.vehicle)
        self.assertFalse(self.vehicle.snapshot()["can_start"])
        with self.assertRaises(ValueError):
            self.vehicle.start_auto(OWNER, self.vehicle.stop_epoch)
        self.vehicle.active = True
        self.assertTrue(self.vehicle._vision_ok(value))

    def test_reference_deadline_and_focus_barrier_reject_tracked_geometry(self):
        for kind in ("expired", "future", "nan", "extended", "focus", "stale"):
            with self.subTest(kind=kind):
                self.preview.vision_valid_after = 0
                self.tracked_frame()
                g = self.preview.metrics["guidance"]
                if kind == "expired":
                    g["reference_captured_at"] -= 2
                    g["tracking_until"] -= 2
                elif kind == "future":
                    g["reference_captured_at"] += 1
                    g["tracking_until"] += 1
                elif kind == "nan":
                    g["reference_captured_at"] = float("nan")
                elif kind == "extended":
                    g["tracking_until"] += 10
                elif kind == "focus":
                    self.preview.vision_valid_after = self.preview.metrics["captured_at"]-.01
                else:
                    self.preview.metrics["captured_at"] -= .31
                value = self.preview.vision_snapshot()
                self.assertEqual(value["state"], "lost")
                self.assertIsNone(value["correction"])
                self.vehicle.active = True
                self.assertFalse(self.vehicle._vision_ok(value))

    def test_adapter_distinguishes_missing_lane_from_stale_frame(self):
        self.preview.metrics["guidance"].update(state="single", control_eligible=False,
                                                confidence=71, correction=None,
                                                reason="只剩一側車道線")
        self.preview.metrics["count"] = 1
        missing = self.preview.vision_snapshot()
        self.assertEqual(missing["failure_code"], "lane_missing")
        self.assertEqual(missing["geometry_state"], "single")
        self.assertEqual(missing["detections"], 1)
        self.assertEqual(missing["confidence"], 71)
        self.preview.metrics["captured_at"] -= .31
        stale = self.preview.vision_snapshot()
        self.assertEqual(stale["failure_code"], "frame_stale")
        self.assertNotEqual(stale["failure_reason"], missing["failure_reason"])

    def test_normalized_correction_sign_and_quality_are_not_model_threshold(self):
        for normalized in (-.25, 0., .4):
            with self.subTest(normalized=normalized):
                install_frame(self.preview, normalized)
                value = self.preview.vision_snapshot()
                self.assertEqual(value["correction"], normalized * 100)
                self.assertEqual(value["confidence"], 80)
                self.assertEqual(value["state"], "both")
                self.assertEqual(value["captured_at"], self.preview.metrics["captured_at"])
                self.assertEqual(value["seq"], 41)
                self.assertTrue(self.vehicle._vision_ok(value))
        self.preview.focus.status.assert_not_called()
        self.preview.recorder.status.assert_not_called()
        self.serial_factory.assert_not_called()

    def test_stale_single_preview_stopped_and_invalid_values_fail_closed(self):
        for kind in ("stale", "future", "single", "preview", "stopped", "nan", "outside", "bool"):
            with self.subTest(kind=kind):
                install_frame(self.preview)
                if kind == "stale":
                    self.preview.metrics["captured_at"] -= .31
                elif kind == "future":
                    self.preview.metrics["captured_at"] += 1
                elif kind in ("single", "preview"):
                    self.preview.metrics["guidance"]["state"] = kind
                elif kind == "stopped":
                    self.preview.state = "stopped"
                else:
                    self.preview.metrics["guidance"]["correction"] = {
                        "nan": float("nan"), "outside": 1.1, "bool": True}[kind]
                value = self.preview.vision_snapshot()
                self.assertNotEqual(value["state"], "both")
                self.assertIsNone(value["correction"])
                self.assertFalse(self.vehicle._vision_ok(value))

    def test_configuration_barrier_requires_new_capture_and_matching_threshold(self):
        self.preview.invalidate_guidance()
        self.assertFalse(self.vehicle._vision_ok(self.preview.vision_snapshot()))
        install_frame(self.preview)
        self.assertTrue(self.vehicle._vision_ok(self.preview.vision_snapshot()))
        self.preview.configure(.4)
        # Even a new capture from the old worker setting cannot arm.
        install_frame(self.preview)
        self.assertFalse(self.vehicle._vision_ok(self.preview.vision_snapshot()))
        install_frame(self.preview, confidence=.4)
        self.assertTrue(self.vehicle._vision_ok(self.preview.vision_snapshot()))

    def test_preview_direction_cannot_grant_control_or_replace_missing_eligibility(self):
        for eligibility in (None, False, 1, "true"):
            with self.subTest(eligibility=eligibility):
                install_frame(self.preview)
                lane = self.preview.metrics["guidance"]
                lane.update(direction="right", preview_correction=.3)
                if eligibility is None:
                    lane.pop("control_eligible")
                else:
                    lane["control_eligible"] = eligibility
                value = self.preview.vision_snapshot()
                self.assertIsNone(value["correction"])
                self.assertFalse(self.vehicle._vision_ok(value))
                self.assertFalse(self.vehicle.snapshot()["can_start"])

    def test_slow_http_status_io_does_not_hold_the_vision_lock(self):
        for name, owner in (("focus", self.preview.focus), ("recorder", self.preview.recorder)):
            with self.subTest(blocked_io=name):
                entered, release, returned = threading.Event(), threading.Event(), threading.Event()
                def blocked_status(*args, **kwargs):
                    entered.set()
                    release.wait(2)
                    return {"state": "idle"}
                with patch.object(owner, "status", side_effect=blocked_status):
                    status_thread = threading.Thread(target=self.preview.snapshot, daemon=True)
                    status_thread.start()
                    self.assertTrue(entered.wait(1))
                    def get_vision():
                        self.preview.vision_snapshot()
                        returned.set()
                    vision_thread = threading.Thread(target=get_vision, daemon=True)
                    vision_thread.start()
                    try:
                        self.assertTrue(returned.wait(.3), "UART callback blocked behind HTTP device/disk I/O")
                    finally:
                        release.set()
                        status_thread.join(2)
                        vision_thread.join(2)

    def test_startup_and_stale_stop_epochs_cannot_arm(self):
        initial = self.vehicle.snapshot()
        self.assertFalse(initial["active"])
        self.assertEqual(initial["link"], "disconnected")
        self.serial_factory.assert_not_called()
        epoch = initial["stop_epoch"]
        ready_without_uart(self.vehicle)
        self.vehicle.stop("test stop")
        self.assertGreater(self.vehicle.stop_epoch, epoch)
        with self.assertRaisesRegex(ValueError, "停止狀態"):
            self.vehicle.start_auto(OWNER, epoch)
        replacement = AutoDrive(self.preview.vision_snapshot, serial_factory=self.serial_factory)
        ready_without_uart(replacement)
        # A restarted process uses a fresh random generation, not a reset counter.
        self.assertNotEqual(replacement.stop_epoch, epoch)
        with self.assertRaisesRegex(ValueError, "停止狀態"):
            replacement.start_auto(OWNER, epoch)


class StopDiagnosticsTests(unittest.TestCase):
    def test_stop_captures_the_failing_sample_and_persists_after_recovery(self):
        failed = dict(source_mode="camera", camera_state="running", state="lost", seq=17,
                      captured_at=99.8, frame_age_ms=200, confidence=73,
                      geometry_state="none", geometry_reason="未偵測到車道線", detections=0,
                      failure_code="lane_missing", failure_reason="目前沒有車道線，已停止。",
                      correction=None)
        source = Mock(return_value=failed)
        vehicle = AutoDrive(source, clock=lambda: 100)
        vehicle.active = True
        vehicle.run_id = 3
        vehicle.commanded = dict(pwm=40, turn=12)
        vehicle.received = dict(state=2, flags=5, reason=1, reason_name="正常", pwm=30)
        vehicle.last_status, vehicle.last_ack = 99.96, 99.95
        vehicle.step()
        source.assert_called_once()  # No recovered second sample can replace the cause.
        saved = vehicle.snapshot()["last_stop"]
        self.assertEqual(saved["code"], "lane_missing")
        self.assertIn("目前沒有車道線", saved["reason"])
        self.assertEqual(saved["vision"]["seq"], 17)
        self.assertEqual(saved["commanded"], {"pwm": 40, "turn": 12})
        self.assertEqual(saved["uart"]["status_age_ms"], 40)
        self.assertEqual(saved["uart"]["ack_age_ms"], 50)
        self.assertEqual(saved["uart"]["vehicle_pwm"], 30)
        source.return_value = dict(failed, state="both", correction=0, failure_code=None)
        vehicle.vision()
        vehicle.disconnect()
        self.assertEqual(vehicle.snapshot()["last_stop"], saved)
        saved["vision"]["seq"] = -1
        self.assertEqual(vehicle.snapshot()["last_stop"]["vision"]["seq"], 17)

    def test_diagnostic_failure_and_nonfinite_values_never_block_stop_or_json(self):
        for source in (Mock(side_effect=RuntimeError("camera unavailable")),
                       Mock(return_value=dict(confidence=float("nan"), frame_age_ms=float("inf")))):
            with self.subTest(source=source):
                vehicle = AutoDrive(source)
                vehicle.active = True
                vehicle.commanded = dict(pwm=40, turn=12)
                vehicle.stop()
                self.assertFalse(vehicle.active)
                self.assertEqual(vehicle.commanded["pwm"], 0)
                json.dumps(vehicle.snapshot(), allow_nan=False)


class HTTPDriveTests(PreviewFixture):
    def setUp(self):
        super().setUp()
        self.http = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.http.daemon_threads = True
        self.http.preview, self.http.vehicle = self.preview, self.vehicle
        self.thread = threading.Thread(target=lambda: self.http.serve_forever(poll_interval=.02), daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.http.server_port}"
        self.addCleanup(self.close_http)

    def close_http(self):
        self.http.shutdown()
        self.http.server_close()
        self.thread.join(2)

    def request(self, path, body=None, headers=None):
        values = {"Content-Type": "application/json", **(headers or {})}
        req = Request(self.base + path, data=json.dumps(body).encode() if body is not None else None,
                      headers=values)
        try:
            response = urlopen(req, timeout=2)
        except HTTPError as error:
            response = error
        with response:
            data = response.read()
            if response.headers.get("Content-Type", "").startswith("application/json"):
                data = json.loads(data)
            return response.status, data, response.headers

    def test_disconnected_start_and_cross_origin_requests_never_open_uart(self):
        code, status, _ = self.request("/api/status")
        self.assertEqual(code, 200)
        self.assertFalse(status["drive"]["active"])
        epoch = status["drive"]["stop_epoch"]
        self.assertEqual(self.request("/api/drive/start", {"owner": OWNER, "stop_epoch": epoch})[0], 400)
        for headers in ({"Origin": "http://unrelated.example"}, {"Sec-Fetch-Site": "cross-site"}):
            self.assertEqual(self.request("/api/drive/connect", {}, headers)[0], 403)
        self.assertEqual(self.request("/api/drive/start", [OWNER])[0], 400)
        self.serial_factory.assert_not_called()

    def test_start_confirmation_is_private_to_response_and_run_id_is_public(self):
        ready_without_uart(self.vehicle)
        code, started, _ = self.request("/api/drive/start", {
            "owner": OWNER, "stop_epoch": self.vehicle.stop_epoch}, {"Origin": self.base})
        self.assertEqual(code, 200)
        self.assertTrue(started["drive"]["active"])
        self.assertTrue(started["drive"]["owner_confirmed"])
        self.assertEqual(started["drive"]["run_id"], 1)
        self.assertNotIn(OWNER, json.dumps(started))
        code, polled, _ = self.request("/api/status")
        self.assertEqual(code, 200)
        self.assertEqual(polled["drive"]["run_id"], 1)
        self.assertNotIn("owner_confirmed", polled["drive"])
        self.assertNotIn("owner", polled["drive"])
        self.assertNotIn(OWNER, json.dumps(polled))
        old_epoch = self.vehicle.stop_epoch
        self.assertEqual(self.request("/api/drive/stop", {})[0], 200)
        self.assertEqual(self.request("/api/drive/start", {"owner": OWNER, "stop_epoch": old_epoch})[0], 400)

    def test_active_focus_threshold_and_drive_settings_are_locked(self):
        self.vehicle.active = True
        self.preview.focus.configure = Mock(side_effect=AssertionError("Changed focus while driving"))
        self.preview.configure = Mock(side_effect=AssertionError("Changed threshold while driving"))
        for path, body in (("/api/focus", {"mode": "auto"}),
                           ("/api/settings", {"confidence": .4}),
                           ("/api/drive/settings", {"pwm": 50})):
            self.assertEqual(self.request(path, body)[0], 400)
        self.preview.focus.configure.assert_not_called()
        self.preview.configure.assert_not_called()

    def test_camera_stop_halts_before_preview_lifecycle_work(self):
        self.vehicle.active = True
        def camera_stop():
            self.assertFalse(self.vehicle.active)
            self.assertEqual(self.vehicle.commanded["pwm"], 0)
            self.preview.state = "stopped"
        self.preview.stop = Mock(side_effect=camera_stop)
        self.assertEqual(self.request("/api/stop", {})[0], 200)
        self.preview.stop.assert_called_once()

    def test_frame_metadata_is_from_the_same_published_jpeg_sequence(self):
        code, jpeg, headers = self.request("/frame.jpg")
        self.assertEqual(code, 200)
        metadata = json.loads(headers["X-Frame-Metadata"])
        self.assertEqual(jpeg, f"jpeg-seq-{metadata['seq']}".encode())
        self.assertEqual((metadata["width"], metadata["height"]), (1600, 640))
        self.assertEqual(metadata["guidance"], self.preview.metrics["guidance"])
        self.preview.state = "stopped"
        self.assertEqual(self.request("/frame.jpg")[0], 503)

    def test_rearm_is_explicit_inactive_locked_only_and_same_origin(self):
        self.vehicle.disconnect = Mock(side_effect=lambda: setattr(self.vehicle, "link", "disconnected"))
        self.vehicle.connect = Mock(side_effect=lambda: setattr(self.vehicle, "link", "probing"))
        self.vehicle.link = "connected"
        self.vehicle.received = dict(state=0, flags=5)
        for headers in ({"Origin": "http://unrelated.example"}, {"Sec-Fetch-Site": "cross-site"}):
            self.assertEqual(self.request("/api/drive/rearm", {}, headers)[0], 403)
        self.vehicle.active = True
        self.assertEqual(self.request("/api/drive/rearm", {})[0], 400)
        self.vehicle.active = False
        self.vehicle.received["state"] = 2
        self.assertEqual(self.request("/api/drive/rearm", {})[0], 400)
        self.vehicle.connect.assert_not_called()
        self.vehicle.disconnect.assert_not_called()
        self.vehicle.received["state"] = 0
        code, body, _ = self.request("/api/drive/rearm", {}, {"Origin": self.base})
        self.assertEqual(code, 200)
        self.assertFalse(body["drive"]["active"])
        self.assertEqual(body["drive"]["link"], "probing")
        self.vehicle.disconnect.assert_called_once()
        self.vehicle.connect.assert_called_once()


class FirmwareIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Compile the same firmware source and GPIO/I2C simulator used by the
        # original control suite, without importing a second server/vehicle.
        fixture_path = Path(__file__).resolve().parents[1] / "lane-preview" / "test_vehicle.py"
        spec = importlib.util.spec_from_file_location("lane_firmware_test_fixture", fixture_path)
        cls.fixture = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {"vehicle": autodrive._module}):
            spec.loader.exec_module(cls.fixture)
        cls.fixture.FirmwareTests.setUpClass.__func__(cls)

    def running_vehicle(self, pwm=40):
        car = self.fixture.Engine(self.binary)
        self.addCleanup(car.finish)
        vision = dict(source_mode="camera", camera_state="running", state="both",
                      confidence=80, correction=20, captured_at=car.time-.1,
                      seq=1, settings={"deadband": 3}, geometry_state="both",
                      geometry_reason="左右車道線有效", detections=2,
                      failure_code=None, failure_reason=None)
        def current_vision():
            value = dict(vision, frame_age_ms=(car.time-vision["captured_at"])*1000)
            if value["frame_age_ms"] > 300:
                value.update(state="lost", correction=None, failure_code="frame_stale",
                             failure_reason="影像超過 300 毫秒未更新。")
            return value
        vehicle = AutoDrive(current_vision,
                            serial_factory=lambda *args, **kwargs: car, clock=lambda: car.time)
        vehicle.configure({"pwm": pwm})
        vehicle.connect()
        def tick(ms=50, new_frame=True, captured=None, heartbeat=True):
            car.advance(ms)
            if new_frame:
                vision["seq"] += 1
                vision["captured_at"] = car.time-.1 if captured is None else captured
            if heartbeat:
                vehicle.heartbeat(OWNER)
            vehicle.step()
        for _ in range(34):
            tick()
        vehicle.start_auto(OWNER, vehicle.stop_epoch)
        for _ in range(5):
            tick()
        return car, vision, vehicle, tick

    @staticmethod
    def missing_one(vision):
        vision.update(state="lost", geometry_state="single", geometry_reason="只有一側車道線",
                      correction=None, detections=1, failure_code="lane_missing",
                      failure_reason="目前只辨識到一側車道線。")

    @staticmethod
    def recovered(vision, correction=20):
        vision.update(state="both", geometry_state="both", geometry_reason="左右車道線有效",
                      correction=correction, detections=2, failure_code=None, failure_reason=None)

    @staticmethod
    def tracked(vision, now):
        vision.update(state="tracked", geometry_state="tracked", observed_side="left",
                      reference_captured_at=now-.1, tracking_until=now+1.9,
                      geometry_reason="依目前左線更新轉向", detections=1,
                      failure_code=None, failure_reason=None)

    def test_pwm60_is_default_and_corners_do_not_reduce_it_to_breakaway_range(self):
        default = AutoDrive(lambda: {})
        self.assertEqual(default.config["pwm"], 60)
        car, vision, vehicle, tick = self.running_vehicle(pwm=60)
        vision["correction"] = 75
        for _ in range(5):
            tick()
        self.assertEqual(vehicle.commanded["pwm"], 60)
        self.assertEqual(car.state[2], 60)
        self.assertEqual(car.state[5:7], [199, 199])  # Inverted PWM: 255 - floor(60*240/255).
        self.assertEqual(abs(vehicle.commanded["turn"]), 90)

    def test_fresh_tracked_curve_continues_many_frames_and_updates_turn(self):
        car, vision, vehicle, tick = self.running_vehicle(pwm=80)
        run, epoch = vehicle.run_id, vehicle.stop_epoch
        self.tracked(vision, car.time)
        turns = []
        for i in range(10):
            vision["correction"] = 10+2*i
            tick(125)
            self.assertTrue(vehicle.active)
            self.assertEqual(vehicle.commanded["pwm"], 60)
            self.assertEqual(vehicle.snapshot()["control_mode"], "single")
            turns.append(vehicle.commanded["turn"])
        self.assertGreater(turns[-1], turns[0])
        self.assertEqual((vehicle.run_id, vehicle.stop_epoch), (run, epoch))
        self.recovered(vision)
        tick(125)
        self.assertTrue(vehicle.active)
        self.assertEqual(vehicle.snapshot()["control_mode"], "paired")
        self.assertEqual(vehicle.commanded["pwm"], 80)

    def test_tracked_deadline_and_camera_stale_still_halt_and_never_auto_resume(self):
        for failure in ("deadline", "stale", "missing", "lease", "ack", "manual"):
            with self.subTest(failure=failure):
                car, vision, vehicle, tick = self.running_vehicle(pwm=60)
                self.tracked(vision, car.time)
                tick(125)
                self.assertTrue(vehicle.active)
                if failure == "deadline":
                    for _ in range(15):
                        tick(125)
                elif failure == "stale":
                    tick(125, new_frame=False)
                    tick(125, new_frame=False)
                elif failure == "missing":
                    vision.update(state="lost", geometry_state="none", correction=None,
                                  failure_code="lane_missing", detections=0)
                    tick(125)
                elif failure == "lease":
                    vehicle.lease_until = car.time
                    tick(50, heartbeat=False)
                elif failure == "ack":
                    vehicle.last_ack = car.time-.4
                    car.exchange("BLOCK 1")
                    car.buffer.clear()
                    with self.assertRaises(IOError) as caught:
                        tick(50)
                    vehicle.stop(str(caught.exception))
                else:
                    vehicle.stop()
                self.assertFalse(vehicle.active)
                self.assertEqual(car.state[2], 0)
                self.recovered(vision)
                # Firmware cannot resume without a fresh handshake and start.
                if failure != "ack":
                    tick(125)
                self.assertFalse(vehicle.active)

    def test_rearm_renews_session_but_requires_new_explicit_start(self):
        car, vision, vehicle, tick = self.running_vehicle()
        with self.assertRaises(ValueError):
            vehicle.rearm()
        vehicle.stop()
        tick()
        self.assertEqual(vehicle.received["state"], 0)
        old_epoch, old_session, saved = vehicle.stop_epoch, vehicle.session, vehicle.snapshot()["last_stop"]
        vehicle.rearm()
        self.assertNotEqual(vehicle.session, old_session)
        self.assertGreater(vehicle.stop_epoch, old_epoch)
        self.assertFalse(vehicle.active)
        for _ in range(34):
            tick()
            self.assertEqual(car.state[2], 0)
        self.assertTrue(vehicle.snapshot()["can_start"])
        self.assertEqual(vehicle.snapshot()["last_stop"], saved)
        with self.assertRaises(ValueError):
            vehicle.start_auto(OWNER, old_epoch)
        self.assertEqual(car.state[2], 0)
        vehicle.start_auto(OWNER, vehicle.stop_epoch)
        for _ in range(3):
            tick()
        self.assertGreater(car.state[2], 0)

    def test_single_frame_wait_neutralizes_immediately_and_recovers_same_run(self):
        car, vision, vehicle, tick = self.running_vehicle()
        run, epoch, seq = vehicle.run_id, vehicle.stop_epoch, vehicle.seq
        self.missing_one(vision)
        tick(10)  # Less than the normal 50 ms send interval.
        self.assertTrue(vehicle.snapshot()["vision_waiting"])
        self.assertTrue(vehicle.active)
        self.assertGreater(vehicle.seq, seq)
        self.assertEqual(vehicle.commanded, {"pwm": 0, "turn": 0})
        self.assertGreater(car.state[2], 0, "Neutral M is ramped deceleration, not an instant motor cut")
        before = car.state[2]
        tick(20, new_frame=False)
        self.assertLess(car.state[2], before)
        self.assertEqual(car.state[3], 0)
        self.recovered(vision, correction=25)
        tick(125)
        self.assertTrue(vehicle.active)
        self.assertFalse(vehicle.snapshot()["vision_waiting"])
        self.assertEqual((vehicle.run_id, vehicle.stop_epoch), (run, epoch))
        self.assertGreater(vehicle.commanded["pwm"], 0)
        self.assertEqual(vehicle.filtered_derivative, 0)

    def test_second_missing_frame_halts_and_cannot_resume(self):
        car, vision, vehicle, tick = self.running_vehicle()
        self.missing_one(vision)
        tick(125)
        self.assertTrue(vehicle.active)
        tick(125)
        self.assertFalse(vehicle.active)
        self.assertEqual(car.state[:3], [0, 3, 0])
        self.assertEqual(vehicle.last_stop["code"], "lane_missing")
        self.recovered(vision)
        tick()
        self.assertFalse(vehicle.active)

    def test_eight_fps_single_miss_recovers_before_400_ms_capture_deadline(self):
        car, vision, vehicle, tick = self.running_vehicle()
        last_good = vehicle._last_good_vision["captured_at"]
        self.missing_one(vision)
        tick(125)
        self.assertTrue(vehicle.snapshot()["vision_waiting"])
        self.recovered(vision)
        tick(125)
        self.assertAlmostEqual(car.time-last_good, .350)
        self.assertTrue(vehicle.active)
        self.assertFalse(vehicle.snapshot()["vision_waiting"])

    def test_valid_recovery_exactly_at_deadline_is_rejected(self):
        car, vision, vehicle, tick = self.running_vehicle()
        self.missing_one(vision)
        tick(125)
        deadline = vehicle._vision_wait["deadline"]
        self.recovered(vision)
        vision["seq"] += 1
        vision["captured_at"] += .1
        # Exercise the exact inclusive cutoff without float clock increments.
        vehicle.step(now=deadline)
        self.assertFalse(vehicle.active)
        self.assertEqual(vehicle.last_stop["code"], "vision_wait_timeout")
        self.assertEqual(car.state[2], 0)

    def test_repeated_bad_sequence_and_polling_do_not_extend_capture_deadline(self):
        car, vision, vehicle, tick = self.running_vehicle()
        deadline = vehicle._last_good_vision["captured_at"] + .400
        self.missing_one(vision)
        tick(125)
        initial = vehicle.snapshot()["vision_wait_deadline_ms"]
        for _ in range(10):
            vehicle.snapshot()
        self.assertEqual(vehicle.snapshot()["vision_wait_deadline_ms"], initial)
        while car.time < deadline-.025:
            tick(25, new_frame=False)
            self.assertEqual(vehicle._vision_wait["deadline"], deadline)
        # A genuinely good frame arriving at/after the deadline cannot revive the run.
        self.recovered(vision)
        tick(30)
        self.assertFalse(vehicle.active)
        self.assertEqual(vehicle.last_stop["code"], "vision_wait_timeout")
        self.assertEqual(car.state[2], 0)

    def test_stale_frame_halts_even_before_the_wait_deadline(self):
        car, vision, vehicle, tick = self.running_vehicle()
        good_capture = vehicle._last_good_vision["captured_at"]
        self.missing_one(vision)
        tick(10, captured=good_capture+.01)
        while car.time-good_capture < .32:
            tick(20, new_frame=False)
        self.assertFalse(vehicle.active)
        self.assertEqual(vehicle.last_stop["code"], "frame_stale")
        self.assertGreater(vehicle.last_stop["vision"]["frame_age_ms"], 300)
        self.assertLess(car.time-good_capture, .400)

    def test_invalid_recovery_or_non_single_failure_halts_immediately(self):
        for failure in ("jump", "replayed", "camera", "settings", "none"):
            with self.subTest(failure=failure):
                car, vision, vehicle, tick = self.running_vehicle()
                self.missing_one(vision)
                tick(50)
                if failure == "jump":
                    self.recovered(vision, correction=33)
                elif failure == "replayed":
                    self.recovered(vision)
                elif failure == "camera":
                    vision.update(camera_state="error", failure_code="camera_unavailable")
                elif failure == "settings":
                    vision["failure_code"] = "settings_changed"
                else:
                    vision.update(geometry_state="none", detections=0)
                tick(50, new_frame=failure != "replayed")
                self.assertFalse(vehicle.active)
                self.assertFalse(vehicle.snapshot()["vision_waiting"])
                self.assertEqual(car.state[2], 0)

    def test_wait_does_not_bypass_lease_uart_fault_or_manual_stop(self):
        for failure in ("lease", "ack", "hardware", "stop"):
            with self.subTest(failure=failure):
                car, vision, vehicle, tick = self.running_vehicle()
                self.missing_one(vision)
                tick(10)
                if failure == "lease":
                    vehicle.lease_until = car.time
                    tick(20, new_frame=False, heartbeat=False)
                elif failure == "ack":
                    car.exchange("BLOCK 1")
                    car.buffer.clear()
                    vehicle.last_ack = car.time-.31
                    with self.assertRaises(IOError) as caught:
                        tick(20, new_frame=False)
                    vehicle.stop(str(caught.exception))  # Same handler as Vehicle._run.
                elif failure == "hardware":
                    car.exchange("FAULT")
                    self.assertEqual(car.state[2], 0)
                    # Firmware publishes status on its regular 100 ms cadence.
                    tick(110, new_frame=False)
                else:
                    vehicle.stop()
                self.assertFalse(vehicle.active)
                self.assertFalse(vehicle.snapshot()["vision_waiting"])
                self.assertEqual(car.state[2], 0)

    def test_high_pwm_and_repeated_alternation_do_not_get_wait_credit(self):
        car, vision, vehicle, tick = self.running_vehicle(pwm=50)
        self.missing_one(vision)
        tick(50)
        self.assertFalse(vehicle.active)
        self.assertIn("PWM 大於 40", vehicle.last_stop["reason"])
        car, vision, vehicle, tick = self.running_vehicle()
        self.missing_one(vision)
        tick(50)
        self.recovered(vision)
        tick(50)
        self.assertTrue(vehicle.active)
        for _ in range(10):
            vehicle.snapshot()
        self.assertFalse(vehicle._wait_credit)
        self.missing_one(vision)
        tick(50)
        self.assertFalse(vehicle.active)
        self.assertIn("0.6 秒", vehicle.last_stop["reason"])

    def test_new_valid_frames_for_point_six_seconds_restore_wait_credit(self):
        car, vision, vehicle, tick = self.running_vehicle()
        self.missing_one(vision)
        tick(50)
        self.recovered(vision)
        tick(50)
        for _ in range(5):
            tick(125)
        self.assertTrue(vehicle._wait_credit)
        self.missing_one(vision)
        tick(50)
        self.assertTrue(vehicle.active)
        self.assertTrue(vehicle.snapshot()["vision_waiting"])

    def test_real_wrapper_neutral_handshake_motion_loss_and_no_auto_resume(self):
        car = self.fixture.Engine(self.binary)
        self.addCleanup(car.finish)
        vision = dict(source_mode="camera", camera_state="running", state="both",
                      frame_age_ms=10, confidence=80, correction=20, captured_at=car.time,
                      seq=1, settings={"deadband": 3})
        vehicle = AutoDrive(lambda: dict(vision), serial_factory=lambda *args, **kwargs: car,
                            clock=lambda: car.time)
        vehicle.connect()
        def tick():
            car.advance(50)
            vision["seq"] += 1
            vision["captured_at"] = car.time
            vehicle.step()
        for _ in range(34):
            tick()
        self.assertTrue(vehicle.snapshot()["can_start"])
        self.assertEqual(car.state[2], 0)
        vehicle.start_auto(OWNER, vehicle.stop_epoch)
        for _ in range(5):
            tick()
        self.assertGreater(car.state[2], 0)
        self.assertGreater(car.state[3], 0)
        vision["correction"] = -20
        for _ in range(4):
            tick()
        self.assertLess(car.state[3], 0)
        old_epoch = vehicle.stop_epoch
        vision["state"] = "lost"
        tick()
        self.assertFalse(vehicle.active)
        self.assertEqual(car.state[:3], [0, 3, 0])
        self.assertGreater(vehicle.stop_epoch, old_epoch)
        vision["state"] = "both"
        for _ in range(15):
            tick()
        self.assertFalse(vehicle.snapshot()["can_start"])
        with self.assertRaises(ValueError):
            vehicle.start_auto(OWNER, old_epoch)


if __name__ == "__main__":
    unittest.main()
