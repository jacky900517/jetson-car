"""Operator-latched mode against the actual firmware simulator, never hardware."""
import json
import unittest

from development_drive import DevelopmentDrive
import test_autodrive as fixtures
import test_lane_tracking as tracking_fixtures
from lane_tracking import LaneTracking


class DevelopmentDriveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixtures.FirmwareIntegrationTests.setUpClass.__func__(cls)

    def ready_vehicle(self):
        car = self.fixture.Engine(self.binary)
        self.addCleanup(car.finish)
        vision = dict(camera_state="stopped", state="lost", geometry_state="none",
                      correction=None, preview_correction=None, confidence=0,
                      seq=0, captured_at=car.time, settings={"deadband": 3})
        def source():
            return dict(vision, frame_age_ms=(car.time-vision["captured_at"])*1000)
        vehicle = DevelopmentDrive(source, serial_factory=lambda *a, **k: car, clock=lambda: car.time)
        vehicle.configure({"pwm": 80})
        vehicle.connect()
        def tick(ms=50, fresh=True):
            car.advance(ms)
            if fresh:
                vision.update(seq=vision["seq"]+1, captured_at=car.time-.05)
            vehicle.step()
        for _ in range(34):
            tick()
        return car, vision, vehicle, tick

    def test_ready_uart_starts_without_camera_lane_or_confirmation_delay(self):
        car, vision, vehicle, tick = self.ready_vehicle()
        vehicle.good_since = None
        self.assertTrue(vehicle.snapshot()["can_start"])
        self.assertFalse(vehicle.active)
        self.assertEqual(car.state[2], 0)
        vehicle.start_auto(fixtures.OWNER, vehicle.stop_epoch)
        for _ in range(120):  # Six seconds without browser heartbeats or images.
            tick(fresh=False)
        self.assertTrue(vehicle.active)
        self.assertEqual(vehicle.commanded, dict(pwm=80, turn=0))
        self.assertEqual(car.state[2], 80)
        self.assertEqual(vehicle.snapshot()["control_mode"], "centred")
        self.assertFalse(vehicle.snapshot()["requires_browser_heartbeat"])
        json.dumps(vehicle.snapshot(), allow_nan=False)

    def test_low_quality_preview_updates_turn_and_missing_or_stale_vision_holds_it(self):
        car, vision, vehicle, tick = self.ready_vehicle()
        vehicle.start_auto(fixtures.OWNER, vehicle.stop_epoch)
        vision.update(camera_state="running", geometry_state="preview", confidence=58,
                      preview_correction=30, control_eligible=False)
        for _ in range(8):
            tick()
        held = dict(vehicle.commanded)
        self.assertGreater(held["turn"], 0)
        for failure in ("stale", "single", "none", "camera", "nan"):
            with self.subTest(failure=failure):
                vision.update(camera_state="running", preview_correction=30)
                if failure == "single":
                    vision.update(geometry_state="single", preview_correction=None)
                elif failure == "none":
                    vision.update(geometry_state="none", preview_correction=None)
                elif failure == "camera":
                    vision["camera_state"] = "error"
                elif failure == "nan":
                    vision["preview_correction"] = float("nan")
                for _ in range(120):
                    tick(fresh=failure != "stale")
                self.assertTrue(vehicle.active)
                self.assertEqual(vehicle.commanded, held)
                self.assertEqual(car.state[2], 80)
                self.assertEqual(vehicle.snapshot()["control_mode"], "hold")
        vision.update(camera_state="running", geometry_state="preview", preview_correction=-30)
        tick(100)
        self.assertLess(vehicle.commanded["turn"], 0)
        self.assertEqual(vehicle.filtered_derivative, 0)

    def test_current_single_line_updates_steering_beyond_old_two_second_limit(self):
        car, vision, vehicle, tick = self.ready_vehicle()
        vehicle.start_auto(fixtures.OWNER, vehicle.stop_epoch)
        vision.update(camera_state="running", geometry_state="tracked", confidence=40,
                      tracking_until=None, preview_correction=10)
        turns = []
        for i in range(60):
            vision["preview_correction"] = 10+i*.4
            tick(100)
            turns.append(vehicle.commanded["turn"])
        self.assertTrue(vehicle.active)
        self.assertGreater(turns[-1], turns[0]+20)
        self.assertEqual(vehicle.commanded["pwm"], 80)
        self.assertEqual(vehicle.snapshot()["control_mode"], "single")

    def test_explicit_stop_is_immediate_and_rearm_does_not_restart(self):
        car, vision, vehicle, tick = self.ready_vehicle()
        epoch = vehicle.stop_epoch
        vehicle.start_auto(fixtures.OWNER, epoch)
        for _ in range(8):
            tick()
        vehicle.stop()
        self.assertEqual(car.state[2], 0)
        self.assertFalse(vehicle.active)
        for _ in range(10):
            tick()
        vehicle.rearm()
        for _ in range(34):
            tick()
        self.assertTrue(vehicle.snapshot()["can_start"])
        self.assertEqual(car.state[2], 0)
        with self.assertRaisesRegex(ValueError, "停止狀態"):
            vehicle.start_auto(fixtures.OWNER, epoch)
        self.assertFalse(vehicle.active)

    def test_uart_ack_loss_and_hardware_fault_still_stop(self):
        for failure in ("ack", "hardware"):
            with self.subTest(failure=failure):
                car, vision, vehicle, tick = self.ready_vehicle()
                vehicle.start_auto(fixtures.OWNER, vehicle.stop_epoch)
                for _ in range(8):
                    tick()
                if failure == "ack":
                    car.exchange("BLOCK 1")
                    car.buffer.clear()
                    vehicle.last_ack = car.time-.31
                    with self.assertRaises(IOError) as caught:
                        tick(20, fresh=False)
                    vehicle.stop(str(caught.exception))  # Same exception path as _run.
                else:
                    car.exchange("FAULT")
                    tick(110, fresh=False)
                self.assertFalse(vehicle.active)
                self.assertEqual(car.state[2], 0)
                self.assertEqual(vehicle.snapshot()["control_mode"], "stopped")


class DevelopmentHTTPTests(unittest.TestCase):
    def setUp(self):
        fixtures.PreviewFixture.setUp(self)
        self.vehicle = DevelopmentDrive(self.preview.vision_snapshot, serial_factory=self.serial_factory)
        self.http = fixtures.ThreadingHTTPServer(("127.0.0.1", 0), fixtures.Handler)
        self.http.daemon_threads = True
        self.http.preview, self.http.vehicle = self.preview, self.vehicle
        self.thread = fixtures.threading.Thread(target=lambda: self.http.serve_forever(poll_interval=.02), daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.http.server_port}"
        self.addCleanup(self.close_http)

    close_http = fixtures.HTTPDriveTests.close_http
    request = fixtures.HTTPDriveTests.request

    def test_start_api_accepts_no_lane_and_stop_remains_cross_tab(self):
        self.preview.state = "stopped"
        self.preview.metrics = {}
        fixtures.ready_without_uart(self.vehicle)
        self.vehicle.good_since = None
        code, data, _ = self.request("/api/drive/start", {"owner": fixtures.OWNER, "stop_epoch": self.vehicle.stop_epoch})
        self.assertEqual(code, 200, data)
        self.assertTrue(data["drive"]["active"])
        self.assertTrue(data["drive"]["development_mode"])
        self.assertTrue(data["drive"]["owner_confirmed"])
        code, data, _ = self.request("/api/drive/stop", {})
        self.assertEqual(code, 200)
        self.assertFalse(data["drive"]["active"])
        self.serial_factory.assert_not_called()

    def test_low_quality_preview_reaches_development_steering_input(self):
        fixtures.install_frame(self.preview)
        self.preview.metrics["guidance"].update(state="preview", confidence=58,
                                                control_eligible=False, correction=None, preview_correction=.25)
        vision = self.preview.vision_snapshot()
        self.assertIsNone(vision["correction"])
        self.assertEqual(vision["preview_correction"], 25)
        fixtures.ready_without_uart(self.vehicle)
        self.assertTrue(self.vehicle.snapshot()["can_start"])


class UnlimitedSingleTrackingTests(unittest.TestCase):
    def test_visible_single_line_keeps_updating_after_six_seconds(self):
        tracker = LaneTracking(max_single_seconds=None)
        mask = tracking_fixtures.fixtures.LaneGuidanceTests.edge_exit_mask()
        for stamp in (10., 10.125, 10.25, 10.375):
            self.assertEqual(tracker.process(mask, stamp)["state"], "both")
        for i in range(1, 50):
            result = tracker.process(tracking_fixtures.LaneTrackingTests.single(.001*i), 10.375+i*.125)
            self.assertEqual(result["state"], "tracked", result)
            self.assertIsNone(result["tracking_until"])
            self.assertIsNotNone(result["preview_correction"])
        self.assertGreater(result["preview_correction"], 0)


if __name__ == "__main__":
    unittest.main()
