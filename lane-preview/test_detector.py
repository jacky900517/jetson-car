"""Behavior checks for image-space guidance and loss of visual evidence."""
import unittest

import cv2
import numpy as np

from detector import DEFAULTS, LaneDetector, validate_settings
from server import Preview


def road(offset=0, curve=0, sides=(-1, 1), gaps=False):
    image = np.full((480, 640, 3), 65, np.uint8)
    ys = np.arange(140, 480)
    center = 320+offset+curve*((480-ys)/340)**2
    for side in sides:
        xs = center+side*(70+(ys-140)*.36)
        pts = np.column_stack((xs, ys)).astype(np.int32)
        cv2.polylines(image, [pts], False, (245, 245, 245), 12)
    if gaps:
        image[250:258] = 65
        image[360:369] = 65
    return image


class LaneBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(2)

    def result(self, image):
        return LaneDetector().process(image, DEFAULTS)[2]

    def test_left_center_right_are_not_mirrored(self):
        for offset, expected in [(-90, "left"), (0, "straight"), (90, "right")]:
            with self.subTest(offset=offset):
                result = self.result(road(offset))
                self.assertEqual(result["state"], "both")
                self.assertEqual(result["direction"], expected)

    def test_curved_boundaries_and_small_gaps(self):
        for curve, expected in [(-150, "left"), (150, "right")]:
            result = self.result(road(curve=curve, gaps=True))
            self.assertEqual(result["direction"], expected)

    def test_single_line_does_not_reuse_previous_direction(self):
        detector = LaneDetector()
        self.assertEqual(detector.process(road(-80), DEFAULTS, now=1)[2]["direction"], "left")
        result = detector.process(road(sides=(1,)), DEFAULTS, now=1.1)[2]
        self.assertEqual(result["direction"], "unknown")
        self.assertIsNone(result["correction"])
        # Reacquisition starts from current evidence instead of old smoothing history.
        result = detector.process(road(80), DEFAULTS, now=1.2)[2]
        self.assertEqual(result["direction"], "right")

    def test_blank_or_overexposed_is_not_a_road(self):
        for brightness in (0, 100, 255):
            result = self.result(np.full((480, 640, 3), brightness, np.uint8))
            self.assertEqual(result["direction"], "unknown")

    def test_small_white_noise_does_not_make_a_lane(self):
        rng = np.random.default_rng(7)
        image = np.full((480, 640, 3), 60, np.uint8)
        for x, y in rng.integers([0, 0], [640, 480], (300, 2)):
            cv2.circle(image, (int(x), int(y)), 2, (255, 255, 255), -1)
        self.assertEqual(self.result(image)["direction"], "unknown")

    def test_preview_target_stays_within_visible_overlap(self):
        image = road(-40)
        image[335:, :320] = 65  # Near left boundary leaves the view.
        settings = dict(DEFAULTS, lookahead=80)
        result = LaneDetector().process(image, settings)[2]
        self.assertEqual(result["state"], "both")
        self.assertLess(result["target"][1], 335)

    def test_bad_settings_rejected(self):
        for value in ({"white_min": float("nan")}, {"roi_top": 70, "lookahead": 65},
                      {"white_min": True}, {"unknown": 1}):
            with self.assertRaises(ValueError):
                validate_settings(value)

    def test_stale_frame_clears_direction_and_video(self):
        preview = Preview({"image": None})
        preview.state = "running"
        preview.jpeg = b"old-image-with-left-arrow"
        preview.metrics = dict(captured_at=0, seq=5, direction="left", state="both",
                               correction=-30, confidence=99, fps=30)
        status = preview.snapshot()
        self.assertEqual(status["camera_state"], "stale")
        self.assertEqual(status["direction"], "unknown")
        self.assertEqual(status["fps"], 0)
        self.assertNotEqual(preview.frame()[1], preview.jpeg)


if __name__ == "__main__":
    unittest.main()
