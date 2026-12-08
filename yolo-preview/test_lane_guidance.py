import json
import unittest

import cv2
import numpy as np

from lane_guidance import LaneGuidance


class LaneGuidanceTests(unittest.TestCase):
    def setUp(self):
        self.guidance = LaneGuidance()

    @staticmethod
    def mask(*, bend=0, start=.18, end=.99, sides="both", width=1600, height=640):
        mask = np.zeros((height, width), np.uint8)
        ys = np.arange(round(height*start), min(height, round(height*end)))
        yy = ys/height
        centre = width*(.5+bend*(1-yy)**2)
        half_width = width*(.13+.23*yy)
        for name, xs in (("left", centre-half_width), ("right", centre+half_width)):
            if sides in ("both", name):
                points = np.column_stack([xs, ys]).round().astype(np.int32)
                cv2.polylines(mask, [points], False, 1, max(8, width//100))
        return mask

    @staticmethod
    def edge_exit_mask(*, bend=0, width=1600, height=640):
        """Visible floor boundaries leave both side edges around y=258/640."""
        mask = np.zeros((height, width), np.uint8)
        ys = np.arange(round(height*.09), round(height*.43))
        along = (ys/height-.09)/.31
        centre = width*(.5+bend*(1-along)**2)
        half_width = width*(.22+.28*along)
        for xs in (centre-half_width, centre+half_width):
            cv2.polylines(mask, [np.column_stack([xs, ys]).round().astype(np.int32)],
                          False, 1, max(8, width//100))
        return mask

    def assert_control_contract(self, result):
        self.assertIsInstance(result["control_eligible"], bool)
        self.assertIsInstance(result["control_reason"], str)
        self.assertTrue(result["control_reason"])
        if result["control_eligible"]:
            self.assertEqual(result["state"], "both")
            self.assertIsNotNone(result["correction"])
            self.assertEqual(result["correction"], result["preview_correction"])
        else:
            self.assertIsNone(result["correction"])
        if result["path"]:
            self.assertTrue(np.isfinite(result["preview_correction"]))
            self.assertLessEqual(abs(result["preview_correction"]), 1)
            self.assertIn(result["direction"], ("left", "right", "straight"))
            y0, y1 = result["observed_y"]
            self.assertAlmostEqual(result["target"][1], y0+.60*(y1-y0), delta=2)
        else:
            self.assertIsNone(result["preview_correction"])
        json.dumps(result, allow_nan=False)

    def test_straight_lane_is_control_eligible_and_json_safe(self):
        result = self.guidance.process(self.mask())
        self.assertEqual(result["state"], "both", result)
        self.assertTrue(result["control_eligible"])
        self.assert_control_contract(result)
        self.assertEqual(result["direction"], "straight")
        self.assertAlmostEqual(result["correction"], 0, delta=.01)
        self.assertGreaterEqual(result["confidence"], 60)
        self.assertEqual(result["car"], [800, 639])
        self.assertGreater(result["path"][0][1], result["path"][-1][1])
        self.assertTrue(all(0 <= x < 1600 and 0 <= y < 640 for x, y in result["path"]))
        json.dumps(result, allow_nan=False)

    def test_curved_lanes_give_mirrored_corrections(self):
        right = self.guidance.process(self.mask(bend=.55))
        left = self.guidance.process(np.fliplr(self.mask(bend=.55)))
        self.assertEqual((right["state"], left["state"]), ("both", "both"))
        self.assertEqual((right["direction"], left["direction"]), ("right", "left"))
        self.assertGreater(right["correction"], .04)
        self.assertAlmostEqual(right["correction"], -left["correction"], delta=.01)
        self.assertGreater(right["path"][-1][0], right["path"][0][0])
        self.assert_control_contract(right)
        self.assert_control_contract(left)

    def test_single_or_two_same_side_markings_never_produce_control(self):
        mask = self.mask(sides="left")
        for extra_line in (False, True):
            if extra_line:
                cv2.line(mask, (75, 120), (75, 630), 1, 20)
            result = self.guidance.process(mask)
            self.assertEqual(result["state"], "single")
            self.assertIsNone(result["correction"])
            self.assertEqual(result["path"], [])
            self.assertFalse(result["control_eligible"])
            self.assert_control_contract(result)

    def test_loss_clears_previous_path_immediately(self):
        self.assertEqual(self.guidance.process(self.mask(), now=10)["state"], "both")
        result = self.guidance.process(np.zeros((640, 1600), bool), now=10.01)
        self.assertEqual(result["state"], "none")
        self.assertIsNone(result["target"])
        self.assertIsNone(result["correction"])
        self.assertEqual(result["path"], [])
        self.assertFalse(result["control_eligible"])
        self.assertEqual(result["direction"], "unknown")
        self.assert_control_contract(result)

    def test_upper_pair_truncated_inside_image_keeps_direction_without_control(self):
        result = self.guidance.process(self.mask(bend=.20, start=.08, end=.43))
        self.assertEqual(result["state"], "preview", result)
        self.assertIsNone(result["correction"])
        self.assertFalse(result["control_eligible"])
        self.assertEqual(result["direction"], "right")
        self.assertGreater(result["preview_correction"], .03)
        self.assertTrue(result["path"])
        self.assertLess(max(y for _, y in result["path"]), 640*.45)
        self.assertLess(result["target"][1], 640*.45)
        self.assert_control_contract(result)

    def test_bottom_pair_uses_visible_interval_and_has_bottom_support(self):
        result = self.guidance.process(self.mask(start=.73))
        self.assertEqual(result["state"], "both", result)
        self.assertTrue(result["control_eligible"])
        self.assertGreater(result["target"][1], 640*.73)
        self.assert_control_contract(result)

    def test_true_edge_exit_straight_pair_has_supported_control(self):
        result = self.guidance.process(self.edge_exit_mask())
        self.assertEqual(result["state"], "both", result)
        self.assertTrue(result["control_eligible"])
        self.assertEqual(result["direction"], "straight")
        self.assertLess(result["observed_y"][1], 640*.45)
        self.assertLessEqual(result["boundaries"]["left"][0][0], 1600*.04)
        self.assertGreaterEqual(result["boundaries"]["right"][0][0], 1600*.96)
        self.assert_control_contract(result)

    def test_true_edge_exit_curves_preserve_mirrored_direction(self):
        right = self.guidance.process(self.edge_exit_mask(bend=.16))
        left = self.guidance.process(np.fliplr(self.edge_exit_mask(bend=.16)))
        for result in (right, left):
            self.assertEqual(result["state"], "both", result)
            self.assertTrue(result["control_eligible"])
            self.assert_control_contract(result)
        self.assertEqual((right["direction"], left["direction"]), ("right", "left"))
        self.assertAlmostEqual(right["correction"], -left["correction"], delta=.01)

    def test_short_pair_has_preview_direction_but_insufficient_span(self):
        result = self.guidance.process(self.mask(bend=.2, start=.25, end=.42))
        self.assertEqual(result["state"], "preview")
        self.assertFalse(result["control_eligible"])
        self.assertIsNone(result["correction"])
        self.assertEqual(result["direction"], "right")
        self.assert_control_contract(result)

    def test_interior_truncation_with_tiny_lower_fragments_is_not_supported(self):
        mask = self.mask(bend=.16, start=.1, end=.45)
        # These fragments are below the minimum tracking length. They must not
        # make the upper pair appear to continue all the way to the vehicle.
        mask |= self.mask(bend=.16, start=.94, end=.99)
        result = self.guidance.process(mask)
        self.assertEqual(result["state"], "preview", result)
        self.assertFalse(result["control_eligible"])
        self.assertEqual(result["direction"], "right")
        self.assertLess(result["observed_y"][1], 640*.48)
        self.assert_control_contract(result)

    def test_ambiguous_pairs_keep_preview_direction_but_cannot_control(self):
        mask = np.zeros((640, 1600), np.uint8)
        cv2.line(mask, (350, 58), (350, 630), 1, 20)
        cv2.line(mask, (1250, 58), (1250, 260), 1, 20)
        cv2.line(mask, (1370, 400), (1370, 630), 1, 20)
        result = self.guidance.process(mask)
        self.assertEqual(result["state"], "preview", result)
        self.assertFalse(result["control_eligible"])
        self.assertEqual(result["direction"], "right")
        self.assert_control_contract(result)

    def test_lookahead_gap_rejects_control_even_with_small_global_gap(self):
        mask = self.edge_exit_mask(bend=.16)
        # The two missing scan rows straddle the visible-interval target. The
        # remaining interval and endpoint evidence are otherwise unchanged.
        mask[166:190] = 0
        result = self.guidance.process(mask)
        self.assertEqual(result["state"], "preview", result)
        self.assertFalse(result["control_eligible"])
        self.assertGreaterEqual(result["paired_rows"], 10)
        self.assertEqual(result["end_support"], {"left": "edge", "right": "edge"})
        self.assertEqual(result["direction"], "right")
        self.assert_control_contract(result)

    def test_long_individual_tracks_with_few_joint_rows_are_not_control_evidence(self):
        left, right = (np.zeros((640, 1600), np.uint8) for _ in range(2))
        yy = np.arange(58, 490)
        xx = 500-1.25*(yy-58)
        cv2.polylines(left, [np.column_stack([xx, yy]).astype(np.int32)], False, 1, 16)
        cv2.line(right, (1200, 270), (1200, 638), 1, 16)
        for y in (295, 345, 395, 445):
            left[y-4:y+5] = 0
        for y in (282, 320, 370, 420):
            right[y-4:y+5] = 0
        mask = left | right
        tracks = self.guidance._tracks(cv2.resize(mask, (640, 256), interpolation=cv2.INTER_NEAREST))
        self.assertEqual(len(tracks), 2)
        self.assertTrue(all(track["n"] >= 20 for track in tracks))
        result = self.guidance.process(mask)
        self.assertEqual(result["state"], "preview", result)
        self.assertFalse(result["control_eligible"])
        self.assertLess(result["paired_rows"], 10)
        self.assertGreaterEqual(result["observed_y"][1]-result["observed_y"][0], 640*.20)
        self.assertEqual(result["direction"], "left")
        self.assert_control_contract(result)

    def test_same_curve_with_changing_visible_interval_does_not_reverse_or_jump(self):
        for flip in (False, True):
            families = [
                [self.mask(bend=.55, start=start) for start in (.10, .15, .20, .25, .30)],
                [self.edge_exit_mask(bend=.16) for _ in range(4)],
            ]
            for mask, top in zip(families[1], (70, 82, 94, 106)):
                mask[:top] = 0
            for masks in families:
                corrections = []
                for mask in masks:
                    result = self.guidance.process(np.fliplr(mask) if flip else mask)
                    self.assertTrue(result["path"], result)
                    value = result["preview_correction"]
                    if flip:
                        self.assertLess(value, 0)
                    else:
                        self.assertGreater(value, 0)
                    self.assert_control_contract(result)
                    corrections.append(value)
                self.assertTrue(all(abs(step) < .05 for step in np.diff(corrections)), corrections)

    def test_crossing_and_implausibly_narrow_pair_are_rejected(self):
        crossing = np.zeros((640, 1600), np.uint8)
        cv2.line(crossing, (200, 120), (1400, 630), 1, 20)
        cv2.line(crossing, (1400, 120), (200, 630), 1, 20)
        narrow = np.zeros_like(crossing)
        cv2.line(narrow, (770, 120), (770, 630), 1, 16)
        cv2.line(narrow, (830, 120), (830, 630), 1, 16)
        for mask in (crossing, narrow):
            result = self.guidance.process(mask)
            self.assertNotEqual(result["state"], "both", result)
            self.assertIsNone(result["correction"])
            self.assert_control_contract(result)

    def test_missing_middle_support_prevents_control(self):
        mask = self.mask()
        mask[400:470] = 0
        result = self.guidance.process(mask)
        self.assertNotEqual(result["state"], "both", result)
        self.assertIsNone(result["correction"])
        self.assertFalse(result["control_eligible"])
        self.assert_control_contract(result)

    def test_noisy_markings_and_excessive_foreground_are_rejected(self):
        mask = np.zeros((640, 1600), np.uint8)
        yy = np.arange(100, 639)
        for base in (400, 1200):
            xx = base+85*np.sin(yy*.09)
            cv2.polylines(mask, [np.column_stack([xx, yy]).astype(np.int32)], False, 1, 16)
        for data in (mask, np.ones_like(mask)):
            result = self.guidance.process(data)
            self.assertNotEqual(result["state"], "both", result)
            self.assertIsNone(result["correction"])
            self.assert_control_contract(result)

    def test_internal_marking_does_not_select_outer_lane(self):
        mask = self.mask()
        cv2.line(mask, (800, 120), (800, 630), 1, 20)
        result = self.guidance.process(mask)
        self.assertNotEqual(result["state"], "both", result)
        self.assertIsNone(result["correction"])
        self.assert_control_contract(result)

    def test_square_and_wide_inputs_return_original_coordinates(self):
        for width, height in ((640, 640), (1600, 640), (320, 240)):
            result = self.guidance.process(self.mask(width=width, height=height))
            self.assertEqual(result["state"], "both", result)
            self.assertEqual((result["width"], result["height"]), (width, height))
            self.assertAlmostEqual(result["target"][0], width/2, delta=3)
            self.assert_control_contract(result)

    def test_nonfinite_input_is_not_foreground_and_invalid_shapes_fail(self):
        mask = np.full((640, 1600), np.nan)
        mask[:, :100] = np.inf
        self.assertEqual(self.guidance.process(mask)["state"], "none")
        for bad in (np.zeros(30), np.zeros((640, 640, 3)), np.zeros((4, 4))):
            with self.assertRaises(ValueError):
                self.guidance.process(bad)


if __name__ == "__main__":
    unittest.main()
