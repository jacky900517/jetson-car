import json
import unittest

import numpy as np

from lane_tracking import LaneTracking
import test_lane_guidance as fixtures


class LaneTrackingTests(unittest.TestCase):
    def setUp(self):
        self.tracker = LaneTracking()

    def seed(self, mask=None):
        mask = fixtures.LaneGuidanceTests.edge_exit_mask() if mask is None else mask
        for stamp in (10., 10.125, 10.25, 10.375):
            result = self.tracker.process(mask, stamp)
            self.assertEqual(result["state"], "both", result)
        return result

    @staticmethod
    def single(bend=0, side="left", flip=False):
        mask = fixtures.LaneGuidanceTests.edge_exit_mask(bend=bend)
        if side == "left":
            mask[:, 800:] = 0
        else:
            mask[:, :800] = 0
        return np.fliplr(mask) if flip else mask

    def test_current_single_boundary_updates_turn_without_two_frame_stop(self):
        for flip in (False, True):
            self.tracker.reset()
            self.seed()
            corrections = []
            for i in range(1, 9):
                result = self.tracker.process(self.single(.02*i, flip=flip), 10.375+i*.125)
                self.assertEqual(result["state"], "tracked", result)
                self.assertTrue(result["control_eligible"])
                self.assertEqual(result["reference_captured_at"], 10.375)
                self.assertEqual(result["tracking_until"], 12.375)
                self.assertEqual(result["observed_side"], "right" if flip else "left")
                self.assertEqual(result["boundaries"]["left" if flip else "right"], [])
                corrections.append(result["correction"])
                json.dumps(result, allow_nan=False)
            self.assertGreater(abs(corrections[-1]), abs(corrections[0])+.02)
            self.assertEqual(result["direction"], "left" if flip else "right")

    def test_no_prior_pair_or_short_reference_cannot_track(self):
        for stamps in ((), (10., 10.125)):
            self.tracker.reset()
            for stamp in stamps:
                self.tracker.process(fixtures.LaneGuidanceTests.edge_exit_mask(), stamp)
            result = self.tracker.process(self.single(), 10.25)
            self.assertEqual(result["state"], "single")
            self.assertFalse(result["control_eligible"])

    def test_reference_deadline_is_fixed_despite_fresh_single_frames(self):
        self.seed()
        for i in range(1, 16):
            result = self.tracker.process(self.single(), 10.375+i*.125)
            self.assertEqual(result["state"], "tracked", result)
        result = self.tracker.process(self.single(), 12.375)
        self.assertFalse(result["control_eligible"])
        self.assertIn("2 秒", result["control_reason"])
        self.assertIsNone(result["correction"])

    def test_one_paired_frame_cannot_renew_deadline_but_stable_pairs_can(self):
        self.seed()
        for stamp in (10.5, 10.625):
            self.tracker.process(self.single(), stamp)
        self.tracker.process(fixtures.LaneGuidanceTests.edge_exit_mask(), 10.75)
        result = self.tracker.process(self.single(), 10.875)
        self.assertEqual(result["tracking_until"], 12.375)
        for stamp in (11., 11.125, 11.25, 11.375):
            self.tracker.process(fixtures.LaneGuidanceTests.edge_exit_mask(), stamp)
        result = self.tracker.process(self.single(), 11.5)
        self.assertEqual(result["tracking_until"], 13.375)

    def test_loss_side_switch_shape_change_and_clock_gap_drop_reference(self):
        for failure in ("none", "switch", "shape", "gap", "old_time", "jump", "truncated"):
            with self.subTest(failure=failure):
                self.tracker.reset()
                self.seed()
                self.assertEqual(self.tracker.process(self.single(), 10.5)["state"], "tracked")
                mask, stamp = self.single(), 10.625
                if failure == "none":
                    mask[:] = 0
                elif failure == "switch":
                    mask = self.single(side="right")
                elif failure == "shape":
                    mask = mask[::2, ::2]
                elif failure == "gap":
                    stamp = 10.9
                elif failure == "old_time":
                    stamp = 10.5
                elif failure == "jump":
                    mask = np.roll(mask, 260, axis=1)
                else:
                    mask[210:] = 0
                result = self.tracker.process(mask, stamp)
                self.assertFalse(result["control_eligible"], result)
                self.assertIsNone(self.tracker.reference)

    def test_width_must_be_observed_at_current_rows_no_extrapolation(self):
        self.seed()
        mask = fixtures.LaneGuidanceTests.mask(start=.6, sides="left")
        result = self.tracker.process(mask, 10.5)
        self.assertFalse(result["control_eligible"])

    def test_reset_invalidates_width_reference(self):
        self.seed()
        self.tracker.reset()
        self.assertFalse(self.tracker.process(self.single(), 10.5)["control_eligible"])


if __name__ == "__main__":
    unittest.main()
