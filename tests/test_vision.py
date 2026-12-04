"""OpenCV HSV ROI vision, band centroid, curve lookahead, and lighting diagnostics tests."""

from __future__ import annotations

import unittest

import green_go
import numpy as np
from helpers import make_tape_frame
from robot.config import RobotConfig
from robot.vision import VisionTracker, band_cx


class VisionTrackerTests(unittest.TestCase):
    def test_blank_aligned_shifted_and_scaled_frames(self) -> None:
        found_blank, err_blank, _ = green_go.find_tape(make_tape_frame(None))
        self.assertFalse(found_blank)
        self.assertEqual(err_blank, 0.0)

        for bg in (120, 235):
            found_c, err_c, _, conf = green_go.find_tape_detailed(
                make_tape_frame(green_go.W // 2, bg=bg)
            )
            self.assertTrue(found_c)
            self.assertLess(abs(err_c), 2.0)
            self.assertGreater(conf, 0.8)

        found_right, err_right, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 + 75))
        self.assertTrue(found_right)
        self.assertGreater(err_right, 65.0)

        found_left, err_left, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 - 75))
        self.assertTrue(found_left)
        self.assertLess(err_left, -65.0)

        # Scaled 640x480 camera frame must resize properly instead of top-left crop
        big = np.full((480, 640, 3), 235, dtype=np.uint8)
        big[:, 306:335] = (40, 200, 40)
        found_big, err_big, _ = green_go.find_tape(big)
        self.assertTrue(found_big)
        self.assertLess(abs(err_big), 2.5)

    def test_ignores_stray_reflection_and_band_edge_cases(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        frame[green_go.NEAR_TOP + 10 : green_go.NEAR_TOP + 22, 298:312] = (40, 200, 40)
        found, err, _ = green_go.find_tape(frame)
        self.assertTrue(found)
        self.assertLess(abs(err), 3.0)

        tracker = VisionTracker()
        found_nomask, err_nomask, mask_none, conf_nomask = tracker.detect(
            frame, copy_full_mask=False
        )
        self.assertTrue(found_nomask)
        self.assertIsNone(mask_none)
        self.assertLess(abs(err_nomask), 3.0)
        self.assertGreater(conf_nomask, 0.7)

        # Tiny scattered dots >= total band_min_area individually below threshold
        dots = np.zeros((100, 100), dtype=np.uint8)
        for i in range(0, 90, 6):
            dots[i : i + 2, i : i + 2] = 255
        self.assertEqual(band_cx(dots, 0, 100, min_area=10), (None, 0))

        # Empty mask and None/empty frames
        found_none, err_none, mask_none_out = green_go.find_tape(None)
        self.assertFalse(found_none)
        self.assertEqual(err_none, 0.0)
        self.assertIsNone(mask_none_out)

    def test_partial_bands_sub_area_failure_and_lighting_warnings(self) -> None:
        cfg = RobotConfig()
        tracker = VisionTracker(cfg)

        # Near band only
        near_only = make_tape_frame(None)
        cx_r = cfg.width // 2 + 40
        near_only[cfg.near_top : cfg.near_bot, cx_r - 14 : cx_r + 15] = (40, 200, 40)
        found_n, err_n, _, conf_n = tracker.detect(near_only)
        self.assertTrue(found_n)
        self.assertAlmostEqual(err_n, 40.0, delta=1.5)
        self.assertLessEqual(conf_n, 0.7)

        # Far band only
        far_only = make_tape_frame(None)
        cx_l = cfg.width // 2 - 40
        far_only[cfg.far_top : cfg.far_bot, cx_l - 14 : cx_l + 15] = (40, 200, 40)
        found_f, err_f, _, conf_f = tracker.detect(far_only)
        self.assertTrue(found_f)
        self.assertAlmostEqual(err_f, -40.0, delta=1.5)
        self.assertLessEqual(conf_f, 0.7)

        # Scattered small spots >= min_pixels total, each well below band_min_area (80 px)
        scattered = make_tape_frame(None)
        for row in (cfg.far_top + 10, cfg.far_top + 42, cfg.near_top + 10, cfg.near_top + 40):
            for col in range(15, 290, 50):
                scattered[row : row + 6, col : col + 6] = (40, 200, 40)
        found_sc, _, _, _ = tracker.detect(scattered)
        self.assertFalse(found_sc)

        # Underexposed frame -> LOW CONFIDENCE
        dark_frame = np.full((cfg.height, cfg.width, 3), 10, dtype=np.uint8)
        found_dark, _, _, _ = tracker.detect(dark_frame)
        self.assertFalse(found_dark)
        self.assertEqual(tracker.last_lighting_warning, "LOW CONFIDENCE")


if __name__ == "__main__":
    unittest.main()
