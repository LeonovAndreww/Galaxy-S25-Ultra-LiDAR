import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from calibration import depth_scale


def frame(ratios):
    ratios = np.broadcast_to(ratios, (16,))
    return ratios * 0.5, np.full(16, 0.5)


class CalibrationTest(unittest.TestCase):
    def test_rejects_disagreeing_frames_that_dominated_the_legacy_median(self):
        good = [frame(1.02)] * 15
        stale = [frame([0.78] * 8 + [0.9] * 8)] * 40
        legacy = np.clip(np.median(np.concatenate([a / b for a, b in good + stale])), 0.93, 1.07)
        self.assertEqual(legacy, 0.93)
        self.assertAlmostEqual(depth_scale(good + stale), 1.02)

    def test_ignores_zero_and_nonfinite_readings_without_poisoning_scale(self):
        bad = [(np.ones(16), np.linspace(0, np.nan, 16)),
               (np.full(16, np.inf), np.zeros(16))]
        with np.errstate(all="raise"):
            self.assertAlmostEqual(depth_scale([frame(1.03)] * 15 + bad), 1.03)

    def test_low_evidence_does_not_rescale_and_window_tracks_recent_pairs(self):
        self.assertEqual(depth_scale([frame(0.94)] * 12), 1)
        self.assertAlmostEqual(depth_scale([frame(0.94)] * 120 + [frame(1.04)] * 100), 1.04)
        self.assertAlmostEqual(depth_scale([frame(1.2)] * 13), 1.07)


if __name__ == "__main__":
    unittest.main()
