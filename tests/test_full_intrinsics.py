import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import s25raw  # noqa: E402


class FullIntrinsicsTest(unittest.TestCase):
    def test_skewed_arcore_values_are_replaced(self):
        fx, fy, cx, cy = s25raw.full_intrinsics(2411, 2848, 1840, 1319, 3648, 2736)
        self.assertAlmostEqual(fx / fy, 1, delta=0.01)
        self.assertAlmostEqual(fx, 2488.6, delta=0.1)

    def test_scaled_to_a_smaller_4x3_photo(self):
        fx, fy, cx, cy = s25raw.full_intrinsics(1205, 1424, 920, 660, 1824, 1368)
        self.assertAlmostEqual(fx, 2488.6 / 2, delta=0.1)
        self.assertAlmostEqual(cx, (1823.4 + .5) / 2 - .5, delta=0.01)

    def test_square_or_other_aspect_kept(self):
        self.assertEqual(s25raw.full_intrinsics(2400, 2410, 1800, 1300, 3648, 2736), (2400, 2410, 1800, 1300))
        self.assertEqual(s25raw.full_intrinsics(1000, 1180, 960, 540, 1920, 1080), (1000, 1180, 960, 540))


if __name__ == "__main__":
    unittest.main()
