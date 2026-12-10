import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from camera_rotation import quaternion, rotation


class CameraRotationTest(unittest.TestCase):
    def test_exact_half_turn_preserves_relative_axis_signs(self):
        for axis in ([1, -1, 0], [0, -2, 3], [-3, 2, 1]):
            a = np.asarray(axis) / np.linalg.norm(axis)
            matrix = 2 * np.outer(a, a) - np.eye(3)
            np.testing.assert_allclose(rotation(quaternion(matrix)), matrix, atol=1e-14)

    def test_round_trip_for_regular_and_near_half_turn_rotations(self):
        rng = np.random.default_rng(326)
        qs = rng.normal(size=(1000, 4))
        qs[:100, 3] = 1e-10
        qs /= np.linalg.norm(qs, axis=1, keepdims=True)
        for q in qs:
            matrix = rotation(q)
            np.testing.assert_allclose(rotation(quaternion(matrix)), matrix, atol=1e-14)


if __name__ == "__main__":
    unittest.main()
