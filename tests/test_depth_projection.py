from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from compare_depth import depth_points, project

try:
    from depth_maps import arcore_prompt
except ModuleNotFoundError as error:
    if error.name != "open3d":
        raise
    arcore_prompt = None


def source():
    return SimpleNamespace(ts=1000, depth=np.array([[500]], dtype=np.uint16),
                           conf=np.array([[255]], dtype=np.uint8), fx=150, fy=150, cx=.5, cy=.5,
                           t=np.array([0., 0., 0.]), q=[0, 0, 0, 1])


def photo():
    return SimpleNamespace(ts=1000, fx=150, fy=150, cx=40, cy=30,
                           t=np.array([.10, 0., .04]), q=[0, 0, 0, 1])


class DepthProjectionTest(unittest.TestCase):
    def test_corrects_axial_depth_before_applying_camera_baseline(self):
        d, p = source(), photo()
        before = project(p, depth_points(d), 80, 60)
        after = project(p, depth_points(d, scale=1.07), 80, 60)
        np.testing.assert_allclose(before[0], [12.2222222], atol=2e-5)
        np.testing.assert_allclose(after[0], [13.9130435], atol=2e-5)
        np.testing.assert_allclose(after[2], [.575], atol=1e-6)
        self.assertNotAlmostEqual(float(before[2][0] * 1.07), float(after[2][0]), places=3)

    @unittest.skipIf(arcore_prompt is None, "Open3D is required for the prompt pipeline")
    def test_prompt_rasterizer_uses_the_corrected_pixel_and_depth(self):
        scan = SimpleNamespace(depth=[source()])
        (u, v, z), raster = arcore_prompt(scan, photo(), np.array([1000]), 1.07, 80, 60)
        self.assertEqual((int(u[0]), int(v[0])), (13, 30))
        self.assertAlmostEqual(float(z[0]), .575)
        self.assertAlmostEqual(float(raster[30, 13]), .575)
        self.assertEqual(float(raster[30, 12]), 0)


if __name__ == "__main__":
    unittest.main()
