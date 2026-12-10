import sys
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from texture import bake, photo_sharpness_weights
except ModuleNotFoundError as error:
    if error.name != "open3d":
        raise
    bake = None


@unittest.skipIf(bake is None, "Open3D is required for texture regression tests")
class TextureTest(unittest.TestCase):
    def test_mostly_flat_photos_do_not_invalidate_the_sharp_photo(self):
        flat = np.full((48, 48, 3), 32, np.uint8)
        sharp = flat.copy()
        sharp[::2, ::2] = 70
        with np.errstate(all="raise"):
            weights = photo_sharpness_weights([flat, flat, sharp])
        self.assertTrue(np.all(weights > 0))
        self.assertGreater(weights[2], weights[0])

    def test_flat_photo_can_bake_visible_faces(self):
        photo = SimpleNamespace(t=np.zeros(3), q=np.array([0, 0, 0, 1]),
                                fx=45, fy=45, cx=24, cy=24)
        verts = np.array([[-0.05, -0.05, -0.5], [0.05, -0.05, -0.5], [0, 0.05, -0.5]])
        faces = np.array([[0, 1, 2]])
        uv = np.array([[[0.2, 0.2], [0.8, 0.2], [0.5, 0.8]]])
        image = np.full((48, 48, 3), (32, 48, 64), np.uint8)
        with np.errstate(all="raise"):
            texture, best = bake(verts, faces, uv, [photo], [image], 32)
        self.assertEqual(best.tolist(), [0])
        self.assertTrue((texture[..., 0] > 0).any())
        self.assertTrue((texture[..., 2] == 64).any())


if __name__ == "__main__":
    unittest.main()
