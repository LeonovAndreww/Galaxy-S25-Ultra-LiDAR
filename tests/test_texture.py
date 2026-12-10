import io
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from s25raw import FullPhoto
    from texture import bake, bilinear_rgb, load_full_photo, photo_sharpness_weights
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

    def test_rounded_resize_reprojects_to_the_same_pixel_centre(self):
        with io.BytesIO() as buf:
            Image.new("RGB", (103, 59)).save(buf, format="JPEG")
            p = FullPhoto(0, np.zeros(3), np.array([0, 0, 0, 1]), 90, 80, 51, 29, 103, 59, buf.getvalue())
        scaled, rgb = load_full_photo(p, 3)
        self.assertEqual(rgb.shape, (19, 34, 3))
        ray = np.array([0.31, -0.2])
        np.testing.assert_allclose(
            ray * [scaled.fx, scaled.fy] + [scaled.cx, scaled.cy],
            (ray * [p.fx, p.fy] + [p.cx + .5, p.cy + .5]) * [34/103, 19/59] - .5)
        pixel = np.array([[[11, 22, 33]]], np.uint8)
        np.testing.assert_array_equal(bilinear_rgb(pixel, np.array([-2.]), np.array([3.])), [[11, 22, 33]])
        with self.assertRaisesRegex(ValueError, "does not match calibration"):
            p.w += 1
            load_full_photo(p, 3)

    def test_mixed_resolutions_use_the_selected_image_bounds(self):
        big = np.full((96, 96, 3), (21, 42, 84), np.uint8)
        small = np.full((32, 32, 3), (220, 20, 66), np.uint8)
        p_big = SimpleNamespace(t=np.zeros(3), q=np.array([0, 0, 0, 1]), fx=50, fy=50, cx=64, cy=61)
        p_small = SimpleNamespace(t=np.zeros(3), q=np.array([0, 0, 0, 1]), fx=50, fy=50, cx=41, cy=27)
        v = np.array([[-.03, -.03, -.5], [.10, -.03, -.5], [.06, .08, -.5]])
        faces = np.array([[0, 1, 2]])
        uv = np.array([[[.2, .2], [.8, .2], [.5, .8]]])
        for photos, imgs, chosen in [([p_big, p_small], [big, small], 0),
                                     ([p_small, p_big], [small, big], 1)]:
            with self.subTest(first=imgs[0].shape):
                atlas, best = bake(v, faces, uv, photos, imgs, 32)
                self.assertEqual(best.tolist(), [chosen])
                np.testing.assert_array_equal(atlas[18, 16], big[61, 64])


if __name__ == "__main__":
    unittest.main()
