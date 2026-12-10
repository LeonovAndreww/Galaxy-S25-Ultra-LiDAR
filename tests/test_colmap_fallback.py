from io import BytesIO
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

try:
    import pycolmap
except ImportError:
    pycolmap = None

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    import photogrammetry as pg
except ModuleNotFoundError as error:
    if error.name != "open3d":
        raise
    pg = None


def write_model(directory, offsets, tracks="1 0 0 -1 255 255 255 0 1 0 2 0\n"):
    directory.mkdir()
    names = [f"{i}.jpg" for i in range(len(offsets))]
    (directory / "cameras.txt").write_text("1 PINHOLE 640 480 500 500 320 240\n", encoding="utf-8")
    (directory / "images.txt").write_text("".join(
        f"{i + 1} 0 1 0 0 {-x} 0 0 1 {name}\n320 240 1\n"
        for i, (name, x) in enumerate(zip(names, offsets))), encoding="utf-8")
    (directory / "points3D.txt").write_text(tracks, encoding="utf-8")
    return [(name, SimpleNamespace(t=np.array([i * 0.1, 0, 0]), q=[0, 0, 0, 1]))
            for i, name in enumerate(names)]


@unittest.skipIf(pg is None, "Open3D is required for the photogrammetry stage")
class GuardedFallbackTest(unittest.TestCase):
    def exercise(self, offsets, choice, points=True):
        with TemporaryDirectory() as tmp:
            sparse = Path(tmp) / "sparse"
            sparse.mkdir()
            items = write_model(sparse / "b1", offsets)
            write_model(sparse / "t0", np.arange(5) * .1)
            calls = []

            def emulate(_colmap, stage, *args):
                calls.append(stage)
                flags = dict(zip(args[::2], args[1::2]))
                src, dst = Path(flags["--input_path"]), Path(flags["--output_path"])
                if stage == "point_triangulator":
                    self.assertEqual(src.name, "guarded-poses")
                    self.assertEqual(flags["--clear_points"], 1)
                    self.assertEqual(flags["--refine_intrinsics"], 0)
                    self.assertEqual((src / "points3D.txt").read_bytes(), b"")
                    self.assertEqual(len(list(src.iterdir())), 3)
                    self.assertTrue(all("320 240" not in row for row in
                                        (src / "images.txt").read_text().splitlines()))
                    centres = pg.read_poses(src)
                    np.testing.assert_allclose(centres["1.jpg"][1], [.1, 0, 0])
                    np.testing.assert_allclose(centres["2.jpg"][1], [offsets[2], 0, 0])
                    shutil.copytree(src, dst, dirs_exist_ok=True)
                    if points:
                        (dst / "points3D.txt").write_text("2 0 0 -1 0 0 0 0 1 0 2 0\n")
                elif src != dst:
                    if dst.name == "aligned":
                        self.assertEqual(src.name, choice)
                    shutil.copytree(src, dst, dirs_exist_ok=True)

            with patch.object(pg, "run", side_effect=emulate):
                if not points:
                    with self.assertRaisesRegex(SystemExit, "No sparse points"):
                        pg.finish_arcore_fallback("colmap", "db", "images", sparse, "refs", items)
                    return
                out = pg.finish_arcore_fallback("colmap", "db", "images", sparse, "refs", items)
            self.assertEqual(out.name, "aligned")
            self.assertEqual(calls.count("point_triangulator"), int(choice == "guarded-triangulated"))
            self.assertTrue((sparse / "ba-aligned" / "points3D.txt").read_text().startswith("1 "))
            self.assertEqual(list(out.glob("*.bin")), [])

    def test_partial_rollback_retriangulates_clean_seed(self):
        self.exercise([0, .22, .21, .3, .4], "guarded-triangulated")

    def test_all_poses_in_tolerance_keep_the_refined_model(self):
        self.exercise([0, .11, .2, .3, .4], "ba-aligned")

    def test_many_rolled_back_poses_keep_original_triangulation(self):
        self.exercise([0, .24, .32, .3, .4], "t0")

    def test_empty_retriangulation_stops_before_dense_stereo(self):
        self.exercise([0, .22, .21, .3, .4], "guarded-triangulated", points=False)


@unittest.skipIf(pg is None or pycolmap is None, "Open3D and PyCOLMAP are required")
class ColmapTriangulationTest(unittest.TestCase):
    def test_mixed_calibrations_extract_real_features_and_write_matching_poses(self):
        p = pycolmap
        with TemporaryDirectory() as tmp:
            work = Path(tmp)
            images = work / "images"
            images.mkdir()
            db_path = work / "database.db"
            known = work / "known"
            rng = np.random.default_rng(42)
            scan = SimpleNamespace(full=[])
            for i, (w, h, fx, fy) in enumerate([
                    (320, 240, 240, 235), (200, 160, 150, 145),
                    (320, 240, 240, 235), (320, 240, 244, 235)]):
                image = Image.fromarray(rng.integers(0, 256, (h, w), dtype=np.uint8))
                with BytesIO() as buf:
                    image.save(buf, format="JPEG")
                    scan.full.append(pg.s25raw.FullPhoto(
                        i, np.array([i * .1, 0, 0]), np.array([0, 0, 0, 1]),
                        fx, fy, w / 2 - .5, h / 2 - .5, w, h, buf.getvalue()))
            items = pg.frames(scan, small=False)
            batches = []

            def extract(_colmap, stage, *args):
                self.assertEqual(stage, "feature_extractor")
                opts = dict(zip(args[::2], args[1::2]))
                self.assertEqual(opts["--ImageReader.single_camera"], 1)
                names = opts["--image_list_path"].read_text().splitlines()
                batches.append(names)
                p.extract_features(opts["--database_path"], opts["--image_path"], names, p.CameraMode.SINGLE,
                                   p.ImageReaderOptions(camera_model=opts["--ImageReader.camera_model"],
                                                        camera_params=opts["--ImageReader.camera_params"]),
                                   p.FeatureExtractionOptions(max_image_size=opts["--FeatureExtraction.max_image_size"],
                                                              num_threads=1), p.Device.cpu)

            with patch.object(pg, "run", side_effect=extract):
                calibration = pg.extract_calibrated_features("colmap", db_path, images, items)
            pg.write_known_model(db_path, known, items, calibration)
            self.assertEqual(batches, [["f0000.jpg", "f0002.jpg"], ["f0001.jpg"], ["f0003.jpg"]])
            model = p.Reconstruction(known)
            self.assertEqual(model.num_reg_images(), 4)
            self.assertEqual(len(model.cameras), 3)
            db = p.Database.open(db_path)
            try:
                for name, pose, fx, fy, cx, cy, _ in items:
                    img = model.find_image_with_name(name)
                    database_image = db.read_image_with_name(name)
                    self.assertEqual((img.image_id, img.camera_id), (database_image.image_id, database_image.camera_id))
                    self.assertGreater(len(db.read_keypoints(img.image_id)), 0)
                    cam = model.camera(img.camera_id)
                    self.assertEqual((cam.width, cam.height), (pose.w, pose.h))
                    np.testing.assert_allclose(cam.params, [fx, fy, cx + .5, cy + .5])
                    np.testing.assert_array_equal(cam.params, db.read_camera(img.camera_id).params)
                    np.testing.assert_allclose(img.projection_center(), pose.t, atol=1e-10)
            finally:
                db.close()

    def test_real_colmap_retriangulates_at_the_guarded_centres(self):
        p = pycolmap
        with TemporaryDirectory() as tmp:
            work = Path(tmp)
            sparse, images = work / "sparse", work / "images"
            sparse.mkdir()
            images.mkdir()
            offsets = [0, .22, .2, .3, .4]
            items = write_model(sparse / "b1", offsets)
            db_path = work / "database.db"
            db = p.Database.open(db_path)
            db.write_camera(p.Camera(camera_id=1, model="PINHOLE", width=640, height=480,
                                     params=[500, 500, 320, 240]), use_camera_id=True)
            rng = np.random.default_rng(42)
            world = rng.uniform([-.15, -.2, -2.0], [.25, .2, -.8], size=(80, 3))
            for i, (name, pose) in enumerate(items, start=1):
                Image.new("RGB", (640, 480), (120, 140, 180)).save(images / name)
                db.write_image(p.Image(image_id=i, camera_id=1, name=name), use_image_id=True)
                camera = (world - pose.t) * np.array([1, -1, -1])
                pixels = camera[:, :2] / camera[:, 2:] * 500 + [320, 240]
                db.write_keypoints(i, pixels.astype(np.float32))
            pairs = np.tile(np.arange(len(world), dtype=np.uint32)[:, None], (1, 2))
            for i in range(1, 6):
                for j in range(i + 1, 6):
                    db.write_two_view_geometry(i, j, p.TwoViewGeometry(
                        config=p.TwoViewGeometryConfiguration.CALIBRATED, inlier_matches=pairs))
            db.close()

            def runner(_colmap, stage, *args):
                flags = dict(zip(args[::2], args[1::2]))
                src, dst = Path(flags["--input_path"]), Path(flags["--output_path"])
                if stage == "model_aligner":
                    # The prescribed aligned BA result already isolates the branch under test.
                    shutil.copytree(src, dst, dirs_exist_ok=True)
                elif stage == "model_converter":
                    p.Reconstruction(src).write_text(dst)
                elif stage == "point_triangulator":
                    p.triangulate_points(p.Reconstruction(src), db_path, images, dst,
                                         clear_points=bool(flags["--clear_points"]),
                                         refine_intrinsics=bool(flags["--refine_intrinsics"]))
                else:
                    self.fail(f"unexpected stage {stage}")

            with patch.object(pg, "run", side_effect=runner):
                final = pg.finish_arcore_fallback("colmap", db_path, images, sparse, "refs", items)
            model = p.Reconstruction(final)
            self.assertEqual(model.num_reg_images(), 5)
            self.assertEqual(model.num_points3D(), 80)
            self.assertLess(model.compute_mean_reprojection_error(), 1e-3)
            for name, pose in items:
                np.testing.assert_allclose(pg.read_poses(final)[name][1], pose.t, atol=1e-10)


if __name__ == "__main__":
    unittest.main()
