import json
import subprocess
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from PIL import Image

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
import dense_stereo


def write_map(path, values, width=2, height=2):
    path.write_bytes(f"{width}&{height}&1&".encode() + np.array(values, dtype="<f4").tobytes())


class DenseStereoTest(unittest.TestCase):
    def test_compare_reports_map_coverage_and_missing_names_without_cuda(self):
        with TemporaryDirectory() as tmp:
            dense = Path(tmp)
            stereo = dense / "stereo"
            depth = stereo / "depth_maps"
            normal = stereo / "normal_maps"
            depth.mkdir(parents=True)
            normal.mkdir()
            (stereo / "fusion.cfg").write_text("# selected images\na.jpg\nb.jpg\n", encoding="utf-8")
            for kind, values in [("photometric", [1, 2, 3, 4]), ("geometric", [1, 0, -1, np.nan])]:
                name = f"a.jpg.{kind}.bin"
                write_map(depth / name, values)
                (normal / name).touch()
            write_map(depth / "b.jpg.geometric.bin", [1, 1, 1, 1])  # missing normals
            result = subprocess.run([sys.executable, str(TOOLS / "dense_stereo.py"), str(dense)],
                                    check=True, capture_output=True, text=True)
            self.assertIn("4 valid depth samples", result.stdout)
            self.assertIn("1 valid depth samples", result.stdout)
            self.assertIn("b.jpg", result.stdout)

    def test_subject_and_background_are_reported_separately(self):
        with TemporaryDirectory() as tmp:
            dense = Path(tmp)
            paths = [dense / "stereo/depth_maps", dense / "images", dense / "masks"]
            for path in paths:
                path.mkdir(parents=True)
            (dense / "stereo/fusion.cfg").write_text("a.jpg\nb.jpg\n", encoding="utf-8")
            Image.new("L", (2, 2)).save(paths[1] / "a.jpg")
            Image.fromarray(np.array([[255, 255], [0, 0]], np.uint8)).save(paths[2] / "a.jpg.png")
            write_map(paths[0] / "a.jpg.geometric.bin", [0, np.nan, .5, .6])
            out = dense / "report.json"
            subprocess.run([sys.executable, str(TOOLS / "dense_stereo.py"), str(dense),
                            "--object-masks", str(paths[2]), "--object-report", str(out)],
                           check=True, capture_output=True, text=True)
            r = json.loads(out.read_text(encoding="utf-8"))
            self.assertEqual(r["missing_masks"], ["b.jpg"])
            self.assertEqual(r["views"]["a.jpg"], {
                "object_pixels": 2, "background_pixels": 2,
                "maps": {"photometric": None, "geometric": {"object_valid": 0, "background_valid": 2}}})
            Image.new("L", (3, 2), 255).save(paths[2] / "a.jpg.png")
            with self.assertRaisesRegex(ValueError, "undistorted image grid"):
                dense_stereo.object_report(dense, paths[2])

    def test_overlays_match_object_mask_and_depth_pixels(self):
        with TemporaryDirectory() as tmp:
            dense = Path(tmp)
            for path in ("stereo/depth_maps/sub", "images/sub", "masks/sub"):
                (dense / path).mkdir(parents=True)
            (dense / "stereo/fusion.cfg").write_text("sub/a.jpg\n", encoding="utf-8")
            Image.new("RGB", (2, 2), (36, 54, 72)).save(dense / "images/sub/a.jpg")
            Image.fromarray(np.array([[255, 255], [0, 255]], np.uint8)).save(dense / "masks/sub/a.jpg.png")
            write_map(dense / "stereo/depth_maps/sub/a.jpg.geometric.bin", [1, np.nan, 1, 0])
            output = dense / "report.json"
            overlays = dense / "overlays"
            command = [sys.executable, str(TOOLS / "dense_stereo.py"), str(dense),
                       "--object-masks", str(dense / "masks"), "--object-report", str(output),
                       "--object-overlays", str(overlays)]
            subprocess.run(command, check=True, capture_output=True)
            maps = json.loads(output.read_text())["views"]["sub/a.jpg"]["maps"]
            self.assertIsNone(maps["photometric"])
            path = overlays / maps["geometric"]["overlay"]
            with Image.open(dense / "images/sub/a.jpg") as photo, Image.open(path) as preview:
                rgb, pixels = np.array(photo), np.array(preview)
            np.testing.assert_array_equal(pixels[0, 0], (rgb[0, 0] + 2 * np.array(
                dense_stereo.OBJECT_VALID_RGB)) // 3)
            np.testing.assert_array_equal(pixels[0, 1], (rgb[0, 1] + 2 * np.array(
                dense_stereo.OBJECT_MISSING_RGB)) // 3)
            np.testing.assert_array_equal(pixels[1, 0], rgb[1, 0])
            np.testing.assert_array_equal(pixels[1, 1], pixels[0, 1])
            self.assertEqual(list(overlays.rglob("*.png")), [path])
            before = path.read_bytes()
            output.unlink()
            rerun = subprocess.run(command, check=False, capture_output=True)
            self.assertNotEqual(rerun.returncode, 0)
            self.assertIn(b"Overlay directory already exists", rerun.stderr)
            self.assertEqual(path.read_bytes(), before)
            self.assertFalse(output.exists())

    def test_bad_map_does_not_publish_partial_overlays(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for directory in ("images", "masks", "stereo/depth_maps"):
                (root / directory).mkdir(parents=True)
            (root / "stereo/fusion.cfg").write_text("a.jpg\n", encoding="utf-8")
            Image.new("RGB", (2, 2)).save(root / "images/a.jpg")
            Image.new("L", (2, 2), 255).save(root / "masks/a.jpg.png")
            write_map(root / "stereo/depth_maps/a.jpg.photometric.bin", [1, 1, 1, 1])
            write_map(root / "stereo/depth_maps/a.jpg.geometric.bin", [1], width=1, height=1)
            output, overlays = root / "output.json", root / "preview"
            with self.assertRaisesRegex(ValueError, "same pixel grid"):
                dense_stereo.write_object_report(root, root / "masks", output, overlays)
            self.assertFalse(output.exists())
            self.assertFalse(overlays.exists())
            self.assertEqual(sorted(p.name for p in root.iterdir()), ["images", "masks", "stereo"])

    def test_rejects_truncated_depth_map(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "truncated.bin"
            write_map(path, [0])
            with self.assertRaisesRegex(ValueError, "size"):
                dense_stereo.read_coverage(path)

    def test_fusion_uses_explicit_input_and_thresholds(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / "result.ply"
            output_data = b"ply\nformat binary_little_endian 1.0\nelement vertex 18\nend_header\n"

            def runner(_colmap, *args, log=None):
                self.assertIn("--input_type", args)
                self.assertEqual(args[args.index("--input_type") + 1], "photometric")
                self.assertEqual(args[args.index("--StereoFusion.min_num_pixels") + 1], 2)
                self.assertEqual(args[args.index("--StereoFusion.max_depth_error") + 1], 0.02)
                self.assertEqual(args[args.index("--StereoFusion.max_normal_error") + 1], 20)
                self.assertEqual(log, Path(tmp) / "result.fusion.log")
                output.write_bytes(output_data)

            with patch.object(dense_stereo, "run_colmap", side_effect=runner):
                self.assertEqual(dense_stereo.fuse("colmap", tmp, output, input_type="photometric",
                                                   min_support=2, max_depth_error=0.02,
                                                   max_normal_error=20), 18)
                with self.assertRaisesRegex(SystemExit, "already exists"):
                    dense_stereo.fuse("colmap", tmp, output)
            self.assertEqual(output.read_bytes(), output_data)

    def test_empty_fusion_does_not_run_poisson_and_depth_range_reaches_patchmatch(self):
        with TemporaryDirectory() as tmp:
            with (patch.object(dense_stereo, "run_colmap") as run,
                  patch.object(dense_stereo, "report_coverage"),
                  patch.object(dense_stereo, "fuse", return_value=0)):
                with self.assertRaisesRegex(SystemExit, "Poisson skipped"):
                    dense_stereo.run_dense("colmap", tmp, "images", "model", 1600,
                                           profile="weak-texture", depth_range=(0.2, 0.7))
            self.assertEqual([call.args[1] for call in run.call_args_list],
                             ["image_undistorter", "patch_match_stereo"])
            stereo = run.call_args.args
            for flag, value in [("window_radius", 9), ("geom_consistency", 1),
                                ("depth_min", 0.2), ("depth_max", 0.7)]:
                self.assertEqual(stereo[stereo.index(f"--PatchMatchStereo.{flag}") + 1], value)


if __name__ == "__main__":
    unittest.main()
