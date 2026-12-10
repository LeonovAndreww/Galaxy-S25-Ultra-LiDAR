import gzip
import io
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import numpy as np
from PIL import Image, ImageDraw

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
from photo_grid_audit import fit_grid


def jpeg(image):
    stream = io.BytesIO()
    image.save(stream, format="JPEG", quality=92)
    return stream.getvalue()


def fixture(path, pairs):
    header = struct.pack(">H6siifq", 6, b"S25RAW", 1, 0, 60, 0)
    records = bytearray(header)
    for tag, timestamp, image in pairs:
        encoded = jpeg(image)
        records += tag + struct.pack(">q11f", timestamp, 0, 0, 0, 0, 0, 0, 1,
                                     300, 354, 256, 192)
        if tag == b"H":
            records += struct.pack(">2i", *image.size)
        records += struct.pack(">i", len(encoded)) + encoded
    path.write_bytes(gzip.compress(records + b"E"))


def cli(path, *args):
    return json.loads(subprocess.check_output(
        [sys.executable, str(TOOLS / "photo_grid_audit.py"), str(path), *args], text=True))


class PhotoGridAuditTests(unittest.TestCase):
    def test_unique_pairs_are_exact_and_ambiguous_excluded(self):
        with tempfile.TemporaryDirectory() as temp:
            scan = Path(temp) / "pairs.s25raw"
            small, full = Image.new("L", (512, 384)), Image.new("L", (1024, 768))
            fixture(scan, [(b"P", 100, small), (b"P", 200, small), (b"P", 300, small),
                           (b"P", 300, small), (b"P", 0, small), (b"H", 100, full),
                           (b"H", 201, full), (b"H", 300, full), (b"H", 0, full)])
            report = cli(scan, "--count-only")
            self.assertEqual(report["exact_unique_pairs"], 1)
            self.assertEqual(report["ambiguous_shared_timestamps"], 1)
            self.assertEqual(report["measurements"], [])

    def test_an_empty_join_never_fabricates_nearest_pairs(self):
        with tempfile.TemporaryDirectory() as temp:
            scan = Path(temp) / "no-pairs.s25raw"
            fixture(scan, [(b"P", 1, Image.new("L", (512, 384)))])
            self.assertEqual(cli(scan)["exact_unique_pairs"], 0)

    def test_shift_and_vertical_scale_from_actual_jpeg_rasters(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV is optional")
        small = Image.new("L", (512, 384), 96)
        draw = ImageDraw.Draw(small)
        rng = np.random.default_rng(12)
        for x, y, r, color in zip(rng.integers(8, 504, 260), rng.integers(8, 376, 260),
                                  rng.integers(2, 11, 260), rng.integers(0, 255, 260)):
            draw.ellipse((x - r, y - r, x + r, y + r), fill=int(color))
        full = small.resize((1024, 768), Image.Resampling.BICUBIC)
        changed = Image.fromarray(cv2.warpAffine(
            np.asarray(small), np.array([[1., 0, 8], [0, .94, 13]]), small.size))
        with tempfile.TemporaryDirectory() as temp:
            scan = Path(temp) / "warped.s25raw"
            fixture(scan, [(b"P", 1, small), (b"H", 1, full), (b"P", 2, changed),
                           (b"H", 2, full)])
            a, b = cli(scan)["measurements"]
            self.assertEqual(a["status"], "measured")
            self.assertLess(a["nominal_error_px_p50_p90"][1], .8)
            self.assertEqual(b["status"], "measured")
            matrix = np.array(b["affine_from_nominal_small_to_recorded_small"])
            np.testing.assert_allclose(matrix[:, :2], [[1, 0], [0, .94]], atol=.004)
            np.testing.assert_allclose(matrix[:, 2], [8, 13], atol=.6)
            self.assertLess(b["affine_inlier_error_px_p50_p90"][1], .8)

    def test_bad_small_dimensions_report_only_that_pair(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV is optional")
        self.assertTrue(hasattr(cv2, "SIFT_create"))
        with tempfile.TemporaryDirectory() as temp:
            scan = Path(temp) / "mismatched.s25raw"
            fixture(scan, [(b"P", 1, Image.new("L", (512, 383))),
                           (b"H", 1, Image.new("L", (1024, 768))),
                           (b"P", 2, Image.new("L", (512, 384))),
                           (b"H", 2, Image.new("L", (1024, 768)))])
            rows = cli(scan)["measurements"]
            self.assertEqual([r["status"] for r in rows],
                             ["invalid_image", "insufficient_matches"])

    def test_clustered_matches_do_not_validate_the_image(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV is optional")
        rng = np.random.default_rng(2)
        a = rng.uniform(10, 45, (32, 2)).astype("float32")
        report = fit_grid(cv2, a, a + 5, (512, 384))
        self.assertEqual(report["status"], "insufficient_spatial_coverage")
