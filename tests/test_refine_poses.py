import gzip
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

TOOLS = Path(__file__).resolve().parents[1] / "tools"


def write_scan(path, depth):
    with gzip.open(path, "wb") as out:
        out.write(b"\x00\x06S25RAW" + struct.pack(">iifq", 1, 1, 60, 0))
        if depth:
            out.write(b"D" + struct.pack(">qii11f", 101, 2, 2, 10, 10, .5, .5, 0, 0, 0, 0, 0, 0, 1))
            out.write(b"\0" * 13)
        out.write(b"E")


class ShortScanTest(unittest.TestCase):
    def setUp(self):
        try:
            import open3d  # noqa: F401
        except ModuleNotFoundError as error:
            if error.name != "open3d":
                raise
            self.skipTest("Open3D is required for the pose CLI")

    def test_short_scan_serializes_a_valid_identity_correction(self):
        with TemporaryDirectory() as tmp:
            raw, poses = Path(tmp) / "short.s25raw", Path(tmp) / "poses.npz"
            write_scan(raw, depth=True)
            result = subprocess.run([sys.executable, str(TOOLS / "refine_poses.py"), raw, poses],
                                    check=True, text=True, capture_output=True)
            self.assertIn("keeping ARCore poses", result.stdout)
            with np.load(poses) as data:
                np.testing.assert_array_equal(data["ts"], [101])
                np.testing.assert_array_equal(data["T"], np.eye(4)[None])

    def test_photo_only_scan_fails_before_creating_pipeline_output(self):
        with TemporaryDirectory() as tmp:
            raw, output = Path(tmp) / "empty.s25raw", Path(tmp) / "output"
            write_scan(raw, depth=False)
            result = subprocess.run([sys.executable, str(TOOLS / "pipeline.py"), raw, output],
                                    text=True, capture_output=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("No ARCore depth frames", result.stderr)
            self.assertFalse(output.exists())


if __name__ == "__main__":
    unittest.main()
