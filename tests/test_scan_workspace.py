import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from scan_workspace import create_output


class OutputDirectoryTest(unittest.TestCase):
    def test_rejects_stale_images_and_poses_without_touching_them(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / "scan"
            create_output(output)
            cache = output / "poses.npz"
            cache.write_bytes(b"previous scan")
            with self.assertRaisesRegex(SystemExit, "Choose a new directory"):
                create_output(output)
            self.assertEqual(cache.read_bytes(), b"previous scan")
            self.assertEqual(list(output.iterdir()), [cache])

    def test_rejects_file_instead_of_directory(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / "file"
            output.touch()
            with self.assertRaisesRegex(SystemExit, "Output path already exists"):
                create_output(output)
            self.assertTrue(output.is_file())


if __name__ == "__main__":
    unittest.main()
