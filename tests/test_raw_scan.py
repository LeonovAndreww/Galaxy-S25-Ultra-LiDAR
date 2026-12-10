import gzip
import struct
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import s25raw


HEADER = b"\x00\x06S25RAW" + struct.pack(">iifq", 1, 1, 60, 0)
META = struct.pack(">q11f", 0, 0, 0, 0, 0, 0, 0, 1, 20, 20, 10, 10)


class RawScanTest(unittest.TestCase):
    def test_rejects_invalid_lengths_and_dimensions_before_reading_payload(self):
        cases = [
            (b"C" + struct.pack(">i", 65), "calibration"),
            (b"D" + struct.pack(">qii4f", 0, 65536, 65536, 10, 10, 5, 5), "depth"),
            (b"P" + META + struct.pack(">i", -1), "photo"),
            (b"H" + META + struct.pack(">iii", 4000, 3000, 40_000_001), "full photo"),
            (b"H" + META + struct.pack(">iii", -200, -200, 5), "full photo dimensions"),
        ]
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "capture.s25raw"
            for body, kind in cases:
                with self.subTest(kind=kind):
                    path.write_bytes(gzip.compress(HEADER + body))
                    with self.assertRaisesRegex(ValueError, f"bad {kind} size"):
                        s25raw.load(path)

    def test_truncated_record_keeps_previous_complete_photo(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "capture.s25raw"
            first = b"P" + META + struct.pack(">i", 4) + b"jpeg"
            cut = b"P" + META + struct.pack(">i", 4) + b"j"
            path.write_bytes(gzip.compress(HEADER + first + cut))
            self.assertEqual([p.jpeg for p in s25raw.load(path).photos], [b"jpeg"])


if __name__ == "__main__":
    unittest.main()
