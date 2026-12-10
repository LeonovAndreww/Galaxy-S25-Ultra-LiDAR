from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
try:
    import open3d as o3d
except ModuleNotFoundError as error:
    if error.name != "open3d":
        raise
    o3d = None
else:
    from floor import floor_height


@unittest.skipIf(o3d is None, "Open3D is required for floor regression tests")
class FloorTest(unittest.TestCase):
    def test_vertical_mesh_has_no_floor_and_cli_does_not_write_an_output(self):
        verts = np.array([[0, 0, 0], [0, 1, 0], [0, 1, 1]], dtype=float)
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts),
                                        o3d.utility.Vector3iVector([[0, 1, 2]]))
        mesh.compute_vertex_normals()
        self.assertIsNone(floor_height(verts, np.asarray(mesh.vertex_normals)))
        with TemporaryDirectory() as tmp:
            wall, out = Path(tmp) / "wall.ply", Path(tmp) / "out.ply"
            self.assertTrue(o3d.io.write_triangle_mesh(str(wall), mesh))
            result = subprocess.run([sys.executable, str(TOOLS / "floor.py"), wall, out],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 1)
            self.assertIn("No upward-facing surface", result.stderr)
            self.assertFalse(out.exists())

    def test_flat_floor_is_still_detected(self):
        verts = np.array([[0, -1, 0], [0, -1, 1], [1, -1, 0]])
        norms = np.tile([0, 1, 0], (3, 1))
        self.assertEqual(floor_height(verts, norms), -1.0)


if __name__ == "__main__":
    unittest.main()
