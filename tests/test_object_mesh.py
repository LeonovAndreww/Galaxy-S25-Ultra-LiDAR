import subprocess
import sys
from pathlib import Path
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
    from object_mesh import trim, write_supported_mesh
    from reconstruct import clean


def patch_mesh(x, steps):
    coordinates = np.linspace(x, x + 0.006, steps + 1)
    vertices = [(a, b, -0.5) for a in coordinates for b in coordinates - x]
    triangles = []
    for i in range(steps):
        for j in range(steps):
            a = (steps + 1) * i + j
            b = a + steps + 1
            triangles.extend([(a, b, a + 1), (a + 1, b, b + 1)])
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                    o3d.utility.Vector3iVector(triangles))


def fixture():
    detail = patch_mesh(0, 1)
    island = patch_mesh(0.1, 40)
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(
        np.vstack([np.asarray(detail.vertices), [[0.103, 0.003, -0.5]] * 4])))
    return detail + island, cloud


@unittest.skipIf(o3d is None, "Open3D is required for mesh regression tests")
class ObjectMeshTest(unittest.TestCase):
    def test_preserves_small_supported_detail_not_dense_one_point_island(self):
        mesh, cloud = fixture()
        # All vertices of both components are within 1 cm of a cloud point.
        old = clean(o3d.geometry.TriangleMesh(mesh), min_triangles=2000)
        self.assertEqual(len(old.triangles), 3200)
        self.assertGreater(old.get_min_bound()[0], 0.09)

        result = trim(mesh, cloud)
        self.assertEqual(len(result.triangles), 2)
        self.assertLess(result.get_max_bound()[0], 0.01)
        self.assertEqual(len(mesh.triangles), 3202)  # source is unmodified

    def test_rejects_empty_cloud_and_reports_no_supported_surface(self):
        mesh = patch_mesh(0, 1)
        with self.assertRaisesRegex(ValueError, "Fused cloud is empty"):
            trim(mesh, o3d.geometry.PointCloud())
        distant = o3d.geometry.PointCloud(o3d.utility.Vector3dVector([(0.1, 0, -0.5)]))
        with self.assertRaisesRegex(ValueError, "No triangles within"):
            trim(mesh, distant)
        duplicate = o3d.geometry.PointCloud(o3d.utility.Vector3dVector([(0, 0, -0.5)] * 4))
        with self.assertRaisesRegex(ValueError, "at least 3 nearby fused points"):
            trim(mesh, duplicate)

    def test_cli_writes_supported_output_from_existing_plys(self):
        mesh, cloud = fixture()
        with TemporaryDirectory() as tmp:
            dense, fused, output = [str(Path(tmp) / f"{name}.ply")
                                    for name in ("poisson", "fused", "object")]
            self.assertTrue(o3d.io.write_triangle_mesh(dense, mesh))
            self.assertTrue(o3d.io.write_point_cloud(fused, cloud))
            result = subprocess.run([sys.executable, str(TOOLS / "object_mesh.py"), dense, fused, output],
                                    check=True, capture_output=True, text=True)
            self.assertIn("1/2 mesh components kept", result.stdout)
            self.assertEqual(len(o3d.io.read_triangle_mesh(output).triangles), 2)
            with self.assertRaisesRegex(ValueError, "Output already exists"):
                write_supported_mesh(dense, fused, output)


if __name__ == "__main__":
    unittest.main()
