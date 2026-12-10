"""Trim a Poisson mesh using the fused stereo cloud, without rerunning COLMAP."""

import argparse
import math
from pathlib import Path

import numpy as np
import open3d as o3d


DEFAULT_DISTANCE = 0.01
DEFAULT_MIN_SAMPLES = 3


def _validate(distance, min_samples, faces):
    if not math.isfinite(distance) or distance <= 0:
        raise ValueError("Support distance must be positive and finite")
    if min_samples < 1 or faces < 1:
        raise ValueError("Minimum samples and face budget must be positive")


def trim(mesh, cloud, distance=DEFAULT_DISTANCE, min_samples=DEFAULT_MIN_SAMPLES, faces=300000):
    """Remove unsupported Poisson geometry, then count samples per connected surface.

    Triangle count is a property of the tessellation, not the amount of stereo evidence.
    Assign each distinct fused point to its closest triangle (at most one component),
    counting only points within the metric support distance. This also stops one fused
    point from supporting a whole cluster of nearby vertices.
    """
    _validate(distance, min_samples, faces)
    if not len(mesh.triangles) or not np.isfinite(np.asarray(mesh.vertices)).all():
        raise ValueError("Poisson mesh has no triangles or contains non-finite coordinates")
    points = np.asarray(cloud.points)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError("Fused cloud is empty or contains non-finite coordinates")

    mesh = o3d.geometry.TriangleMesh(mesh)
    mesh.remove_duplicated_vertices().remove_duplicated_triangles().remove_degenerate_triangles()
    vertices = o3d.geometry.PointCloud(mesh.vertices)
    distances = np.asarray(vertices.compute_point_cloud_distance(cloud))
    mesh.remove_vertices_by_mask(distances > distance)
    mesh.remove_unreferenced_vertices()
    if not len(mesh.triangles):
        raise ValueError("No triangles within the support distance of the fused cloud")

    components, counts, _ = mesh.cluster_connected_triangles()
    labels = np.asarray(components)
    votes = np.zeros(len(counts), dtype=np.int64)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    points = np.unique(points, axis=0).astype(np.float32)
    for start in range(0, len(points), 65536):
        batch = points[start:start + 65536]
        hit = scene.compute_closest_points(o3d.core.Tensor(batch))
        delta = hit["points"].numpy() - batch
        supported = np.einsum("ij,ij->i", delta, delta) <= distance * distance
        triangles = hit["primitive_ids"].numpy()[supported]
        votes += np.bincount(labels[triangles], minlength=len(counts))
    keep = votes >= min_samples
    print(f"  stereo support: {np.count_nonzero(keep)}/{len(counts)} mesh components kept", flush=True)
    mesh.remove_triangles_by_mask(~keep[labels])
    mesh.remove_unreferenced_vertices()
    if not len(mesh.triangles):
        raise ValueError(f"No mesh components have at least {min_samples} nearby fused points")
    if len(mesh.triangles) > faces:
        mesh = mesh.simplify_quadric_decimation(faces)
        if not len(mesh.triangles):
            raise ValueError("Face budget removed every triangle")
    mesh.compute_vertex_normals()
    return mesh


def write_supported_mesh(mesh_path, cloud_path, output, **kwargs):
    output = Path(output)
    if output.suffix.lower() != ".ply":
        raise ValueError("Mesh output must be a .ply file")
    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    mesh = o3d.io.read_triangle_mesh(str(mesh_path))
    cloud = o3d.io.read_point_cloud(str(cloud_path))
    mesh = trim(mesh, cloud, **kwargs)
    if not o3d.io.write_triangle_mesh(str(output), mesh, write_vertex_normals=False):
        raise ValueError(f"Could not write mesh: {output}")
    return len(mesh.triangles)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("poisson_mesh")
    parser.add_argument("fused_cloud")
    parser.add_argument("output")
    parser.add_argument("--distance", type=float, default=DEFAULT_DISTANCE,
                        help="Maximum distance in metres (default: %(default)s)")
    parser.add_argument("--min-samples", type=int, default=DEFAULT_MIN_SAMPLES,
                        help="Minimum distinct fused points per component (default: %(default)s)")
    parser.add_argument("--faces", type=int, default=300000)
    args = parser.parse_args()
    try:
        count = write_supported_mesh(args.poisson_mesh, args.fused_cloud, args.output,
                                     distance=args.distance, min_samples=args.min_samples, faces=args.faces)
    except ValueError as error:
        raise SystemExit(str(error)) from error
    print(f"  object mesh: {count:,} triangles")


if __name__ == "__main__":
    main()
