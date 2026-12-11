"""Refine a silhouette hull with a dense stereo cloud.

The hull (silhouette.py) is closed and clean but can only be too big: carving cannot see
concave parts or anything a silhouette hides. The dense cloud (COLMAP stereo) sees those,
but is noisy and has holes on plain, textureless plastic. So the hull is kept as the
surface and only moved along its normals to where the cloud agrees it really is; the
offsets are smoothed over the mesh so a few stray points cannot dent it.
"""
import argparse

import numpy as np
import open3d as o3d


def vertex_neighbours(mesh):
    tri = np.asarray(mesh.triangles)
    e = np.vstack([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]])
    e = np.vstack([e, e[:, ::-1]])
    return e[:, 0], e[:, 1]


def refine(hull, cloud, reach=0.006, out=0.0015, radius=0.0025, min_points=6, iters=60):
    hull = hull.filter_smooth_taubin(10)
    hull.compute_vertex_normals()
    v, n = np.asarray(hull.vertices), np.asarray(hull.vertex_normals)
    cloud = cloud.crop(o3d.geometry.AxisAlignedBoundingBox(v.min(0) - .01, v.max(0) + .01))
    cloud, _ = cloud.remove_statistical_outlier(20, 2.0)
    p = np.asarray(cloud.points)
    tree = o3d.geometry.KDTreeFlann(cloud)

    off = np.zeros(len(v))
    weight = np.zeros(len(v))
    for i in range(len(v)):
        k, idx, _ = tree.search_radius_vector_3d(v[i], reach)
        if k < min_points:
            continue
        d = p[np.asarray(idx)] - v[i]
        t = d @ n[i]
        r = np.linalg.norm(d - np.outer(t, n[i]), axis=1)
        t = t[(r < radius) & (t > -reach) & (t < out)]
        if len(t) >= min_points:
            off[i] = np.median(t)
            weight[i] = min(len(t), 30) / 30

    # spread the measured offsets to the vertices without data, then smooth them
    a, b = vertex_neighbours(hull)
    deg = np.bincount(a, minlength=len(v))
    known = weight > 0
    val = off.copy()
    for _ in range(iters):
        avg = np.bincount(a, weights=val[b], minlength=len(v)) / np.maximum(deg, 1)
        val = np.where(known, weight * off + (1 - weight) * avg, avg)
    for _ in range(10):
        val = 0.5 * val + 0.5 * np.bincount(a, weights=val[b], minlength=len(v)) / np.maximum(deg, 1)

    mesh = o3d.geometry.TriangleMesh(hull)
    mesh.vertices = o3d.utility.Vector3dVector(v + n * val[:, None])
    mesh = mesh.filter_smooth_taubin(5)
    mesh.compute_vertex_normals()
    print(f"{known.mean():.0%} of the hull backed by the cloud, offset median {np.median(val[known]) * 1000:.1f} mm, "
          f"deepest {val.min() * 1000:.1f} mm")
    return mesh


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("hull")
    ap.add_argument("cloud")
    ap.add_argument("out")
    a = ap.parse_args()
    mesh = refine(o3d.io.read_triangle_mesh(a.hull), o3d.io.read_point_cloud(a.cloud))
    o3d.io.write_triangle_mesh(a.out, mesh)


if __name__ == "__main__":
    main()
