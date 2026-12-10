"""Level the floor of a scanned room and drop what lies under it.

    python tools/floor.py mesh.ply out.ply [--band 0.15] [--below 0.03]

Glossy floors fool ARCore twice: seen at a shallow angle their depth bends, so
the floor comes out tilted and wavy, and they mirror the room, so reflections
land under the floor. ARCore's world is gravity aligned, so the floor is a level
plane: it is found as the lowest large group of upward-facing surface, the
mesh under it is removed, the floor patches are cut out and replaced by one
flat polygon with the holes filled.
"""
import sys
import numpy as np
import open3d as o3d

from blockout import plane_polygon
from planarize import option


def floor_height(V, N, min_share=0.08):
    """lowest height bin holding a large share of the upward-facing surface"""
    up = V[(N[:, 1] > 0.9) & np.isfinite(V[:, 1]), 1]
    if not len(up):
        return None
    lo, hi = np.percentile(up, 0.5), np.percentile(up, 99.5)
    hist, edges = np.histogram(up, bins=max(10, int((hi - lo) / 0.02)), range=(lo, hi))
    smooth = np.convolve(hist, np.ones(5), "same")
    for i in range(len(smooth)):
        if smooth[i] >= min_share * len(up) and smooth[i] >= smooth[max(i - 1, 0)] and smooth[i] >= smooth[min(i + 1, len(smooth) - 1)]:
            sel = (up >= edges[max(i - 3, 0)]) & (up <= edges[min(i + 4, len(edges) - 1)])
            return float(np.median(up[sel]))
    return float(lo)


def main():
    src, out = sys.argv[1], sys.argv[2]
    band = option("--band", 0.15)
    below = option("--below", 0.03)
    mesh = o3d.io.read_triangle_mesh(src)
    mesh.compute_vertex_normals()
    V = np.asarray(mesh.vertices)
    N = np.asarray(mesh.vertex_normals)
    y0 = floor_height(V, N)
    if y0 is None:
        raise SystemExit("No upward-facing surface supports a floor estimate")
    print(f"floor at y={y0:+.3f}")

    tri = np.asarray(mesh.triangles)
    ty = V[tri, 1]
    under = (ty < y0 - below).all(1)
    # floor patches: low, roughly upward faces (the bent floor is up to ~25 degrees off)
    fn = np.cross(V[tri[:, 1]] - V[tri[:, 0]], V[tri[:, 2]] - V[tri[:, 0]])
    fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
    floor = (np.abs(ty - y0) < band).all(1) & (fn[:, 1] > 0.9) & ~under
    print(f"removed {under.sum()} triangles under the floor, replaced {floor.sum()} floor triangles")

    # reflections sit under real floor, so their footprint is floor too
    pts = V[tri[floor | under]].reshape(-1, 3)
    mesh.remove_triangles_by_mask(under | floor)
    mesh.remove_unreferenced_vertices()
    # crumbs of the bent floor left just above the new one
    lab, cnt, area = mesh.cluster_connected_triangles()
    lab, area = np.asarray(lab), np.asarray(area)
    tri = np.asarray(mesh.triangles)
    V = np.asarray(mesh.vertices)
    top = np.full(len(area), -np.inf)
    np.maximum.at(top, lab, V[tri, 1].max(1))
    crumb = (top < y0 + band) & (area < 0.05)
    mesh.remove_triangles_by_mask(crumb[lab])
    mesh.remove_unreferenced_vertices()
    print(f"removed {crumb.sum()} crumbs above the floor")
    flat_pts = pts.copy()
    flat_pts[:, 1] = y0
    poly = plane_polygon(flat_pts, np.array([0.0, 1.0, 0.0]), -y0, 0.01, 0.05,
                         max_edge=option("--max-edge", 0.06), max_hole=0.5, close=5)
    if poly is not None:
        mesh += poly
    mesh.remove_degenerate_triangles()
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(out, mesh)
    print(f"{len(mesh.triangles)} triangles -> {out}")


if __name__ == "__main__":
    main()
