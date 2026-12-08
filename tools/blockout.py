"""Rebuild a scanned room the way one would block it out by hand.

    python tools/blockout.py mesh.ply out.ply [--grid 0.01] [--min-plane 0.12] [--max-edge 0.06]

Large planes (desk, walls, floor) are replaced by flat polygons cut from their
footprint on a grid. What stands on them is split into objects: an object whose
points sit close to their convex hull becomes that hull (a clean block or
wedge); anything else becomes a heavily simplified surface. Crumbs are dropped.
"""
import sys
import numpy as np
import open3d as o3d

from planarize import find_planes, manhattan, merge_levels, option


def shift(m, dy, dx):
    out = np.zeros_like(m)
    h, w = m.shape
    out[max(dy, 0):h + min(dy, 0), max(dx, 0):w + min(dx, 0)] = m[max(-dy, 0):h + min(-dy, 0), max(-dx, 0):w + min(-dx, 0)]
    return out


def dilate(m, r):
    out = m.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dy * dy + dx * dx <= r * r:
                out |= shift(m, dy, dx)
    return out


def erode(m, r):
    return ~dilate(~m, r)


def components(m):
    """4-connected labels without scipy: repeated min-propagation"""
    h, w = m.shape
    lab = np.where(m, np.arange(h * w).reshape(h, w), -1)
    big = h * w + 1
    while True:
        cur = np.where(lab >= 0, lab, big)
        nb = np.minimum.reduce([cur, shift(cur + 0, 1, 0) + (~shift(m, 1, 0)) * big,
                                shift(cur + 0, -1, 0) + (~shift(m, -1, 0)) * big,
                                shift(cur + 0, 0, 1) + (~shift(m, 0, 1)) * big,
                                shift(cur + 0, 0, -1) + (~shift(m, 0, -1)) * big])
        new = np.where(m, np.minimum(cur, nb), -1)
        if np.array_equal(new, lab):
            return lab
        lab = new


def fill_holes(m, max_cells):
    """fill enclosed holes smaller than max_cells"""
    holes = ~m
    lab = components(holes)
    border = set(np.unique(np.concatenate([lab[0], lab[-1], lab[:, 0], lab[:, -1]])))
    ids, cnt = np.unique(lab[lab >= 0], return_counts=True)
    out = m.copy()
    for i, c in zip(ids, cnt):
        if i not in border and c <= max_cells:
            out |= lab == i
    return out


def split_long(mesh, max_edge):
    """bisect triangles along their longest edge until every edge is short enough;
    on a flat polygon the T-junctions this leaves do not open cracks"""
    V = [v for v in np.asarray(mesh.vertices)]
    T = [t for t in np.asarray(mesh.triangles)]
    out = []
    while T:
        t = T.pop()
        p = [V[i] for i in t]
        e = [np.linalg.norm(p[(k + 1) % 3] - p[k]) for k in range(3)]
        k = int(np.argmax(e))
        if e[k] <= max_edge:
            out.append(t)
            continue
        a, b, c = t[k], t[(k + 1) % 3], t[(k + 2) % 3]
        V.append((V[a] + V[b]) / 2)
        m = len(V) - 1
        T += [np.array([a, m, c]), np.array([m, b, c])]
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.array(V)), o3d.utility.Vector3iVector(np.array(out)))


def plane_polygon(points, n, d, grid, min_area, max_edge=0.0, max_hole=0.03, close=3):
    """flat mesh covering the plane's footprint"""
    a = np.cross(n, [0, 1, 0] if abs(n[1]) < 0.9 else [1, 0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(n, a)
    o = -d * n
    uv = np.stack([(points - o) @ a, (points - o) @ b], 1)
    lo = uv.min(0) - 3 * grid
    ij = np.floor((uv - lo) / grid).astype(int)
    h, w = ij.max(0) + 4
    occ = np.zeros((h, w), bool)
    occ[ij[:, 0], ij[:, 1]] = True
    occ = erode(dilate(occ, close), close)
    occ = fill_holes(occ, int(max_hole / grid ** 2))
    lab = components(occ)
    ids, cnt = np.unique(lab[lab >= 0], return_counts=True)
    keep = np.isin(lab, ids[cnt * grid ** 2 >= min_area])
    ci, cj = np.nonzero(keep)
    if not len(ci):
        return None
    # one quad per cell, vertices shared on the grid corners
    vid = -np.ones((h + 1, w + 1), int)
    corners = np.concatenate([np.stack([ci + di, cj + dj], 1) for di in (0, 1) for dj in (0, 1)])
    uniq = np.unique(corners, axis=0)
    vid[uniq[:, 0], uniq[:, 1]] = np.arange(len(uniq))
    v00, v01, v10, v11 = vid[ci, cj], vid[ci, cj + 1], vid[ci + 1, cj], vid[ci + 1, cj + 1]
    tris = np.concatenate([np.stack([v00, v10, v11], 1), np.stack([v00, v11, v01], 1)])
    uvw = uniq * grid + lo
    verts = o + uvw[:, :1] * a + uvw[:, 1:] * b
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(tris))
    # make the winding face along n
    m.compute_triangle_normals()
    if np.asarray(m.triangle_normals)[0] @ n < 0:
        m.triangles = o3d.utility.Vector3iVector(tris[:, ::-1])
    target = max(200, len(tris) // 40)
    m = m.simplify_quadric_decimation(target, boundary_weight=50.0)
    return split_long(m, max_edge) if max_edge else m


def box(origin, ax, ay, az):
    """box spanned by three edge vectors from a corner, outward winding"""
    c = np.array([origin + i * ax + j * ay + k * az for i in (0, 1) for j in (0, 1) for k in (0, 1)])
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = [t for a, b, c_, d in quads for t in ((a, b, c_), (a, c_, d))]
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(c), o3d.utility.Vector3iVector(tris))
    if np.dot(np.cross(ax, ay), az) < 0:
        m.triangles = o3d.utility.Vector3iVector(np.asarray(tris)[:, ::-1])
    return m


def min_rect(xy):
    """minimum-area rectangle: angle, min corner, size (in the rotated frame)"""
    best = None
    for deg in np.arange(0, 90, 1.0):
        a = np.radians(deg)
        r = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
        q = xy @ r.T
        lo, hi = np.percentile(q, 2, 0), np.percentile(q, 98, 0)
        area = np.prod(hi - lo)
        if best is None or area < best[0]:
            best = (area, a, lo, hi)
    return best[1:]


def block(pts, floor_y, top=None, up=np.array([0.0, 1.0, 0.0])):
    """box standing on a horizontal surface at height floor_y, up to top (or the points' top)"""
    xz = pts[:, [0, 2]]
    a, lo, hi = min_rect(xz)
    ex = np.array([np.cos(a), 0, np.sin(a)])
    ez = np.array([-np.sin(a), 0, np.cos(a)])
    h = max((top if top is not None else np.percentile(pts[:, 1], 95)) - floor_y, 0.004)
    origin = lo[0] * ex + lo[1] * ez + floor_y * up
    return box(origin, ex * (hi[0] - lo[0]), up * h, ez * (hi[1] - lo[1]))


def panel(pts, n, thickness=0.006):
    """thin slab over the points of a tilted face"""
    a = np.cross(n, [0, 1, 0])
    a /= np.linalg.norm(a)
    b = np.cross(n, a)
    c = pts.mean(0)
    q = np.stack([(pts - c) @ a, (pts - c) @ b], 1)
    lo, hi = np.percentile(q, 2, 0), np.percentile(q, 98, 0)
    origin = c + lo[0] * a + lo[1] * b - n * thickness
    return box(origin, a * (hi[0] - lo[0]), b * (hi[1] - lo[1]), n * thickness)


def object_mesh(pts, normals, supports, grid):
    """blocks for things standing on a horizontal plane, a simplified surface otherwise"""
    bottom = np.percentile(pts[:, 1], 3)
    under = [y for y in supports if -0.03 < bottom - y < 0.1]
    ext = pts.max(0) - pts.min(0)
    small = max(ext[0], ext[2]) < 0.75 and ext[1] < 0.45
    if "-v" in sys.argv:
        c = pts.mean(0)
        print(f"  cluster at ({c[0]:+.2f} {c[1]:+.2f} {c[2]:+.2f}) size {np.round(ext, 2)} "
              f"{len(pts)} pts, support {'yes' if under else 'no'}")
    if under and small:
        y = max(under)
        parts = []
        rest = pts
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
        if len(pts) * grid ** 2 > 0.03 and ext[1] > 0.08:
            # a tall object may be a box with a tilted face standing on it (an open laptop's lid)
            cand = pts
            top_pts = None
            for _ in range(3):
                if len(cand) < 100:
                    break
                pcc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cand))
                model, inl = pcc.segment_plane(0.015, 3, 1000)
                n = np.array(model[:3]) / np.linalg.norm(model[:3])
                if "-v" in sys.argv:
                    print(f"    plane n=({n[0]:+.2f} {n[1]:+.2f} {n[2]:+.2f}) {len(inl)} of {len(pts)} pts")
                if abs(n[1]) < 0.9 and len(inl) > 0.15 * len(pts) and len(inl) * grid ** 2 > 0.025:
                    lid = cand[inl]
                    parts.append(panel(lid, n))
                    lp = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(lid))
                    near = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts)).compute_point_cloud_distance(lp))
                    rest = pts[near > 0.012]
                    if top_pts is not None:
                        rest = top_pts
                    break
                if abs(n[1]) > 0.95 and len(inl) > 0.25 * len(pts):
                    top_pts = cand[inl]
                cand = np.delete(cand, inl, 0)
        if len(rest) * grid ** 2 > 0.004:
            top = np.median(rest[:, 1]) if rest is not pts and len(parts) else None
            parts.append(block(rest, y, top))
        if parts:
            m = parts[0]
            for p in parts[1:]:
                m += p
            return m, "block"
    if len(pts) * grid ** 2 < 0.05:
        return None, None
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    pc.normals = o3d.utility.Vector3dVector(normals)
    mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=7)
    dens = np.asarray(dens)
    mesh.remove_vertices_by_mask(dens < np.quantile(dens, 0.2))
    tree = o3d.geometry.KDTreeFlann(pc)
    far = np.array([tree.search_knn_vector_3d(v, 1)[2][0] > 0.02 ** 2 for v in np.asarray(mesh.vertices)])
    mesh.remove_vertices_by_mask(far)
    mesh = mesh.simplify_quadric_decimation(max(60, len(pts) // 6))
    return mesh, "surface"


def main():
    src, out = sys.argv[1], sys.argv[2]
    grid = option("--grid", 0.01)
    min_plane = option("--min-plane", 0.12)
    mesh = o3d.io.read_triangle_mesh(src)
    mesh = mesh.filter_smooth_taubin(number_of_iterations=8)
    mesh.compute_vertex_normals()
    pc = mesh.sample_points_uniformly(len(mesh.triangles)).voxel_down_sample(grid)
    ref = np.asarray(pc.normals).copy()  # mesh normals point towards where the camera was
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.04, max_nn=30))
    N = np.asarray(pc.normals)
    N[np.sum(N * ref, 1) < 0] *= -1
    pc.normals = o3d.utility.Vector3dVector(N)
    P = np.asarray(pc.points)
    planes = merge_levels(manhattan(find_planes(pc)), P)

    # big planes, merged by level
    levels = {}
    for p in planes:
        key = (tuple(np.round(p[0], 4)), round(p[1], 4))
        levels.setdefault(key, []).append(p)
    used = np.zeros(len(P), bool)
    parts = []
    supports = []  # heights of upward-facing planes
    support_meshes = []
    for (n, d), group in sorted(levels.items(), key=lambda kv: -sum(len(p[2]) for p in kv[1])):
        n = np.array(n)
        count = sum(len(p[2]) for p in group)
        if count * grid ** 2 < min_plane:
            continue
        r = P @ n + d
        near = (np.abs(r) < 0.02) & (np.abs(N @ n) > 0.6) & ~used
        # stay on this plane's patches, not on another surface at the same level far away
        member = np.concatenate([p[2] for p in group])
        pcm = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[member]))
        dist = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[near])).compute_point_cloud_distance(pcm))
        sel = np.nonzero(near)[0][dist < 0.08]
        poly = plane_polygon(P[sel], n, d, grid, 0.02, option("--max-edge", 0.06))
        if poly is None:
            continue
        used[sel] = True
        # also claim points just above/below the polygon that belong to it (noise layers)
        parts.append(("plane", poly))
        if n[1] > 0.99:
            supports.append(-d)
            support_meshes.append(poly)
        print(f"plane n=({n[0]:+.2f} {n[1]:+.2f} {n[2]:+.2f}) area {len(sel) * grid ** 2:.2f} m2 "
              f"-> {len(poly.triangles)} triangles")

    # noise layers right next to a plane are not objects
    for kind, poly in list(parts):
        scene = o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(poly))
        dist = scene.compute_distance(o3d.core.Tensor(P.astype(np.float32))).numpy()
        used |= dist < 0.018

    rest = np.nonzero(~used)[0]
    # what stands on a desk or the floor: points above an upward plane's outline
    scene = o3d.t.geometry.RaycastingScene()
    for m in support_meshes:
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    rays = np.concatenate([P[rest], np.tile([0, -1, 0], (len(rest), 1))], 1).astype(np.float32)
    drop = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    above = drop < 0.45
    kinds = {"block": 0, "surface": 0}
    groups = [(rest[above], 0.02), (rest[~above], 0.025)]
    for gi, (ids, eps) in enumerate(groups):
        if not len(ids):
            continue
        lab = np.array(pc.select_by_index(ids).cluster_dbscan(eps, 6))
        for k in range(lab.max() + 1):
            idx = ids[lab == k]
            if len(idx) * grid ** 2 < 0.006:
                continue
            m, kind = object_mesh(P[idx], N[idx], supports if gi == 0 else [], grid)
            if m is not None and len(m.triangles):
                if kind == "block":
                    m = split_long(m, option("--max-edge", 0.06))
                parts.append((kind, m))
                kinds[kind] += 1
    print(f"objects: {kinds['block']} blocks, {kinds['surface']} simplified surfaces")

    out_mesh = o3d.geometry.TriangleMesh()
    for _, m in parts:
        out_mesh += m
    out_mesh.remove_degenerate_triangles()
    out_mesh.remove_unreferenced_vertices()
    out_mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(out, out_mesh)
    print(f"{len(out_mesh.triangles)} triangles -> {out}")


if __name__ == "__main__":
    main()
