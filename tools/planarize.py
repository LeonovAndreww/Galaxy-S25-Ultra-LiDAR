"""Turn a scanned room into a cleaner, low-poly model: flat planes, straight walls.

    python tools/planarize.py mesh.ply out.ply [--faces 60000] [--snap 0.03] [--crumb 0.004]

Finds planar patches (desk, walls, floor, sides of boxes), snaps their normals to
gravity and to the main wall direction when they are close, flattens the mesh
vertices that belong to each patch onto it, then decimates. Flat areas collapse
into a few large triangles; everything that is not flat is only smoothed.
"""
import sys
import numpy as np
import open3d as o3d

UP = np.array([0.0, 1.0, 0.0])  # ARCore world is gravity aligned


def option(name, default):
    return type(default)(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


def find_planes(pc, dist=0.012, min_pts=350, max_planes=60):
    """iterative RANSAC; each accepted plane is one connected patch with matching normals"""
    P = np.asarray(pc.points)
    N = np.asarray(pc.normals)
    free = np.ones(len(P), bool)
    planes = []  # (normal, d, indices)
    misses = 0
    while len(planes) < max_planes and misses < 8 and free.sum() > min_pts:
        idx = np.nonzero(free)[0]
        sub = pc.select_by_index(idx)
        model, inl = sub.segment_plane(dist, 3, 3000)
        n, d = np.array(model[:3]), model[3]
        inl = idx[np.asarray(inl)]
        inl = inl[np.abs(N[inl] @ n) > 0.8]
        best = None
        if len(inl) >= min_pts:
            lab = np.array(pc.select_by_index(inl).cluster_dbscan(0.03, 8))
            if (lab >= 0).any():
                big = np.argmax(np.bincount(lab[lab >= 0]))
                best = inl[lab == big]
        if best is None or len(best) < min_pts:
            # no usable patch here: retire these points so RANSAC looks elsewhere
            if not len(inl):
                break
            free[inl] = False
            misses += 1
            continue
        misses = 0
        # refit on the patch
        c = P[best].mean(0)
        _, _, vt = np.linalg.svd(P[best] - c, full_matrices=False)
        n = vt[2] * np.sign(vt[2] @ N[best].mean(0))
        planes.append([n, -n @ c, best])
        free[best] = False
    return planes


def manhattan(planes):
    """snap near-horizontal and near-vertical planes to gravity and the main wall direction"""
    walls = [(p, len(p[2])) for p in planes if abs(p[0] @ UP) < 0.2]
    yaw0 = None
    if walls:
        # dominant heading, modulo 90 degrees, weighted by patch size
        ang = np.array([np.arctan2(p[0][2], p[0][0]) for p, _ in walls])
        w = np.array([s for _, s in walls], float)
        z = np.sum(w * np.exp(4j * ang))
        yaw0 = np.angle(z) / 4
    for p in planes:
        n = p[0]
        if abs(n @ UP) > 0.97:
            m = UP * np.sign(n @ UP)
        elif abs(n @ UP) < 0.2:
            h = np.array([n[0], 0, n[2]])
            h /= np.linalg.norm(h)
            m = h
            if yaw0 is not None:
                a = np.arctan2(h[2], h[0])
                k = np.round((a - yaw0) / (np.pi / 2))
                snapped = yaw0 + k * np.pi / 2
                if abs(a - snapped) < np.radians(8):
                    m = np.array([np.cos(snapped), 0, np.sin(snapped)])
        else:
            continue
        p[0] = m
    return planes


def merge_levels(planes, P, tol=0.012):
    """patches with the same normal and nearly the same offset share one exact plane"""
    for p in planes:
        p[1] = -np.median(P[p[2]] @ p[0])
    order = sorted(range(len(planes)), key=lambda i: -len(planes[i][2]))
    for a in order:
        for b in order:
            if a == b:
                continue
            pa, pb = planes[a], planes[b]
            if len(pb[2]) <= len(pa[2]) and pa[0] @ pb[0] > 0.9995 and abs(pa[1] - pb[1]) < tol:
                pb[1] = pa[1]
    return planes


def main():
    src, out = sys.argv[1], sys.argv[2]
    faces = option("--faces", 60000)
    snap = option("--snap", 0.03)
    crumb_area = option("--crumb", 0.004)
    mesh = o3d.io.read_triangle_mesh(src)
    mesh = mesh.filter_smooth_taubin(number_of_iterations=8)
    mesh.compute_vertex_normals()

    pc = mesh.sample_points_uniformly(len(mesh.triangles)).voxel_down_sample(0.01)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.04, max_nn=30))
    P = np.asarray(pc.points)
    planes = merge_levels(manhattan(find_planes(pc)), P)
    label = np.full(len(P), -1)
    for k, p in enumerate(planes):
        label[p[2]] = k
    print(f"{len(planes)} planes, {np.mean(label >= 0) * 100:.0f}% of the surface is flat")
    if "-v" in sys.argv:
        for k, p in enumerate(planes):
            q = P[p[2]]
            print(f"  {k:2d} n=({p[0][0]:+.2f} {p[0][1]:+.2f} {p[0][2]:+.2f}) d={p[1]:+.3f} pts {len(q):5d} "
                  f"from {np.round(q.min(0), 2)} to {np.round(q.max(0), 2)}")
        rng = np.random.default_rng(1)
        pal = rng.uniform(0.2, 1, (len(planes), 3))
        dbg = o3d.geometry.PointCloud(pc)
        dbg.colors = o3d.utility.Vector3dVector(np.where(label[:, None] >= 0, pal[label], 0.1))
        o3d.io.write_point_cloud(out[:-4] + "_labels.ply", dbg)

    V = np.asarray(mesh.vertices).copy()
    VN = np.asarray(mesh.vertex_normals)
    tree = o3d.geometry.KDTreeFlann(pc)
    flat = np.zeros(len(V), bool)
    for i, v in enumerate(V):
        k, idx, d2 = tree.search_knn_vector_3d(v, 1)
        if not k or d2[0] > 0.02 ** 2:
            continue
        lab = label[idx[0]]
        if lab < 0:
            continue
        n, d = planes[lab][0], planes[lab][1]
        r = v @ n + d
        if abs(r) < snap and abs(VN[i] @ n) > 0.3:
            V[i] = v - r * n
            flat[i] = True
    mesh.vertices = o3d.utility.Vector3dVector(V)
    print(f"flattened {flat.mean() * 100:.0f}% of the vertices")

    # crumbs: small bumpy bits left between flat areas (noise, ghost copies)
    tri = np.asarray(mesh.triangles)
    rough = ~flat[tri].all(1)
    sub = o3d.geometry.TriangleMesh(mesh.vertices, o3d.utility.Vector3iVector(tri[rough]))
    lab, cnt, area = sub.cluster_connected_triangles()
    lab = np.asarray(lab)
    ext = np.zeros((len(cnt), 3))
    lo = np.full((len(cnt), 3), np.inf)
    hi = np.full((len(cnt), 3), -np.inf)
    corners = V[tri[rough]]
    np.minimum.at(lo, lab, corners.min(1))
    np.maximum.at(hi, lab, corners.max(1))
    ext = np.max(hi - lo, 1)
    area = np.asarray(area)
    crumb = (area < crumb_area) | ((area < crumb_area * 4) & (ext < 0.06))
    drop = np.zeros(len(tri), bool)
    drop[np.nonzero(rough)[0][crumb[lab]]] = True
    mesh.remove_triangles_by_mask(drop)
    mesh.remove_unreferenced_vertices()
    print(f"removed {crumb.sum()} crumbs ({drop.mean() * 100:.0f}% of the triangles)")

    mesh = mesh.simplify_quadric_decimation(faces)
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    labels, counts, _ = mesh.cluster_connected_triangles()
    counts = np.asarray(counts)
    mesh.remove_triangles_by_mask(counts[np.asarray(labels)] < 40)
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(out, mesh)
    print(f"{len(mesh.triangles)} triangles -> {out}")


if __name__ == "__main__":
    main()
