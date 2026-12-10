"""Shape of a single object from its silhouettes (visual hull).

    python tools/silhouette.py out/colmap out/object_hull.ply [--fused out/colmap/fused.ply]
        [--voxel 0.001] [--agree 0.9] [--model sam-vit-base]

Stereo needs surface texture; a black or glossy object (a mouse, headphones) has none, but
its outline is easy to find in every photo. The scan circles the object, so the point all
cameras look at is the object: SAM cuts it out of each photo starting from that point,
and a voxel survives only if most photos that see it show it inside the outline. The
support (desk, bed) is found as the main plane of the stereo cloud and cut off.
Memory is bounded: voxels are projected in chunks and the grid is capped.
"""
import argparse
import os

import numpy as np
from PIL import Image

MAX_VOXELS = 6_000_000
SCALE = 4  # masks at a quarter of the photo size


def qmat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_model(model):
    cams = {}
    for line in open(os.path.join(model, "cameras.txt")):
        v = line.split()
        if v and not line.startswith("#"):
            cams[v[0]] = (int(v[2]), int(v[3]), *map(float, v[4:8]))
    views = []
    lines = [l for l in open(os.path.join(model, "images.txt")) if l.strip() and not l.startswith("#")]
    for v in (l.split() for l in lines[::2]):
        w, h, fx, fy, cx, cy = cams[v[8]]
        views.append(dict(name=v[9], R=qmat(*map(float, v[1:5])), t=np.array(list(map(float, v[5:8]))),
                          w=w, h=h, K=(fx, fy, cx, cy)))
    return views


def project(view, X, scale=1):
    Y = X @ view["R"].T + view["t"]
    z = Y[:, 2]
    fx, fy, cx, cy = view["K"]
    zs = np.maximum(z, 1e-6)
    return (fx * Y[:, 0] / zs + cx) / scale, (fy * Y[:, 1] / zs + cy) / scale, z


def look_point(views):
    """least-squares point closest to every camera's optical axis"""
    A, b = np.zeros((3, 3)), np.zeros(3)
    for v in views:
        c = -v["R"].T @ v["t"]
        d = v["R"][2]  # optical axis in world
        P = np.eye(3) - np.outer(d, d)
        A += P
        b += P @ c
    return np.linalg.solve(A, b)


def ray_point(views, masks_):
    """least-squares point closest to the rays through the centres of compact masks"""
    A, b, used = np.zeros((3, 3)), np.zeros(3), 0
    for v, m in zip(views, masks_):
        if not 0.003 < m.mean() < 0.25:
            continue
        ys, xs = np.nonzero(m)
        fx, fy, cx, cy = v["K"]
        d = v["R"].T @ np.array([(xs.mean() * SCALE - cx) / fx, (ys.mean() * SCALE - cy) / fy, 1.0])
        d /= np.linalg.norm(d)
        P = np.eye(3) - np.outer(d, d)
        A += P
        b += P @ (-v["R"].T @ v["t"])
        used += 1
    return (np.linalg.solve(A, b) if used >= 3 else None), used


def masks(views, images, seed, model_name, cache):
    import torch
    from transformers import SamModel, SamProcessor
    if cache:
        os.makedirs(cache, exist_ok=True)
    proc = model = None
    out = []
    for v in views:
        path = os.path.join(cache, v["name"] + ".png") if cache else None
        if path and os.path.exists(path):
            out.append(np.asarray(Image.open(path)) > 127)
            continue
        if model is None:
            proc = SamProcessor.from_pretrained("facebook/" + model_name)
            model = SamModel.from_pretrained("facebook/" + model_name).eval()
            torch.set_num_threads(max(1, os.cpu_count() - 1))
        img = Image.open(os.path.join(images, v["name"])).convert("RGB")
        img = img.resize((v["w"] // SCALE, v["h"] // SCALE))
        u, w, z = project(v, seed[None], SCALE)
        inputs = proc(img, input_points=[[[float(u[0]), float(w[0])]]], return_tensors="pt")
        with torch.no_grad():
            res = model(**inputs)
        m = proc.image_processor.post_process_masks(res.pred_masks, inputs["original_sizes"],
                                                    inputs["reshaped_input_sizes"])[0][0].numpy()
        score = res.iou_scores[0, 0].numpy()
        # SAM offers part, object and object-with-surroundings: take the largest confident
        # one that is still small enough not to be the support under the object
        area = m.reshape(3, -1).mean(1)
        good = [i for i in range(3) if score[i] > 0.7 and area[i] < 0.25] or [int(np.argmax(score))]
        k = max(good, key=lambda i: area[i])
        if path:
            Image.fromarray((m[k] * 255).astype(np.uint8)).save(path)
        out.append(m[k])
        print(f"  mask {v['name']}: {area[k]:.1%} of the photo, score {score[k]:.2f}", flush=True)
    return out


def carve(views, M, lo, hi, step, agree, keep_above):
    dims = np.ceil((hi - lo) / step).astype(int)
    if np.prod(dims) > MAX_VOXELS:
        raise SystemExit(f"grid {dims} too large for {step * 1000:.1f} mm voxels")
    axes = [lo[i] + step * (np.arange(dims[i]) + .5) for i in range(3)]
    X = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    seen = np.zeros(len(X), np.int16)
    inside = np.zeros(len(X), np.int16)
    for v, m in zip(views, M):
        H, W = m.shape
        for s in range(0, len(X), 1_000_000):
            u, w, z = project(v, X[s:s + 1_000_000], SCALE)
            ok = (z > .03) & (u >= 0) & (u < W) & (w >= 0) & (w < H)
            idx = np.nonzero(ok)[0]
            seen[s + idx] += 1
            inside[s + idx] += m[w[idx].astype(int), u[idx].astype(int)]
    occ = (seen >= max(5, 0.3 * len(views))) & (inside >= agree * seen) & keep_above(X)
    return occ.reshape(dims), axes


def sparse_points(model):
    rows = [l.split() for l in open(os.path.join(model, "points3D.txt")) if l.strip() and not l.startswith("#")]
    return np.array([list(map(float, r[1:4])) for r in rows])


def support_plane(fused, seed, radius=0.25):
    import open3d as o3d
    if isinstance(fused, np.ndarray):
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(fused))
    else:
        pc = o3d.io.read_point_cloud(fused)
    P = np.asarray(pc.points)
    near = np.linalg.norm(P - seed, axis=1) < radius
    pc = pc.select_by_index(np.nonzero(near)[0])
    plane, _ = pc.segment_plane(0.004, 3, 2000)
    n, d = np.array(plane[:3]), plane[3]
    return n, d


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("work", help="COLMAP work dir of photogrammetry.py (sparse/aligned, images)")
    ap.add_argument("out")
    ap.add_argument("--fused")
    ap.add_argument("--voxel", type=float, default=0.001)
    ap.add_argument("--agree", type=float, default=0.9)
    ap.add_argument("--size", type=float, default=0.35, help="search cube around the object, m")
    ap.add_argument("--model", default="sam-vit-base")
    a = ap.parse_args()
    import open3d as o3d
    from skimage import measure

    views = read_model(os.path.join(a.work, "sparse", "aligned"))
    seed = look_point(views)
    print(f"{len(views)} photos, cameras look at {np.round(seed, 3)}", flush=True)
    images = os.path.join(a.work, "images")
    cache = os.path.join(a.work, "masks")
    if not os.path.isdir(cache):
        # the cameras aim near the object, not at its middle: move the prompt to the
        # point where the centres of the outlines agree, twice, on every fourth photo
        for _ in range(2):
            new, used = ray_point(views[::4], masks(views[::4], images, seed, a.model, None))
            if new is None or np.linalg.norm(new - seed) > a.size / 2:
                break
            print(f"  prompt moved {np.linalg.norm(new - seed) * 1000:.0f} mm ({used} outlines)", flush=True)
            seed = new
    M = masks(views, images, seed, a.model, cache)
    fused = a.fused or os.path.join(a.work, "fused.ply")
    if not os.path.exists(fused):
        fused = sparse_points(os.path.join(a.work, "sparse", "aligned"))
    if len(fused):
        n, d = support_plane(fused, seed)
        cams = np.mean([-v["R"].T @ v["t"] for v in views], 0)
        if cams @ n + d < 0:
            n, d = -n, -d
        keep = lambda X: X @ n + d > 0.0015
        print(f"  support plane {np.round(n, 3)}", flush=True)
    else:
        keep = lambda X: np.ones(len(X), bool)
    half = a.size / 2
    # a few outlines are wrong (SAM took the cable, a shadow or the sheet): carve loosely,
    # score each photo by how much of that rough shape its outline covers, drop the bad ones
    occ, axes = carve(views, M, seed - half, seed + half, 0.005, 0.6, keep)
    X = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)[occ.ravel()]
    score = []
    for v, m in zip(views, M):
        u, w, z = project(v, X, SCALE)
        ok = (z > .03) & (u >= 0) & (u < m.shape[1]) & (w >= 0) & (w < m.shape[0])
        score.append(m[w[ok].astype(int), u[ok].astype(int)].mean() if ok.sum() > 20 else 0)
    good = [i for i, sc in enumerate(score) if sc >= 0.8]
    print(f"  {len(good)} of {len(views)} outlines agree with the rough shape", flush=True)
    views, M = [views[i] for i in good], [M[i] for i in good]
    occ, axes = carve(views, M, seed - half, seed + half, 0.005, a.agree, keep)
    idx = np.argwhere(occ)
    if not len(idx):
        raise SystemExit("nothing survived the silhouettes")
    lo = np.array([axes[i][idx[:, i].min()] for i in range(3)]) - 0.01
    hi = np.array([axes[i][idx[:, i].max()] for i in range(3)]) + 0.01
    print(f"  coarse object {np.round((hi - lo) * 1000)} mm", flush=True)
    occ, axes = carve(views, M, lo, hi, a.voxel, a.agree, keep)
    # keep the largest connected piece
    import open3d as o3d
    vol = np.pad(occ, 1).astype(np.float32)
    verts, faces, _, _ = measure.marching_cubes(vol, 0.5)
    verts = (verts - 1) * a.voxel + lo
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(faces[:, ::-1].copy()))
    tri_cl, counts, _ = mesh.cluster_connected_triangles()
    mesh.remove_triangles_by_mask(np.asarray(tri_cl) != int(np.argmax(counts)))
    mesh.remove_unreferenced_vertices()
    mesh = mesh.filter_smooth_taubin(30)
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(a.out, mesh)
    V = np.asarray(mesh.vertices)
    print(f"done: {a.out}, {len(mesh.triangles):,} triangles, box {np.round((V.max(0) - V.min(0)) * 1000)} mm")


if __name__ == "__main__":
    main()
