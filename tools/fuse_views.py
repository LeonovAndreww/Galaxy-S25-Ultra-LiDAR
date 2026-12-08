"""Fuse per-photo metric depth maps with a multi-view consistency check.

A depth map pixel survives only if at least `need` of its neighbouring photos see the same
surface there (their own depth agrees within a relative tolerance). This removes the floating
sheets single-image networks produce at object borders and in the background.

    python tools/fuse_views.py scan.s25raw out_dir maps_a.npz [maps_b.npz ...] [--arcore]

Each maps file holds one float16 depth map (metres, cropped photo size) per photo timestamp.
Results are appended to out_dir/results.tsv and written as coloured PLY.
"""
import io
import os
import sys
import time
from dataclasses import replace

import numpy as np
from PIL import Image

import s25raw
from compare_depth import rotation
from reconstruct import CROP, volume, integrate, edges, clean, colorize, holdout_error, save


def neighbours(photos, i, count=6, min_gap=0.03, max_angle=45):
    """nearby photos with some baseline and similar viewing direction"""
    fwd = [-rotation(p.q)[:, 2] for p in photos]
    best = []
    for j, p in enumerate(photos):
        if j == i:
            continue
        gap = np.linalg.norm(p.t - photos[i].t)
        ang = np.degrees(np.arccos(np.clip(fwd[i] @ fwd[j], -1, 1)))
        if gap < min_gap or ang > max_angle or gap > 0.6:
            continue
        best.append((gap / 0.1 + ang / 15, j))
    return [j for _, j in sorted(best)[:count]]


def consistent(photos, maps, i, nbrs, tol=0.02, need=2):
    p = photos[i]
    d = maps[i]
    h, w = d.shape
    v, u = np.nonzero(d > 0)
    z = d[v, u]
    cam = np.stack([(u + 0.5 - p.cx) / p.fx * z, -(v + 0.5 - p.cy) / p.fy * z, -z], 1)
    world = cam @ rotation(p.q).T + p.t
    votes = np.zeros(len(z), np.int32)
    for j in nbrs:
        q = photos[j]
        c = (world - q.t) @ rotation(q.q)
        zz = -c[:, 2]
        ok = zz > 0.05
        uu = q.fx * c[:, 0] / np.where(ok, zz, 1) + q.cx
        vv = -q.fy * c[:, 1] / np.where(ok, zz, 1) + q.cy
        ok &= (uu >= 0) & (uu < w - 1) & (vv >= 0) & (vv < h - 1)
        ref = np.zeros(len(z), np.float32)
        ref[ok] = maps[j][vv[ok].astype(int), uu[ok].astype(int)]
        agree = ok & (ref > 0) & (np.abs(ref - zz) < tol * zz + 0.004)
        votes += agree
    keep = np.zeros_like(d)
    m = votes >= need
    keep[v[m], u[m]] = d[v[m], u[m]]
    return keep, m.mean() if len(m) else 0


def fill_from(mesh, other_path, gap=0.012):
    """add the triangles of another mesh where this one has no surface within `gap`"""
    import open3d as o3d
    other = o3d.io.read_triangle_mesh(other_path)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    v = np.asarray(other.vertices)
    tri = np.asarray(other.triangles)
    cen = v[tri].mean(1).astype(np.float32)
    dist = scene.compute_distance(o3d.core.Tensor(cen)).numpy()
    keep = tri[dist > gap]
    n = len(mesh.vertices)
    merged = o3d.geometry.TriangleMesh(
        o3d.utility.Vector3dVector(np.concatenate([np.asarray(mesh.vertices), v])),
        o3d.utility.Vector3iVector(np.concatenate([np.asarray(mesh.triangles), keep + n])))
    merged.remove_unreferenced_vertices()
    merged.compute_vertex_normals()
    print(f"  filled with {len(keep)} of {len(tri)} triangles from {os.path.basename(other_path)}", flush=True)
    return merged


def main():
    args = [a for i, a in enumerate(sys.argv[1:], 1) if not a.startswith("--") and sys.argv[i - 1] != "--fill"]
    with_arcore = "--arcore" in sys.argv
    fill = sys.argv[sys.argv.index("--fill") + 1] if "--fill" in sys.argv else None
    src, out, files = args[0], args[1], args[2:]
    scan = s25raw.load(src)
    ratios = np.concatenate([a / b for a, b in scan.calib]) if scan.calib else np.ones(1)
    scale = float(np.clip(np.median(ratios), 0.93, 1.07))
    held = [(d, scale) for i, d in enumerate(scan.depth) if i % 10 == 5]
    by_ts = {p.ts: replace(p, cy=p.cy - CROP) for p in scan.photos}
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0].replace("maps_", "")
        data = np.load(f)
        keys = sorted(data.keys(), key=int)
        photos = [by_ts[int(k)] for k in keys]
        maps = [data[k].astype(np.float32) for k in keys]
        images = [np.asarray(Image.open(io.BytesIO(p.jpeg)).convert("RGB"))[CROP:384 - CROP] for p in photos]
        t0 = time.time()
        vol = volume(0.004)
        if with_arcore:
            for k, d in enumerate(scan.depth):
                if k % 10 == 5:
                    continue
                z = d.depth.astype(np.float32) * 0.001 * scale
                z[(d.conf < 60) | edges(z)] = 0
                for _ in range(3):
                    integrate(vol, z, d.w, d.h, d.fx, d.fy, d.cx, d.cy, d.t, d.q)
        kept = []
        for i, p in enumerate(photos):
            m, frac = consistent(photos, maps, i, neighbours(photos, i))
            kept.append(frac)
            m[edges(m, 0.03)] = 0
            integrate(vol, m, m.shape[1], m.shape[0], p.fx, p.fy, p.cx, p.cy, p.t, p.q)
        mesh = clean(vol.extract_triangle_mesh())
        if fill:
            mesh = fill_from(mesh, fill)
        colorize(mesh, scan, photos[::2], images[::2])
        med, p90, cov = holdout_error(mesh, held)
        tag = ("hybrid_" if with_arcore else "filled_" if fill else "mv_") + name
        save(mesh, os.path.join(out, tag + ".ply"))
        note = f"{name}: kept {np.mean(kept) * 100:.0f}% of pixels after multi-view check" + (" + ARCore x3" if with_arcore else "")
        print(f"{tag:26} tris {len(mesh.triangles):8d}  err median {med:5.2f} mm  p90 {p90:6.2f} mm  seen {cov * 100:4.1f}%  "
              f"kept {np.mean(kept) * 100:4.1f}%  ({time.time() - t0:.0f}s)", flush=True)
        with open(os.path.join(out, "results.tsv"), "a", encoding="utf-8") as fh:
            fh.write("\t".join(str(x) for x in (tag, len(mesh.triangles), med, p90, cov, note)) + "\n")


if __name__ == "__main__":
    main()
