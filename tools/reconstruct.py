"""Rebuild a raw scan on a PC with different depth sources and post-processing.

    python tools/reconstruct.py scan.s25raw out_dir [small=models/small.onnx base=... large=...]

Writes coloured PLY meshes to out_dir and prints a table of hold-out errors: every 10th
ARCore depth frame is left out of fusion and used to measure each mesh.
Needs numpy, pillow, open3d and (for networks) onnxruntime.
"""
import io
import os
import sys
import time
from dataclasses import replace

import numpy as np
import open3d as o3d
from PIL import Image

import s25raw
from compare_depth import Net, rotation, depth_points, project, sample, fit

FLIP = np.diag([1.0, -1.0, -1.0])  # ARCore camera (y up, looks along -z) -> OpenCV camera
MAX_DEPTH = 1.4
CROP = 48


def extrinsic(t, q):
    """world -> OpenCV camera"""
    r = rotation(q)
    e = np.eye(4)
    e[:3, :3] = FLIP @ r.T
    e[:3, 3] = FLIP @ (-r.T @ t)
    return e


def intrinsic(w, h, fx, fy, cx, cy):
    return o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)


def volume(voxel):
    return o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=voxel, sdf_trunc=voxel * 4,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.NoColor)


def integrate(vol, depth_m, w, h, fx, fy, cx, cy, t, q):
    d = o3d.geometry.Image(depth_m.astype(np.float32))
    c = o3d.geometry.Image(np.zeros((h, w, 3), np.uint8))
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        c, d, depth_scale=1.0, depth_trunc=MAX_DEPTH, convert_rgb_to_intensity=False)
    vol.integrate(rgbd, intrinsic(w, h, fx, fy, cx, cy), extrinsic(t, q))


def edges(depth, rel=0.04):
    """mask of depth discontinuities (flying pixels)"""
    m = np.zeros(depth.shape, bool)
    for dy, dx in ((0, 1), (1, 0)):
        a = depth[:depth.shape[0] - dy, :depth.shape[1] - dx]
        b = depth[dy:, dx:]
        jump = np.abs(a - b) > rel * np.maximum(a, b)
        m[:a.shape[0], :a.shape[1]] |= jump
        m[dy:, dx:] |= jump
    return m


def clean(mesh, min_triangles=500):
    mesh.remove_duplicated_vertices()
    mesh.remove_degenerate_triangles()
    labels, counts, _ = mesh.cluster_connected_triangles()
    labels = np.asarray(labels)
    counts = np.asarray(counts)
    mesh.remove_triangles_by_mask(counts[labels] < min_triangles)
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    return mesh


def colorize(mesh, scan, photos, images):
    """vertex colour = weighted mean over photos that see the vertex unoccluded"""
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    v = np.asarray(mesh.vertices)
    n = np.asarray(mesh.vertex_normals)
    acc = np.zeros((len(v), 3))
    wsum = np.zeros(len(v))
    for p, rgb in zip(photos, images):
        h, w = rgb.shape[:2]
        cam = (v - p.t) @ rotation(p.q)
        z = -cam[:, 2]
        ok = z > 0.05
        u = p.fx * cam[:, 0] / np.where(ok, z, 1) + p.cx
        y = -p.fy * cam[:, 1] / np.where(ok, z, 1) + p.cy
        ok &= (u >= 0) & (u < w - 1) & (y >= 0) & (y < h - 1)
        idx = np.nonzero(ok)[0]
        if not len(idx):
            continue
        # occlusion: cast rays from the camera to the vertex
        dirs = v[idx] - p.t
        dist = np.linalg.norm(dirs, axis=1)
        rays = np.concatenate([np.repeat(p.t[None], len(idx), 0), dirs / dist[:, None]], 1).astype(np.float32)
        hit = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        vis = hit > dist - 0.006
        idx = idx[vis]
        view = -(dirs[vis] / dist[vis, None])
        facing = np.clip(np.sum(n[idx] * view, 1), 0, 1)
        wt = facing ** 2 / np.maximum(dist[vis], 0.1) ** 2
        col = rgb[np.round(y[idx]).astype(int), np.round(u[idx]).astype(int)].astype(float)
        acc[idx] += col * wt[:, None]
        wsum[idx] += wt
    colors = np.where(wsum[:, None] > 0, acc / np.maximum(wsum, 1e-9)[:, None], 160) / 255
    mesh.vertex_colors = o3d.utility.Vector3dVector(colors)
    return mesh


def holdout_error(mesh, frames):
    """median / p90 absolute error (mm) of the mesh against held-out confident ARCore depth"""
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    errs = []
    covered = []
    for d, scale in frames:
        vv, uu = np.nonzero((d.depth > 0) & (d.conf >= 120))
        z = d.depth[vv, uu] * 0.001 * scale
        keep = (z > 0.15) & (z < 1.2)
        vv, uu, z = vv[keep], uu[keep], z[keep]
        x = (uu + 0.5 - d.cx) / d.fx
        y = -(vv + 0.5 - d.cy) / d.fy
        ray = np.stack([x, y, -np.ones_like(x)], 1)
        dist = np.linalg.norm(ray, axis=1)
        world_dir = (ray / dist[:, None]) @ rotation(d.q).T
        rays = np.concatenate([np.repeat(d.t[None], len(z), 0), world_dir], 1).astype(np.float32)
        hit = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy() / dist  # along the axis
        ok = np.isfinite(hit)
        if len(ok):
            covered.append(np.mean(ok))
        errs.append(np.abs(hit[ok] - z[ok]))
    e = np.concatenate(errs) * 1000
    return np.median(e), np.percentile(e, 90), np.mean(covered)


def guided_depth(pred, u, v, z, w, h, gx=16, gy=9, min_pts=12):
    """Network depth corrected by a coarse field of ARCore ratios: metric scale from ARCore,
    shape between ARCore samples from the network. Cells without ARCore support are dropped."""
    a, b = fit(sample(pred, u, v, w, h), z)
    full = np.asarray(Image.fromarray(pred).resize((w, h), Image.BILINEAR))
    inv = a * full + b
    da = np.where(inv > 0.2, 1 / np.maximum(inv, 1e-3), 0)
    at = da[np.clip(v.astype(int), 0, h - 1), np.clip(u.astype(int), 0, w - 1)]
    ok = at > 0
    ratio = np.full((gy, gx), np.nan)
    cx = np.clip((u[ok] * gx / w).astype(int), 0, gx - 1)
    cy = np.clip((v[ok] * gy / h).astype(int), 0, gy - 1)
    r = z[ok] / at[ok]
    for j in range(gy):
        for i in range(gx):
            m = (cx == i) & (cy == j)
            if m.sum() >= min_pts:
                ratio[j, i] = np.median(r[m])
    support = np.isfinite(ratio)
    if support.sum() < 6:
        return None
    # fill gaps from neighbours so interpolation is smooth, then drop unsupported cells
    filled = ratio.copy()
    for _ in range(4):
        nan = ~np.isfinite(filled)
        if not nan.any():
            break
        pad = np.pad(filled, 1, constant_values=np.nan)
        neigh = np.stack([pad[1 + dy:gy + 1 + dy, 1 + dx:gx + 1 + dx] for dy in (-1, 0, 1) for dx in (-1, 0, 1)])
        filled[nan] = np.nanmean(neigh, 0)[nan]
    filled = np.where(np.isfinite(filled), filled, 1.0)
    field = np.asarray(Image.fromarray(filled.astype(np.float32)).resize((w, h), Image.BILINEAR))
    mask = np.asarray(Image.fromarray(support.astype(np.uint8) * 255).resize((w, h), Image.NEAREST)) > 0
    out = (da * field).astype(np.float32)
    out[~mask] = 0
    return out


def run_guided(scan, photos, images, out, names, scale, finish):
    depth_ts = np.array([d.ts for d in scan.depth], np.int64)
    for name in names:
        preds = dict(np.load(os.path.join(out, f"pred_{name}.npz")))
        vol = volume(0.004)
        mix = volume(0.004)
        # hybrid: ARCore measurements counted three times, network depth fills in between
        for k, d in enumerate(scan.depth):
            if k % 10 == 5:
                continue
            z = d.depth.astype(np.float32) * 0.001 * scale
            z[(d.conf < 60) | edges(z)] = 0
            for _ in range(3):
                integrate(mix, z, d.w, d.h, d.fx, d.fy, d.cx, d.cy, d.t, d.q)
        used = 0
        for p, rgb in zip(photos, images):
            pred = preds.get(str(p.ts))
            if pred is None:
                continue
            h, w = rgb.shape[:2]
            near = [k for k in np.argsort(np.abs(depth_ts - p.ts))[:3]
                    if abs(depth_ts[k] - p.ts) < 300_000_000 and k % 10 != 5]
            if not near:
                continue
            u, v, z = project(p, np.concatenate([depth_points(scan.depth[k]) for k in near]), w, h)
            if len(z) < 300:
                continue
            d = guided_depth(pred, u, v, z * scale, w, h)
            if d is None:
                continue
            d[edges(d, 0.03)] = 0
            integrate(vol, d, w, h, p.fx, p.fy, p.cx, p.cy, p.t, p.q)
            integrate(mix, d, w, h, p.fx, p.fy, p.cx, p.cy, p.t, p.q)
            used += 1
        print(f"  guided {name}: {used} photos", flush=True)
        finish(f"guided_{name}_4mm", vol.extract_triangle_mesh(),
               f"Depth Anything V2 {name}, scale corrected per image region by ARCore")
        finish(f"hybrid_{name}_4mm", mix.extract_triangle_mesh(),
               f"ARCore depth (weight 3) plus Depth Anything V2 {name} corrected by ARCore")


def save(mesh, path):
    o3d.io.write_triangle_mesh(path, mesh, write_ascii=False, compressed=False, write_vertex_normals=False)


def main():
    src, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    nets = dict(a.split("=", 1) for a in sys.argv[3:] if "=" in a)
    scan = s25raw.load(src)
    ratios = np.concatenate([a / b for a, b in scan.calib]) if scan.calib else np.ones(1)
    scale = float(np.clip(np.median(ratios), 0.93, 1.07))
    print(f"ToF scale {scale:.4f}, depth frames {len(scan.depth)}, photos {len(scan.photos)}")
    fuse = [d for i, d in enumerate(scan.depth) if i % 10 != 5]
    held = [(d, scale) for i, d in enumerate(scan.depth) if i % 10 == 5]
    # the app letterboxes the 16:9 camera image into 512x384 and smears the edge rows:
    # keep only the real image (rows 48..335) and shift the principal point.
    photos = [replace(p, cy=p.cy - CROP) for p in scan.photos[::6]]
    images = [np.asarray(Image.open(io.BytesIO(p.jpeg)).convert("RGB"))[CROP:384 - CROP] for p in photos]
    tex_photos, tex_images = photos[::2], images[::2]
    results = []
    guided_only = [n for n in nets if nets[n] == "guided"]

    def finish(name, mesh, note):
        t0 = time.time()
        mesh = clean(mesh)
        colorize(mesh, scan, tex_photos, tex_images)
        med, p90, cov = holdout_error(mesh, held)
        save(mesh, os.path.join(out, name + ".ply"))
        results.append((name, len(mesh.triangles), med, p90, cov, note))
        print(f"{name:22} tris {len(mesh.triangles):8d}  err median {med:5.2f} mm  p90 {p90:6.2f} mm  "
              f"seen {cov * 100:4.1f}%  ({time.time() - t0:.0f}s)", flush=True)
        return mesh

    if guided_only:
        def finish_g(name, mesh, note):
            mesh = clean(mesh)
            colorize(mesh, scan, tex_photos, tex_images)
            med, p90, cov = holdout_error(mesh, held)
            save(mesh, os.path.join(out, name + ".ply"))
            print(f"{name:22} tris {len(mesh.triangles):8d}  err median {med:5.2f} mm  p90 {p90:6.2f} mm  seen {cov * 100:4.1f}%", flush=True)
            with open(os.path.join(out, "results.tsv"), "a", encoding="utf-8") as f:
                f.write("\t".join(str(x) for x in (name, len(mesh.triangles), med, p90, cov, note)) + "\n")
        run_guided(scan, photos, images, out, guided_only, scale, finish_g)
        return

    # 1. ARCore raw depth, like the phone
    t0 = time.time()
    vol = volume(0.006)
    for d in fuse:
        z = d.depth.astype(np.float32) * 0.001 * scale
        z[(d.conf < 60) | edges(z)] = 0
        integrate(vol, z, d.w, d.h, d.fx, d.fy, d.cx, d.cy, d.t, d.q)
    base = finish("arcore_raw_6mm", vol.extract_triangle_mesh(), "ARCore raw depth, 6 mm voxels")
    print(f"  fused in {time.time() - t0:.0f}s")

    # (ARCore's smoothed depth was tried here and dropped: 129 mm median error on this scan)

    # 3. networks: per-photo depth at 512x384, scale/shift fitted to ARCore points nearby
    depth_ts = np.array([d.ts for d in scan.depth], np.int64)
    pts_cache = {}
    for name, path in nets.items():
        net = Net(path)
        cache = os.path.join(out, f"pred_{name}.npz")
        preds = dict(np.load(cache)) if os.path.exists(cache) else {}
        vol = volume(0.004)
        t0 = time.time()
        fitted = 0
        for i, (p, rgb) in enumerate(zip(photos, images)):
            key = str(p.ts)
            if key not in preds:
                preds[key] = net(rgb)
            pred = preds[key]
            h, w = rgb.shape[:2]
            near = np.argsort(np.abs(depth_ts - p.ts))[:3]
            near = [k for k in near if abs(depth_ts[k] - p.ts) < 300_000_000 and k % 10 != 5]
            if not near:
                continue
            if i not in pts_cache:
                world = np.concatenate([depth_points(scan.depth[k]) for k in near])
                pts_cache[i] = project(p, world, w, h)
            u, v, z = pts_cache[i]
            if len(z) < 300:
                continue
            a, b = fit(sample(pred, u, v, w, h), z * scale)
            full = np.asarray(Image.fromarray(pred).resize((w, h), Image.BILINEAR))
            inv = a * full + b
            depth = np.where(inv > 0.2, 1 / np.maximum(inv, 1e-3), 0).astype(np.float32)
            depth[edges(depth, 0.03)] = 0
            integrate(vol, depth, w, h, p.fx, p.fy, p.cx, p.cy, p.t, p.q)
            fitted += 1
        np.savez(cache, **preds)
        print(f"  {name}: {fitted} photos fused in {time.time() - t0:.0f}s")
        finish(f"da_{name}_4mm", vol.extract_triangle_mesh(), f"Depth Anything V2 {name}, fitted to ARCore")

    # 4. post-processing of the baseline
    pcd = o3d.geometry.PointCloud(base.vertices)
    pcd.normals = base.vertex_normals
    poisson, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=10)
    dens = np.asarray(dens)
    poisson.remove_vertices_by_mask(dens < np.quantile(dens, 0.08))
    finish("arcore_poisson", poisson, "Poisson surface from the baseline: closed, smooth")
    for tris in (50_000, 10_000):
        low = o3d.geometry.TriangleMesh(base)
        low = low.filter_smooth_taubin(number_of_iterations=10)
        low = low.simplify_quadric_decimation(tris)
        finish(f"arcore_game_{tris // 1000}k", low, f"smoothed and decimated to {tris // 1000}k triangles")

    with open(os.path.join(out, "results.tsv"), "w", encoding="utf-8") as f:
        f.write("name\ttriangles\tmedian_mm\tp90_mm\tseen\tnote\n")
        for r in results:
            f.write("\t".join(str(x) for x in r) + "\n")


if __name__ == "__main__":
    main()
