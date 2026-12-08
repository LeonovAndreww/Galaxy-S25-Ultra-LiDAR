"""Measure meshes against the ToF sensor, a reference independent of ARCore depth.

    python tools/tof_eval.py scan.s25raw mesh1.ply [mesh2.ply ...] [--offset 16,-18,0] [--poses poses.npz]

For every 4th fresh ToF frame, each zone (150-1400 mm) gives a ray from the sensor; the mesh is
ray-cast along it and the hit distance compared with the measured one. ToF zones average over
a ~5.6 degree cone, so edges and slanted surfaces add spread: compare methods by the median.
Uses the same zone model (ST zone angles) and default sensor offset as the app.
"""
import os
import sys

import numpy as np
import open3d as o3d

import s25raw
from compare_depth import rotation

PITCH = np.array([
    [59, 64, 67.5, 70, 70, 67.5, 64, 59], [64, 70, 72.9, 74.9, 74.9, 72.9, 70, 64],
    [67.5, 72.9, 77.4, 80.5, 80.5, 77.4, 72.9, 67.5], [70, 74.9, 80.5, 85.75, 85.75, 80.5, 74.9, 70],
    [70, 74.9, 80.5, 85.75, 85.75, 80.5, 74.9, 70], [67.5, 72.9, 77.4, 80.5, 80.5, 77.4, 72.9, 67.5],
    [64, 70, 72.9, 74.9, 74.9, 72.9, 70, 64], [59, 64, 67.5, 70, 70, 67.5, 64, 59]])
YAW = np.array([
    [135, 125.40, 113.20, 98.13, 81.87, 66.80, 54.60, 45], [144.60, 135, 120.96, 101.31, 78.69, 59.04, 45, 35.40],
    [156.80, 149.04, 135, 108.45, 71.55, 45, 30.96, 23.20], [171.87, 168.69, 161.55, 135, 45, 18.45, 11.31, 8.13],
    [188.13, 191.31, 198.45, 225, 315, 341.55, 348.69, 351.87], [203.20, 210.96, 225, 251.55, 288.45, 315, 329.04, 336.80],
    [215.40, 225, 239.04, 258.69, 281.31, 300.96, 315, 324.60], [225, 234.60, 246.80, 261.87, 278.13, 293.20, 305.40, 315]])
RHO = 1 / np.tan(np.radians(PITCH))
SX = (RHO * np.cos(np.radians(YAW))).ravel()  # zone i = y*8+x
SY = (RHO * np.sin(np.radians(YAW))).ravel()


def zone_points(mm, fov, offset):
    """sensor-frame points for the 64 zones, record index i -> grid (i%8, i//8) like the app"""
    i = np.arange(64)
    gx, gy = i % 8, i // 8
    k = gy * 8 + gx
    z = mm * 0.001
    s = np.tan(np.radians(fov / 2)) / np.tan(np.radians(22.5))
    p = np.stack([z * SX[k] * s, z * SY[k] * s, -z], 1)
    return p - offset


def main():
    argv = sys.argv[1:]
    args = [a for k, a in enumerate(argv)
            if not a.startswith("--") and (k == 0 or argv[k - 1] not in ("--offset", "--poses"))]
    off = [16, -18, 0]
    if "--offset" in sys.argv:
        off = [float(x) for x in sys.argv[sys.argv.index("--offset") + 1].split(",")]
    offset = np.array(off) * 0.001
    scan = s25raw.load(args[0])
    if "--poses" in sys.argv:
        import refine_poses
        refine_poses.apply(scan, sys.argv[sys.argv.index("--poses") + 1])
    rays, meas = [], []
    last = None
    fresh = 0
    for f in scan.tof:
        if last is not None and np.array_equal(f.mm, last):
            continue
        last = f.mm
        fresh += 1
        if fresh % 4:
            continue
        ok = (f.mm > 150) & (f.mm < 1400)
        if ok.sum() < 8:
            continue
        r = rotation(f.q)
        pts = zone_points(f.mm, scan.fov, offset)[ok] @ r.T + f.t
        origin = (-offset) @ r.T + f.t
        d = pts - origin
        dist = np.linalg.norm(d, axis=1)
        rays.append(np.concatenate([np.repeat(origin[None], len(d), 0), d / dist[:, None]], 1))
        meas.append(dist)
    rays = np.concatenate(rays).astype(np.float32)
    meas = np.concatenate(meas)
    print(f"{len(meas)} ToF zone rays from {fresh // 4} frames")
    hits = {}
    for path in args[1:]:
        mesh = o3d.io.read_triangle_mesh(path)
        scene = o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
        hits[os.path.basename(path)[:-4]] = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    common = np.all([np.isfinite(h) for h in hits.values()], 0)
    print(f"rays every mesh hits: {common.mean() * 100:.1f}%")
    print(f"{'mesh':24} {'all hit rays':>22} {'common rays':>24}")
    for name, hit in hits.items():
        ok = np.isfinite(hit)
        e = np.abs(hit - meas) * 1000
        print(f"{name:24} {ok.mean() * 100:5.1f}% hit, med {np.median(e[ok]):5.1f} mm   "
              f"med {np.median(e[common]):5.1f} mm, <10 mm {np.mean(e[common] < 10) * 100:4.1f}%", flush=True)

if __name__ == "__main__":
    main()
