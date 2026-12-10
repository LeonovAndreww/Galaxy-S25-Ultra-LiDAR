"""Everything the PC does with a raw scan, in one go.

    python tools/pipeline.py scan.s25raw out_dir [--colmap path/to/colmap.exe] [--max-images 150]
        [--no-floor] [--no-photogrammetry] [--faces 150000]

1. refine_poses: fixes ARCore drift and relocalization jumps          -> poses.npz
2. fuses the ARCore depth with those poses                            -> room_raw.ply
3. floor: levels the floor and drops reflections under it, if the
   scan shows one (the camera was well above the lowest surface)      -> room.ply
4. photogrammetry (needs --colmap and full-resolution photos): COLMAP
   dense stereo from the full-resolution photos, for small objects ARCore depth
   cannot resolve; the mesh is cut back to where stereo found points  -> object.ply
5. texture: bakes the full-resolution photos onto both meshes,
   with the photo poses COLMAP refined when it ran                     -> room.obj, object.obj

Photogrammetry costs about 35 s per photo on a 4 GB laptop GPU, so 150 photos take ~1.5 h.
"""
import argparse
import os
import subprocess
import sys
import time

import numpy as np
import open3d as o3d

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import s25raw  # noqa: E402
import refine_poses  # noqa: E402
from floor import floor_height  # noqa: E402
from dense_stereo import add_dense_options, validate_dense_options  # noqa: E402
from scan_workspace import create_output  # noqa: E402
from reconstruct import volume, integrate, edges, clean, save  # noqa: E402


def step(name, *args):
    t0 = time.time()
    print(f"== {name}", flush=True)
    r = subprocess.run([sys.executable, os.path.join(HERE, name + ".py"), *map(str, args)])
    if r.returncode:
        raise SystemExit(f"{name} failed")
    print(f"   {name} {time.time() - t0:.0f}s", flush=True)


def fuse(scan, voxel=0.006, min_conf=60):
    ratios = np.concatenate([a / b for a, b in scan.calib]) if scan.calib else np.ones(1)
    scale = float(np.clip(np.median(ratios), 0.93, 1.07))
    vol = volume(voxel)
    for d in scan.depth:
        z = d.depth.astype(np.float32) * 0.001 * scale
        z[(d.conf < min_conf) | edges(z)] = 0
        integrate(vol, z, d.w, d.h, d.fx, d.fy, d.cx, d.cy, d.t, d.q)
    return clean(vol.extract_triangle_mesh())


def has_floor(mesh, scan, min_drop=0.8):
    """a floor is worth fixing only if the camera looked down on it from standing or sitting
    height; on a desk-only scan the lowest flat surface is the desk itself"""
    mesh.compute_vertex_normals()
    y0 = floor_height(np.asarray(mesh.vertices), np.asarray(mesh.vertex_normals))
    cam = np.median([d.t[1] for d in scan.depth])
    return cam - y0 > min_drop, cam - y0


def cut_to_points(mesh_path, cloud_path, out, dist=0.01, faces=300000):
    """Poisson closes the surface everywhere; keep only the part stereo actually saw"""
    mesh = o3d.io.read_triangle_mesh(mesh_path)
    cloud = o3d.io.read_point_cloud(cloud_path)
    pts = o3d.geometry.PointCloud(mesh.vertices)
    d = np.asarray(pts.compute_point_cloud_distance(cloud))
    mesh.remove_vertices_by_mask(d > dist)
    mesh = clean(mesh, min_triangles=2000)
    if len(mesh.triangles) > faces:
        mesh = mesh.simplify_quadric_decimation(faces)
    save(mesh, out)
    return len(mesh.triangles)


def main():
    parser = argparse.ArgumentParser(description="Reconstruct an S25 scan on the PC")
    parser.add_argument("scan")
    parser.add_argument("output")
    parser.add_argument("--colmap", default="")
    parser.add_argument("--faces", type=int, default=150000)
    parser.add_argument("--max-images", type=int, default=150)
    parser.add_argument("--no-floor", action="store_true")
    parser.add_argument("--no-photogrammetry", action="store_true")
    add_dense_options(parser)
    args = parser.parse_args()
    validate_dense_options(parser, args)
    if args.max_images < 3 or args.faces < 1:
        parser.error("--max-images must be at least 3 and --faces must be positive")
    src, out, colmap = args.scan, args.output, args.colmap
    t0 = time.time()
    scan = s25raw.load(src)
    create_output(out)
    print(f"{os.path.basename(src)}: {len(scan.depth)} depth frames, {len(scan.photos)} photos, "
          f"{len(scan.full)} full-resolution photos", flush=True)

    poses = os.path.join(out, "poses.npz")
    step("refine_poses", src, poses, "--frames", 10)
    refine_poses.apply(scan, poses)

    print("== fuse", flush=True)
    room = fuse(scan)
    raw = os.path.join(out, "room_raw.ply")
    save(room, raw)
    print(f"   {len(room.triangles)} triangles", flush=True)

    mesh = os.path.join(out, "room.ply")
    floor, drop = has_floor(room, scan)
    if floor and not args.no_floor:
        step("floor", raw, mesh)
    else:
        print(f"== floor skipped (lowest flat surface {drop:.2f} m below the camera)", flush=True)
        save(room, mesh)

    refined = None
    if colmap and scan.full and not args.no_photogrammetry:
        work = os.path.join(out, "colmap")
        step("photogrammetry", src, work, "--colmap", colmap, "--poses", poses,
             "--max-images", args.max_images, "--stereo-profile", args.stereo_profile,
             *(["--depth-range", *args.depth_range] if args.depth_range else []))
        refined = os.path.join(work, "sparse", "aligned")
        n = cut_to_points(os.path.join(work, "poisson.ply"), os.path.join(work, "fused.ply"),
                          os.path.join(out, "object.ply"))
        print(f"   object mesh {n} triangles", flush=True)
    elif scan.full and not colmap:
        print("== photogrammetry skipped (no --colmap)", flush=True)

    extra = ["--poses", poses] + (["--colmap", refined] if refined else [])
    step("texture", src, mesh, os.path.join(out, "room"), "--faces", args.faces, *extra,
         *(["--agree", 0.03] if refined else []))
    if refined:
        step("texture", src, os.path.join(out, "object.ply"), os.path.join(out, "object"),
             "--faces", 150000, "--size", 8192, *extra)
    print(f"done in {(time.time() - t0) / 60:.0f} min: {out}")


if __name__ == "__main__":
    main()
