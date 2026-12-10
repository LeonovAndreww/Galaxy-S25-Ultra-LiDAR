"""Photogrammetry for a raw scan with COLMAP, starting from the ARCore camera poses.

    python tools/photogrammetry.py scan.s25raw workdir --colmap path/to/colmap.exe
        [--poses poses.npz] [--center x,y,z --radius 0.4] [--size 1600] [--max-images 150] [--small]

Uses the full-resolution photos of the scan (or, with --small or when there are none, the
512x384 texture photos). COLMAP fits a sparse model from feature tracks and aligns it
to ARCore, falling back to triangulation from recorded poses if necessary. PatchMatch
estimates dense depth on the GPU, then the PC fuses it and builds a mesh.
--center/--radius keep only photos looking at a small object, which also bounds disk use.
"""
import argparse
import io
import os
import sqlite3
from pathlib import Path
import shutil

import numpy as np
from PIL import Image

import s25raw
from camera_rotation import quaternion, rotation
from dense_stereo import add_dense_options, run_colmap as run, run_dense, validate_dense_options
from reconstruct import CROP, extrinsic
from scan_workspace import create_output


def quat_wxyz(r):
    return quaternion(r)[[3, 0, 1, 2]]


def frames(scan, small):
    """(name, pose t, q, fx, fy, cx, cy, jpeg or PIL loader) of the photos to use"""
    out = []
    if scan.full and not small:
        for i, p in enumerate(scan.full):
            out.append((f"f{i:04d}.jpg", p, p.fx, p.fy, p.cx, p.cy, lambda p=p: Image.open(io.BytesIO(p.jpeg))))
    else:
        for i, p in enumerate(scan.photos):
            # the GPU photos are letterboxed: only rows CROP..384-CROP are real
            out.append((f"p{i:04d}.jpg", p, p.fx, p.fy, p.cx, p.cy - CROP,
                        lambda p=p: Image.open(io.BytesIO(p.jpeg)).crop((0, CROP, 512, 384 - CROP))))
    return out


def qmat(qw, qx, qy, qz):
    return np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                     [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                     [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def image_pose_rows(model):
    """Yield COLMAP image headers, consuming each associated POINTS2D line."""
    with (Path(model) / "images.txt").open(encoding="utf-8") as stream:
        for line in stream:
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            values = line.strip().split(maxsplit=9)
            if len(values) != 10 or not stream.readline():
                raise ValueError(f"Incomplete COLMAP image record: {model}")
            yield values


def guarded_pose_rows(model, items, max_move=0.04, max_turn=2.0):
    """Compare the aligned one-camera model with the recorded ARCore poses."""
    known = {name: extrinsic(p.t, p.q) for name, p, *_ in items}
    shifts, rows, reset = [], [], 0
    for values in image_pose_rows(model):
        r = qmat(*map(float, values[1:5]))
        t = np.asarray(values[5:8], dtype=float)
        e = known[values[9]]
        move = np.linalg.norm(-r.T @ t - (-e[:3, :3].T @ e[:3, 3]))
        turn = np.degrees(np.arccos(np.clip((np.trace(r @ e[:3, :3].T) - 1) / 2, -1, 1)))
        shifts.append(move)
        if move > max_move or turn > max_turn:
            values[1:8] = [repr(float(x)) for x in (*quat_wxyz(e[:3, :3]), *e[:3, 3])]
            reset += 1
        rows.append(" ".join(values))
    if not rows:
        raise SystemExit("No registered images in the aligned ARCore fallback")
    return rows, reset, float(np.median(shifts))


def triangulate(colmap, db, img_dir, model, output):
    output = Path(output)
    output.mkdir()
    # COLMAP 4.2 point_triangulator holds existing frame poses fixed. A clean
    # triangulation reloads correspondences from the feature database.
    run(colmap, "point_triangulator", "--database_path", db, "--image_path", img_dir,
        "--input_path", model, "--output_path", output, "--clear_points", 1, "--refine_intrinsics", 0)


def finish_arcore_fallback(colmap, db, img_dir, sparse, refs, items):
    """Publish a sparse model whose poses and tracks have been computed together."""
    sparse = Path(sparse)
    refined = sparse / "ba-aligned"
    refined.mkdir()
    run(colmap, "model_aligner", "--input_path", sparse / "b1", "--output_path", refined,
        "--ref_images_path", refs, "--ref_is_gps", 0, "--alignment_type", "custom", "--alignment_max_error", 0.05)
    run(colmap, "model_converter", "--input_path", refined, "--output_path", refined, "--output_type", "TXT")
    rows, reset, shift = guarded_pose_rows(refined, items)
    print(f"  refined poses moved {shift * 1000:.0f} mm (median), {reset} of {len(rows)} reset to ARCore")
    selected = refined
    if reset > len(rows) * 0.3:
        print("  refinement unreliable, using the original ARCore triangulation")
        selected = sparse / "t0"
    elif reset:
        print("  re-triangulating feature tracks with the guarded poses")
        # These are single-camera frames: a pose-only model in COLMAP's
        # legacy text layout is read as one trivial rig/frame per image.
        seed = sparse / "guarded-poses"
        seed.mkdir()
        shutil.copyfile(refined / "cameras.txt", seed / "cameras.txt")
        (seed / "images.txt").write_text("".join(row + "\n\n" for row in rows), encoding="utf-8")
        (seed / "points3D.txt").touch()
        selected = sparse / "guarded-triangulated"
        triangulate(colmap, db, img_dir, seed, selected)

    final = sparse / "aligned"
    final.mkdir()
    run(colmap, "model_converter", "--input_path", selected, "--output_path", final, "--output_type", "TXT")
    with (final / "points3D.txt").open(encoding="utf-8") as points:
        if not any(line.strip() and not line.lstrip().startswith("#") for line in points):
            raise SystemExit(f"No sparse points in the ARCore fallback model: {final}")
    return final


def read_poses(model):
    """name -> (R camera_from_world, centre) of a text model"""
    out = {}
    for v in image_pose_rows(model):
        r = qmat(*map(float, v[1:5]))
        out[v[9]] = (r, -r.T @ np.array(list(map(float, v[5:8]))))
    return out


def similarity(model, items, tol=0.03, max_turn=5.0):
    """Scale, rotation and shift that put a structure-from-motion model onto the ARCore poses.
    COLMAP's model_aligner uses camera centres only: when the photos were taken along a line
    or a flat arc that leaves a tilt about it free (seen: 16 degrees). The camera orientations
    pin the rotation down, ARCore's gravity especially, so the rotation is the robust mean of
    the per-photo ones and only scale and shift come from centres, by RANSAC over pairs.
    Returns (s, M, t, inlier names)."""
    sfm = read_poses(model)
    names = [name for name, *_ in items if name in sfm]
    known = {name: extrinsic(p.t, p.q) for name, p, *_ in items}
    Ms = np.array([known[n][:3, :3].T @ sfm[n][0] for n in names])
    A = np.array([sfm[n][1] for n in names])
    B = np.array([-known[n][:3, :3].T @ known[n][:3, 3] for n in names])
    keep = np.ones(len(names), bool)
    for _ in range(3):
        u, _, vt = np.linalg.svd(Ms[keep].sum(0))
        M = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
        turn = np.degrees(np.arccos(np.clip((np.einsum("ij,nij->n", M, Ms) - 1) / 2, -1, 1)))
        keep = turn < max(max_turn, np.median(turn) * 1.5)
    Am = A @ M.T
    best, best_in = None, np.zeros(len(names), bool)
    rng = np.random.default_rng(0)
    for _ in range(2000):
        i, j = rng.choice(len(names), 2, replace=False)
        db, da = np.linalg.norm(B[i] - B[j]), np.linalg.norm(Am[i] - Am[j])
        if db < 0.05 or da < 1e-9:
            continue
        sc = db / da
        t = B[i] - sc * Am[i]
        inl = (np.linalg.norm(sc * Am + t - B, axis=1) < tol) & keep
        if inl.sum() > best_in.sum():
            best, best_in = (sc, t), inl
    if best is None or best_in.sum() < 3:
        return None
    # ARCore drifts along a long path (seen: 5-15 cm over 10 m) while the photo model holds
    # together, so the final fit spreads over all photos with a robust (Huber) weight
    # instead of trusting the few that happen to agree with the RANSAC pick
    sc, t = best
    w = keep.astype(float)
    for _ in range(10):
        am = np.sum(Am * w[:, None], 0) / w.sum()
        bm = np.sum(B * w[:, None], 0) / w.sum()
        a, b = Am - am, B - bm
        sc = float(np.sum(w[:, None] * a * b) / np.sum(w[:, None] * a * a))
        t = bm - sc * am
        err = np.linalg.norm(sc * Am + t - B, axis=1)
        w = keep * np.minimum(1.0, 0.05 / np.maximum(err, 1e-9))
    inl = (err < tol) & keep
    print(f"  aligned to ARCore: median {np.median(err) * 1000:.0f} mm, {inl.sum()} of {len(names)} photos "
          f"within {tol * 1000:.0f} mm (the rest is ARCore drift)")
    return sc, M, t, {n for n, k in zip(names, inl) if k}


def sfm_model(colmap, db, img_dir, sparse, refs, n, items, min_share=0.5):
    """Poses from the photos themselves. Dense stereo at 12 MP needs poses right to a pixel,
    which ARCore (centimetres) is not, and refining ARCore poses in a bundle adjustment breaks
    when features are tracked over only two or three photos. Incremental structure from
    motion builds its own consistent model; the largest one is scaled and placed onto the
    ARCore camera centres. Returns its path, or None if it covers too few photos."""
    out = os.path.join(sparse, "sfm")
    os.makedirs(out, exist_ok=True)
    run(colmap, "mapper", "--database_path", db, "--image_path", img_dir, "--output_path", out,
        "--Mapper.ba_refine_focal_length", 0, "--Mapper.ba_refine_principal_point", 0,
        "--Mapper.ba_refine_extra_params", 0)
    best, count = None, 0
    for m in sorted(os.listdir(out)):
        stats = run(colmap, "model_analyzer", "--path", os.path.join(out, m))
        for line in stats.splitlines():
            if "Registered images" in line:
                k = int(line.split(":")[-1])
                if k > count:
                    best, count = os.path.join(out, m), k
    print(f"  structure from motion: {count} of {n} photos in the largest model")
    if best is None or count < max(3, n * min_share):
        return None
    run(colmap, "model_converter", "--input_path", best, "--output_path", best, "--output_type", "TXT")
    sim = similarity(best, items)
    if sim is None:
        return None
    sc, M, t, _ = sim
    q = quat_wxyz(M)
    transform = os.path.join(sparse, "to_arcore.txt")
    with open(transform, "w") as f:
        f.write(" ".join(repr(float(x)) for x in (sc, *q, *t)) + chr(10))
    final = os.path.join(sparse, "aligned")
    os.makedirs(final, exist_ok=True)
    run(colmap, "model_transformer", "--input_path", best, "--output_path", final, "--transform_path", transform)
    run(colmap, "model_converter", "--input_path", final, "--output_path", final, "--output_type", "TXT")
    return final


def looks_at(p, center, radius):
    cam = (center - p.t) @ rotation(p.q)
    z = -cam[2]
    if z < 0.08 or z > 1.5:
        return False
    return np.hypot(cam[0], cam[1]) < (radius + z * 0.6)


def main():
    parser = argparse.ArgumentParser(description="Reconstruct a scan with COLMAP")
    parser.add_argument("scan")
    parser.add_argument("work")
    parser.add_argument("--colmap", default="colmap")
    parser.add_argument("--size", type=int, default=1600)
    parser.add_argument("--max-images", type=int, default=150)
    parser.add_argument("--small", action="store_true")
    parser.add_argument("--poses")
    parser.add_argument("--center", help="Only use photos looking towards world X,Y,Z")
    parser.add_argument("--radius", type=float, default=0.4)
    add_dense_options(parser)
    args = parser.parse_args()
    validate_dense_options(parser, args)
    if args.size <= 0 or args.max_images < 3:
        parser.error("--size must be positive and --max-images at least 3")
    work, colmap, small = args.work, args.colmap, args.small
    scan = s25raw.load(args.scan)
    if args.poses:
        import refine_poses
        refine_poses.apply(scan, args.poses)
    items = frames(scan, small)
    if args.center:
        try:
            center = np.array([float(v) for v in args.center.split(",")])
        except ValueError:
            parser.error("--center must be finite world X,Y,Z")
        if center.shape != (3,) or not np.isfinite(center).all():
            parser.error("--center must be finite world X,Y,Z")
        if not (0 < args.radius < np.inf):
            parser.error("--radius must be positive and finite")
        items = [it for it in items if looks_at(it[1], center, args.radius)]
    if len(items) > args.max_images:
        items = [items[int(i)] for i in np.linspace(0, len(items) - 1, args.max_images)]
    print(f"{len(items)} photos ({'full resolution' if scan.full and not small else '512x384'})")
    if len(items) < 3:
        raise SystemExit("not enough photos")

    create_output(work)
    img_dir = os.path.join(work, "images")
    os.makedirs(img_dir, exist_ok=True)
    for name, p, *_rest, load in items:
        path = os.path.join(img_dir, name)
        with load() as image:
            image.convert("RGB").save(path, quality=95)
    with Image.open(os.path.join(img_dir, items[0][0])) as image:
        w, h = image.size
    fx, fy, cx, cy = (float(np.median([it[k] for it in items])) for k in (2, 3, 4, 5))

    db = os.path.join(work, "database.db")
    run(colmap, "feature_extractor", "--database_path", db, "--image_path", img_dir,
        "--ImageReader.camera_model", "PINHOLE", "--ImageReader.single_camera", 1,
        "--ImageReader.camera_params", f"{fx},{fy},{cx},{cy}",
        "--FeatureExtraction.max_image_size", max(w, h))
    if len(items) <= 200:
        run(colmap, "exhaustive_matcher", "--database_path", db)
    else:
        run(colmap, "sequential_matcher", "--database_path", db, "--SequentialMatching.overlap", 25)

    # the known model: ids as the database assigned them, poses world -> OpenCV camera
    con = sqlite3.connect(db)
    ids = dict(con.execute("SELECT name, image_id FROM images").fetchall())
    cam_id = con.execute("SELECT camera_id FROM cameras").fetchone()[0]
    con.close()
    known = os.path.join(work, "known")
    os.makedirs(known, exist_ok=True)
    with open(os.path.join(known, "cameras.txt"), "w") as f:
        f.write(f"{cam_id} PINHOLE {w} {h} {fx} {fy} {cx} {cy}\n")
    with open(os.path.join(known, "images.txt"), "w") as f:
        for name, p, *_ in items:
            e = extrinsic(p.t, p.q)
            q = quat_wxyz(e[:3, :3])
            t = e[:3, 3]
            f.write(f"{ids[name]} {q[0]} {q[1]} {q[2]} {q[3]} {t[0]} {t[1]} {t[2]} {cam_id} {name}\n\n")
    open(os.path.join(known, "points3D.txt"), "w").close()
    # camera centres in the scan frame: bundle adjustment has a free gauge (it drifts and
    # rescales the whole model), so the result is put back onto these by a similarity
    refs = os.path.join(work, "camera_centres.txt")
    with open(refs, "w") as f:
        for name, p, *_ in items:
            f.write(f"{name} {p.t[0]} {p.t[1]} {p.t[2]}" + chr(10))

    sparse = os.path.join(work, "sparse")
    final = sfm_model(colmap, db, img_dir, sparse, refs, len(items), items)
    if final is None:
        print("  structure from motion failed, refining the ARCore poses instead")
        for k in range(2):
            out = os.path.join(sparse, f"t{k}")
            triangulate(colmap, db, img_dir, known if k == 0 else os.path.join(sparse, f"b{k - 1}"), out)
            ba = os.path.join(sparse, f"b{k}")
            os.makedirs(ba, exist_ok=True)
            run(colmap, "bundle_adjuster", "--input_path", out, "--output_path", ba,
                      "--BundleAdjustment.refine_focal_length", 0, "--BundleAdjustment.refine_principal_point", 0,
                      "--BundleAdjustment.refine_extra_params", 0)
        final = finish_arcore_fallback(colmap, db, img_dir, sparse, refs, items)
    stats = run(colmap, "model_analyzer", "--path", final, log=os.path.join(work, "sparse.log"))
    for line in stats.splitlines():
        if any(k in line for k in ("Registered images", "Points", "Mean reprojection", "Mean track")):
            print("  " + line.split("]")[-1].strip())

    run_dense(colmap, work, img_dir, final, args.size,
              profile=args.stereo_profile, depth_range=args.depth_range)
    print(f"done: fused.ply and poisson.ply in {work}")


if __name__ == "__main__":
    main()
