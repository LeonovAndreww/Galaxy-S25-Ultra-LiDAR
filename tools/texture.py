"""Bake a texture atlas for a mesh from the photos of a raw scan.

    python tools/texture.py scan.s25raw mesh.ply out_prefix [--faces 150000] [--size 4096] [--photos 160] [--poses poses.npz]
        [--small] [--downscale N] [--colmap workdir/sparse/aligned [--agree 0.03]]

--colmap takes the photo poses photogrammetry.py refined (right for its own mesh). With --agree,
only refined poses within that many metres (and 3 degrees) of ARCore are taken: right for a mesh
built from ARCore depth, when part of the photogrammetry model sits elsewhere.

Uses the scan's full-resolution photos when it has them (read at about 2000 px wide),
otherwise, or with --small, the 512x384 texture photos.

Writes out_prefix.obj / .mtl / .png (UV atlas) and out_prefix_atlas.ply-free preview data.
"""
import io
import sys
import time
from dataclasses import replace

import numpy as np
import open3d as o3d
from PIL import Image

import s25raw
from reconstruct import CROP, extrinsic


def option(name, default):
    return type(default)(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


def sharpness(rgb):
    g = rgb.mean(2)
    return float(np.var(g[1:-1, 2:] + g[1:-1, :-2] + g[2:, 1:-1] + g[:-2, 1:-1] - 4 * g[1:-1, 1:-1]))


def photo_sharpness_weights(images):
    """Prefer detail without disqualifying flat photos that can still supply colour."""
    scores = np.array([sharpness(image) for image in images])
    positive = scores[scores > 0]
    if not len(positive):
        return np.ones_like(scores)
    reference = np.median(positive)
    return np.sqrt(np.clip(scores / reference, 0.25 ** 2, 4.0 ** 2))


def pick(photos, images, count):
    """sharp photos spread over the camera path"""
    score = np.array([sharpness(i) for i in images])
    pos = np.array([p.t for p in photos])
    chosen = []
    for i in np.argsort(-score):
        if len(chosen) >= count:
            break
        if all(np.linalg.norm(pos[i] - pos[j]) > 0.04 for j in chosen):
            chosen.append(i)
    return sorted(chosen)


def face_neighbours(tri):
    """pairs of faces sharing an edge"""
    e = np.concatenate([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]])
    e.sort(1)
    f = np.tile(np.arange(len(tri)), 3)
    key = e[:, 0].astype(np.int64) * (int(tri.max()) + 1) + e[:, 1]
    o = np.argsort(key)
    key, f = key[o], f[o]
    same = key[1:] == key[:-1]
    return np.stack([f[:-1][same], f[1:][same]], 1)


def choose_photos(S, tri, rounds=6, pull=0.6):
    """best photo per face, then neighbours pull each face towards their photo so the texture
    comes in large patches from one photo each instead of a mosaic of seams"""
    best = np.where(S.max(1) > 0, S.argmax(1), -1)
    pairs = face_neighbours(tri)
    a, b = pairs[:, 0], pairs[:, 1]
    rows = np.arange(len(S))
    for _ in range(rounds):
        votes = np.zeros(S.shape, np.float32)
        for x, y in ((a, b), (b, a)):
            ok = best[y] >= 0
            np.add.at(votes, (x[ok], best[y][ok]), 1)
        score = S * (1 + pull * votes)
        score[S <= 0] = 0
        new = np.where(score.max(1) > 0, score.argmax(1), -1)
        changed = np.mean(new != best)
        best = new
        if changed < 0.002:
            break
    return best


def photo_gains(S, C, best, rounds=4):
    """per-photo colour gain so overlapping photos agree (exposure and white balance differ)"""
    n = S.shape[1]
    gain = np.ones((n, 3), np.float32)
    seen = S > 0
    for _ in range(rounds):
        ref = np.sum(C * gain[None] * seen[..., None], 1) / np.maximum(seen.sum(1), 1)[:, None]
        for k in range(n):
            f = seen[:, k] & (seen.sum(1) > 1)
            if f.sum() < 30:
                continue
            c = C[f, k]
            good = c.min(1) > 8
            if good.sum() < 30:
                continue
            gain[k] = np.median(ref[f][good] / c[good], 0)
        gain /= np.median(gain, 0)
    return np.clip(gain, 0.6, 1.6)


def bake(v, tri, uv, photos, images, size):
    """one best photo per face (no averaging, so detail stays sharp); atlas size x size"""
    from compare_depth import rotation
    h, w = images[0].shape[:2]
    a, b, c = v[tri[:, 0]], v[tri[:, 1]], v[tri[:, 2]]
    cen = (a + b + c) / 3
    nrm = np.cross(b - a, c - a)
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(tri.astype(np.uint32)))
    sharp = photo_sharpness_weights(images)
    n = len(photos)
    S = np.zeros((len(tri), n), np.float32)  # how well photo k shows face f
    C = np.zeros((len(tri), n, 3), np.float32)  # colour of the face centre in photo k
    for k, p in enumerate(photos):
        cam = (cen - p.t) @ rotation(p.q)
        z = -cam[:, 2]
        ok = z > 0.08
        u = p.fx * cam[:, 0] / np.where(ok, z, 1) + p.cx
        y = -p.fy * cam[:, 1] / np.where(ok, z, 1) + p.cy
        margin = max(6, w // 80)
        ok &= (u > margin) & (u < w - margin) & (y > margin) & (y < h - margin)
        i = np.nonzero(ok)[0]
        if not len(i):
            continue
        d = cen[i] - p.t
        dist = np.linalg.norm(d, axis=1)
        facing = -np.sum(nrm[i] * d, 1) / dist
        facing = np.abs(facing)  # poisson normals may be flipped
        rays = np.concatenate([np.repeat(p.t[None], len(i), 0), d / dist[:, None]], 1).astype(np.float32)
        hit = scene.cast_rays(o3d.core.Tensor(rays))
        vis = (hit["t_hit"].numpy() > dist - 0.004) | (hit["primitive_ids"].numpy() == i)
        edge = np.minimum(np.minimum(u[i], w - u[i]), np.minimum(y[i], h - y[i]))
        s = vis * facing ** 2 / np.maximum(dist, 0.15) ** 2 * sharp[k] * np.clip(edge / (w * 0.08), 0.3, 1)
        s[facing < 0.25] = 0
        S[i, k] = s
        img = images[k]
        iu = np.clip(u[i].astype(int), 0, w - 1)
        iv = np.clip(y[i].astype(int), 0, h - 1)
        C[i, k] = img[iv, iu]
    best = choose_photos(S, tri)
    gain = photo_gains(S, C, best)
    print(f"  photo gains {np.round(np.percentile(gain.mean(1), [5, 50, 95]), 2)}", flush=True)
    tex = np.zeros((size, size, 3), np.uint8)
    filled = np.zeros((size, size), bool)
    P = uv * size  # (F,3,2), v down later
    for f in np.nonzero(best >= 0)[0]:
        p = photos[best[f]]
        img = images[best[f]]
        t0, t1, t2 = P[f]
        x0, y0 = np.floor(np.min(P[f], 0)).astype(int)
        x1, y1 = np.ceil(np.max(P[f], 0)).astype(int)
        xs, ys = np.meshgrid(np.arange(max(x0, 0), min(x1 + 1, size)), np.arange(max(y0, 0), min(y1 + 1, size)))
        px, py = xs.ravel() + 0.5, ys.ravel() + 0.5
        den = (t1[1] - t2[1]) * (t0[0] - t2[0]) + (t2[0] - t1[0]) * (t0[1] - t2[1])
        if abs(den) < 1e-12:
            continue
        l0 = ((t1[1] - t2[1]) * (px - t2[0]) + (t2[0] - t1[0]) * (py - t2[1])) / den
        l1 = ((t2[1] - t0[1]) * (px - t2[0]) + (t0[0] - t2[0]) * (py - t2[1])) / den
        l2 = 1 - l0 - l1
        eps = 1.0 / max(1.0, abs(den)) ** 0.5  # about one texel of slack: no cracks between faces
        inside = (l0 >= -eps) & (l1 >= -eps) & (l2 >= -eps)
        if not inside.any():
            continue
        l0, l1, l2 = l0[inside], l1[inside], l2[inside]
        X = l0[:, None] * a[f] + l1[:, None] * b[f] + l2[:, None] * c[f]
        cam = (X - p.t) @ rotation(p.q)
        z = -cam[:, 2]
        u = np.clip(p.fx * cam[:, 0] / z + p.cx - 0.5, 0, w - 1.001)
        yy = np.clip(-p.fy * cam[:, 1] / z + p.cy - 0.5, 0, h - 1.001)
        iu, iv = u.astype(int), yy.astype(int)
        fu, fv = (u - iu)[:, None], (yy - iv)[:, None]
        col = (img[iv, iu] * (1 - fu) * (1 - fv) + img[iv, iu + 1] * fu * (1 - fv)
               + img[iv + 1, iu] * (1 - fu) * fv + img[iv + 1, iu + 1] * fu * fv)
        tx, ty = xs.ravel()[inside], ys.ravel()[inside]
        tex[size - 1 - ty, tx] = np.clip(col * gain[best[f]], 0, 255).astype(np.uint8)  # OBJ v axis points up
        filled[size - 1 - ty, tx] = True
    # grow charts a few texels so filtering does not pull in black
    for _ in range(4):
        pad = np.pad(tex, ((1, 1), (1, 1), (0, 0)))
        fp = np.pad(filled, 1)
        acc = np.zeros(tex.shape, np.float32)
        cnt = np.zeros(filled.shape, np.float32)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                m = fp[1 + dy:size + 1 + dy, 1 + dx:size + 1 + dx]
                acc += pad[1 + dy:size + 1 + dy, 1 + dx:size + 1 + dx] * m[..., None]
                cnt += m
        grow = ~filled & (cnt > 0)
        tex[grow] = (acc[grow] / cnt[grow][:, None]).astype(np.uint8)
        filled |= grow
    return tex, best


def colmap_poses(model_dir):
    """refined photo poses from a photogrammetry.py model, in this tool's convention:
    name -> (t, q) with the ARCore camera (y up, looking along -z)"""
    import os
    from camera_rotation import quaternion
    flip = np.diag([1.0, -1.0, -1.0])
    out = {}
    lines = [l for l in open(os.path.join(model_dir, "images.txt")) if not l.startswith("#")]
    for l in lines[::2]:
        v = l.split()
        if len(v) < 10:
            continue
        qw, qx, qy, qz, tx, ty, tz = map(float, v[1:8])
        r = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                      [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                      [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
        centre = -r.T @ np.array([tx, ty, tz])
        out[v[9]] = (centre, quaternion(r.T @ flip))
    return out


def main():
    src, mesh_path, out = sys.argv[1:4]
    faces, size, count = option("--faces", 150000), option("--size", 4096), option("--photos", 160)
    t0 = time.time()
    scan = s25raw.load(src)
    if "--poses" in sys.argv:
        import refine_poses
        refine_poses.apply(scan, sys.argv[sys.argv.index("--poses") + 1])
    if "--colmap" in sys.argv:
        refined = colmap_poses(option("--colmap", ""))
        names = [f"f{i:04d}.jpg" for i in range(len(scan.full))] if scan.full and "--small" not in sys.argv             else [f"p{i:04d}.jpg" for i in range(len(scan.photos))]
        items = scan.full if names[0].startswith("f") else scan.photos
        from compare_depth import rotation
        agree = option("--agree", 0.0)
        used = 0
        for name, p in zip(names, items):
            if name not in refined:
                continue
            t, q = refined[name]
            if agree:
                r = rotation(q).T @ rotation(p.q)
                turn = np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1)))
                if np.linalg.norm(t - p.t) > agree or turn > 3:
                    continue
            p.t, p.q = t, q
            used += 1
        print(f"{used} photos with refined poses", flush=True)
    if scan.full and "--small" not in sys.argv:
        # work at about 2000 px wide: sharper than any texel of the atlas needs
        k = option("--downscale", max(1, round(scan.full[0].w / 2040)))
        # choose on thumbnails, then decode only the chosen photos at working size
        thumbs = []
        for p in scan.full:
            im = Image.open(io.BytesIO(p.jpeg))
            im.draft("RGB", (p.w // 8, p.h // 8))
            thumbs.append(np.asarray(im.convert("RGB")))
        idx = pick(scan.full, thumbs, count)
        photos, images = [], []
        for i in idx:
            p = scan.full[i]
            im = Image.open(io.BytesIO(p.jpeg)).convert("RGB")
            if k > 1:
                im = im.resize((p.w // k, p.h // k), Image.LANCZOS)
            photos.append(replace(p, fx=p.fx / k, fy=p.fy / k, cx=(p.cx + .5) / k - .5, cy=(p.cy + .5) / k - .5))
            images.append(np.asarray(im))
        idx = list(range(len(photos)))
        print(f"{len(photos)} full-resolution photos at {images[0].shape[1]}x{images[0].shape[0]}", flush=True)
    else:
        photos = [replace(p, cy=p.cy - CROP) for p in scan.photos]
        images = [np.asarray(Image.open(io.BytesIO(p.jpeg)).convert("RGB"))[CROP:384 - CROP] for p in scan.photos]
        idx = pick(photos, images, count)
    mesh = o3d.io.read_triangle_mesh(mesh_path)
    if len(mesh.triangles) > faces:
        mesh = mesh.simplify_quadric_decimation(faces)
    # UV unwrapping needs a manifold mesh
    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    for _ in range(3):
        mesh.remove_non_manifold_edges()
        bad = np.asarray(mesh.get_non_manifold_vertices())
        if len(bad) == 0:
            break
        mesh.remove_vertices_by_index(bad)
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    print(f"mesh {len(mesh.triangles)} faces, {len(idx)} photos ({time.time() - t0:.0f}s)", flush=True)
    import xatlas
    v = np.asarray(mesh.vertices, np.float32)
    f = np.asarray(mesh.triangles, np.uint32)
    vmap, faces_uv, uvs = xatlas.parametrize(v, f)
    # re-index the mesh by the atlas so every vertex has one uv
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v[vmap].astype(np.float64)),
                                     o3d.utility.Vector3iVector(faces_uv.astype(np.int32)))
    mesh.compute_vertex_normals()
    print(f"uv atlas done ({time.time() - t0:.0f}s)", flush=True)
    h, w = images[0].shape[:2]
    v = np.asarray(mesh.vertices)
    tri = np.asarray(mesh.triangles)
    uv = uvs[faces_uv]  # (F,3,2)
    tex, best = bake(v, tri, uv, [photos[i] for i in idx], [images[i] for i in idx], size)
    print(f"baked: {np.mean(best >= 0) * 100:.0f}% of faces textured ({time.time() - t0:.0f}s)", flush=True)
    Image.fromarray(tex).save(out + ".png")
    name = out.replace("\\", "/").split("/")[-1]
    with open(out + ".mtl", "w") as m:
        m.write(f"newmtl photo\nKa 1 1 1\nKd 1 1 1\nillum 1\nmap_Kd {name}.png\n")
    with open(out + ".obj", "w") as o:
        o.write(f"mtllib {name}.mtl\nusemtl photo\n")
        o.write("".join(f"v {a:.5f} {b:.5f} {c:.5f}\n" for a, b, c in v))
        o.write("".join(f"vt {a:.5f} {b:.5f}\n" for a, b in uvs))
        o.write("".join(f"f {a+1}/{a+1} {b+1}/{b+1} {c+1}/{c+1}\n" for a, b, c in tri))
    np.savez_compressed(out + "_mesh.npz", pos=v.astype(np.float32), uv=uvs.astype(np.float32), idx=tri.astype(np.uint32))
    print(f"wrote {out}.obj/.png ({time.time() - t0:.0f}s)")


if __name__ == "__main__":
    main()
