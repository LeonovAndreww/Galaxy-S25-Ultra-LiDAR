"""Turn a scanned object mesh into a game-ready asset: quad retopology, photo texture,
normal map baked from the detailed mesh, real size, Y up, origin at the bottom centre.

  python game_asset.py SCAN.s25raw COLMAP/sparse/aligned HIGH.ply OUT_DIR \
      --instant "Instant Meshes.exe" [--quads 800] [--length 0.1196]

HIGH.ply is the detailed closed surface (object_merge.py output) in the COLMAP frame.
Writes OUT_DIR/asset.glb (base colour + normal map, metres) and asset.obj with its maps.
"""
import argparse
import os
import subprocess
import sys

import cv2
import numpy as np
import open3d as o3d
import trimesh
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))


def close(m):
    """Instant Meshes leaves a few cracks and stray bits: keep the main body, cut faces on
    non-manifold edges and close every hole with a fan around its centre."""
    m.merge_vertices(merge_tex=True, merge_norm=True)
    m = max(m.split(only_watertight=False), key=lambda b: len(b.faces))
    for _ in range(5):
        e, inv, cnt = np.unique(m.edges_sorted, axis=0, return_inverse=True, return_counts=True)
        bad = cnt[inv.ravel()].reshape(-1, 3).max(1) > 2
        if bad.any():
            m.update_faces(~bad)
            m.remove_unreferenced_vertices()
            continue
        border = trimesh.grouping.group_rows(m.edges_sorted, require_count=1)
        if len(border) == 0:
            break
        edges = m.edges[border]  # directed as in their faces; the fill runs the other way
        nxt = {a: b for a, b in edges}
        seen, v, faces = set(), list(m.vertices), list(m.faces)
        for start in list(nxt):
            if start in seen:
                continue
            loop, k = [], start
            while k not in seen and k in nxt:
                seen.add(k)
                loop.append(k)
                k = nxt[k]
            if len(loop) < 3:
                continue
            c = len(v)
            v.append(m.vertices[loop].mean(0))
            faces += [[loop[i + 1 - len(loop)], loop[i], c] for i in range(len(loop))]
        m = trimesh.Trimesh(np.array(v), np.array(faces), process=True)
    trimesh.repair.fix_normals(m)
    return m


def retopo(high, out_dir, instant, quads):
    base = high.filter_smooth_taubin(30)
    base_path = os.path.join(out_dir, "base.ply")
    o3d.io.write_triangle_mesh(base_path, base)
    quad_path = os.path.join(out_dir, "retopo_quads.obj")
    # pure quad mode doubles the resolution twice, so ask for a quarter of the vertices
    subprocess.run([instant, "-o", quad_path, "-v", str(max(quads // 4, 50)), "-d", "-r", "4", "-p", "4",
                    "-S", "2", base_path], check=True, capture_output=True)
    m = close(trimesh.load(quad_path, process=False))
    path = os.path.join(out_dir, "retopo.ply")
    m.export(path)
    print(f"retopology: {len(m.faces)} triangles from quads, watertight {m.is_watertight}")
    return path


def rasterize(uv, idx, size):
    """Per texel: triangle id (-1 for none) and barycentrics, OBJ v axis up."""
    tid = np.full((size, size), -1, np.int32)
    bary = np.zeros((size, size, 3), np.float32)
    P = uv[idx] * size
    for f, (t0, t1, t2) in enumerate(P):
        x0, y0 = np.floor(np.min(P[f], 0)).astype(int)
        x1, y1 = np.ceil(np.max(P[f], 0)).astype(int)
        xs, ys = np.meshgrid(np.arange(max(x0, 0), min(x1 + 1, size)), np.arange(max(y0, 0), min(y1 + 1, size)))
        px, py = xs.ravel() + .5, ys.ravel() + .5
        den = (t1[1] - t2[1]) * (t0[0] - t2[0]) + (t2[0] - t1[0]) * (t0[1] - t2[1])
        if abs(den) < 1e-12:
            continue
        l0 = ((t1[1] - t2[1]) * (px - t2[0]) + (t2[0] - t1[0]) * (py - t2[1])) / den
        l1 = ((t2[1] - t0[1]) * (px - t2[0]) + (t0[0] - t2[0]) * (py - t2[1])) / den
        l2 = 1 - l0 - l1
        eps = 1.0 / max(1.0, abs(den)) ** .5
        ins = (l0 >= -eps) & (l1 >= -eps) & (l2 >= -eps)
        r, c = size - 1 - ys.ravel()[ins], xs.ravel()[ins]
        tid[r, c] = f
        bary[r, c] = np.stack([l0[ins], l1[ins], l2[ins]], 1)
    return tid, bary


def dilate(img, mask, steps=16):
    """Grow the charts outwards so mipmaps do not bleed the background in."""
    img, mask = img.astype(np.float32), mask.copy()
    k = np.ones((3, 3), np.float32)
    for _ in range(steps):
        acc = cv2.filter2D(img * mask[..., None], -1, k, borderType=cv2.BORDER_CONSTANT)
        cnt = cv2.filter2D(mask.astype(np.float32), -1, k, borderType=cv2.BORDER_CONSTANT)
        grow = (~mask) & (cnt > 0)
        img[grow] = acc[grow] / cnt[grow, None]
        mask = mask | grow
    return img


def bake_normals(pos, uv, idx, tid, bary, high):
    """Tangent-space normal map of HIGH on the low mesh (per-face tangents from the uv layout)."""
    low = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(pos), o3d.utility.Vector3iVector(idx))
    low.compute_vertex_normals()
    vn = np.asarray(low.vertex_normals)
    high.compute_vertex_normals()
    hv, hn, ht = np.asarray(high.vertices), np.asarray(high.vertex_normals), np.asarray(high.triangles)

    e1, e2 = pos[idx[:, 1]] - pos[idx[:, 0]], pos[idx[:, 2]] - pos[idx[:, 0]]
    d1, d2 = uv[idx[:, 1]] - uv[idx[:, 0]], uv[idx[:, 2]] - uv[idx[:, 0]]
    r = d1[:, 0] * d2[:, 1] - d2[:, 0] * d1[:, 1]
    r = np.where(np.abs(r) < 1e-12, 1e-12, r)
    T = (e1 * d2[:, 1:2] - e2 * d1[:, 1:2]) / r[:, None]
    B = (e2 * d1[:, 0:1] - e1 * d2[:, 0:1]) / r[:, None]

    m = tid >= 0
    f = tid[m]
    w = bary[m]
    P = (pos[idx[f]] * w[..., None]).sum(1)
    N = (vn[idx[f]] * w[..., None]).sum(1)
    N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(high))
    hit = scene.compute_closest_points(o3d.core.Tensor(P.astype(np.float32)))
    pid = hit["primitive_ids"].numpy()
    puv = hit["primitive_uvs"].numpy()
    hw = np.stack([1 - puv[:, 0] - puv[:, 1], puv[:, 0], puv[:, 1]], 1)
    H = (hn[ht[pid]] * hw[..., None]).sum(1)
    H /= np.linalg.norm(H, axis=1, keepdims=True) + 1e-12

    t = T[f] - N * (T[f] * N).sum(1, keepdims=True)
    t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-12
    b = np.cross(N, t) * np.sign((np.cross(N, t) * B[f]).sum(1, keepdims=True))
    ts = np.stack([(H * t).sum(1), (H * b).sum(1), (H * N).sum(1)], 1)
    ts[ts[:, 2] < 0.5] = (0, 0, 1)  # the closest high-poly point is on another part: keep flat
    ts /= np.linalg.norm(ts, axis=1, keepdims=True)
    out = np.zeros(tid.shape + (3,), np.float32)
    out[..., 2] = 1
    out[m] = ts
    return np.clip(dilate((out + 1) * 127.5, m), 0, 255).astype(np.uint8)


def canonical(pos, length=None):
    """Y up (flat bottom down), length along Z with the front (away from the hump) at -Z,
    origin at the centre of the footprint on the bottom; optional uniform scale to LENGTH."""
    c = pos.mean(0)
    _, _, R = np.linalg.svd(pos - c, full_matrices=False)
    p = (pos - c) @ R.T  # major, middle, minor (height)
    h = p[:, 2]
    if np.sum(h < h.min() + .001) < np.sum(h > h.max() - .001):
        p[:, 2] *= -1
        p[:, 1] *= -1
    top = p[np.argmax(p[:, 2]), 0]
    if top < (p[:, 0].max() + p[:, 0].min()) / 2:  # hump towards -major: flip so it sits at +Z
        p[:, 0] *= -1
        p[:, 1] *= -1
    # glTF: X right, Y up, -Z forward
    q = np.stack([p[:, 1], p[:, 2], p[:, 0]], 1)
    lo, hi = q.min(0), q.max(0)
    q -= [(lo[0] + hi[0]) / 2, lo[1], (lo[2] + hi[2]) / 2]
    s = 1.0 if not length else length / (hi[2] - lo[2])
    return q * s, s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan")
    ap.add_argument("colmap")
    ap.add_argument("high")
    ap.add_argument("out")
    ap.add_argument("--instant", required=True, help="Instant Meshes executable")
    ap.add_argument("--quads", type=int, default=3000)
    ap.add_argument("--size", type=int, default=2048)
    ap.add_argument("--length", type=float, help="known real length in metres (uniform scale)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    high = o3d.io.read_triangle_mesh(a.high)

    low_path = retopo(high, a.out, a.instant, a.quads)
    prefix = os.path.join(a.out, "low")
    subprocess.run([sys.executable, os.path.join(HERE, "texture.py"), a.scan, low_path, prefix,
                    "--colmap", a.colmap, "--size", str(a.size), "--faces", "1000000", "--blend", "10"], check=True)
    d = np.load(prefix + "_mesh.npz")
    pos, uv, idx = d["pos"].astype(np.float64), d["uv"].astype(np.float64), d["idx"].astype(np.int64)

    tid, bary = rasterize(uv, idx, a.size)
    tex = np.asarray(Image.open(prefix + ".png").convert("RGB"))
    covered = tid >= 0
    unseen = covered & (tex.sum(2) == 0)
    if unseen.any():  # faces no photo saw (the bottom): paint them from their surroundings
        tex = cv2.inpaint(tex, unseen.astype(np.uint8), 9, cv2.INPAINT_TELEA)
    tex = np.clip(dilate(tex, covered), 0, 255).astype(np.uint8)
    nrm = bake_normals(pos, uv, idx, tid, bary, high)
    print(f"textures: {unseen.sum() / covered.sum():.0%} of the surface unseen and filled")

    q, s = canonical(pos, a.length)
    size_mm = (q.max(0) - q.min(0)) * 1000
    print(f"size W x H x L: {size_mm[0]:.1f} x {size_mm[1]:.1f} x {size_mm[2]:.1f} mm (scale {s:.3f})")
    base_img, nrm_img = Image.fromarray(tex), Image.fromarray(nrm)
    base_img.save(os.path.join(a.out, "asset_basecolor.png"))
    nrm_img.save(os.path.join(a.out, "asset_normal.png"))
    mat = trimesh.visual.material.PBRMaterial(baseColorTexture=base_img, normalTexture=nrm_img,
                                              metallicFactor=0.0, roughnessFactor=0.7)
    mesh = trimesh.Trimesh(q, idx, visual=trimesh.visual.TextureVisuals(uv=uv, material=mat), process=False)
    mesh.export(os.path.join(a.out, "asset.glb"))
    mesh.export(os.path.join(a.out, "asset.obj"))
    print(f"wrote {a.out}/asset.glb: {len(idx)} triangles, {len(q)} vertices")


if __name__ == "__main__":
    main()
