"""Compute one metric depth map per photo of a raw scan with a chosen method.

    python tools/depth_maps.py scan.s25raw out.npz METHOD [options]

Methods:
  dav2=model.onnx        Depth Anything V2 (ONNX), affine fit to ARCore per photo
  dav2g=model.onnx       same, scale corrected per image region by ARCore
  promptda=REPO_DIR[:size]  Prompt Depth Anything: ARCore depth as the metric prompt (PyTorch)
  da3=MODEL_NAME         Depth Anything 3, all photos together with known poses (PyTorch)
  arcore                 ARCore raw depth upsampled to the photo (reference)

Options: --every N (use every Nth photo, default 6), --max-depth M (default 1.4)
Output: npz of float16 depth maps (metres) at the cropped photo size, keyed by photo timestamp.
"""
import io
import sys
import time
from dataclasses import replace

import numpy as np
from PIL import Image

import s25raw
from compare_depth import rotation, depth_points, project, sample, fit
from reconstruct import CROP


def option(name, default):
    if name in sys.argv:
        return type(default)(sys.argv[sys.argv.index(name) + 1])
    return default


def arcore_prompt(scan, p, depth_ts, scale, w, h):
    """ARCore points around the photo's time, rendered into the photo as a sparse depth image"""
    near = [k for k in np.argsort(np.abs(depth_ts - p.ts))[:3] if abs(depth_ts[k] - p.ts) < 300_000_000 and k % 10 != 5]
    if not near:
        return None, None
    u, v, z = project(p, np.concatenate([depth_points(scan.depth[k]) for k in near]), w, h)
    z = z * scale
    img = np.zeros((h, w), np.float32)
    ui, vi = u.astype(int), v.astype(int)
    order = np.argsort(-z)  # nearest written last wins
    img[vi[order], ui[order]] = z[order]
    return (u, v, z), img


def main():
    src, out, method = sys.argv[1], sys.argv[2], sys.argv[3]
    every = option("--every", 6)
    max_depth = option("--max-depth", 1.4)
    scan = s25raw.load(src)
    ratios = np.concatenate([a / b for a, b in scan.calib]) if scan.calib else np.ones(1)
    scale = float(np.clip(np.median(ratios), 0.93, 1.07))
    depth_ts = np.array([d.ts for d in scan.depth], np.int64)
    photos = [replace(p, cy=p.cy - CROP) for p in scan.photos[::every]]
    images = [np.asarray(Image.open(io.BytesIO(p.jpeg)).convert("RGB"))[CROP:384 - CROP] for p in photos]
    h, w = images[0].shape[:2]
    kind, _, arg = method.partition("=")
    maps = {}
    t0 = time.time()
    if kind in ("dav2", "dav2g"):
        from compare_depth import Net
        from reconstruct import guided_depth
        net = Net(arg)
        for p, rgb in zip(photos, images):
            pts, _ = arcore_prompt(scan, p, depth_ts, scale, w, h)
            if pts is None or len(pts[2]) < 300:
                continue
            pred = net(rgb)
            u, v, z = pts
            if kind == "dav2g":
                d = guided_depth(pred, u, v, z, w, h)
                if d is None:
                    continue
            else:
                a, b = fit(sample(pred, u, v, w, h), z)
                full = np.asarray(Image.fromarray(pred).resize((w, h), Image.BILINEAR))
                inv = a * full + b
                d = np.where(inv > 0.2, 1 / np.maximum(inv, 1e-3), 0)
            maps[str(p.ts)] = d
    elif kind == "arcore":
        for p in photos:
            pts, img = arcore_prompt(scan, p, depth_ts, scale, w, h)
            if img is not None:
                maps[str(p.ts)] = img
    elif kind == "promptda":
        import torch
        repo, _, size = arg.rpartition(":")
        if size not in ("vits", "vitb", "vitl"):
            repo, size = arg, ""
        sys.path.insert(0, repo)
        from promptda.promptda import PromptDA
        enc = size or "vits"
        model = PromptDA.from_pretrained(f"depth-anything/prompt-depth-anything-{enc}",
                                         model_kwargs={"encoder": enc}).to("cuda").eval()
        for p, rgb in zip(photos, images):
            # prompt: ARCore depth (frames around this photo) rendered into a 160x90 grid,
            # the native ARCore depth size, like the iPhone LiDAR map the model was trained with
            pts, _ = arcore_prompt(scan, p, depth_ts, scale, w, h)
            if pts is None or len(pts[2]) < 300:
                continue
            u, v, z = pts
            grid = np.zeros((90, 160), np.float32)
            gu = np.clip((u * 160 / w).astype(int), 0, 159)
            gv = np.clip((v * 90 / h).astype(int), 0, 89)
            order = np.argsort(-z)
            grid[gv[order], gu[order]] = z[order]
            grid = fill_holes(grid, 8)
            img = np.asarray(Image.fromarray(rgb).resize((504, 280), Image.BICUBIC))
            image = torch.from_numpy(img.copy()).permute(2, 0, 1)[None].float().cuda() / 255
            prompt = torch.from_numpy(grid)[None, None].cuda()
            with torch.no_grad():
                pred = model.predict(image, prompt)[0, 0].float().cpu().numpy()
            maps[str(p.ts)] = np.asarray(Image.fromarray(pred).resize((w, h), Image.BILINEAR))
    elif kind == "da3":
        import torch
        from depth_anything_3.api import DepthAnything3
        model = DepthAnything3.from_pretrained(arg).to("cuda").eval()
        chunk = option("--chunk", 16)
        for s in range(0, len(photos), chunk):
            group = photos[s:s + chunk]
            imgs = images[s:s + chunk]
            ext = np.stack([w2c(p) for p in group]).astype(np.float32)
            K = np.stack([np.array([[p.fx, 0, p.cx], [0, p.fy, p.cy], [0, 0, 1]]) for p in group]).astype(np.float32)
            with torch.no_grad():
                try:
                    pred = model.inference(imgs, extrinsics=ext, intrinsics=K, process_res=504)
                except Exception:
                    # nearly collinear cameras: pose alignment is degenerate; scale comes from ARCore below
                    pred = model.inference(imgs, process_res=504)
            depth = np.asarray(pred.depth)
            for p, rgb, dm in zip(group, imgs, depth):
                dm = np.asarray(Image.fromarray(dm.astype(np.float32)).resize((w, h), Image.BILINEAR))
                pts, _ = arcore_prompt(scan, p, depth_ts, scale, w, h)
                if pts is not None and len(pts[2]) > 300:
                    u, v, z = pts
                    at = dm[v.astype(int), u.astype(int)]
                    ok = at > 0
                    dm = dm * float(np.median(z[ok] / at[ok]))  # metric scale from ARCore
                maps[str(p.ts)] = dm
            del pred, depth
            import gc
            gc.collect()
            torch.cuda.empty_cache()
            print(f"  da3 {s + len(group)}/{len(photos)} ({time.time() - t0:.0f}s)", flush=True)
    else:
        sys.exit("unknown method " + method)
    for k in maps:
        d = np.array(maps[k], np.float32)
        d[(d > max_depth) | ~np.isfinite(d)] = 0
        maps[k] = d.astype(np.float16)
    np.savez_compressed(out, **maps)
    print(f"{method}: {len(maps)} maps in {time.time() - t0:.0f}s")


def w2c(p):
    """world -> OpenCV camera 4x4"""
    r = rotation(p.q)
    flip = np.diag([1.0, -1.0, -1.0])
    e = np.eye(4)
    e[:3, :3] = flip @ r.T
    e[:3, 3] = flip @ (-r.T @ p.t)
    return e


def letterbox(rgb):
    """16:9 photo into the 4:3 frame PromptDA was trained with (black bars)"""
    h, w = rgb.shape[:2]
    H = w * 3 // 4
    out = np.zeros((H, w, 3), np.uint8)
    top = (H - h) // 2
    out[top:top + h] = rgb
    return out


def fill_holes(d, steps=6):
    """nearest-neighbour fill of empty prompt pixels (LiDAR prompts are dense)"""
    d = d.copy()
    for _ in range(steps):
        empty = d == 0
        if not empty.any():
            break
        pad = np.pad(d, 1)
        stack = np.stack([pad[1 + dy:d.shape[0] + 1 + dy, 1 + dx:d.shape[1] + 1 + dx]
                          for dy in (-1, 0, 1) for dx in (-1, 0, 1)])
        cnt = (stack > 0).sum(0)
        s = stack.sum(0)
        d[empty & (cnt > 0)] = (s / np.maximum(cnt, 1))[empty & (cnt > 0)]
    return d


if __name__ == "__main__":
    main()
