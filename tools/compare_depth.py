"""Compare monocular depth networks on the colour frames of a raw scan.

For every photo the network's relative inverse depth is fitted (scale and shift) to
confident ARCore depth from the nearest depth frame, reprojected into the photo with the
recorded poses. Half of the points fit, the other half measure the error.

    python tools/compare_depth.py scan.s25raw small=models/small.onnx large=models/large.onnx

Needs numpy, pillow and onnxruntime.
"""
import io
import sys
import time

import numpy as np
from PIL import Image

import s25raw

MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


def rotation(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def depth_points(d, min_conf=60):
    """World points of confident raw ARCore depth (camera looks along -z, y up)."""
    v, u = np.nonzero((d.depth > 0) & (d.conf >= min_conf))
    z = d.depth[v, u].astype(np.float32) * 0.001
    keep = (z > 0.12) & (z < 3)
    u, v, z = u[keep], v[keep], z[keep]
    cam = np.stack([(u + 0.5 - d.cx) / d.fx * z, -(v + 0.5 - d.cy) / d.fy * z, -z], 1)
    return cam @ rotation(d.q).T + d.t


def project(photo, world, w, h):
    cam = (world - photo.t) @ rotation(photo.q)
    z = -cam[:, 2]
    ok = z > 0.05
    u = photo.fx * cam[:, 0] / np.where(ok, z, 1) + photo.cx
    v = -photo.fy * cam[:, 1] / np.where(ok, z, 1) + photo.cy
    ok &= (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
    return u[ok], v[ok], z[ok]


class Net:
    def __init__(self, path, size=(518, 392)):
        import onnxruntime as ort
        self.session = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
        self.input = self.session.get_inputs()[0]
        shape = self.input.shape
        fixed = all(isinstance(s, int) for s in shape[2:])
        self.size = (shape[3], shape[2]) if fixed else None
        self.width = size[0]

    def __call__(self, rgb):
        h, w = rgb.shape[:2]
        # keep the image's aspect ratio (sides multiples of 14 for the ViT patches)
        size = self.size or (self.width, max(14, round(self.width * h / w / 14) * 14))
        img = Image.fromarray(rgb).resize(size, Image.BICUBIC)
        x = ((np.asarray(img, np.float32) / 255 - MEAN) / STD).transpose(2, 0, 1)[None]
        out = self.session.run(None, {self.input.name: x})[0]
        return np.squeeze(out).astype(np.float32)


def sample(pred, u, v, w, h):
    ph, pw = pred.shape
    x = np.clip((u + 0.5) * pw / w - 0.5, 0, pw - 1.001)
    y = np.clip((v + 0.5) * ph / h - 0.5, 0, ph - 1.001)
    i, j = x.astype(int), y.astype(int)
    a, b = x - i, y - j
    return ((pred[j, i] * (1 - a) + pred[j, i + 1] * a) * (1 - b)
            + (pred[j + 1, i] * (1 - a) + pred[j + 1, i + 1] * a) * b)


def fit(d, z):
    """inverse depth = a * prediction + b, refit once without the worst 20%."""
    keep = np.ones(len(d), bool)
    for _ in range(2):
        A = np.stack([d[keep], np.ones(keep.sum())], 1)
        a, b = np.linalg.lstsq(A, 1 / z[keep], rcond=None)[0]
        err = np.abs(1 / np.maximum(a * d + b, 1e-3) - z)
        keep = err <= np.percentile(err, 80)
    return a, b


def main():
    scan = s25raw.load(sys.argv[1])
    nets = {}
    for arg in sys.argv[2:]:
        name, path = arg.split("=", 1)
        nets[name] = Net(path)
    depth_ts = np.array([d.ts for d in scan.depth], np.int64)
    if not len(depth_ts) or not scan.photos:
        sys.exit("scan has no depth frames or photos")
    stats = {n: {"rel": [], "d05": [], "ms": []} for n in nets}
    used = 0
    for photo in scan.photos:
        rgb = np.asarray(Image.open(io.BytesIO(photo.jpeg)).convert("RGB"))
        h, w = rgb.shape[:2]
        # ARCore depth around the photo, up to 3 frames, gives the reference points
        near = np.argsort(np.abs(depth_ts - photo.ts))[:3]
        world = [depth_points(scan.depth[k]) for k in near if abs(depth_ts[k] - photo.ts) < 300_000_000]
        if not world:
            continue
        u, v, z = project(photo, np.concatenate(world), w, h)
        if len(z) < 200:
            continue
        used += 1
        rng = np.random.default_rng(used)
        half = rng.random(len(z)) < 0.5
        for name, net in nets.items():
            t0 = time.perf_counter()
            pred = net(rgb)
            stats[name]["ms"].append((time.perf_counter() - t0) * 1000)
            d = sample(pred, u, v, w, h)
            a, b = fit(d[half], z[half])
            est = 1 / np.maximum(a * d[~half] + b, 1e-3)
            rel = np.abs(est - z[~half]) / z[~half]
            stats[name]["rel"].append(np.median(rel))
            stats[name]["d05"].append(np.mean(rel < 0.05))
    print(f"photos evaluated: {used} of {len(scan.photos)}")
    print(f"{'model':8} {'median rel. error':>18} {'within 5%':>10} {'ms/frame':>9}")
    for name, s in stats.items():
        if s["rel"]:
            print(f"{name:8} {np.median(s['rel']) * 100:17.2f}% {np.mean(s['d05']) * 100:9.1f}% {np.median(s['ms']):9.0f}")


if __name__ == "__main__":
    main()
