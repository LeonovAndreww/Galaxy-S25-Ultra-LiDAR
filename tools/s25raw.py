"""Reader for .s25raw files written by the app (RawScan.java)."""
from __future__ import annotations
import gzip, struct, sys
from dataclasses import dataclass, field
import numpy as np


@dataclass
class Tof:
    ts: int
    t: np.ndarray
    q: np.ndarray  # x, y, z, w
    near: int
    limit: int
    angle: float
    fast: bool
    mm: np.ndarray  # 64 zones, zone order as DepthFrame.index
    flags: np.ndarray


@dataclass
class Depth:
    ts: int
    w: int
    h: int
    fx: float
    fy: float
    cx: float
    cy: float
    t: np.ndarray
    q: np.ndarray
    depth: np.ndarray  # uint16 mm, h x w
    conf: np.ndarray  # uint8, h x w
    dense: np.ndarray | None


@dataclass
class Photo:
    ts: int
    t: np.ndarray
    q: np.ndarray
    fx: float
    fy: float
    cx: float
    cy: float
    jpeg: bytes


# S25 Ultra main camera, 4:3 JPEG at 3648x2736, calibrated with OpenCV on a checkerboard
# (13 views, 0.32 px RMS); COLMAP's self-calibration on a real scan agrees within 0.3 %.
# ARCore reports fy 15-30 % too large and varying between sessions (2848, 3110), so the
# recorded intrinsics of full photos are replaced by these, scaled to the photo size.
S25_MAIN_4X3 = (3648, 2736, 2488.6, 2489.9, 1823.4, 1338.3)


def full_intrinsics(fx, fy, cx, cy, w, h):
    W, H, FX, FY, CX, CY = S25_MAIN_4X3
    if abs(w * H - h * W) > max(w, h) or abs(fy / fx - 1) < 0.05:
        return fx, fy, cx, cy  # another aspect, or already square: keep the recorded values
    k = w / W
    return FX * k, FY * k, (CX + .5) * k - .5, (CY + .5) * k - .5


@dataclass
class FullPhoto:
    """full-resolution camera frame (sensor orientation, like Photo)"""
    ts: int
    t: np.ndarray
    q: np.ndarray
    fx: float
    fy: float
    cx: float
    cy: float
    w: int
    h: int
    jpeg: bytes


@dataclass
class Scan:
    flags: int
    fov: float
    started: int
    tof: list = field(default_factory=list)
    calib: list = field(default_factory=list)
    depth: list = field(default_factory=list)
    photos: list = field(default_factory=list)
    full: list = field(default_factory=list)

    @property
    def depth_mode(self):
        return bool(self.flags & 1)


MAX_CALIBRATION_ZONES = 64
MAX_DEPTH_PIXELS = 4_000_000
MAX_FULL_PIXELS = 64_000_000
MAX_PHOTO_BYTES = 8_000_000
MAX_FULL_BYTES = 40_000_000


def check_size(value, limit, kind):
    if not 0 < value <= limit:
        raise ValueError(f"bad {kind} size")


class _Reader:
    def __init__(self, f):
        self.f = f

    def take(self, n):
        b = self.f.read(n)
        if len(b) != n:
            raise EOFError
        return b

    def unpack(self, fmt):
        return struct.unpack(">" + fmt, self.take(struct.calcsize(">" + fmt)))


def load(path):
    with gzip.open(path, "rb") as f:
        r = _Reader(f)
        magic = r.take(r.unpack("H")[0]).decode()
        if magic != "S25RAW":
            raise ValueError("not a raw scan")
        version, flags, fov, started = r.unpack("iifq")
        if version != 1:
            raise ValueError(f"unsupported version {version}")
        scan = Scan(flags, fov, started)
        try:
            while True:
                tag = r.take(1)
                if tag == b"E":
                    break
                if tag == b"T":
                    ts, = r.unpack("q")
                    v = r.unpack("7f")
                    near, limit, angle, fast = r.unpack("iif?")
                    z = np.frombuffer(r.take(64 * 3), dtype=np.dtype([("mm", ">u2"), ("fl", "i1")]))
                    scan.tof.append(Tof(ts, np.array(v[:3]), np.array(v[3:]), near, limit, angle, fast,
                                        z["mm"].astype(np.int32), z["fl"].astype(np.int32)))
                elif tag == b"C":
                    n, = r.unpack("i")
                    check_size(n, MAX_CALIBRATION_ZONES, "calibration")
                    a = np.array(r.unpack(f"{n}f")); b = np.array(r.unpack(f"{n}f"))
                    scan.calib.append((a, b))
                elif tag == b"D":
                    ts, w, h, fx, fy, cx, cy = r.unpack("qii4f")
                    check_size(w * h if w > 0 and h > 0 else 0, MAX_DEPTH_PIXELS, "depth")
                    v = r.unpack("7f")
                    d = np.frombuffer(r.take(w * h * 2), ">u2").reshape(h, w).astype(np.uint16)
                    c = np.frombuffer(r.take(w * h), np.uint8).reshape(h, w)
                    dense = None
                    if r.unpack("?")[0]:
                        dense = np.frombuffer(r.take(w * h * 2), ">u2").reshape(h, w).astype(np.uint16)
                    scan.depth.append(Depth(ts, w, h, fx, fy, cx, cy, np.array(v[:3]), np.array(v[3:]), d, c, dense))
                elif tag == b"P":
                    ts, = r.unpack("q")
                    v = r.unpack("7f")
                    fx, fy, cx, cy, n = r.unpack("4fi")
                    check_size(n, MAX_PHOTO_BYTES, "photo")
                    scan.photos.append(Photo(ts, np.array(v[:3]), np.array(v[3:]), fx, fy, cx, cy, r.take(n)))
                elif tag == b"H":
                    ts, = r.unpack("q")
                    v = r.unpack("7f")
                    fx, fy, cx, cy, w, h, n = r.unpack("4f3i")
                    check_size(w * h if w > 0 and h > 0 else 0, MAX_FULL_PIXELS, "full photo dimensions")
                    check_size(n, MAX_FULL_BYTES, "full photo")
                    fx, fy, cx, cy = full_intrinsics(fx, fy, cx, cy, w, h)
                    scan.full.append(FullPhoto(ts, np.array(v[:3]), np.array(v[3:]), fx, fy, cx, cy, w, h, r.take(n)))
                else:
                    raise ValueError(f"bad record {tag!r}")
        except EOFError:
            pass  # recording interrupted: keep complete records
        return scan


if __name__ == "__main__":
    s = load(sys.argv[1])
    print(f"depth mode={s.depth_mode} fov={s.fov:.1f} tof={len(s.tof)} calib={len(s.calib)} depth={len(s.depth)} photos={len(s.photos)} full={len(s.full)}")
    if s.depth:
        valid = np.mean([np.mean(d.depth & 0x1FFF > 0) for d in s.depth])
        conf = np.mean([np.mean(d.conf[d.depth > 0]) if (d.depth > 0).any() else 0 for d in s.depth])
        dense = np.mean([np.mean(d.dense > 0) for d in s.depth if d.dense is not None]) if s.depth[0].dense is not None else 0
        print(f"depth {s.depth[0].w}x{s.depth[0].h}: raw valid {valid:.1%}, mean conf {conf:.0f}, dense valid {dense:.1%}")
        path = np.array([d.t for d in s.depth])
        print(f"camera travel {np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)) * 1000:.0f} mm")
