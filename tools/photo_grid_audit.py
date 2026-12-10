"""Compare the recorded RGB grids without changing a scan or its calibration."""

import argparse
from collections import Counter
import io
import json

import numpy as np
from PIL import Image

import s25raw


def paired_photos(scan):
    small = Counter(p.ts for p in scan.photos if p.ts > 0)
    full = Counter(p.ts for p in scan.full if p.ts > 0)
    common = small.keys() & full.keys()
    unique = {ts for ts in common if small[ts] == full[ts] == 1}
    a = {p.ts: p for p in scan.photos if p.ts in unique}
    b = {p.ts: p for p in scan.full if p.ts in unique}
    return [(a[ts], b[ts]) for ts in sorted(unique)], len(common - unique)


def raster(photo, expected, resize):
    with Image.open(io.BytesIO(photo.jpeg)) as image:
        if image.format != "JPEG" or image.size != expected:
            raise ValueError(f"Expected a {expected[0]}x{expected[1]} JPEG, got "
                             f"{image.size} {image.format}")
        orientation = image.getexif().get(274, 1)
        gray = image.convert("L").resize(resize, Image.Resampling.LANCZOS)
        return np.asarray(gray), orientation


def reciprocal_matches(cv, a, b):
    sift = cv.SIFT_create(nfeatures=1800)
    ka, da = sift.detectAndCompute(a, None)
    kb, db = sift.detectAndCompute(b, None)
    if da is None or db is None or min(len(da), len(db)) < 2:
        return np.empty((0, 2)), np.empty((0, 2))
    matcher = cv.BFMatcher(cv.NORM_L2)

    def filtered(d1, d2):
        return {x.queryIdx: x.trainIdx for x, y in matcher.knnMatch(d1, d2, k=2)
                if x.distance < .75 * y.distance}

    forward, backward = filtered(da, db), filtered(db, da)
    pairs = [(ka[i].pt, kb[j].pt) for i, j in forward.items() if backward.get(j) == i]
    if not pairs:
        return np.empty((0, 2)), np.empty((0, 2))
    a, b = zip(*pairs)
    return np.asarray(a, dtype=np.float32), np.asarray(b, dtype=np.float32)


def fit_grid(cv, expected, observed, size):
    w, h = size
    if len(expected) < 12:
        return {"status": "insufficient_matches", "matches": len(expected)}
    matrix, inliers = cv.estimateAffine2D(expected, observed, method=cv.RANSAC,
                                         ransacReprojThreshold=2.0, maxIters=4000,
                                         confidence=.999, refineIters=10)
    if matrix is None:
        return {"status": "no_consensus", "matches": len(expected)}
    ok = inliers.ravel().astype(bool)
    x, y = expected[ok], observed[ok]
    row = {"matches": len(expected), "inliers": len(x),
           "inlier_ratio": round(float(ok.mean()), 4)}
    if len(x) < 12 or ok.mean() < .5:
        return {"status": "no_consensus", **row}
    span = np.ptp(x, axis=0) / [w, h]
    area = cv.contourArea(cv.convexHull(x.astype(np.float32))) / (w * h)
    row["inlier_span_fraction"] = span.round(4).tolist()
    row["inlier_area_fraction"] = round(float(area), 4)
    if min(span) < .40 or area < .16 or np.linalg.det(matrix[:, :2]) <= 0:
        return {"status": "insufficient_spatial_coverage", **row}

    def errors(delta):
        return np.quantile(np.linalg.norm(delta, axis=1), [.5, .9]).round(3).tolist()

    center = (np.array(size) - 1) / 2
    return {"status": "measured", **row,
            "affine_from_nominal_small_to_recorded_small": matrix.round(7).tolist(),
            "center_shift_px": (matrix[:, :2] @ center + matrix[:, 2] - center).round(3).tolist(),
            "nominal_error_px_p50_p90": errors(y - x),
            "affine_inlier_error_px_p50_p90": errors(y - (x @ matrix[:, :2].T + matrix[:, 2]))}


def measure_pair(cv, small, full):
    size = (512, 384)
    expected, full_orientation = raster(full, (full.w, full.h), size)
    observed, small_orientation = raster(small, size, size)
    a, b = reciprocal_matches(cv, expected, observed)
    return {"timestamp_ns": small.ts, "full_size": [full.w, full.h],
            "nominal_scale_xy": [size[0] / full.w, size[1] / full.h],
            "raster_exif_orientation": {"full": full_orientation, "small": small_orientation},
            **fit_grid(cv, a, b, size)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", help="Original .s25raw recording")
    parser.add_argument("--count-only", action="store_true", help="Count exact pairs without OpenCV")
    parser.add_argument("--max-pairs", type=int, default=24, help="Compare up to this many pairs")
    args = parser.parse_args()
    if args.max_pairs < 1:
        parser.error("--max-pairs must be positive")
    scan = s25raw.load(args.scan)
    pairs, ambiguous = paired_photos(scan)
    report = {"small_photos": len(scan.photos), "full_photos": len(scan.full),
              "exact_unique_pairs": len(pairs), "ambiguous_shared_timestamps": ambiguous,
              "small_photo_source": "not recorded", "measurements": []}
    if pairs and not args.count_only:
        try:
            import cv2
        except ImportError:
            parser.error("Measurements need opencv-python-headless; --count-only does not")
        sample = np.linspace(0, len(pairs) - 1, min(len(pairs), args.max_pairs), dtype=int)
        for index in sample:
            small, full = pairs[index]
            try:
                row = measure_pair(cv2, small, full)
            except (ValueError, OSError) as error:
                row = {"timestamp_ns": small.ts, "status": "invalid_image", "error": str(error)}
            report["measurements"].append(row)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
