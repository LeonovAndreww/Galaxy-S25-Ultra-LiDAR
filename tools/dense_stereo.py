"""Inspect COLMAP maps and compare fusion settings without rerunning PatchMatch."""

import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path, PurePosixPath
import shutil
import subprocess
from tempfile import TemporaryDirectory
import time

import numpy as np

INPUT_TYPES = ("photometric", "geometric")
DEFAULT_SUPPORT = 3
OBJECT_VALID_RGB = (30, 219, 224)
OBJECT_MISSING_RGB = (255, 130, 35)


def run_colmap(colmap, *args, log=None):
    started = time.monotonic()
    result = subprocess.run([colmap, *map(str, args)], capture_output=True, text=True,
                            errors="replace")
    output = result.stdout + "\n" + result.stderr
    if log is not None:
        Path(log).write_text(output, encoding="utf-8")
    if result.returncode:
        print(output[-6000:])
        raise SystemExit(f"{args[0]} failed (exit {result.returncode})")
    print(f"  {args[0]} {time.monotonic() - started:.0f}s", flush=True)
    return output


def read_depth_map(path):
    """Decode camera Z from one single-channel COLMAP depth map."""
    with path.open("rb") as stream:
        header = bytearray()
        while header.count(b"&") < 3:
            char = stream.read(1)
            if not char or len(header) >= 64:
                raise ValueError(f"Invalid COLMAP map header: {path}")
            header.extend(char)
        width, height, channels = map(int, header[:-1].split(b"&"))
        if width <= 0 or height <= 0 or channels != 1:
            raise ValueError(f"Invalid COLMAP depth map dimensions: {path}")
        if path.stat().st_size - stream.tell() != 4 * width * height:
            raise ValueError(f"Invalid COLMAP depth map size: {path}")
        depth = np.fromfile(stream, dtype="<f4")
    if channels != 1:
        raise ValueError(f"Expected one depth channel: {path}")
    return depth.reshape(height, width)


def read_coverage(path):
    depth = read_depth_map(path)
    return int(np.count_nonzero(np.isfinite(depth) & (depth > 0))), depth.size


def coverage_overlay(rgb, mask, valid):
    """Tint only subject pixels; leave the source photograph visible beneath."""
    colors = np.where(valid[mask, None], OBJECT_VALID_RGB, OBJECT_MISSING_RGB)
    preview = rgb.copy()
    preview[mask] = (rgb[mask].astype(np.uint16) + 2 * colors) // 3
    return preview


def object_report(workspace, masks, overlay_root=None):
    """Compare the subject and background on the exact undistorted pixel grid."""
    from PIL import Image

    images = workspace / "images"
    maps = workspace / "stereo" / "depth_maps"
    result = {"views": {}, "missing_masks": []}
    for name in fusion_names(workspace):
        mask_path = masks / (name + ".png")
        if not mask_path.is_file():
            result["missing_masks"].append(name)
            continue
        with Image.open(mask_path) as image:
            mask = np.asarray(image.convert("L")) >= 128
        with Image.open(images / name) as image:
            shape = image.height, image.width
            rgb = np.asarray(image.convert("RGB")) if overlay_root is not None else None
        if mask.shape != shape:
            raise ValueError(f"{mask_path}: mask must match the undistorted image grid {shape[1]}x{shape[0]}")
        if not mask.any():
            raise ValueError(f"{mask_path}: mask contains no object pixels")
        row = {"object_pixels": int(mask.sum()), "background_pixels": int((~mask).sum()), "maps": {}}
        for kind in INPUT_TYPES:
            path = maps / f"{name}.{kind}.bin"
            if not path.is_file():
                row["maps"][kind] = None
                continue
            depth = read_depth_map(path)
            if depth.shape != mask.shape:
                raise ValueError(f"{path}: use an undistorted workspace with depth maps on the same pixel grid")
            valid = np.isfinite(depth) & (depth > 0)
            row["maps"][kind] = {"object_valid": int((valid & mask).sum()),
                                 "background_valid": int((valid & ~mask).sum())}
            if overlay_root is not None:
                overlay_name = name + f".{kind}.coverage.png"
                destination = overlay_root / overlay_name
                destination.parent.mkdir(parents=True, exist_ok=True)
                with destination.open("xb") as stream:
                    Image.fromarray(coverage_overlay(rgb, mask, valid)).save(stream, format="PNG")
                row["maps"][kind]["overlay"] = overlay_name
        result["views"][name] = row
    if not result["views"]:
        raise ValueError("No masks for selected views; expected names such as f0000.jpg.png")
    return result


def write_object_report(workspace, masks, output, overlays):
    if output.exists():
        raise FileExistsError(f"Object report already exists: {output}")
    if overlays:
        if overlays.resolve() == output.resolve():
            raise ValueError("Overlay directory and JSON report must have different paths")
        if overlays.exists():
            raise FileExistsError(f"Overlay directory already exists: {overlays}")
    context = TemporaryDirectory(dir=overlays.parent) if overlays else nullcontext()
    with context as staged:
        report = object_report(workspace, masks, Path(staged) if staged else None)
        if staged:
            shutil.copytree(staged, overlays)
        with output.open("x", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2)
            stream.write("\n")
    return report


def fusion_names(workspace):
    names = []
    config = workspace / "stereo" / "fusion.cfg"
    for line in config.read_text(encoding="utf-8").splitlines():
        name = line.strip()
        if not name or name.startswith("#"):
            continue
        relative = PurePosixPath(name)
        if (relative.is_absolute() or ".." in relative.parts or
                not relative.name or any(c in name for c in "\\:")):
            raise ValueError(f"Invalid relative COLMAP image name: {name!r}")
        names.append(name)
    return names

def coverage(workspace, input_type):
    stereo = Path(workspace) / "stereo"
    names = fusion_names(Path(workspace))
    rows, missing = [], []
    for name in names:
        depth = stereo / "depth_maps" / f"{name}.{input_type}.bin"
        normals = stereo / "normal_maps" / f"{name}.{input_type}.bin"
        if not (depth.is_file() and normals.is_file()):
            missing.append(name)
        else:
            rows.append((name, *read_coverage(depth)))
    return rows, missing


def report_coverage(workspace, input_type):
    rows, missing = coverage(workspace, input_type)
    fractions = [valid / total for _, valid, total in rows]
    print(f"  {input_type}: {len(rows)} map pairs, {len(missing)} missing, "
          f"{sum(valid == 0 for _, valid, _ in rows)} empty, "
          f"{sum(valid for _, valid, _ in rows):,} valid depth samples"
          + (f", median per-view coverage {np.median(fractions):.1%}" if rows else ""), flush=True)
    if missing:
        print("    missing: " + ", ".join(missing[:8]) + (" …" if len(missing) > 8 else ""))
    return rows


def ply_vertices(path):
    with Path(path).open("rb") as stream:
        if stream.readline(4096).strip() != b"ply":
            raise ValueError(f"Invalid PLY file: {path}")
        count = None
        for line in stream:
            fields = line.split()
            if fields == [b"end_header"] and count is not None and count >= 0:
                return count
            if fields[:2] == [b"element", b"vertex"] and len(fields) == 3:
                count = int(fields[2])
    raise ValueError(f"Missing PLY vertex count: {path}")


def fuse(colmap, workspace, output, *, input_type="geometric", min_support=DEFAULT_SUPPORT,
         max_depth_error=None, max_normal_error=None):
    output = Path(output)
    if output.exists() or output.with_name(output.name + ".vis").exists():
        raise SystemExit(f"Fusion output already exists: {output}. Choose a new output file.")
    args = ["stereo_fusion", "--workspace_path", workspace, "--input_type", input_type,
            "--output_path", output, "--StereoFusion.min_num_pixels", min_support]
    if max_depth_error is not None:
        args += ["--StereoFusion.max_depth_error", max_depth_error]
    if max_normal_error is not None:
        args += ["--StereoFusion.max_normal_error", max_normal_error]
    run_colmap(colmap, *args, log=output.with_suffix(".fusion.log"))
    count = ply_vertices(output)
    print(f"  {count:,} fused vertices: {output}", flush=True)
    return count


def run_dense(colmap, work, images, model, size, *, profile="standard", depth_range=None):
    work = Path(work)
    dense = work / "dense"
    run_colmap(colmap, "image_undistorter", "--image_path", images, "--input_path", model,
               "--output_path", dense, "--max_image_size", size, log=work / "undistort.log")
    # A larger window is an opt-in experiment for weakly textured surfaces (COLMAP FAQ).
    # Retain geometric verification and the default confidence cutoffs in either profile.
    radius = 9 if profile == "weak-texture" else 5
    args = ["patch_match_stereo", "--workspace_path", dense, "--PatchMatchStereo.geom_consistency", 1,
            "--PatchMatchStereo.max_image_size", size, "--PatchMatchStereo.window_radius", radius]
    if depth_range is not None:
        args += ["--PatchMatchStereo.depth_min", depth_range[0],
                 "--PatchMatchStereo.depth_max", depth_range[1]]
    run_colmap(colmap, *args, log=work / "patch_match.log")
    for input_type in INPUT_TYPES:
        report_coverage(dense, input_type)
    fused = work / "fused.ply"
    if not fuse(colmap, dense, fused):
        raise SystemExit(f"No fused stereo points; Poisson skipped. Review {work / 'fused.fusion.log'}.")
    run_colmap(colmap, "poisson_mesher", "--input_path", fused, "--output_path", work / "poisson.ply",
               "--PoissonMeshing.trim", 6, log=work / "poisson.log")


def add_dense_options(parser):
    parser.add_argument("--stereo-profile", choices=("standard", "weak-texture"), default="standard")
    parser.add_argument("--depth-range", nargs=2, type=float, metavar=("NEAR_M", "FAR_M"),
                        help="Override COLMAP's sparse-track depth range (camera Z in metres)")


def validate_dense_options(parser, args):
    if args.depth_range is not None:
        near, far = args.depth_range
        if not (0 < near < far and math.isfinite(far)):
            parser.error("--depth-range requires finite metres with 0 < near < far")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workspace", type=Path, help="Existing COLMAP dense directory")
    parser.add_argument("--colmap", default="colmap")
    parser.add_argument("--object-masks", type=Path, help="Undistorted black/white PNG masks named IMAGE_NAME.png")
    parser.add_argument("--object-report", type=Path, help="Write per-image object/background depth counts as JSON")
    parser.add_argument("--object-overlays", type=Path,
                        help="New directory for per-map subject coverage PNGs (requires an object report)")
    parser.add_argument("--output", type=Path, help="New .ply to create; omit to only inspect depth maps")
    parser.add_argument("--input-type", choices=INPUT_TYPES, default="geometric")
    parser.add_argument("--min-support", type=int, default=DEFAULT_SUPPORT)
    parser.add_argument("--max-depth-error", type=float, help="Relative depth disagreement (0.01 = 1%%)")
    parser.add_argument("--max-normal-error", type=float, help="Normal disagreement in degrees")
    args = parser.parse_args()
    if args.min_support < 2 or args.min_support > 10000:
        parser.error("--min-support must be 2–10000 (no single-view fusion)")
    if args.max_depth_error is not None and not (0 < args.max_depth_error < 1):
        parser.error("--max-depth-error must be between 0 and 1")
    if args.max_normal_error is not None and not (0 < args.max_normal_error <= 180):
        parser.error("--max-normal-error must be in (0, 180]")
    if not (args.workspace / "stereo" / "fusion.cfg").is_file():
        parser.error("workspace must be the COLMAP dense directory (with stereo/fusion.cfg)")
    if bool(args.object_masks) != bool(args.object_report):
        parser.error("--object-masks and --object-report must be used together")
    if args.object_overlays and not args.object_report:
        parser.error("--object-overlays requires --object-masks and --object-report")
    if args.object_report:
        try:
            report = write_object_report(args.workspace, args.object_masks, args.object_report, args.object_overlays)
        except (OSError, ValueError) as error:
            parser.error(str(error))
        print(f"  Object coverage: {len(report['views'])} masked views, "
              f"{len(report['missing_masks'])} views without masks: {args.object_report}")
    try:
        for input_type in INPUT_TYPES:
            rows = report_coverage(args.workspace, input_type)
            if args.output and input_type == args.input_type and not any(valid for _, valid, _ in rows):
                parser.error(f"no usable {input_type} maps to fuse")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if args.output:
        if args.output.suffix.lower() != ".ply" or not args.output.parent.is_dir():
            parser.error("--output must be a .ply file in an existing directory")
        if args.input_type == "photometric":
            print("  Diagnostic only: these maps were not geometrically verified.")
        fuse(args.colmap, args.workspace, args.output, input_type=args.input_type,
             min_support=args.min_support, max_depth_error=args.max_depth_error,
             max_normal_error=args.max_normal_error)


if __name__ == "__main__":
    main()
