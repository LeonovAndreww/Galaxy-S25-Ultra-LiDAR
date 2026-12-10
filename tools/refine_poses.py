"""Fix ARCore pose drift and relocalization jumps in a raw scan.

    python tools/refine_poses.py scan.s25raw poses.npz [--frames 20]

ARCore poses drift over a long scan and jump when tracking relocalizes, so the
same wall or desk ends up fused several centimetres apart and the mesh looks
crumpled. This splits the depth frames into short fragments, fuses each one on
its own, registers the fragments to each other with point-to-plane ICP and
solves a pose graph. The result is one world correction per fragment; other
tools take it with --poses and apply it to depth frames, photos and ToF frames
by timestamp.
"""
import sys, time
import numpy as np
import open3d as o3d

from calibration import depth_scale
import s25raw
from compare_depth import rotation
from reconstruct import volume, integrate, edges

reg = o3d.pipelines.registration


def quaternion(r):
    """rotation matrix -> x, y, z, w"""
    w = np.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2
    x = np.copysign(x, r[2, 1] - r[1, 2])
    y = np.copysign(y, r[0, 2] - r[2, 0])
    z = np.copysign(z, r[1, 0] - r[0, 1])
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def load_poses(path):
    data = np.load(path)
    return data["ts"], data["T"]


def correct(ts_list, T_list, ts, t, q):
    """apply the correction of the fragment nearest in time"""
    k = int(np.argmin(np.abs(ts_list - ts)))
    T = T_list[k]
    return T[:3, :3] @ t + T[:3, 3], quaternion(T[:3, :3] @ rotation(q))


def apply(scan, path):
    ts_list, T_list = load_poses(path)
    for items in (scan.depth, scan.photos, scan.tof, getattr(scan, "full", [])):
        for f in items:
            f.t, f.q = correct(ts_list, T_list, f.ts, f.t, f.q)
    return scan


def fragment_cloud(frames, scale):
    vol = volume(0.008)
    for d in frames:
        z = d.depth.astype(np.float32) * 0.001 * scale
        z[(d.conf < 90) | edges(z)] = 0
        integrate(vol, z, d.w, d.h, d.fx, d.fy, d.cx, d.cy, d.t, d.q)
    pc = vol.extract_point_cloud().voxel_down_sample(0.015)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.05, max_nn=30))
    return pc


def overlap(a, b, dist=0.03):
    ba, bb = a.get_axis_aligned_bounding_box(), b.get_axis_aligned_bounding_box()
    if np.any(ba.min_bound > bb.max_bound + dist) or np.any(bb.min_bound > ba.max_bound + dist):
        return 0.0
    return float(np.mean(np.asarray(a.compute_point_cloud_distance(b)) < dist))


def yaw_pose(x):
    """tx, ty, tz, yaw (about the gravity axis y) -> 4x4"""
    c, s = np.cos(x[3]), np.sin(x[3])
    T = np.eye(4)
    T[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    T[:3, 3] = x[:3]
    return T


def icp(src, dst):
    """point-to-plane ICP in 4 DOF: ARCore's gravity is reliable, its drift is position and heading"""
    P = np.asarray(src.points)
    Q = np.asarray(dst.points)
    N = np.asarray(dst.normals)
    c = P.mean(0)
    x = np.zeros(4)
    for d in (0.06, 0.04, 0.025, 0.015, 0.015, 0.015):
        for _ in range(6):
            T = yaw_pose(x)
            # rotate about the source centroid so yaw and translation stay decoupled
            Pc = (P - c) @ T[:3, :3].T + c + x[:3]
            r = reg.evaluate_registration(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Pc)), dst, d)
            cs = np.asarray(r.correspondence_set)
            if len(cs) < 100:
                return np.eye(4), 0.0, 1.0, None
            p, q, n = Pc[cs[:, 0]], Q[cs[:, 1]], N[cs[:, 1]]
            res = np.sum((p - q) * n, 1)
            w = np.where(np.abs(res) < d, (1 - (res / d) ** 2) ** 2, 0)
            # d p / d yaw for rotation about y through c
            dp = np.stack([(p - c)[:, 2], np.zeros(len(p)), -(p - c)[:, 0]], 1)
            J = np.concatenate([n, np.sum(n * dp, 1, keepdims=True)], 1)
            H = (J * w[:, None]).T @ J + np.eye(4) * 1e-6
            g = (J * w[:, None]).T @ res
            dx = -np.linalg.solve(H, g)
            x += dx
            if np.abs(dx).max() < 1e-5:
                break
    R = yaw_pose(x)[:3, :3]
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = c + x[:3] - R @ c
    r = reg.evaluate_registration(src, dst, 0.015, T)
    info = reg.get_information_matrix_from_point_clouds(src, dst, 0.015, T)
    return T, r.fitness, r.inlier_rmse, info


def moved(T, cloud):
    c = np.asarray(cloud.points).mean(0)
    return np.linalg.norm(T[:3, :3] @ c + T[:3, 3] - c)


def main():
    src, out = sys.argv[1], sys.argv[2]
    n = int(sys.argv[sys.argv.index("--frames") + 1]) if "--frames" in sys.argv else 20
    scan = s25raw.load(src)
    if n < 1:
        raise SystemExit("--frames must be positive")
    if not scan.depth:
        raise SystemExit("No ARCore depth frames in this scan")
    scale = depth_scale(scan.calib)

    # cut fragments every n frames, and also wherever the pose jumps
    groups, cur = [], []
    for d in scan.depth:
        if cur:
            prev = cur[-1]
            jump = np.linalg.norm(d.t - prev.t) > 0.25 and (d.ts - prev.ts) < 1.5e9
            if len(cur) >= n or jump:
                groups.append(cur)
                cur = []
        cur.append(d)
    if cur:
        groups.append(cur)
    t0 = time.time()
    clouds = [fragment_cloud(g, scale) for g in groups]
    keep = [i for i, c in enumerate(clouds) if len(c.points) > 800]
    print(f"{len(groups)} fragments, {len(keep)} usable, built in {time.time() - t0:.0f}s", flush=True)

    if len(keep) < 2:
        # One fragment has no relative transform to estimate. Preserve ARCore's poses.
        ts = np.array([d.ts for d in scan.depth], dtype=np.int64)
        np.savez(out, ts=ts, T=np.repeat(np.eye(4)[None], len(ts), axis=0))
        print("  Not enough usable fragments to refine poses; keeping ARCore poses.")
        return

    graph = reg.PoseGraph()
    for _ in keep:
        graph.nodes.append(reg.PoseGraphNode(np.eye(4)))
    t0 = time.time()
    edges_n = 0
    for a in range(len(keep)):
        for b in range(a + 1, len(keep)):
            i, j = keep[a], keep[b]
            neighbour = b == a + 1
            ov = overlap(clouds[i], clouds[j], 0.08)
            ok = ov >= (0.1 if neighbour else 0.25)
            if ok:
                T, fit, rmse, info = icp(clouds[i], clouds[j])
                ok = info is not None and fit >= 0.35 and moved(T, clouds[i]) < 0.15
                if "-v" in sys.argv:
                    print(f"  {a:2d}-{b:2d} overlap {ov:.2f} fit {fit:.2f} rmse {rmse * 1000:4.1f} mm "
                          f"shift {moved(T, clouds[i]) * 1000:5.1f} mm {'ok' if ok else 'drop'}")
            if not ok and neighbour:
                # keep the chain connected: trust ARCore's relative pose, weakly
                T, info = np.eye(4), np.eye(6) * 50
                ok = True
            if not ok:
                continue
            # T maps fragment a onto fragment b (x_b = T x_a); Open3D wants exactly that
            graph.edges.append(reg.PoseGraphEdge(a, b, T, info, uncertain=not neighbour))
            edges_n += 1
    print(f"{edges_n} edges in {time.time() - t0:.0f}s", flush=True)

    # Open3D: edge T ~= inv(pose_t) @ pose_s, node poses map fragment coordinates to
    # the world. Fragments are already in ARCore's world, so poses start at identity
    # and the solved pose is the correction for that fragment.
    option = reg.GlobalOptimizationOption(
        max_correspondence_distance=0.015, edge_prune_threshold=0.25, reference_node=0)
    reg.global_optimization(graph, reg.GlobalOptimizationLevenbergMarquardt(),
                            reg.GlobalOptimizationConvergenceCriteria(), option)

    ts, Ts = [], []
    for a, i in enumerate(keep):
        T = graph.nodes[a].pose
        for d in groups[i]:
            ts.append(d.ts)
            Ts.append(T)
    ts = np.array(ts, np.int64)
    Ts = np.array(Ts)
    shift = np.array([moved(graph.nodes[a].pose, clouds[i]) for a, i in enumerate(keep)]) * 1000
    print(f"corrections: median {np.median(shift):.0f} mm, max {shift.max():.0f} mm")
    np.savez(out, ts=ts, T=Ts)


if __name__ == "__main__":
    main()
