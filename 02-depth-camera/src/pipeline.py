"""Depth -> point cloud -> ground plane (RANSAC) -> obstacle clusters.

Dec 2026 practice project (ROS2 hands-on exercise, started 2026-12-22).
Pure numpy (no Open3D / scipy / OpenCV) so the identical code runs on the
host and inside the ros:jazzy-ros-base container.

Conventions: camera optical frame, x right, y down, z forward, metres.
Obstacle bounding boxes / centroids describe the *visible surface* points
only (a depth camera cannot see the back of an object), so the reported
depth extent and centroid Z are front-surface values, not object centres.
"""
import numpy as np

# Tunables (documented in README).
MIN_DEPTH, MAX_DEPTH = 0.3, 6.0     # range gate; back wall at 7 m excluded
VOXEL = 0.03                        # downsampling voxel, metres
RANSAC_ITERS = 300
RANSAC_THRESH = 0.03                # plane inlier distance, metres
EXPECTED_UP = np.array([0.0, -1.0, 0.0])  # roughly level camera prior
UP_TOLERANCE_COS = np.cos(np.deg2rad(30.0))
CLUSTER_VOXEL = 0.09
MIN_CLUSTER_POINTS = 35
MIN_HEIGHT, MAX_HEIGHT = 0.06, 1.7  # above ground plane, metres


def depth_to_pointcloud(depth, intrinsics):
    """Back-project a depth image (optical Z, metres) to Nx3 points."""
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    z = depth.astype(float)
    valid = (z >= MIN_DEPTH) & (z <= MAX_DEPTH)
    x = (u - intrinsics["cx"]) * z / intrinsics["fx"]
    y = (v - intrinsics["cy"]) * z / intrinsics["fy"]
    return np.stack([x[valid], y[valid], z[valid]], axis=1)


def voxel_downsample(points, voxel=VOXEL):
    if len(points) == 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    _uniq, inverse = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((_uniq.shape[0], 3))
    np.add.at(sums, inverse, points)
    counts = np.bincount(inverse).astype(float)
    return sums / counts[:, None]


def _fit_plane(points):
    centroid = points.mean(axis=0)
    _u, _s, vt = np.linalg.svd(points - centroid, full_matrices=False)
    normal = vt[-1]
    if normal @ EXPECTED_UP < 0:
        normal = -normal
    return normal, float(normal @ centroid)


def ransac_ground_plane(points, seed=0):
    """RANSAC plane with an up-direction prior (rejects the back wall).

    Returns (normal, offset, inlier_mask) with plane: normal . p = offset,
    normal pointing up (against camera y), offset ~= -camera height
    (ground points satisfy up . p = -height in the camera frame).
    """
    rng = np.random.default_rng(seed)
    n = len(points)
    score_pts = points if n <= 4000 else points[rng.choice(n, 4000, replace=False)]
    best_inliers, best = -1, None
    for _ in range(RANSAC_ITERS):
        sample = score_pts[rng.choice(len(score_pts), 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        if normal @ EXPECTED_UP < 0:
            normal = -normal
        if normal @ EXPECTED_UP < UP_TOLERANCE_COS:
            continue                      # wall / object face, not ground
        offset = float(normal @ sample[0])
        if not (-2.2 <= offset <= -0.4):  # plausible camera height 0.4-2.2 m
            continue
        dist = np.abs(score_pts @ normal - offset)
        inliers = int(np.sum(dist < RANSAC_THRESH))
        if inliers > best_inliers:
            best_inliers, best = inliers, (normal, offset)
    if best is None:
        raise RuntimeError("RANSAC found no ground plane candidate")
    normal, offset = best
    for _ in range(2):                    # refit on full-resolution inliers
        mask = np.abs(points @ normal - offset) < RANSAC_THRESH
        normal, offset = _fit_plane(points[mask])
    mask = np.abs(points @ normal - offset) < RANSAC_THRESH
    return normal, offset, mask


def cluster_points(points, voxel=CLUSTER_VOXEL):
    """Connected components over occupied voxels (26-neighbourhood)."""
    if len(points) == 0:
        return np.empty(0, dtype=int), 0
    cells = np.floor(points / voxel).astype(np.int64)
    cell_to_points = {}
    for idx, cell in enumerate(map(tuple, cells)):
        cell_to_points.setdefault(cell, []).append(idx)
    labels = np.full(len(points), -1, dtype=int)
    neighbours = [(dx, dy, dz) for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                  for dz in (-1, 0, 1) if (dx, dy, dz) != (0, 0, 0)]
    cluster_id = 0
    for start in list(cell_to_points):
        if labels[cell_to_points[start][0]] != -1:
            continue
        stack, component = [start], []
        seen = {start}
        while stack:
            cell = stack.pop()
            component.append(cell)
            for dx, dy, dz in neighbours:
                nb = (cell[0] + dx, cell[1] + dy, cell[2] + dz)
                if nb in cell_to_points and nb not in seen:
                    seen.add(nb)
                    stack.append(nb)
        for cell in component:
            labels[cell_to_points[cell]] = cluster_id
        cluster_id += 1
    return labels, cluster_id


def detect(depth, intrinsics):
    """Full pipeline. Returns dict with plane, obstacles, and the labelled
    downsampled cloud (for visualisation)."""
    raw = depth_to_pointcloud(depth, intrinsics)
    points = voxel_downsample(raw)
    normal, offset, plane_mask = ransac_ground_plane(points)
    height = points @ normal - offset     # metres above ground plane

    cand_mask = (~plane_mask) & (height >= MIN_HEIGHT) & (height <= MAX_HEIGHT)
    cand_idx = np.where(cand_mask)[0]
    labels_cand, n_clusters = cluster_points(points[cand_idx])

    obstacles, point_labels = [], np.full(len(points), -1, dtype=int)
    point_labels[plane_mask] = -2         # -2 ground, -1 other, >=0 obstacle
    for cid in range(n_clusters):
        idx = cand_idx[labels_cand == cid]
        if len(idx) < MIN_CLUSTER_POINTS:
            continue
        pts = points[idx]
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        size = hi - lo
        if np.any(size > 2.0):            # implausibly large: not an obstacle
            continue
        centroid = pts.mean(axis=0)
        ranges = np.linalg.norm(pts, axis=1)
        oid = len(obstacles)
        point_labels[idx] = oid
        obstacles.append({
            "id": oid,
            "n_points": int(len(idx)),
            "centroid_camera_m": [round(float(x), 3) for x in centroid],
            "bbox_min_camera_m": [round(float(x), 3) for x in lo],
            "bbox_max_camera_m": [round(float(x), 3) for x in hi],
            "bbox_size_m": [round(float(x), 3) for x in size],
            "height_above_ground_m": round(float(height[idx].max()), 3),
            "range_to_centroid_m": round(float(np.linalg.norm(centroid)), 3),
            "nearest_point_m": round(float(ranges.min()), 3),
            "azimuth_deg": round(float(np.rad2deg(
                np.arctan2(centroid[0], centroid[2]))), 1),
        })
    obstacles.sort(key=lambda o: o["nearest_point_m"])
    # Re-label points to match the sorted obstacle ids.
    remap = {o["id"]: new for new, o in enumerate(obstacles)}
    for old, new in remap.items():
        point_labels[point_labels == old] = 100 + new
    point_labels[point_labels >= 100] -= 100
    for new, obs in enumerate(obstacles):
        obs["id"] = new

    return {
        "plane": {
            "normal_camera": [round(float(x), 6) for x in normal],
            "offset_m": round(float(offset), 3),
            "camera_height_m": round(float(-offset), 3),
            "inlier_ratio": round(float(plane_mask.mean()), 3),
            "n_inliers": int(plane_mask.sum()),
        },
        "obstacles": obstacles,
        "points": points,
        "point_labels": point_labels,
        "height": height,
        "n_raw_points": int(len(raw)),
    }
