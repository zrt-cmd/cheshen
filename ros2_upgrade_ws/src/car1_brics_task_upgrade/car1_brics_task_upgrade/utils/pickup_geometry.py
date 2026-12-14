"""C1 升级版远景搜索的深度候选、跨帧确认和抓取站位计算。"""
import math

import cv2
import numpy as np


def depth_candidates(depth, intrinsics, camera):
    """Find small raised objects using a fitted floor and registered depth."""
    candidates = depth_observation(depth, intrinsics, camera)
    return [] if candidates is None else candidates


def depth_observation(depth, intrinsics, camera):
    """Return cube candidates, or None when the floor geometry cannot be observed."""
    v, u = np.indices(depth.shape)
    z = depth.astype(np.float32) * 0.001
    k = intrinsics
    rays = np.stack(((u-k['cx'])*z/k['fx'], (v-k['cy'])*z/k['fy'], z), axis=-1)
    q = camera.rotation
    axis = np.array((q.x, q.y, q.z))
    cross = np.cross(axis, rays)
    t = camera.translation
    xyz = rays + 2 * (q.w * cross + np.cross(axis, cross)) + (t.x, t.y, t.z)
    x, y, height = xyz.transpose(2, 0, 1)
    valid = (z > 0.18) & (z < 2.2) & (x > 0.24) & (np.hypot(x, y) < 2.05)
    floor = xyz[::4, ::4][(valid & (abs(height) < 0.10))[::4, ::4]]
    design = np.c_[floor[:, :2], np.ones(len(floor))]
    inliers = np.ones(len(floor), dtype=bool)
    for tolerance in (0.035, 0.020, 0.012, 0.008):
        if np.count_nonzero(inliers) < 40:
            return None
        plane = np.linalg.lstsq(design[inliers], floor[inliers, 2], rcond=None)[0]
        inliers = abs(floor[:, 2] - design @ plane) < tolerance
    if np.count_nonzero(inliers) < 40:
        return None
    relative = height - (x * plane[0] + y * plane[1] + plane[2])
    raised = valid & (relative > 0.016) & (relative < 0.075)
    closed = cv2.morphologyEx(raised.astype(np.uint8), cv2.MORPH_CLOSE,
                              np.ones((3, 3), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
    cubes = []
    for i, (left, top, width, tall, area) in enumerate(stats[1:], 1):
        if (area < 45 or not 7 < width < 145 or not 7 < tall < 140
                or min(left, top, depth.shape[1]-left-width, depth.shape[0]-top-tall) < 4):
            continue
        region = (slice(top, top+tall), slice(left, left+width))
        mask = (labels[region] == i) & raised[region]
        points, levels = xyz[region][mask], relative[region][mask]
        top_height = float(np.quantile(levels, 0.85))
        top_points = points[levels >= top_height - 0.011]
        if len(top_points) < 14 or not 0.023 < top_height < 0.073:
            continue
        center, sides, _ = cv2.minAreaRect(top_points[:, :2].astype(np.float32))
        short, long = sorted(sides)
        if 0.014 <= short <= long <= 0.084 and short / long >= 0.27:
            cubes.append(np.array((*center, np.median(top_points[:, 2]))))
    return cubes


def stable_cubes(frames):
    """Group by position across distinct frames and choose the nearest first."""
    tracks = []
    for frame, candidates in enumerate(frames):
        used = set()
        for point in candidates:
            distances = [(math.dist(point[:2], center[:2]), i)
                         for i, (center, _) in enumerate(tracks) if i not in used]
            distance, index = min(distances, default=(math.inf, -1))
            if distance >= 0.065:
                tracks.append((point, [(frame, point)]))
                used.add(len(tracks) - 1)
            else:
                _, samples = tracks[index]
                samples.append((frame, point))
                tracks[index] = (np.median([p for _, p in samples], axis=0), samples)
                used.add(index)
    cubes = [center for center, samples in tracks if len(samples) >= 3]
    return sorted(cubes, key=lambda point: math.hypot(*point[:2]))


def pickup_waypoint(start, cube, distance):
    yaw = math.atan2(cube[1] - start[1], cube[0] - start[0])
    x = cube[0] - distance * math.cos(yaw)
    y = cube[1] - distance * math.sin(yaw)
    return x, y, yaw
