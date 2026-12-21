"""Planar startup search and 3-D validation for a gravity-aligned lidar prior."""
from dataclasses import dataclass
import math

import cv2
import numpy as np
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class Match:
    # Pose of the centered, odom-oriented cloud in map.
    x: float
    y: float
    yaw: float
    hit15: float
    hit30: float
    median: float

    def map_from_odom(self, odom_xy):
        origin = np.array((self.x, self.y)) - rotate(odom_xy, self.yaw)
        return origin[0], origin[1], self.yaw


def rotate(xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(xy) @ np.array([[c, s], [-s, c]])


def walls(points):
    keep = np.isfinite(points).all(axis=1) & (points[:, 2] > 0.18) & (points[:, 2] < 1.2)
    return points[keep, :3].astype(float)


def _near(a, b, distance, angle):
    return (math.hypot(a[0] - b[0], a[1] - b[1]) < distance and
            abs(math.remainder(a[2] - b[2], math.tau)) < angle)


def _raster(indices):
    w, h = indices.max(axis=0) + 1
    if not (0 < w <= 2048 and 0 < h <= 2048):
        raise ValueError('invalid point cloud extent for arena search')
    grid = np.zeros((h, w), dtype=np.float32)
    grid[indices[:, 1], indices[:, 0]] = 1
    return grid


def _candidates(source, prior, step, roi, resolution):
    low, high = prior[:, :2].min(axis=0), prior[:, :2].max(axis=0)
    origin = np.floor(low / resolution) * resolution
    indices = np.floor((prior[:, :2] - origin) / resolution).astype(int)
    image = cv2.GaussianBlur(_raster(indices), (7, 7), 1.35)
    peaks = []
    for deg in range(-180, 180, step):
        yaw = math.radians(deg)
        pixels = np.floor(rotate(source[:, :2], yaw) / resolution).astype(int)
        corner = pixels.min(axis=0)
        template = _raster(pixels - corner)
        pad_y, pad_x = np.subtract(template.shape, 1).tolist()
        # An outlier or a changed wall may extend past the limits of the old
        # map. Keep partial overlaps, counting out-of-map cells as misses.
        padded = cv2.copyMakeBorder(image, pad_y, pad_y, pad_x, pad_x, cv2.BORDER_CONSTANT)
        scores = cv2.matchTemplate(padded, template, cv2.TM_CCORR) / template.sum()
        xs = origin[0] + (np.arange(scores.shape[1]) - pad_x - corner[0]) * resolution
        ys = origin[1] + (np.arange(scores.shape[0]) - pad_y - corner[1]) * resolution
        scores[:, (xs < low[0]) | (xs > high[0])] = -1
        scores[(ys < low[1]) | (ys > high[1]), :] = -1
        if roi is not None:
            x, y, radius = roi
            scores[(xs[None, :] - x)**2 + (ys[:, None] - y)**2 > radius**2] = -1
        # Retain spatial alternatives, including repeated geometry at the same yaw.
        for _ in range(3):
            _, score, _, (u, v) = cv2.minMaxLoc(scores)
            if score <= 0:
                break
            peaks.append((score, (xs[u], ys[v], yaw)))
            cv2.circle(scores, (u, v), int(0.75 / resolution), -1, -1)
    selected = []
    for _, pose in sorted(peaks, reverse=True):
        if not any(_near(pose, other, 0.75, 0.3) for other in selected):
            selected.append(pose)
            if len(selected) == 12:
                break
    return selected


def _refine(source, tree, pose):
    """Use full 3-D correspondences but fit only translation in XY and yaw."""
    translation = np.array(pose[:2])
    yaw = pose[2]
    transformed = source.copy()
    for limit in (0.35, 0.25, 0.18, 0.13, 0.10):
        for _ in range(10):
            transformed[:, :2] = rotate(source[:, :2], yaw) + translation
            distances, indices = tree.query(transformed, distance_upper_bound=limit)
            keep = np.isfinite(distances)
            if keep.sum() < 100:
                break
            a = transformed[keep, :2]
            b = tree.data[indices[keep], :2]
            center_a, center_b = a.mean(axis=0), b.mean(axis=0)
            cross = (a - center_a).T @ (b - center_b)
            delta = math.atan2(cross[0, 1] - cross[1, 0], cross.trace())
            translation = rotate(translation - center_a, delta) + center_b
            yaw += delta
            if abs(delta) < 1e-5 and np.linalg.norm(center_b - center_a) < 1e-4:
                break
    transformed[:, :2] = rotate(source[:, :2], yaw) + translation
    distances, _ = tree.query(transformed)
    return Match(*translation, math.remainder(yaw, math.tau),
                 float(np.mean(distances < 0.15)), float(np.mean(distances < 0.30)),
                 float(np.median(distances)))


def find_matches(live, prior, odom_xy, angle_step=3, roi=None):
    """Return distinct hypotheses, ordered by support in 3-D (not 2-D score)."""
    if not 1 <= angle_step <= 10:
        raise ValueError('angle step must be 1..10 degrees')
    source, reference = walls(live), walls(prior)
    if len(reference) < 100 or len(source) < 100:
        raise ValueError('too few wall returns in prior or live cloud')
    # Center at base_link so both suppression and ROI bounds apply to the
    # chassis position even if the odometry origin is far from the chassis.
    source[:, :2] -= odom_xy
    resolution = 0.08
    source = (np.unique(np.floor(source / resolution), axis=0) + 0.5) * resolution
    if len(source) < 100:
        raise ValueError('too few occupied wall voxels')
    tree = cKDTree(reference)
    matches = []
    for pose in _candidates(source, reference, angle_step, roi, resolution):
        match = _refine(source, tree, pose)
        if roi and math.hypot(match.x - roi[0], match.y - roi[1]) > roi[2]:
            continue
        matches.append(match)
    unique = []
    for m in sorted(matches, key=lambda v: (v.hit15, -v.median), reverse=True):
        if not any(_near((m.x, m.y, m.yaw), (u.x, u.y, u.yaw), 0.35, 0.2)
                   for u in unique):
            unique.append(m)
    return unique


def verified_match(matches):
    """Fail closed on weak evidence and on near-tied, distinct alternatives."""
    if not matches:
        raise ValueError('no matching pose inside the search area')
    best = matches[0]
    if not (best.hit15 >= 0.60 and best.median <= 0.10):
        raise ValueError('weak 3-D match, check the prior and lidar coverage')
    if len(matches) > 1 and best.hit15 - matches[1].hit15 < 0.05:
        raise ValueError('ambiguous 3-D match, specify a known spawn ROI')
    return best
