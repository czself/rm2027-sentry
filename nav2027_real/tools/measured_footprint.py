#!/usr/bin/env python3
"""Conservative rectangle-clearance probe along a recorded map path.

Fixed yaw values are geometric assumptions only, not live vehicle heading.
The output is not a real-vehicle safety determination.
"""

import argparse
import json
import math

import numpy as np
from scipy.spatial import cKDTree

SAMPLE_STEP_M = 0.005
CLEARANCE_THRESHOLD_M = 0.05


def resample_path(path):
    if len(path) == 0:
        return np.empty((0, 2), dtype=float), np.empty(0, dtype=float)
    samples = [path[0].astype(float)]
    arcs = [0.0]
    total = 0.0
    for p0, p1 in zip(path[:-1], path[1:]):
        delta = p1 - p0
        length = float(np.hypot(delta[0], delta[1]))
        if length <= 0.0:
            continue
        count = max(1, int(math.ceil(length / SAMPLE_STEP_M)))
        for k in range(1, count + 1):
            samples.append(p0 + (k / count) * delta)
            total += length / count
            arcs.append(total)
    return np.asarray(samples, dtype=float), np.asarray(arcs, dtype=float)


def to_body(relative, theta):
    c, s = math.cos(theta), math.sin(theta)
    x = relative[:, 0]
    y = relative[:, 1]
    return np.column_stack((c * x + s * y, -s * x + c * y))


def rectangle_sdf(body_xy, half_length, half_width):
    qx = np.abs(body_xy[:, 0]) - half_length
    qy = np.abs(body_xy[:, 1]) - half_width
    outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
    inside = np.minimum(np.maximum(qx, qy), 0.0)
    return outside + inside


def below_threshold_length(arcs, signed_distances, threshold):
    total = 0.0
    for i in range(len(arcs) - 1):
        da = signed_distances[i]
        db = signed_distances[i + 1]
        if da is None or db is None:
            continue
        ds = arcs[i + 1] - arcs[i]
        a_below = da < threshold
        b_below = db < threshold
        if a_below and b_below:
            total += ds
        elif a_below != b_below:
            denominator = db - da
            if abs(denominator) <= 1e-15:
                fraction = 0.5
            else:
                fraction = (threshold - da) / denominator
            fraction = min(1.0, max(0.0, fraction))
            total += ds * (fraction if a_below else 1.0 - fraction)
    return total


def evaluate_yaw(points, tree, samples, arcs, length, width, yaw_deg):
    theta = math.radians(yaw_deg)
    half_length, half_width = length / 2.0, width / 2.0
    half_diagonal = math.hypot(half_length, half_width)
    if len(points) == 0:
        records = [{
            "center_xy": center.tolist(),
            "arc_length_m": float(arcs[i]),
            "signed_distance_m": None,
            "nearest_obstacle_xy": None,
        } for i, center in enumerate(samples)]
        return {
            "yaw_deg": float(yaw_deg),
            "path_length_m": float(arcs[-1]) if len(arcs) else 0.0,
            "min_clearance_m": None,
            "min_clearance_center_xy": None,
            "min_clearance_obstacle_xy": None,
            "length_below_5cm_m": None,
            "samples": records,
        }

    nearest_dist, nearest_idx = tree.query(samples, k=1)
    nearest_points = points[nearest_idx]
    upper_sdf = rectangle_sdf(
        to_body(nearest_points - samples, theta), half_length, half_width)

    signed_distances = []
    nearest_obstacles = []
    for i, center in enumerate(samples):
        radius = half_diagonal + max(0.0, float(upper_sdf[i])) + 1e-9
        candidates = tree.query_ball_point(center, radius)
        if not candidates:
            candidates = [int(nearest_idx[i])]
        candidate_points = points[np.asarray(candidates, dtype=int)]
        body = to_body(candidate_points - center, theta)
        sdf = rectangle_sdf(body, half_length, half_width)
        best = int(np.argmin(sdf))
        signed_distances.append(float(sdf[best]))
        nearest_obstacles.append(candidate_points[best].tolist())

    if signed_distances:
        min_i = int(np.argmin(signed_distances))
        min_clearance = signed_distances[min_i]
        min_center = samples[min_i].tolist()
        min_obstacle = nearest_obstacles[min_i]
    else:
        min_clearance = None
        min_center = None
        min_obstacle = None

    below_length = below_threshold_length(
        arcs, signed_distances, CLEARANCE_THRESHOLD_M)
    records = []
    for i, center in enumerate(samples):
        records.append({
            "center_xy": center.tolist(),
            "arc_length_m": float(arcs[i]),
            "signed_distance_m": signed_distances[i],
            "nearest_obstacle_xy": nearest_obstacles[i],
        })
    return {
        "yaw_deg": float(yaw_deg),
        "path_length_m": float(arcs[-1]) if len(arcs) else 0.0,
        "min_clearance_m": min_clearance,
        "min_clearance_center_xy": min_center,
        "min_clearance_obstacle_xy": min_obstacle,
        "length_below_5cm_m": float(below_length),
        "samples": records,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", required=True)
    parser.add_argument("--length", type=float, default=0.56)
    parser.add_argument("--width", type=float, default=0.60)
    parser.add_argument("--yaw-deg", type=float, nargs="+", default=[0.0])
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    with np.load(args.scene, allow_pickle=False) as data:
        points = np.asarray(data["points"], dtype=float).reshape(-1, 2)
        path = np.asarray(data["path"], dtype=float).reshape(-1, 2)
    samples, arcs = resample_path(path)
    tree = cKDTree(points) if len(points) else None

    results = [
        evaluate_yaw(points, tree, samples, arcs,
                     float(args.length), float(args.width), float(yaw))
        for yaw in args.yaw_deg
    ]
    output = {
        "scene": args.scene,
        "assumptions": [
            "固定 yaw 仅作为几何假设，不代表实时车辆朝向。",
            "结果是路径采样上的矩形保守净距，不是实车安全判定。",
            "signed_distance: 矩形外为正、矩形内为负；+x 为车长方向，+y 为车宽方向。",
        ],
        "not_real_vehicle_safety_judgment": True,
        "model": {
            "length_m": float(args.length),
            "width_m": float(args.width),
            "sample_step_max_m": SAMPLE_STEP_M,
            "clearance_threshold_m": CLEARANCE_THRESHOLD_M,
        },
        "results": results,
    }
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(output, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


if __name__ == "__main__":
    main()
