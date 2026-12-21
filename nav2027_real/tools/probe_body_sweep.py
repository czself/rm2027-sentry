#!/usr/bin/env python3
"""Read-only original narrow-passage rotation/directed geometry diagnostic."""

import argparse
import json
import math
import os

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.signal import fftconvolve
from scipy.spatial import ConvexHull

DEFAULT_RADIUS_M = 0.30
DEFAULT_OUTLINE_SIDES = 64
DEFAULT_OUTLINE = [
    [DEFAULT_RADIUS_M * math.cos(2.0 * math.pi * i / DEFAULT_OUTLINE_SIDES),
     DEFAULT_RADIUS_M * math.sin(2.0 * math.pi * i / DEFAULT_OUTLINE_SIDES)]
    for i in range(DEFAULT_OUTLINE_SIDES)
]
FOUR_CONN = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.int32)


def ensure_ccw(poly):
    area2 = np.sum(
        poly[:, 0] * np.roll(poly[:, 1], -1) -
        np.roll(poly[:, 0], -1) * poly[:, 1])
    return poly if area2 >= 0.0 else poly[::-1]


def load_outline(raw):
    if raw is None:
        points = np.asarray(DEFAULT_OUTLINE, dtype=float)
        is_default = True
    else:
        try:
            value = json.loads(raw)
        except json.JSONDecodeError:
            if os.path.isfile(raw):
                with open(raw, "r", encoding="utf-8") as handle:
                    value = json.load(handle)
            else:
                raise SystemExit("invalid --outline JSON")
        points = np.asarray(value, dtype=float)
        is_default = False
    if points.ndim != 2 or points.shape[1] != 2 or points.shape[0] < 3:
        raise SystemExit("outline must be [[x,y],...] with at least 3 points")
    if not np.isfinite(points).all():
        raise SystemExit("outline contains non-finite coordinates")
    try:
        hull = ConvexHull(points)
    except Exception as exc:  # noqa: BLE001
        raise SystemExit("outline convex hull failed: " + str(exc))
    return ensure_ccw(points[hull.vertices]), is_default


def parse_heading_log(path, base_yaw_deg):
    if base_yaw_deg is None or not math.isfinite(base_yaw_deg):
        raise SystemExit("--heading-log requires finite --base-yaw-deg")
    total = 0
    valid = 0
    sin_sum = 0.0
    cos_sum = 0.0
    with open(path, "r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(record, dict):
                continue
            total += 1
            if record.get("valid") is not True:
                continue
            motors = record.get("motors")
            if not isinstance(motors, dict):
                continue
            yaw = motors.get("yaw")
            if not isinstance(yaw, dict) or yaw.get("valid") is not True:
                continue
            freshness = yaw.get("freshness")
            if not isinstance(freshness, dict) or \
                    freshness.get("fresh_in_group") is not True:
                continue
            ecd = yaw.get("ecd")
            if isinstance(ecd, bool) or not isinstance(ecd, (int, float)):
                continue
            ecd = float(ecd)
            if not math.isfinite(ecd) or not (0.0 <= ecd <= 8191.0):
                continue
            angle_deg = base_yaw_deg - (ecd - 6820.0) * 360.0 / 8192.0
            angle_rad = math.radians(angle_deg)
            sin_sum += math.sin(angle_rad)
            cos_sum += math.cos(angle_rad)
            valid += 1
    if valid == 0:
        raise SystemExit("no valid DAP heading records")
    mean_deg = math.degrees(math.atan2(sin_sum, cos_sum))
    mean_deg = (mean_deg + 180.0) % 360.0 - 180.0
    return mean_deg, {
        "path": path,
        "base_yaw_deg": float(base_yaw_deg),
        "records_total": total,
        "valid_records": valid,
        "circular_mean_yaw_deg": float(mean_deg),
        "rule": "base_yaw_deg - (ecd - 6820) * 360 / 8192",
    }


def inside_convex(poly, x, y, tolerance=1e-9):
    mask = np.ones(x.shape, dtype=bool)
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        cross = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)
        mask &= cross >= -tolerance
    return mask


def make_reflected_hull_kernel(hull, yaw_deg, resolution):
    theta = math.radians(yaw_deg)
    c, s = math.cos(theta), math.sin(theta)
    rotation = np.array([[c, -s], [s, c]], dtype=float)
    rotated = hull @ rotation.T
    reflected = ensure_ccw(-rotated)
    hx = int(math.ceil(np.max(np.abs(reflected[:, 0])) / resolution))
    hy = int(math.ceil(np.max(np.abs(reflected[:, 1])) / resolution))
    xs = np.arange(-hx, hx + 1, dtype=float) * resolution
    ys = np.arange(-hy, hy + 1, dtype=float) * resolution
    gx, gy = np.meshgrid(xs, ys)
    return inside_convex(reflected, gx, gy).astype(np.float32)


def max_bottleneck(clearance, traversable, start_cell, goal_cell):
    height, width = clearance.shape
    sx, sy = start_cell
    gx, gy = goal_cell
    reasons = []
    if not (0 <= sx < width and 0 <= sy < height):
        reasons.append("start_outside_map")
    if not (0 <= gx < width and 0 <= gy < height):
        reasons.append("goal_outside_map")
    if reasons:
        return False, None, reasons
    if not traversable[sy, sx]:
        reasons.append("start_blocked")
    if not traversable[gy, gx]:
        reasons.append("goal_blocked")
    if reasons:
        return False, None, reasons
    values = np.unique(clearance[traversable])
    if values.size == 0:
        return False, None, ["no_traversable_cells"]

    def connected(threshold):
        mask = traversable & (clearance >= threshold)
        labels, _ = label(mask, structure=FOUR_CONN)
        a = labels[sy, sx]
        b = labels[gy, gx]
        return a != 0 and a == b

    if not connected(values[0]):
        return False, None, ["start_goal_disconnected"]
    lo, hi = 0, len(values) - 1
    best = values[0]
    while lo <= hi:
        mid = (lo + hi) // 2
        if connected(values[mid]):
            best = values[mid]
            lo = mid + 1
        else:
            hi = mid - 1
    return True, float(best), []


def mode_result(connected, bottleneck, reasons, grid_error, uncertainty,
                spin_radius=None):
    edge = None
    reaches = False
    if connected and bottleneck is not None:
        edge = bottleneck - grid_error - uncertainty
        if spin_radius is not None:
            edge -= spin_radius
        reaches = bool(edge >= 0.05)
    result = {
        "connected": bool(connected),
        "disconnected_reasons": reasons,
        "max_bottleneck_distance_m": bottleneck,
        "estimated_edge_clearance_m": edge,
        "reaches_5cm": reaches,
    }
    if spin_radius is not None:
        result["assumed_spin_radius_m"] = float(spin_radius)
        result["max_allowable_spin_radius_m"] = (
            max(0.0, bottleneck - grid_error) if connected else None)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--outline")
    parser.add_argument("--spin-radius", type=float)
    parser.add_argument("--uncertainty", type=float, default=0.0)
    group = parser.add_mutually_exclusive_group(required=False)
    group.add_argument("--yaw-deg", nargs="+", type=float)
    group.add_argument("--heading-log")
    parser.add_argument("--base-yaw-deg", type=float)
    args = parser.parse_args()

    if not math.isfinite(args.uncertainty) or args.uncertainty < 0.0:
        raise SystemExit("--uncertainty must be finite and non-negative")
    hull, default_outline = load_outline(args.outline)
    outline_max_radius = float(np.max(np.hypot(hull[:, 0], hull[:, 1])))
    if args.spin_radius is None:
        if default_outline:
            spin_radius = DEFAULT_RADIUS_M
            spin_source = "user_diameter_60cm"
        else:
            spin_radius = outline_max_radius
            spin_source = "outline_max_radius"
    else:
        if not math.isfinite(args.spin_radius) or args.spin_radius < 0.0:
            raise SystemExit("--spin-radius must be finite and non-negative")
        spin_radius = float(args.spin_radius)
        spin_source = "explicit_cli_assumption"

    if args.yaw_deg is not None:
        if not all(math.isfinite(v) for v in args.yaw_deg):
            raise SystemExit("--yaw-deg contains non-finite values")
        yaws = [(float(v), "fixed_yaw_deg_assumption") for v in args.yaw_deg]
        heading_meta = None
    elif args.heading_log is not None:
        if args.base_yaw_deg is None:
            raise SystemExit("--heading-log requires --base-yaw-deg")
        mean_yaw, heading_meta = parse_heading_log(
            args.heading_log, float(args.base_yaw_deg))
        yaws = [(float(mean_yaw), "dap_heading_log_circular_mean")]
    else:
        yaws = []
        heading_meta = None

    with np.load(args.input, allow_pickle=False) as data:
        origin = np.asarray(data["origins"], dtype=float).reshape(2)
        resolution = float(data["resolution"])
        occupied = np.asarray(data["occupied"], dtype=bool)
        start = np.asarray(data["start"], dtype=float).reshape(2)
        goal = np.asarray(data["goal"], dtype=float).reshape(2)
    if occupied.ndim != 2 or occupied.size == 0:
        raise SystemExit("occupied must be a non-empty 2-D array")
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise SystemExit("resolution must be positive")
    if not (np.isfinite(origin).all() and np.isfinite(start).all() and
            np.isfinite(goal).all()):
        raise SystemExit("non-finite input coordinates")
    height, width = occupied.shape
    if height < 2 or width < 2:
        raise SystemExit("grid is too small")

    blocked = occupied.copy()
    blocked[0, :] = True
    blocked[-1, :] = True
    blocked[:, 0] = True
    blocked[:, -1] = True
    sx = int(math.floor((start[0] - origin[0]) / resolution))
    sy = int(math.floor((start[1] - origin[1]) / resolution))
    gx = int(math.floor((goal[0] - origin[0]) / resolution))
    gy = int(math.floor((goal[1] - origin[1]) / resolution))
    start_inside = 0 <= sx < width and 0 <= sy < height
    goal_inside = 0 <= gx < width and 0 <= gy < height

    half_diagonal = 0.5 * math.sqrt(2.0) * resolution
    grid_error = 2.0 * half_diagonal
    rotation_clearance = distance_transform_edt(~blocked, sampling=resolution)
    rot_ok, rot_bn, rot_reasons = max_bottleneck(
        rotation_clearance, ~blocked, (sx, sy), (gx, gy))
    rot = {
        "mode": "rotation",
        "yaw_deg": None,
        "yaw_source": "not_applicable_continuous_rotation",
    }
    rot.update(mode_result(
        rot_ok, rot_bn, rot_reasons, grid_error, args.uncertainty,
        spin_radius=spin_radius))
    modes = [rot]

    for yaw_deg, yaw_source in yaws:
        kernel = make_reflected_hull_kernel(hull, yaw_deg, resolution)
        convolution = fftconvolve(
            blocked.astype(np.float32), kernel, mode="same")
        blocked_center = (convolution > 0.5) | blocked
        clearance = distance_transform_edt(
            ~blocked_center, sampling=resolution)
        ok, bottleneck, reasons = max_bottleneck(
            clearance, ~blocked_center, (sx, sy), (gx, gy))
        item = {
            "mode": "directed",
            "yaw_deg": float(yaw_deg),
            "yaw_source": yaw_source,
        }
        item.update(mode_result(
            ok, bottleneck, reasons, grid_error, args.uncertainty))
        modes.append(item)

    result = {
        "input": args.input,
        "assumptions": [
            "仅几何诊断，不代表实车通过、安全判定或控制输出。",
            "原始占用格与地图边界均不可穿越。",
            "固定 yaw 或由静止 DAP 编码器计算的 yaw 仅作几何假设。",
            "EDT与卷积掩模均基于格心采样；已扣除格心到角及采样误差。",
            "轮廓按车辆中心原点取凸包，定向模式使用旋转反射后的凸包掩模。",
        ],
        "outline": {
            "default_radius_0_30_64gon": bool(default_outline),
            "convex_hull_xy_m": hull.tolist(),
        },
        "spin_radius": {
            "value_m": float(spin_radius),
            "source": spin_source,
            "outline_max_radius_m": outline_max_radius,
            "explicit_value_is_assumption": bool(spin_source ==
                                                 "explicit_cli_assumption"),
        },
        "heading_log": heading_meta,
        "uncertainty_m": float(args.uncertainty),
        "grid_error": {
            "cell_center_to_corner_m": float(half_diagonal),
            "sampling_error_m": float(half_diagonal),
            "total_m": float(grid_error),
        },
        "start": {
            "map_xy": start.tolist(),
            "cell": [sx, sy],
            "inside_map": bool(start_inside),
            "original_occupied": bool(occupied[sy, sx])
            if start_inside else None,
            "blocked_occupied_or_boundary": bool(blocked[sy, sx])
            if start_inside else None,
        },
        "goal": {
            "map_xy": goal.tolist(),
            "cell": [gx, gy],
            "inside_map": bool(goal_inside),
            "original_occupied": bool(occupied[gy, gx])
            if goal_inside else None,
            "blocked_occupied_or_boundary": bool(blocked[gy, gx])
            if goal_inside else None,
        },
        "modes": modes,
    }
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


if __name__ == "__main__":
    main()
