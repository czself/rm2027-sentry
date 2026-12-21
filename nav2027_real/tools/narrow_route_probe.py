#!/usr/bin/env python3
"""Read-only narrow-route A* probe for a provided occupancy NPZ file."""

import argparse
import heapq
import json
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree


def cell_center(idx, width, origin, resolution):
    y, x = divmod(int(idx), width)
    return (origin[0] + (x + 0.5) * resolution,
            origin[1] + (y + 0.5) * resolution)


def astar_path(dist_map, allowed, resolution, radius, start_cell, goal_cell):
    height, width = dist_map.shape
    sx, sy = start_cell
    gx, gy = goal_cell
    start = sy * width + sx
    goal = gy * width + gx
    if not (allowed[sy, sx] and allowed[gy, gx]):
        return None
    dirs = (
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)),
    )
    gscore = {start: 0.0}
    parent = {}
    heap = [(math.hypot((sx - gx) * resolution, (sy - gy) * resolution),
             0.0, start)]
    while heap:
        _, g_cost, cur = heapq.heappop(heap)
        if g_cost > gscore.get(cur, float("inf")) + 1e-12:
            continue
        if cur == goal:
            cells = [goal]
            while cells[-1] != start:
                cells.append(parent[cells[-1]])
            cells.reverse()
            return cells
        cy, cx = divmod(cur, width)
        for dx, dy, mult in dirs:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < width and 0 <= ny < height):
                continue
            if not allowed[ny, nx]:
                continue
            if dx != 0 and dy != 0 and not (
                    allowed[cy, nx] and allowed[ny, cx]):
                continue
            nxt = ny * width + nx
            clearance = min(dist_map[cy, cx], dist_map[ny, nx])
            step = mult * resolution * (
                1.0 + 2.0 * math.exp(-12.0 * (clearance - radius)))
            new_g = g_cost + step
            if new_g >= gscore.get(nxt, float("inf")):
                continue
            gscore[nxt] = new_g
            parent[nxt] = cur
            heuristic = math.hypot(
                (nx - gx) * resolution, (ny - gy) * resolution)
            heapq.heappush(heap, (new_g + heuristic, new_g, nxt))
    return None


def validate_xy(xy, obstacle_tree, occupied_centers, resolution):
    samples = []
    if len(xy) == 1:
        samples.append(xy[0])
    for p0, p1 in zip(xy, xy[1:]):
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        length = math.hypot(dx, dy)
        steps = max(1, int(math.ceil(length / (0.5 * resolution))))
        for i in range(steps + 1):
            t = i / steps
            samples.append((p0[0] + t * dx, p0[1] + t * dy))
    if not samples:
        return None, None, None
    samples = np.asarray(samples, dtype=float)
    if obstacle_tree is None or len(occupied_centers) == 0:
        return None, samples[0].tolist(), None
    distances, indices = obstacle_tree.query(samples, k=1)
    k = int(np.argmin(distances))
    min_point = samples[k].tolist()
    nearest_obstacle = occupied_centers[int(indices[k])].tolist()
    return float(distances[k]), min_point, nearest_obstacle


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--radius", type=float, default=0.41)
    args = parser.parse_args()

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
    if not math.isfinite(args.radius) or args.radius <= 0.0:
        raise SystemExit("radius must be a finite positive number")

    height, width = occupied.shape
    border_blocked = occupied.copy()
    border_blocked[0, :] = True
    border_blocked[-1, :] = True
    border_blocked[:, 0] = True
    border_blocked[:, -1] = True
    dist_map = distance_transform_edt(~border_blocked, sampling=resolution)
    allowed = (~border_blocked) & (dist_map >= args.radius)

    start_fx = (start[0] - origin[0]) / resolution
    start_fy = (start[1] - origin[1]) / resolution
    goal_fx = (goal[0] - origin[0]) / resolution
    goal_fy = (goal[1] - origin[1]) / resolution
    sx, sy = int(math.floor(start_fx)), int(math.floor(start_fy))
    gx, gy = int(math.floor(goal_fx)), int(math.floor(goal_fy))
    inside = (0 <= sx < width and 0 <= sy < height and
              0 <= gx < width and 0 <= gy < height)

    cells = None
    if inside:
        cells = astar_path(
            dist_map, allowed, resolution, args.radius, (sx, sy), (gx, gy))

    xy = []
    if cells is not None:
        xy.append([float(start[0]), float(start[1])])
        for idx in cells:
            point = cell_center(idx, width, origin, resolution)
            if (math.hypot(point[0] - xy[-1][0],
                           point[1] - xy[-1][1]) > 1e-12):
                xy.append([float(point[0]), float(point[1])])
        if (math.hypot(goal[0] - xy[-1][0],
                       goal[1] - xy[-1][1]) <= 1e-12):
            xy[-1] = [float(goal[0]), float(goal[1])]
        else:
            xy.append([float(goal[0]), float(goal[1])])

    occupied_cells = np.argwhere(border_blocked)
    occupied_centers = np.column_stack((
        origin[0] + (occupied_cells[:, 1] + 0.5) * resolution,
        origin[1] + (occupied_cells[:, 0] + 0.5) * resolution,
    )) if len(occupied_cells) else np.empty((0, 2), dtype=float)
    obstacle_tree = (
        cKDTree(occupied_centers) if len(occupied_centers) else None)

    min_distance = None
    min_xy = None
    nearest_obstacle = None
    length = None
    satisfies = False
    if cells is not None and xy:
        segments = list(zip(xy, xy[1:]))
        length = float(sum(
            math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            for p0, p1 in segments))
        min_distance, min_xy, nearest_obstacle = validate_xy(
            xy, obstacle_tree, occupied_centers, resolution)
        satisfies = (min_distance is None or
                     min_distance >= args.radius)
    valid = bool(cells is not None and satisfies)
    result = {
        "status": "ok" if valid else "no_path",
        "found": valid,
        "message": "" if valid else "无路 / no_path",
        "radius_m": float(args.radius),
        "xy": xy if cells is not None else [],
        "length_m": length,
        "min_distance_m": min_distance,
        "min_distance_xy": min_xy,
        "nearest_obstacle_xy": nearest_obstacle,
        "satisfies_radius": bool(satisfies),
    }
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


if __name__ == "__main__":
    main()
