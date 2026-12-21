#!/usr/bin/env python3
"""Local static-map boundary review generator (no ROS control)."""

import argparse
import json
import math
import os

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
import yaml

SENSOR_BASE = np.array([0.0, 0.0, 0.53], dtype=float)
MIN_FRAMES = 10
MIN_PAIR_DISTANCE_M = 0.5
MIN_FRAME_RATIO = 0.8
MIN_HEIGHT_BINS = 5
MIN_NEAREST_DIST_M = 0.08
RAY_HALF_WIDTH_FACTOR = 0.48
RAY_MIN_OVERSHOOT_M = 0.12
RAY_Z_MIN_M = 0.10
RAY_Z_MAX_M = 1.15
HEIGHT_BIN_M = 0.10
OBSTACLE_Z_MIN_M = 0.12
OBSTACLE_Z_MAX_M = 1.20


def quaternion_matrix(q):
    x, y, z, w = q
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


def load_view(path):
    with np.load(path, allow_pickle=False) as data:
        points = np.asarray(data["c"], dtype=float)
        frame_ids = np.asarray(data["ci"], dtype=float)
        tf = np.asarray(data["tf"], dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or points.shape[0] == 0:
        raise SystemExit(f"{path}: c must have shape [N,3] with N>0")
    if frame_ids.shape != (points.shape[0],):
        raise SystemExit(f"{path}: ci shape does not match c")
    if not np.isfinite(points).all():
        raise SystemExit(f"{path}: c contains non-finite values")
    if not np.isfinite(frame_ids).all():
        raise SystemExit(f"{path}: ci contains non-finite values")
    if np.any(frame_ids < 0.0) or np.any(frame_ids != np.floor(frame_ids)):
        raise SystemExit(f"{path}: ci must contain non-negative integers")
    frame_ids = frame_ids.astype(np.int64)
    frames = np.unique(frame_ids)
    if frames.size < MIN_FRAMES:
        raise SystemExit(f"{path}: need at least {MIN_FRAMES} frames")
    if tf.ndim == 1:
        tf = tf.reshape(1, -1)
    if tf.ndim != 2 or tf.shape[0] < 1 or tf.shape[1] < 7:
        raise SystemExit(f"{path}: tf must contain [tx,ty,tz,qx,qy,qz,qw]")
    if not np.isfinite(tf).all():
        raise SystemExit(f"{path}: tf contains non-finite values")
    pose = tf[0, :7]
    quat = pose[3:7]
    norm = float(np.linalg.norm(quat))
    if norm <= 1e-9 or abs(norm - 1.0) > 1e-2:
        raise SystemExit(f"{path}: tf quaternion is invalid")
    rotation = quaternion_matrix(quat / norm)
    translation = pose[0:3]
    points_map = points @ rotation.T + translation
    sensor_map = SENSOR_BASE @ rotation.T + translation
    return points, frame_ids, frames, points_map, sensor_map


def evaluate_view(view, cell_xy, resolution):
    points_base, frame_ids, frames, points_map, sensor_map = view
    selected = (
        (points_base[:, 2] >= OBSTACLE_Z_MIN_M) &
        (points_base[:, 2] <= OBSTACLE_Z_MAX_M))
    if np.any(selected):
        tree = cKDTree(points_map[selected, :2])
        nearest_dist, _ = tree.query(cell_xy, k=1)
    else:
        nearest_dist = np.full(len(cell_xy), np.nan, dtype=float)

    ray_xy = points_map[:, :2]
    sx, sy, sz = sensor_map
    dx = ray_xy[:, 0] - sx
    dy = ray_xy[:, 1] - sy
    horizontal = np.hypot(dx, dy)
    valid_ray_mask = horizontal > 1e-12
    valid_indices = np.where(valid_ray_mask)[0]
    rdx = dx[valid_ray_mask]
    rdy = dy[valid_ray_mask]
    rlen = horizontal[valid_ray_mask]
    rpz = points_map[valid_ray_mask, 2]
    rframes = frame_ids[valid_ray_mask]
    angles = np.mod(np.arctan2(rdy, rdx), 2.0 * math.pi)
    order = np.argsort(angles)
    sorted_angles = angles[order]
    ext_angles = np.concatenate(
        (sorted_angles - 2.0 * math.pi, sorted_angles,
         sorted_angles + 2.0 * math.pi))
    ext_order = np.concatenate((order, order, order))
    total_frames = int(frames.size)
    half_width = RAY_HALF_WIDTH_FACTOR * resolution
    results = []
    for center in cell_xy:
        vx = float(center[0] - sx)
        vy = float(center[1] - sy)
        distance_xy = math.hypot(vx, vy)
        if distance_xy <= half_width:
            half_angle = math.pi
        else:
            half_angle = math.asin(min(1.0, half_width / distance_xy))
        theta = math.atan2(vy, vx)
        if theta < 0.0:
            theta += 2.0 * math.pi
        lo = int(np.searchsorted(
            ext_angles, theta - half_angle - 1e-12, side="left"))
        hi = int(np.searchsorted(
            ext_angles, theta + half_angle + 1e-12, side="right"))
        candidates = np.unique(ext_order[lo:hi])
        evidence_frames = set()
        height_bins = set()
        if candidates.size:
            clen = rlen[candidates]
            ux = rdx[candidates] / clen
            uy = rdy[candidates] / clen
            proj = vx * ux + vy * uy
            perp = np.abs(vx * uy - vy * ux)
            keep = (
                (proj > 0.0) & (perp < half_width) &
                (clen - proj >= RAY_MIN_OVERSHOOT_M))
            z_at = sz + (rpz[candidates] - sz) * (proj / clen)
            keep &= (z_at >= RAY_Z_MIN_M) & (z_at <= RAY_Z_MAX_M)
            if np.any(keep):
                kept_idx = candidates[keep]
                kept_z = z_at[keep]
                for idx, z_val in zip(kept_idx, kept_z):
                    evidence_frames.add(int(rframes[idx]))
                    height_bins.add(int(math.floor(z_val / HEIGHT_BIN_M)))
        frame_count = len(evidence_frames)
        results.append({
            "nearest_obstacle_dist_m":
                None if np.isnan(nearest_dist[len(results)])
                else float(nearest_dist[len(results)]),
            "ray_evidence_frames": frame_count,
            "total_frames": total_frames,
            "ray_frame_ratio": frame_count / float(total_frames),
            "ray_height_bins": len(height_bins),
        })
    return results


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True)
    parser.add_argument("--views", nargs="+", required=True)
    parser.add_argument("--roi", nargs=4, type=float, required=True,
                        metavar=("XMIN", "YMIN", "XMAX", "YMAX"))
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    if os.path.exists(args.out):
        raise SystemExit("output directory already exists")
    xmin, ymin, xmax, ymax = args.roi
    if not all(math.isfinite(v) for v in args.roi) or \
            xmin >= xmax or ymin >= ymax:
        raise SystemExit("invalid ROI")

    with open(args.map, "r", encoding="utf-8") as handle:
        map_meta = yaml.safe_load(handle)
    if str(map_meta.get("mode", "trinary")) != "trinary":
        raise SystemExit("only trinary map mode is supported")
    if float(map_meta.get("negate", 0)) != 0.0:
        raise SystemExit("only negate=0 maps are supported")
    origin = np.asarray(map_meta.get("origin"), dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all():
        raise SystemExit("origin must be [x,y,yaw]")
    if abs(float(origin[2])) > 1e-6:
        raise SystemExit("only zero map yaw is supported")
    resolution = float(map_meta["resolution"])
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise SystemExit("resolution must be positive")
    occupied_thresh = float(map_meta["occupied_thresh"])
    free_thresh = float(map_meta["free_thresh"])
    if not (0.0 <= free_thresh < occupied_thresh <= 1.0):
        raise SystemExit("invalid thresholds")
    image_path = os.path.join(
        os.path.dirname(os.path.abspath(args.map)), str(map_meta["image"]))
    image = Image.open(image_path).convert("L")
    pixels = np.asarray(image, dtype=np.uint8)
    height, width = pixels.shape
    occupancy = (255.0 - pixels.astype(float)) / 255.0
    original_occupied = occupancy > occupied_thresh

    views = [load_view(path) for path in args.views]
    if len(views) < 2:
        raise SystemExit("at least two views are required")
    sensor_centers = np.asarray([view[4] for view in views], dtype=float)
    pair_dists = []
    for i in range(len(views)):
        for j in range(i + 1, len(views)):
            pair_dists.append(float(np.linalg.norm(
                sensor_centers[i] - sensor_centers[j])))
    pair_ok = bool(max(pair_dists, default=0.0) >= MIN_PAIR_DISTANCE_M)

    gy = np.arange(height)
    gx = np.arange(width)
    xx = origin[0] + (gx + 0.5) * resolution
    yy = origin[1] + (gy + 0.5) * resolution
    roi_mask = (
        (xx[None, :] >= xmin) & (xx[None, :] <= xmax) &
        (yy[:, None] >= ymin) & (yy[:, None] <= ymax))
    occupied_bottom_up = original_occupied[::-1, :]
    selected_mask = occupied_bottom_up & roi_mask
    cell_ys, cell_xs = np.where(selected_mask)
    rows = height - 1 - cell_ys
    cols = cell_xs
    cell_xy = np.column_stack((
        origin[0] + (cols + 0.5) * resolution,
        origin[1] + (cell_ys + 0.5) * resolution,
    ))
    view_inputs = []
    for path, view in zip(args.views, views):
        view_inputs.append({
            "path": path,
            "raw": view,
            "sensor_center_map": view[4].tolist(),
            "metrics": evaluate_view(view, cell_xy, resolution),
        })
    cells_evidence = []
    changed_count = 0
    for cell_index in range(len(cell_xy)):
        per_view = []
        cell_passes = pair_ok
        for view in view_inputs:
            metrics = view["metrics"][cell_index]
            per_view.append(metrics)
            nearest = metrics["nearest_obstacle_dist_m"]
            passed = (
                metrics["ray_frame_ratio"] >= MIN_FRAME_RATIO and
                metrics["ray_height_bins"] >= MIN_HEIGHT_BINS and
                nearest is not None and nearest > MIN_NEAREST_DIST_M)
            if not passed:
                cell_passes = False
        changed = bool(cell_passes)
        if changed:
            changed_count += 1
        cells_evidence.append({
            "map_xy": [float(cell_xy[cell_index, 0]),
                       float(cell_xy[cell_index, 1])],
            "image_row": int(rows[cell_index]),
            "image_col": int(cols[cell_index]),
            "changed_to_free": changed,
            "views": per_view,
        })

    candidate_pixels = pixels.copy()
    for cell in cells_evidence:
        if cell["changed_to_free"]:
            candidate_pixels[cell["image_row"], cell["image_col"]] = 254

    os.makedirs(args.out, exist_ok=False)
    candidate_image = os.path.join(args.out, "candidate.pgm")
    Image.fromarray(candidate_pixels, mode="L").save(candidate_image)
    candidate_meta = dict(map_meta)
    candidate_meta["image"] = "candidate.pgm"
    with open(os.path.join(args.out, "candidate.yaml"), "w",
              encoding="utf-8") as handle:
        yaml.safe_dump(candidate_meta, handle, sort_keys=False)
    evidence = {
        "source_map": args.map,
        "source_image": image_path,
        "roi": [xmin, ymin, xmax, ymax],
        "views": [{
            "path": path,
            "sensor_center_map": np.asarray(view[4]).tolist(),
            "frames": int(np.unique(view[1]).size),
            "points": int(view[0].shape[0]),
        } for path, view in zip(args.views, views)],
        "summary": {
            "roi_original_occupied_cells": int(len(cell_xy)),
            "changed_to_free_cells": int(changed_count),
            "unchanged_cells": int(len(cell_xy) - changed_count),
            "views": len(views),
            "sensor_pair_distance_ok": pair_ok,
            "max_sensor_pair_distance_m": float(max(pair_dists, default=0.0)),
        },
        "cells": cells_evidence,
    }
    with open(os.path.join(args.out, "evidence.json"), "w",
              encoding="utf-8") as handle:
        json.dump(evidence, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


if __name__ == "__main__":
    main()
