#!/usr/bin/env python3
"""Incremental 3D map patcher with a frozen map->odom transform.

record:
  - wait for TF map->odom and (if present) /gicp_healthy;
  - freeze T_map_odom once;
  - transform every /cloud_registered_body point through
        T_map_odom_frozen * TF(odom -> body)
    so a small_gicp jump in an unmapped area can never smear the patch;
  - record /scan + base_link pose in map frame for merge-time raycasting.

merge:
  - merge the patch into map_3d_clean.pcd;
  - rebuild map_2d_from_3d.{pgm,yaml} with raycast Log-Odds (no slice noise).

Usage:
  patch_3d_map.py record [--out /tmp/patch_3d_session.npz]
  patch_3d_map.py merge  [--map-dir ~/nav2027_real/maps3d/...] [--patch /tmp/patch_3d_session.npz]
"""
import argparse
import math
import os
import shutil
import signal
import sys
import time

import cv2
import numpy as np

TOOLS = os.path.dirname(os.path.abspath(__file__))
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)
import prepare_3d_map as pmap  # noqa: E402  (offline CDR / raycast helpers)


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),     2*(x*z + y*w)],
        [    2*(x*y + z*w), 1 - 2*(x*x + z*z),     2*(y*z - x*w)],
        [    2*(x*z - y*w),     2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ], dtype=np.float64)


def transform_to_matrix(tf):
    m = np.eye(4, dtype=np.float64)
    m[:3, :3] = quat_to_rot(tf.transform.rotation)
    m[:3, 3] = (tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z)
    return m


def read_pcd_xyz(path):
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline()
            if not line:
                break
            s = line.decode("ascii", errors="replace").strip()
            header.append(s)
            if s.startswith("DATA "):
                break
        raw = f.read()
    meta = {}
    for l in header:
        parts = l.split()
        if parts and not l.startswith("#"):
            meta[parts[0]] = parts[1:]
    fields = meta["FIELDS"]
    sizes = [int(x) for x in meta["SIZE"]]
    types = meta["TYPE"]
    counts = [int(x) for x in meta.get("COUNT", ["1"] * len(fields))]
    tmap = {("F", 4): "f4", ("F", 8): "f8", ("I", 4): "i4",
            ("U", 4): "u4", ("U", 1): "u1"}
    dt = [(fn, tmap[(ty, sz)]) if c == 1 else (fn, tmap[(ty, sz)], (c,))
          for fn, sz, ty, c in zip(fields, sizes, types, counts)]
    step = sum(sz * c for sz, c in zip(sizes, counts))
    n = len(raw) // step
    arr = np.frombuffer(raw[:n * step], dtype=np.dtype(dt))
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)
    inten = (arr["intensity"].astype(np.float32)
             if "intensity" in arr.dtype.names else np.zeros(n, dtype=np.float32))
    return xyz, inten


def write_pcd_xyzi(path, xyz, inten):
    n = len(xyz)
    hdr = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    out = np.empty(n, dtype=[("x", "f4"), ("y", "f4"),
                             ("z", "f4"), ("intensity", "f4")])
    out["x"] = xyz[:, 0]
    out["y"] = xyz[:, 1]
    out["z"] = xyz[:, 2]
    out["intensity"] = inten
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(out.tobytes())


def voxel_dedup(xyz, inten, voxel=0.10):
    keys = np.floor(xyz / voxel).astype(np.int64)
    off = 1 << 20
    packed = (((keys[:, 0] + off) << 42)
              | ((keys[:, 1] + off) << 21)
              | (keys[:, 2] + off))
    _, idx = np.unique(packed, return_index=True)
    return xyz[idx], inten[idx]


def cmd_record(args):
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, QoSProfile,
                           ReliabilityPolicy, qos_profile_sensor_data)
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2
    from std_msgs.msg import Bool
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = Node("patch_3d_recorder")
    tf_buf = Buffer()
    tf_lis = TransformListener(tf_buf, node)

    health = {'value': None}

    def health_cb(msg):
        health['value'] = bool(msg.data)

    health_qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, "/gicp_healthy", health_cb, health_qos)

    def lookup(target, source, stamp=None):
        try:
            if stamp is not None:
                return tf_buf.lookup_transform(
                    target, source, stamp,
                    timeout=Duration(seconds=0.05))
            return tf_buf.lookup_transform(target, source, Time(),
                                           timeout=Duration(seconds=0.05))
        except TransformException:
            return None

    # Freeze T_map_odom once, before recording any points.
    t_map_odom = None
    t0 = time.time()
    while rclpy.ok() and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        tf = lookup("map", "odom", Time())
        if tf is not None:
            t_map_odom = transform_to_matrix(tf)
            break
    if t_map_odom is None:
        print("ERROR: TF map->odom is not available; start 3D localization first")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    print("frozen T_map_odom: x=%.3f y=%.3f yaw=%.1fdeg"
          % (t_map_odom[0, 3], t_map_odom[1, 3],
             math.degrees(math.atan2(t_map_odom[1, 0], t_map_odom[0, 0]))))

    # Wait briefly for /gicp_healthy if a 3D node is publishing it.
    t0 = time.time()
    while rclpy.ok() and health['value'] is None and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if health['value'] is False:
        print("ERROR: /gicp_healthy is false; refusing to freeze an unhealthy map->odom")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    if health['value'] is None:
        print("WARN: /gicp_healthy not seen; freezing TF map->odom anyway")

    voxels = {}
    traj = []
    frames = [0]
    dropped_tf = [0]
    scan_count = [0]
    scan_ranges = []
    scan_poses = []
    scan_lengths = []
    scan_meta = [None]
    voxel = args.voxel
    off = 1 << 20

    def record_base_pose(stamp):
        tf = lookup("odom", "base_link", stamp)
        if tf is None:
            tf = lookup("odom", "base_link", Time())
        if tf is None:
            return None
        m = t_map_odom @ transform_to_matrix(tf)
        return float(m[0, 3]), float(m[1, 3]), \
            math.atan2(m[1, 0], m[0, 0])

    def cb(msg):
        frame = msg.header.frame_id or "body"
        tf_ob = lookup("odom", frame, msg.header.stamp)
        if tf_ob is None:
            tf_ob = lookup("odom", frame, Time())
        if tf_ob is None:
            dropped_tf[0] += 1
            return
        t_map_body = t_map_odom @ transform_to_matrix(tf_ob)

        pose = record_base_pose(msg.header.stamp)
        if pose is not None:
            traj.append(pose)

        step = msg.point_step
        n_pts = msg.width * msg.height
        if n_pts == 0 or step < 12:
            return
        arr = np.frombuffer(msg.data, dtype=np.float32).reshape(n_pts, step // 4)
        pts = arr[:, :3]
        valid = np.all(np.isfinite(pts), axis=1)
        r_xy = np.hypot(pts[:, 0], pts[:, 1])
        valid &= (r_xy >= args.self_radius) & (r_xy <= 15.0)
        pts = pts[valid]
        if len(pts) == 0:
            return

        pts_m = (pts.astype(np.float64) @ t_map_body[:3, :3].T
                 + t_map_body[:3, 3])
        z_ok = (pts_m[:, 2] >= -0.15) & (pts_m[:, 2] <= 2.60)
        pts_m = pts_m[z_ok].astype(np.float32)
        if len(pts_m) == 0:
            return

        ks = np.floor(pts_m / voxel).astype(np.int64)
        packed = (((ks[:, 0] + off) << 42)
                  | ((ks[:, 1] + off) << 21)
                  | (ks[:, 2] + off))
        uniq, idx = np.unique(packed, return_index=True)
        for k, i in zip(uniq.tolist(), idx.tolist()):
            if k not in voxels:
                voxels[k] = (float(pts_m[i, 0]), float(pts_m[i, 1]),
                             float(pts_m[i, 2]), 0.0)
        frames[0] += 1

    def scan_cb(msg):
        scan_count[0] += 1
        if (scan_count[0] - 1) % args.scan_stride != 0:
            return
        pose = record_base_pose(msg.header.stamp)
        if pose is None:
            return
        r = np.asarray(msg.ranges, dtype=np.float32).copy()
        if scan_meta[0] is None:
            scan_meta[0] = (msg.angle_min, msg.angle_max,
                            msg.angle_increment, msg.range_min,
                            msg.range_max)
        scan_ranges.append(r)
        scan_lengths.append(len(r))
        scan_poses.append(pose)

    node.create_subscription(PointCloud2, "/cloud_registered_body", cb,
                             qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", scan_cb,
                             qos_profile_sensor_data)

    stop_flag = [False]

    def _sig(_s, _f):
        stop_flag[0] = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    t0 = time.time()
    last_stat = 0.0
    while rclpy.ok() and not stop_flag[0]:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time()
        if now - last_stat >= 1.0:
            last_stat = now
            dist = 0.0
            if len(traj) >= 2:
                tr = np.array(traj)
                dist = float(np.hypot(np.diff(tr[:, 0]),
                                      np.diff(tr[:, 1])).sum())
            status = (
                "elapsed=%.1fs frames=%d dropped_tf=%d voxels=%d "
                "traj_pts=%d scans=%d dist=%.2fm frozen_map_odom="
                "x%.3f,y%.3f,yaw%.1f health=%s\n"
                % (now - t0, frames[0], dropped_tf[0], len(voxels),
                   len(traj), len(scan_poses), dist, t_map_odom[0, 3],
                   t_map_odom[1, 3],
                   math.degrees(math.atan2(t_map_odom[1, 0], t_map_odom[0, 0])),
                   health['value']))
            with open("/tmp/patch_3d_status.txt", "w") as sf:
                sf.write(status)

    pts_out = (np.array(list(voxels.values()), dtype=np.float32)
               if voxels else np.zeros((0, 4), dtype=np.float32))
    traj_out = (np.array(traj, dtype=np.float32)
                if traj else np.zeros((0, 3), dtype=np.float32))

    if scan_poses:
        max_len = max(scan_lengths)
        ranges_out = np.full((len(scan_ranges), max_len), np.nan, dtype=np.float32)
        for i, r in enumerate(scan_ranges):
            ranges_out[i, :len(r)] = r
        poses_out = np.asarray(scan_poses, dtype=np.float32)
        lengths_out = np.asarray(scan_lengths, dtype=np.int32)
        meta_out = np.asarray(scan_meta[0], dtype=np.float64)
    else:
        ranges_out = np.zeros((0, 0), dtype=np.float32)
        poses_out = np.zeros((0, 3), dtype=np.float32)
        lengths_out = np.zeros((0,), dtype=np.int32)
        meta_out = np.zeros((5,), dtype=np.float64)

    np.savez_compressed(
        args.out, xyz=pts_out[:, :3], intensity=pts_out[:, 3],
        traj=traj_out, t_map_odom=t_map_odom,
        scan_ranges=ranges_out, scan_poses=poses_out,
        scan_lengths=lengths_out, scan_meta=meta_out)
    print("SAVED %s: points=%d traj=%d scans=%d frames=%d"
          % (args.out, len(pts_out), len(traj_out), len(poses_out), frames[0]))
    node.destroy_node()
    rclpy.shutdown()
    return 0


def cmd_merge(args):
    mdir = os.path.expanduser(args.map_dir)
    pcd_path = os.path.join(mdir, "map_3d_clean.pcd")
    pgm_path = os.path.join(mdir, "map_2d_from_3d.pgm")
    yaml_path = os.path.join(mdir, "map_2d_from_3d.yaml")

    data = np.load(args.patch)
    new_xyz = data["xyz"].astype(np.float32)
    new_int = data["intensity"].astype(np.float32)
    new_traj = data["traj"].astype(np.float32) if "traj" in data else np.zeros((0, 3), np.float32)
    if len(new_xyz) == 0:
        print("ERROR: patch has 0 points, aborting merge")
        return 1

    old_xyz, old_int = read_pcd_xyz(pcd_path)
    ts = time.strftime("%Y%m%d_%H%M%S")
    bdir = os.path.join(mdir, f"backup_patch_{ts}")
    os.makedirs(bdir, exist_ok=True)
    for fp in (pcd_path, pgm_path, yaml_path):
        if os.path.exists(fp):
            shutil.copy2(fp, bdir)
    print(f"Backed up originals to {bdir}")

    # Preserve the old free corridor in the merged map.
    try:
        old_traj_xyz, _ = pmap.load_trajectory(os.path.join(mdir, "bag"))[:2]
        old_traj = old_traj_xyz[:, :2].astype(np.float32)
    except Exception as exc:
        print(f"WARN: could not read old trajectory: {exc}")
        old_traj = np.zeros((0, 2), dtype=np.float32)
    all_traj = (np.vstack([old_traj, new_traj[:, :2]])
                if len(old_traj) else new_traj[:, :2])

    merged_xyz = np.vstack([old_xyz, new_xyz])
    merged_int = np.concatenate([old_int, new_int])
    merged_xyz, merged_int = voxel_dedup(merged_xyz, merged_int, voxel=0.05)

    # Self-filter around the new trajectory (old map was already filtered).
    if len(new_traj) > 0:
        sub = [new_traj[0, :2]]
        for p in new_traj[1:, :2]:
            if math.hypot(p[0] - sub[-1][0], p[1] - sub[-1][1]) >= 0.10:
                sub.append(p)
        sub = np.asarray(sub, dtype=np.float32)
        keep = np.ones(len(merged_xyz), dtype=bool)
        wall_idx = np.nonzero(merged_xyz[:, 2] >= 0.15)[0]
        if len(wall_idx) > 0:
            wxy = merged_xyz[wall_idx, :2]
            for i in range(0, len(wxy), 20000):
                chunk = wxy[i:i + 20000]
                d2 = ((chunk[:, None, 0] - sub[None, :, 0]) ** 2
                      + (chunk[:, None, 1] - sub[None, :, 1]) ** 2).min(axis=1)
                keep[wall_idx[i:i + 20000]] = d2 >= (0.35 ** 2)
        removed = int((~keep).sum())
        merged_xyz = merged_xyz[keep]
        merged_int = merged_int[keep]
        print(f"New-traj self-filter removed {removed} pts")

    # Raycast the recorded /scan into the 2D map when available.
    ranges = data["scan_ranges"] if "scan_ranges" in data else np.zeros((0, 0))
    poses = data["scan_poses"] if "scan_poses" in data else np.zeros((0, 3))
    lengths = data["scan_lengths"] if "scan_lengths" in data else np.zeros((0,))
    meta = data["scan_meta"] if "scan_meta" in data else np.zeros(5)
    mode = "slice"
    if ranges.size and len(poses) > 0:
        scans = []
        for i in range(len(poses)):
            n = int(lengths[i])
            scans.append((i, {
                "frame_id": "base_link",
                "angle_min": float(meta[0]),
                "angle_max": float(meta[1]),
                "angle_increment": float(meta[2]),
                "range_min": float(meta[3]),
                "range_max": float(meta[4]),
                "ranges": ranges[i, :n].astype(np.float64),
            }))
        pose_ts = np.arange(len(poses), dtype=np.int64)
        try:
            grid, origin, width, height, log_odds, used = pmap.raycast_map(
                scans, poses, pose_ts, all_traj, merged_xyz[:, :2],
                0.05, 1, -0.4, 1.2, -4.0, 6.0, 0.8, -0.4, 0.45, 2.0, 10.0)
            mode = "raycast"
            print(f"Raycast 2D map: {used} scans -> {width}x{height}")
            # Clean floating/dynamic new points in high-confidence free space.
            gx = np.floor((new_xyz[:, 0] - origin[0]) / 0.05).astype(np.int64)
            gy = np.floor((new_xyz[:, 1] - origin[1]) / 0.05).astype(np.int64)
            inside = (gx >= 0) & (gx < width) & (gy >= 0) & (gy < height)
            high_free = np.zeros((height, width), dtype=bool)
            high_free[log_odds <= -1.2] = True
            dyn = np.zeros(len(new_xyz), dtype=bool)
            dyn[inside] = (high_free[gy[inside], gx[inside]]
                           & (new_xyz[inside, 2] >= 0.15)
                           & (new_xyz[inside, 2] <= 2.00))
            if dyn.any():
                # Remove only the patch points; the old map is already cleaned.
                new_keep = ~dyn
                new_xyz = new_xyz[new_keep]
                new_int = new_int[new_keep]
                print(f"Raycast dynamic filter removed {int(dyn.sum())} new pts")
                merged_xyz = np.vstack([old_xyz, new_xyz])
                merged_int = np.concatenate([old_int, new_int])
                merged_xyz, merged_int = voxel_dedup(merged_xyz, merged_int,
                                                      voxel=0.05)
            pmap.write_pgm(pgm_path, grid)
            pmap.write_yaml(yaml_path, os.path.basename(pgm_path), 0.05, origin)
        except Exception as exc:
            print(f"WARN: raycast merge failed ({exc}); falling back to slice")
            mode = "slice"

    if mode == "slice":
        res = 0.05
        pad = 0.50
        x0 = math.floor((float(merged_xyz[:, 0].min()) - pad) / res) * res
        y0 = math.floor((float(merged_xyz[:, 1].min()) - pad) / res) * res
        x1 = math.ceil((float(merged_xyz[:, 0].max()) + pad) / res) * res
        y1 = math.ceil((float(merged_xyz[:, 1].max()) + pad) / res) * res
        w = int(round((x1 - x0) / res))
        h = int(round((y1 - y0) / res))
        gx = np.clip(np.floor((merged_xyz[:, 0] - x0) / res).astype(np.int32), 0, w - 1)
        gy = np.clip(np.floor((merged_xyz[:, 1] - y0) / res).astype(np.int32), 0, h - 1)
        wall_mask = (merged_xyz[:, 2] >= 0.18) & (merged_xyz[:, 2] <= 1.20)
        occ_cnt = np.zeros((h, w), dtype=np.int32)
        np.add.at(occ_cnt, (gy[wall_mask], gx[wall_mask]), 1)
        occ = occ_cnt >= 2
        floor_mask = (merged_xyz[:, 2] >= -0.15) & (merged_xyz[:, 2] <= 0.15)
        free = np.zeros((h, w), dtype=np.uint8)
        free[gy[floor_mask], gx[floor_mask]] = 1
        r_px = int(round(0.45 / res))
        if len(all_traj) > 0:
            tx = np.clip(np.floor((all_traj[:, 0] - x0) / res).astype(np.int32), 0, w - 1)
            ty = np.clip(np.floor((all_traj[:, 1] - y0) / res).astype(np.int32), 0, h - 1)
            for px, py in set(zip(tx.tolist(), ty.tolist())):
                cv2.circle(free, (px, py), r_px, 1, -1)
        free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        grid = np.full((h, w), 205, dtype=np.uint8)
        grid[free > 0] = 254
        grid[occ] = 0
        pmap.write_pgm(pgm_path, grid)
        pmap.write_yaml(yaml_path, os.path.basename(pgm_path), res, (x0, y0))
        print(f"Slice 2D map: {w}x{h} origin=({x0:.2f},{y0:.2f})")

    write_pcd_xyzi(pcd_path, merged_xyz, merged_int)
    print(f"Merged PCD: old={len(old_xyz)} + patch={len(new_xyz)} "
          f"-> final={len(merged_xyz)}")
    print(f"2D map mode: {mode}; isolated={pmap._isolated_count(grid)}")
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("--out", default="/tmp/patch_3d_session.npz")
    r.add_argument("--voxel", type=float, default=0.05)
    r.add_argument("--self-radius", type=float, default=0.40)
    r.add_argument("--scan-stride", type=int, default=3)
    m = sub.add_parser("merge")
    m.add_argument("--map-dir",
                   default="/home/myself/nav2027_real/maps3d/"
                           "corridor_20261203_205222")
    m.add_argument("--patch", default="/tmp/patch_3d_session.npz")
    a = ap.parse_args()
    if a.cmd == "record":
        raise SystemExit(cmd_record(a))
    raise SystemExit(cmd_merge(a))