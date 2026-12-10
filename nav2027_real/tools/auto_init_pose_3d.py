#!/usr/bin/env python3
"""Global 3D-verified initial pose estimator for small_gicp_relocalization.

Matches ~1s of live /cloud_registered_odom wall points (0.2 < z < 1.2 m) against
the prior 3D PCD via 2D correlation + 3D KD-tree verification, then publishes
the corresponding map->base_link pose on /initialpose. Never touches /cmd_vel.
"""

import argparse
import math
import os
import time

import cv2
import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener

DEFAULT_PCD = os.path.join(
    os.path.expanduser("~"),
    "nav2027_real/maps3d/corridor_20261211_040302/map_3d_clean.pcd",
)


def load_pcd_xyz(path):
    with open(path, "rb") as f:
        fields = []
        while True:
            line = f.readline().decode("ascii", "ignore").strip()
            if line.startswith("FIELDS"):
                fields = line.split()[1:]
            if line.startswith("DATA"):
                break
        ncols = max(len(fields), 3)
        data = np.frombuffer(f.read(), dtype=np.float32)
        return data.reshape(-1, ncols)[:, :3]


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pcd", default=DEFAULT_PCD)
    parser.add_argument("--cloud-topic", default="/cloud_registered_odom")
    parser.add_argument("--min-pts", type=int, default=35000)
    parser.add_argument("--collect-sec", type=float, default=2.5)
    parser.add_argument("--angle-step", type=int, default=3)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    mp = load_pcd_xyz(args.pcd)
    mp_w = mp[(mp[:, 2] > 0.20) & (mp[:, 2] < 1.20)]
    if len(mp_w) < 100:
        raise SystemExit(f"Prior PCD has too few wall points: {len(mp_w)}")

    rclpy.init()
    node = Node("auto_init_pose_3d")
    buf = Buffer()
    TransformListener(buf, node)
    pts = []

    def on_cloud(msg):
        if len(pts) < args.min_pts:
            pts.extend(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))

    node.create_subscription(PointCloud2, args.cloud_topic, on_cloud, qos_profile_sensor_data)
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.collect_sec and len(pts) < args.min_pts:
        rclpy.spin_once(node, timeout_sec=0.05)

    if len(pts) < 500:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(f"Not enough live cloud points collected ({len(pts)})")

    ob = None
    t_tf = time.monotonic()
    while time.monotonic() - t_tf < 2.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            ob = buf.lookup_transform("odom", "base_link", Time())
            break
        except Exception:
            pass
    if ob is None:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("TF odom->base_link unavailable")

    arr = np.array([(p[0], p[1], p[2]) for p in pts], dtype=np.float32)
    arr_w = arr[(arr[:, 2] > 0.20) & (arr[:, 2] < 1.20)]
    vox = np.unique(np.floor(arr_w / 0.15).astype(np.int32), axis=0) * 0.15 + 0.075

    res = 0.10
    xmin, xmax = float(mp_w[:, 0].min()) - 0.5, float(mp_w[:, 0].max()) + 0.5
    ymin, ymax = float(mp_w[:, 1].min()) - 0.5, float(mp_w[:, 1].max()) + 0.5
    W = int((xmax - xmin) / res) + 1
    H = int((ymax - ymin) / res) + 1
    grid = np.zeros((H, W), dtype=np.float32)
    ix = np.clip(((mp_w[:, 0] - xmin) / res).astype(np.int32), 0, W - 1)
    iy = np.clip(((mp_w[:, 1] - ymin) / res).astype(np.int32), 0, H - 1)
    grid[iy, ix] = 1.0
    score_map = cv2.GaussianBlur(grid, (7, 7), 1.5)

    candidates = []
    for deg in range(-180, 180, args.angle_step):
        rad = math.radians(deg)
        c, s = math.cos(rad), math.sin(rad)
        rx = vox[:, 0] * c - vox[:, 1] * s
        ry = vox[:, 0] * s + vox[:, 1] * c
        tx0, tx1 = int(math.floor(rx.min() / res)), int(math.ceil(rx.max() / res))
        ty0, ty1 = int(math.floor(ry.min() / res)), int(math.ceil(ry.max() / res))
        tw, th = tx1 - tx0 + 1, ty1 - ty0 + 1
        if tw >= W or th >= H:
            continue
        tmpl = np.zeros((th, tw), dtype=np.float32)
        tmpl[((ry / res).astype(np.int32) - ty0).clip(0, th - 1),
             ((rx / res).astype(np.int32) - tx0).clip(0, tw - 1)] = 1.0
        corr = cv2.matchTemplate(score_map, tmpl, cv2.TM_CCORR)
        _, max_val, _, max_loc = cv2.minMaxLoc(corr)
        mx = xmin + (max_loc[0] - tx0) * res
        my = ymin + (max_loc[1] - ty0) * res
        candidates.append((float(max_val), mx, my, deg))

    candidates.sort(reverse=True)
    tree = cKDTree(mp_w)
    best = None
    checked = []
    for val, mx, my, deg in candidates:
        if any(math.hypot(mx - k[1], my - k[2]) < 0.8 and abs(((deg - k[3] + 180) % 360) - 180) < 20 for k in checked):
            continue
        rad = math.radians(deg)
        c, s = math.cos(rad), math.sin(rad)
        tx = vox[:, 0] * c - vox[:, 1] * s + mx
        ty = vox[:, 0] * s + vox[:, 1] * c + my
        d, _ = tree.query(np.column_stack([tx, ty, vox[:, 2]]), distance_upper_bound=1.0)
        med = float(np.median(d))
        h15 = float(np.mean(d < 0.15))
        h30 = float(np.mean(d < 0.30))
        entry = (h15, -med, val, mx, my, deg, med, h30)
        checked.append((val, mx, my, deg))
        if best is None or entry > best:
            best = entry
        if len(checked) >= 8:
            break

    h15, _, val, mx, my, deg, med, h30 = best
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    ox = ob.transform.translation.x
    oy = ob.transform.translation.y
    oyaw = yaw_of(ob.transform.rotation)
    mb_x = mx + ox * c - oy * s
    mb_y = my + ox * s + oy * c
    mb_yaw = math.atan2(math.sin(rad + oyaw), math.cos(rad + oyaw))

    print(
        f"[auto_init_pose_3d] map->odom=({mx:+.2f}, {my:+.2f}, {deg:+d}deg) "
        f"map->base_link=({mb_x:+.2f}, {mb_y:+.2f}, {math.degrees(mb_yaw):+.1f}deg) "
        f"med3D={med:.3f}m <15cm={h15*100:.1f}% <30cm={h30*100:.1f}%",
        flush=True,
    )

    if not args.dry_run:
        pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        t_pub = time.monotonic()
        while pub.get_subscription_count() == 0 and time.monotonic() - t_pub < 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x = mb_x
        msg.pose.pose.position.y = mb_y
        msg.pose.pose.orientation.z = math.sin(mb_yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(mb_yaw * 0.5)
        pub.publish(msg)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f"[auto_init_pose_3d] published /initialpose (subscribers={pub.get_subscription_count()})", flush=True)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
