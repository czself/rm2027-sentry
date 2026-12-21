#!/usr/bin/env python3
"""Offline route clearance comparison from a same-trip trace and cost snapshot.

Builds the post-snapshot obstacle cells (cost==254), merges bidirectional
near-return cells observed in the trace (per-frame 5 cm cell dedupe), and
compares the original /plan with geometry-filtered candidates and a stricter
observation control. Pure offline math; it never publishes goals or velocities.

Usage:
    python3 tools/compare_nav_routes.py --trace trace.jsonl \
        --route-npz route_check.npz [--out result.json]
"""
import argparse
from pathlib import Path
import collections
import heapq
import json
import math

import numpy as np
import yaml
from scipy.interpolate import interp1d
from scipy.ndimage import distance_transform_edt, maximum_filter
from scipy.spatial import cKDTree


def load_trace_streams(path):
    records = [json.loads(line) for line in open(path) if line.strip()]
    by = collections.defaultdict(list)
    for r in records:
        by[r["src"]].append(r)
    diffs = [r["wall"] - r["t"] for r in records if "wall" in r and "t" in r]
    base = float(np.median(diffs)) if diffs else 0.0

    def recv(r):
        return float(r["t"]) + base

    def tf_series(src):
        rows = by.get(src, [])
        t = np.array([r["d"]["stamp"] for r in rows], float)
        x = np.array([r["d"]["x"] for r in rows], float)
        y = np.array([r["d"]["y"] for r in rows], float)
        yaw = np.unwrap(np.array([r["d"]["yaw"] for r in rows], float))
        order = np.argsort(t, kind="stable")
        t, x, y, yaw = t[order], x[order], y[order], yaw[order]
        last = {}
        for i, ti in enumerate(t):
            last[float(ti)] = i
        keep = np.array([last[ti] for ti in sorted(last)], int)
        return t[keep], x[keep], y[keep], yaw[keep]

    act = by.get("action:/navigate_to_pose", [])
    goals = []
    for r in act:
        now = recv(r)
        for st, stamp in r["d"]["statuses"]:
            if st == 2 and stamp not in [g["stamp"] for g in goals]:
                goals.append({"stamp": stamp, "start": now, "end": None})
    for r in act:
        now = recv(r)
        for st, stamp in r["d"]["statuses"]:
            if st == 4:
                for g in goals:
                    if g["stamp"] == stamp and g["end"] is None:
                        g["end"] = now
    legs = [{"start": g["start"], "end": g["end"]} for g in goals]
    plans = sorted(
        ((recv(r), np.array(r["d"]["xy"], float))
         for r in by.get("path:/plan", []) if r["d"].get("frame") == "map"),
        key=lambda x: x[0])
    scans = by.get("scan", [])
    return legs, plans, scans, tf_series, by


def reviewed_obstacles(trace_path, route_npz):
    legs, plans, scans, tf_series, _ = load_trace_streams(trace_path)
    d = np.load(route_npz, allow_pickle=True)
    cost = d["cost"]
    occ_origin = d["occorigin"]
    ox, oy, res = float(occ_origin[0]), float(occ_origin[1]), float(occ_origin[2])
    H, W = cost.shape
    tt, tx, ty, tyaw = tf_series("tf:map->base_link")
    fx = interp1d(tt, tx, bounds_error=False, fill_value="extrapolate")
    fy = interp1d(tt, ty, bounds_error=False, fill_value="extrapolate")
    fya = interp1d(tt, tyaw, bounds_error=False, fill_value="extrapolate")
    n1 = np.zeros((H, W), np.int32)
    n2 = np.zeros((H, W), np.int32)
    used = [0, 0]
    for r in scans:
        d0 = r["d"]
        stamp = d0.get("stamp")
        near = d0.get("near", [])
        if stamp is None or not near:
            continue
        leg = -1
        if len(legs) > 0 and legs[0]["start"] <= stamp <= legs[0]["end"]:
            leg = 0
        elif len(legs) > 1 and legs[1]["start"] <= stamp <= legs[1]["end"]:
            leg = 1
        if leg < 0:
            continue
        yaw = float(fya(stamp))
        px, py = float(fx(stamp)), float(fy(stamp))
        c, s = math.cos(yaw), math.sin(yaw)
        cells = set()
        for bearing, rng in near:
            a = math.radians(bearing)
            lx, ly = rng * math.cos(a), rng * math.sin(a)
            x = px + c * lx - s * ly
            y = py + s * lx + c * ly
            col = int(math.floor((x - ox) / res))
            row = int(math.floor((y - oy) / res))
            if 0 <= row < H and 0 <= col < W:
                cells.add((row, col))
        used[leg] += 1
        for row, col in cells:
            if leg == 0:
                n1[row, col] += 1
            else:
                n2[row, col] += 1
    base_occ = cost == 254
    near1 = maximum_filter(n1, size=3)
    near2 = maximum_filter(n2, size=3)
    sel = (n1 + n2 >= 3) & (near1 >= 2) & (near2 >= 2)
    reviewed = base_occ | sel
    strict = base_occ | ((n1 >= 2) & (n2 >= 2))
    return {
        "cost": cost, "origin": (ox, oy, res), "base_occ": base_occ,
        "reviewed": reviewed, "strict": strict, "plans": plans,
        "legs": legs, "scan_frames_used": used,
        "observation_cells": int(sel.sum()),
        "strict_extra_cells": int(((n1 >= 2) & (n2 >= 2)).sum()),
    }


def make_metric_context(data):
    ox, oy, res = data["origin"]
    rev = data["reviewed"]
    rr, cc = np.nonzero(rev)
    rev_xy = np.column_stack(((cc + 0.5) * res + ox, (rr + 0.5) * res + oy))
    rev_tree = cKDTree(rev_xy)
    H, W = rev.shape
    y_grid = oy + (np.arange(H) + 0.5) * res
    YY = np.repeat(y_grid[:, None], W, axis=1)
    return rev_tree, YY


def sample_path(P, step=0.005):
    P = np.asarray(P, float)
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    P = P[np.r_[True, seg > 0]]
    if len(P) < 2:
        return P
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    u = np.arange(0, s[-1], step)
    u = np.r_[u, s[-1]]
    return np.column_stack((np.interp(u, s, P[:, 0]),
                            np.interp(u, s, P[:, 1])))


def path_metrics(P, rev_tree, raw_length=False):
    S = sample_path(P)
    lens = np.linalg.norm(np.diff(S, axis=0), axis=1)
    length = float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()) if raw_length else float(lens.sum())
    dc = rev_tree.query(S)[0]
    below = dc[:-1] < 0.58
    return {"length_m": length, "min_clearance_m": float(dc.min()),
            "length_below_058_m": float(lens[below].sum()),
            "samples": int(len(S))}


def dijkstra_route(allowed, origin, start_xy, goal_xy):
    ox, oy, res = origin
    H, W = allowed.shape
    al = np.argwhere(allowed)
    if len(al) == 0:
        raise RuntimeError("no allowed cells")
    cell_xy = np.column_stack(((al[:, 1] + 0.5) * res + ox,
                               (al[:, 0] + 0.5) * res + oy))
    tree = cKDTree(cell_xy)
    _, i0 = tree.query(start_xy)
    _, i1 = tree.query(goal_xy)
    sr, sc = map(int, al[i0])
    gr, gc = map(int, al[i1])
    dist = np.full((H, W), np.inf)
    prev = np.full((H, W), -1, np.int64)
    dist[sr, sc] = 0.0
    pq = [(0.0, sr, sc)]
    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
             (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    while pq:
        du, r, c = heapq.heappop(pq)
        if du > dist[r, c] + 1e-12:
            continue
        if r == gr and c == gc:
            break
        for dr, dc, w in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < H and 0 <= nc < W) or not allowed[nr, nc]:
                continue
            if dr != 0 and dc != 0 and not (allowed[r + dr, c] and allowed[r, c + dc]):
                continue
            nd = du + w
            if nd < dist[nr, nc] - 1e-12:
                dist[nr, nc] = nd
                prev[nr, nc] = r * W + c
                heapq.heappush(pq, (nd, nr, nc))
    if not np.isfinite(dist[gr, gc]):
        raise RuntimeError("goal unreachable")
    path = []
    cur = gr * W + gc
    while cur != -1:
        r, c = divmod(cur, W)
        path.append((c, r))
        cur = int(prev[r, c])
    path.reverse()
    P = np.array([[(c + 0.5) * res + ox, (r + 0.5) * res + oy]
                  for c, r in path], float)
    P[0], P[-1] = np.asarray(start_xy, float), np.asarray(goal_xy, float)

    def line_ok(a, b):
        n = max(2, int(np.linalg.norm(b - a) / 0.01) + 1)
        q = np.linspace(a, b, n)
        cc = np.floor((q[:, 0] - ox) / res).astype(int)
        rr = np.floor((q[:, 1] - oy) / res).astype(int)
        if np.any((cc < 0) | (cc >= W) | (rr < 0) | (rr >= H)):
            return False
        return bool(allowed[rr, cc].all())

    simp = [P[0]]
    i = 0
    n = len(P)
    while i < n - 1:
        j = n - 1
        while j > i + 1 and not line_ok(P[i], P[j]):
            j -= 1
        simp.append(P[j])
        i = j
    return np.array(simp)


def analyze(trace_path, route_npz, goals=None, params_yaml=None):
    data = reviewed_obstacles(trace_path, route_npz)
    cost = data["cost"]
    origin = data["origin"]
    ox, oy, res = origin
    H, W = cost.shape
    rev_tree, YY = make_metric_context(data)
    edt_rev = distance_transform_edt(~data["reviewed"]) * res
    edt_strict = distance_transform_edt(~data["strict"]) * res
    edt_base = distance_transform_edt(~data["base_occ"]) * res
    base_pass = cost < 253
    pairs = []
    for i in range(min(2, len(data["plans"]))):
        P = data["plans"][i][1]
        pairs.append((P[0], P[-1]))
    result = {
        "scan_frames_used": data["scan_frames_used"],
        "observation_cells": data["observation_cells"],
        "strict_extra_cells": data["strict_extra_cells"],
        "routes": {},
    }
    original = []
    for i in range(min(2, len(data["plans"]))):
        m = path_metrics(data["plans"][i][1], rev_tree, raw_length=True)
        original.append(m)
    result["routes"]["original_plan"] = original
    configs = {
        "short_snapshot_only": (
            base_pass & (edt_base >= np.where(YY > -1.40, 0.56, 0.625))),
        "candidate_1": (
            base_pass & np.where(YY > -1.55, edt_rev >= 0.47, edt_rev >= 0.56)),
        "candidate_2": (
            base_pass & np.where(YY > -1.55, edt_rev >= 0.47, edt_rev >= 0.58)),
    }
    cand_paths = {}
    for name, allowed in configs.items():
        rows = []
        cand_paths[name] = []
        for k, (a, b) in enumerate(pairs):
            try:
                P = dijkstra_route(allowed, origin, a, b)
                cand_paths[name].append(P)
                rows.append(path_metrics(P, rev_tree))
            except Exception as exc:
                cand_paths[name].append(None)
                rows.append({"error": str(exc)})
        result["routes"][name] = rows
    # Control: keep the candidate-2 geometry and re-measure against the
    # stricter same-cell bidirectional observed obstacle set.
    sr, sc = np.nonzero(data["strict"])
    strict_xy = np.column_stack(((sc + 0.5) * res + ox,
                                 (sr + 0.5) * res + oy))
    strict_tree = cKDTree(strict_xy)
    strict_rows = []
    for P in cand_paths.get("candidate_2", []):
        if P is None:
            strict_rows.append({"error": "unreachable"})
        else:
            strict_rows.append(path_metrics(P, strict_tree))
    result["routes"]["candidate_2_strict_obs"] = strict_rows
    # Requested-goal vs plan-end and goal-cell checks for exact endpoint mode.
    params = {}
    if params_yaml:
        try:
            with open(params_yaml) as f:
                params = yaml.safe_load(f) or {}
        except Exception as exc:
            params = {"error": str(exc)}
    tol_navfn = None
    tol_goal = None
    try:
        tol_navfn = params["planner_server"]["ros__parameters"]["GridBased"]["tolerance"]
        tol_goal = params["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
    except Exception:
        pass
    goal_list = None
    if goals:
        goal_list = [tuple(float(v) for v in part.split(","))
                     for part in goals.split(";") if part.strip()]
    endpoint_rows = []
    for i in range(min(2, len(data["plans"]))):
        P = data["plans"][i][1]
        row = {"leg": i + 1, "plan_start": P[0].tolist(),
               "plan_end": P[-1].tolist()}
        if goal_list and i < len(goal_list):
            g = np.asarray(goal_list[i], float)
            row["requested_goal"] = g.tolist()
            row["goal_to_plan_end_m"] = float(np.linalg.norm(P[-1] - g))
            col = int(math.floor((g[0] - ox) / res))
            rr = int(math.floor((g[1] - oy) / res))
            if 0 <= rr < H and 0 <= col < W:
                c = int(cost[rr, col])
                row.update({"goal_cell": [rr, col], "goal_cell_cost": c,
                            "goal_cell_passable": bool(c < 253)})
                exact_same = (row["goal_to_plan_end_m"] <= 1e-6 and
                              bool(c < 253))
                row["exact_endpoint_same_as_current"] = exact_same
        endpoint_rows.append(row)
    result["endpoint_check"] = {
        "xy_goal_tolerance_m": tol_goal,
        "navfn_tolerance_m": tol_navfn,
        "legs": endpoint_rows,
    }
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", required=True)
    ap.add_argument("--route-npz", required=True)
    ap.add_argument("--out", help="write JSON result")
    ap.add_argument("--goals", help="semicolon-separated map x,y per leg")
    ap.add_argument("--params-yaml",
                    default=str(Path(__file__).resolve().parents[1] /
                                "nav2" / "nav2_params_corridor_real.yaml"))
    args = ap.parse_args()
    res = analyze(args.trace, args.route_npz, args.goals, args.params_yaml)
    if args.out:
        open(args.out, "w").write(json.dumps(res, indent=2))
    print("scan_frames_used", res["scan_frames_used"],
          "observation_cells", res["observation_cells"],
          "strict_extra_cells", res["strict_extra_cells"])
    for name, rows in res["routes"].items():
        print(f"{name}:")
        for i, row in enumerate(rows):
            if "error" in row:
                print(f"  leg{i+1} ERROR {row['error']}")
            else:
                print(f"  leg{i+1} len={row['length_m']:.3f}m "
                      f"min_clr={row['min_clearance_m']:.3f}m "
                      f"len<0.58={row['length_below_058_m']:.3f}m")
    ec = res.get("endpoint_check")
    if ec:
        print("endpoint_check", json.dumps(ec, separators=(",", ":")))


if __name__ == "__main__":
    main()
