#!/usr/bin/env python3
"""Lightweight read-only analyzer for record_motion_trace.py JSONL traces.

Aligns TF/scan/odometry by message header time, aligns timestamp-less Twist
messages by receive monotonic time, deduplicates TF by source stamp, unwraps
and interpolates yaw, projects poses onto the active /plan polyline with a
segment projection and a tangent cross product (left positive), and reports
speed-direction stable windows and /cmd_vel_smoothed -> /cmd_vel checks.

No ROS imports and no navigation node changes. Usage:
    python3 tools/analyze_nav_trace.py --trace trace.jsonl \
        --goals "2.25,-4.60;0.00,-0.40" [--out summary.json] [--timeline t.jsonl]
    python3 tools/analyze_nav_trace.py --legacy-telemetry roundtrip.telemetry
"""
import argparse
import collections
import json
import math
import re
from pathlib import Path

import numpy as np
from scipy.interpolate import interp1d

WINDOW_S = 0.60
GRID_S = 0.01
ODOM_LAG_S = 0.15
LEGACY_LAG_S = 0.25
MIN_MEAN_SPEED = 0.35
MAX_VEC_DEV = 0.13
MAX_WZ_RANGE = 0.03


def dedupe_unwrap(times, values, yaw_cols=()):
    """Sort by source timestamp, keep the last duplicate, unwrap yaw columns."""
    times = np.asarray(times, float)
    values = np.asarray(values, float)
    if len(times) == 0:
        return times, values
    order = np.argsort(times, kind="stable")
    times, values = times[order], values[order]
    last = {}
    for i, t in enumerate(times):
        last[float(t)] = i
    keep = np.array([last[t] for t in sorted(last)], dtype=int)
    times, values = times[keep], values[keep]
    for c in yaw_cols:
        values[:, c] = np.unwrap(values[:, c])
    return times, values


def header_series(records, keys, yaw_keys=()):
    if not records:
        return np.array([], float), np.empty((0, len(keys)), float)
    times = np.array([r["d"]["stamp"] for r in records], float)
    vals = np.array([[r["d"][k] for k in keys] for r in records], float)
    yaw_cols = tuple(keys.index(k) for k in yaw_keys if k in keys)
    return dedupe_unwrap(times, vals, yaw_cols)


def get_epoch_base(records):
    diffs = [r["wall"] - r["t"] for r in records
             if "wall" in r and "t" in r]
    return float(np.median(diffs)) if diffs else 0.0


def recv_time(record, epoch_base):
    return float(record["t"]) + epoch_base


def project_to_polyline(plan, points):
    """Nearest segment projection; signed lateral via tangent cross product."""
    plan = np.asarray(plan, float)
    points = np.asarray(points, float)
    seg = plan[1:] - plan[:-1]
    seg_len = np.linalg.norm(seg, axis=1)
    valid = seg_len > 1e-12
    a = plan[:-1][valid]
    seg = seg[valid]
    seg_len = seg_len[valid]
    out_lat = np.zeros(len(points))
    out_dist = np.zeros(len(points))
    out_seg = np.zeros(len(points), int)
    out_s = np.zeros(len(points))
    for i, p in enumerate(points):
        rel = p - a
        t = np.clip((rel * seg).sum(axis=1) / (seg_len ** 2), 0.0, 1.0)
        nearest = a + seg * t[:, None]
        diff = p - nearest
        dist = np.linalg.norm(diff, axis=1)
        j = int(np.argmin(dist))
        tangent = seg[j] / seg_len[j]
        cross = tangent[0] * diff[j][1] - tangent[1] * diff[j][0]
        out_lat[i] = cross if dist[j] > 1e-9 else 0.0
        out_dist[i] = dist[j]
        out_seg[i] = j
        out_s[i] = float(np.clip((p - a[j]) @ tangent, 0.0,
                                 seg_len[j]) + seg_len[:j].sum())
    return out_lat, out_dist, out_seg, out_s


def parse_slowdowns(log_records, epoch_base):
    events = []
    open_start = None
    for r in log_records:
        if r["d"].get("node") != "collision_monitor":
            continue
        t = recv_time(r, epoch_base)
        msg = r["d"].get("msg", "")
        if "Robot to slowdown" in msg:
            open_start = t
        elif "Robot to continue normal" in msg and open_start is not None:
            events.append((open_start, t))
            open_start = None
    return events


def compute_leg_tracking(leg, plans, tf_map, log_events, leg_index,
                         timeline_rows):
    ts, te = leg["start"], leg["end"]
    # Never reuse a previous leg's /plan when this leg has none.
    raw_leg_plans = [p for p in plans if ts <= p[0] <= te]
    leg_plans = [p for p in raw_leg_plans if len(p[1]) >= 2]
    base_result = {
        "leg": leg_index, "start": ts, "end": te, "duration_s": te - ts,
        "uuid": leg.get("uuid"),
        "legacy_reference_only": leg.get("legacy_reference_only", False),
        "requested_goal_verified": bool(leg.get("requested_goal_verified", False)),
    }
    if not leg_plans:
        reason = ("empty_plan_in_leg_previous_plan_not_reused"
                  if raw_leg_plans else
                  "no_plan_in_leg_previous_plan_not_reused")
        return {**base_result, "samples": 0, "error": reason}
    degenerate = True
    for _, P in leg_plans:
        segs = np.linalg.norm(np.diff(np.asarray(P, float), axis=0), axis=1)
        if len(segs) and float(segs.max()) > 1e-12:
            degenerate = False
            break
    if degenerate:
        return {**base_result, "samples": 0,
                "error": "degenerate_plan_in_leg"}
    times = tf_map[0]
    if len(times) == 0 or tf_map[1].ndim != 2 or tf_map[1].shape[0] == 0:
        return {**base_result, "samples": 0, "error": "missing_map_tf"}
    mask = (times >= ts) & (times <= te)
    T = tf_map[1][mask, :2]
    Tt = times[mask]
    if len(T) < 2:
        return {**base_result, "samples": 0,
                "error": "insufficient_map_tf_in_leg"}
    # Follow plan updates by time when a replan appears during the leg.
    plan_times = [p[0] for p in leg_plans]
    lateral = np.full(len(T), np.nan)
    dist = np.full(len(T), np.nan)
    seg_idx = np.zeros(len(T), int)
    s_prog = np.zeros(len(T))
    for act_i, (pt, P) in enumerate(leg_plans):
        t_end = plan_times[act_i + 1] if act_i + 1 < len(plan_times) else te + 1.0
        sel = (Tt >= pt) & (Tt < t_end)
        if not sel.any():
            continue
        P_arr = np.asarray(P, float)
        segs = np.linalg.norm(np.diff(P_arr, axis=0), axis=1)
        if len(P_arr) < 2 or len(segs) == 0 or float(segs.max()) <= 1e-12:
            continue
        lat, d, si, sp = project_to_polyline(P_arr, T[sel])
        lateral[sel], dist[sel], seg_idx[sel], s_prog[sel] = lat, d, si, sp
    valid = np.isfinite(lateral)
    if not valid.any():
        return {**base_result, "samples": 0, "error": "no_map_tf_after_plan"}
    lat_v = lateral[valid]
    dist_v = dist[valid]
    last_05m = None
    requested_goal = leg.get("requested_goal")
    if requested_goal is not None and leg.get("requested_goal_verified"):
        dgoal = np.linalg.norm(T - np.asarray(requested_goal, float), axis=1)
        inside = np.where(dgoal <= 0.5)[0]
        if len(inside):
            j = int(inside[0])
            if j > 0 and dgoal[j - 1] != dgoal[j]:
                frac = (dgoal[j - 1] - 0.5) / (dgoal[j - 1] - dgoal[j])
                t_cross = Tt[j - 1] + frac * (Tt[j] - Tt[j - 1])
            else:
                t_cross = Tt[j]
            last_05m = float(te - t_cross)
    evs = [e for e in log_events if ts <= e[0] < te]
    ev_rows = []
    for a, b in evs:
        mid = 0.5 * (a + b)
        j = int(np.argmin(np.abs(Tt[valid] - mid)))
        ev_rows.append({"start": a, "end": b, "t0_rel": a - ts,
                        "t1_rel": b - ts, "duration_s": b - a,
                        "lateral_mid_m": float(lat_v[j]),
                        "abs_error_mid_m": float(dist_v[j])})
    if timeline_rows is not None:
        for t, lat, d, si, sp in zip(Tt[valid], lat_v, dist_v,
                                     seg_idx[valid], s_prog[valid]):
            timeline_rows.append({"time": float(t), "type": "sample",
                                  "leg": leg_index, "t_rel": float(t - ts),
                                  "lateral_m": float(lat),
                                  "abs_error_m": float(d),
                                  "segment": int(si), "s_m": float(sp)})
        for k, e in enumerate(ev_rows):
            timeline_rows.append({"time": e["start"], "type": "slowdown_start",
                                  "leg": leg_index, "id": k,
                                  "t_rel": e["t0_rel"]})
            timeline_rows.append({"time": e["end"], "type": "slowdown_end",
                                  "leg": leg_index, "id": k,
                                  "t_rel": e["t1_rel"]})
    return {
        **base_result,
        "samples": int(valid.sum()),
        "lateral_median_m": float(np.median(lat_v)),
        "lateral_p95_abs_m": float(np.percentile(np.abs(lat_v), 95)),
        "lateral_max_abs_m": float(np.max(np.abs(lat_v))),
        "nearest_plan_median_m": float(np.median(dist_v)),
        "nearest_plan_p95_m": float(np.percentile(dist_v, 95)),
        "nearest_plan_max_m": float(np.max(dist_v)),
        "slowdown_count": len(ev_rows),
        "slowdown_total_s": float(sum(e["duration_s"] for e in ev_rows)),
        "last_05m_to_arrival_s": last_05m,
        "slowdowns": ev_rows,
    }


def stable_windows_series(legs, cmd_t, cmd_v, odom_t, odom_xy, yaw_t, yaw_v,
                          lag_s, duration=WINDOW_S):
    results = []
    if not legs:
        return results
    if len(cmd_t) == 0 or len(odom_t) < 2 or len(yaw_t) < 2 or len(odom_xy) == 0:
        error = ("missing_cmd_vel" if len(cmd_t) == 0 else
                 "missing_odom_tf" if len(odom_t) < 2 else
                 "missing_odom_yaw")
        for li, leg in enumerate(legs):
            results.append({
                "leg": li + 1, "uuid": leg.get("uuid"),
                "legacy_reference_only": leg.get("legacy_reference_only", False),
                "windows": 0, "ratio_median": None,
                "angle_median_deg": None, "items": [], "error": error})
        return results
    pos = interp1d(odom_t, odom_xy, axis=0, bounds_error=False,
                   fill_value="extrapolate")
    yawf = interp1d(yaw_t, yaw_v, bounds_error=False, fill_value="extrapolate")
    for li, leg in enumerate(legs):
        ts, te = leg["start"], leg["end"]
        # Stable windows stay strictly inside this action's execution..terminal.
        t_bound = te
        m = (cmd_t >= ts) & (cmd_t <= t_bound)
        ct, cv = cmd_t[m], cmd_v[m]
        if len(ct) == 0:
            results.append({
                "leg": li + 1, "uuid": leg.get("uuid"),
                "legacy_reference_only": leg.get("legacy_reference_only", False),
                "windows": 0, "ratio_median": None,
                "angle_median_deg": None, "items": [],
                "error": "missing_cmd_vel_in_leg"})
            continue
        tfirst = ct[0]
        nseg = int((t_bound - tfirst) // duration)
        rows = []
        for k in range(nseg):
            t0 = tfirst + k * duration
            if t0 + duration > t_bound + 1e-9:
                continue
            grid = np.arange(t0, t0 + duration - 1e-9, GRID_S)
            idx = np.searchsorted(ct, grid, side="right") - 1
            if idx.min() < 0 or idx.max() >= len(ct):
                continue
            vx, vy, wz = cv[idx, 0], cv[idx, 1], cv[idx, 2]
            yaw = yawf(grid)
            c, s = np.cos(yaw), np.sin(yaw)
            wx, wy = c * vx - s * vy, s * vx + c * vy
            mean_v = np.array([wx.mean(), wy.mean()])
            speed = float(np.linalg.norm(mean_v))
            if speed < MIN_MEAN_SPEED:
                continue
            dev = np.linalg.norm(np.column_stack((wx, wy)) - mean_v, axis=1)
            if float(dev.max()) > MAX_VEC_DEV:
                continue
            if float(wz.max() - wz.min()) > MAX_WZ_RANGE:
                continue
            t1, t2 = t0 + lag_s, t0 + lag_s + duration
            if (t1 < ts or t2 > t_bound or t1 < odom_t[0] or
                    t2 > odom_t[-1]):
                continue
            disp = pos(t2) - pos(t1)
            ratio = float(np.linalg.norm(disp) / (speed * duration))
            cross = mean_v[0] * disp[1] - mean_v[1] * disp[0]
            dot = mean_v[0] * disp[0] + mean_v[1] * disp[1]
            angle = math.degrees(math.atan2(cross, dot))
            rows.append({"t0": float(t0), "t_rel": float(t0 - ts),
                         "speed": speed, "wz": float(wz.mean()),
                         "ratio": ratio, "angle_deg": angle})
        ratios = [r["ratio"] for r in rows]
        angles = [r["angle_deg"] for r in rows]
        results.append({
            "leg": li + 1, "uuid": leg.get("uuid"),
            "legacy_reference_only": leg.get("legacy_reference_only", False),
            "windows": len(rows),
            "ratio_median": float(np.median(ratios)) if ratios else None,
            "angle_median_deg": float(np.median(angles)) if angles else None,
            "items": rows})
    return results


def analyze_trace(path, goals=None, timeline_out=None):
    records = [json.loads(line) for line in open(path) if line.strip()]
    by = collections.defaultdict(list)
    for r in records:
        by[r["src"]].append(r)
    epoch_base = get_epoch_base(records)

    def header(source, keys, yaw_keys=()):
        return header_series(by[source], keys, yaw_keys)

    tf_map = header("tf:map->base_link", ["x", "y", "yaw"], ("yaw",))
    tf_odom = header("tf:odom->base_link", ["x", "y", "yaw"], ("yaw",))
    tf_map_t = tf_map[0]
    tf_odom_t = tf_odom[0]

    # Action statuses -> goals paired/deduplicated by goal UUID when available.
    # Legacy traces without UUIDs fall back to goal stamp and are reference-only.
    act = by.get("action:/navigate_to_pose", [])
    goal_map = {}
    legacy_reference = False
    malformed_action_records = 0

    def note_goal(key, uuid, stamp, status, t, is_legacy):
        rec = goal_map.get(key)
        if rec is None:
            rec = {"uuid": uuid, "stamp": stamp, "key": key,
                   "exec_start": None, "terminal_time": None,
                   "terminal_status": None, "first_seen": t,
                   "legacy_reference_only": bool(is_legacy),
                   "observed_statuses": []}
            goal_map[key] = rec
        elif rec["legacy_reference_only"] and not is_legacy:
            rec["legacy_reference_only"] = False
        status = int(status)
        rec["observed_statuses"].append([float(t), status])
        if status == 2 and rec["exec_start"] is None:
            rec["exec_start"] = t
        if status in (4, 5, 6) and rec["terminal_status"] is None:
            rec["terminal_status"] = status
            rec["terminal_time"] = t
        return rec

    for r in act:
        t = recv_time(r, epoch_base)
        d = r.get("d") or {}
        statuses = d.get("statuses")
        if not isinstance(statuses, list) or not statuses:
            malformed_action_records += 1
            continue
        uuids = d.get("goal_uuids")
        pair_ok = (isinstance(uuids, list) and len(uuids) == len(statuses))
        if not pair_ok and uuids is not None:
            malformed_action_records += 1
        for idx, item in enumerate(statuses):
            if not isinstance(item, (list, tuple)) or len(item) < 2:
                malformed_action_records += 1
                continue
            st, stamp = item[0], item[1]
            raw_uuid = uuids[idx] if pair_ok else None
            uuid = str(raw_uuid) if raw_uuid else None
            if uuid:
                key = ("uuid", uuid)
                note_goal(key, uuid, stamp, st, t, False)
            else:
                legacy_reference = True
                key = ("stamp", stamp)
                note_goal(key, None, stamp, st, t, True)

    ordered_goals = sorted(goal_map.values(), key=lambda g: g["first_seen"])
    executed_goals = [g for g in ordered_goals if g["exec_start"] is not None]
    executed_goals.sort(key=lambda g: g["exec_start"])
    goal_list = None
    if goals is not None:
        goal_list = [tuple(float(v) for v in part.split(","))
                     for part in goals.split(";") if part.strip()]
    if goal_list is None:
        goal_mapping_valid = None
        goal_mapping_status = "not_provided"
    elif len(goal_list) == len(executed_goals):
        goal_mapping_valid = True
        goal_mapping_status = "matched"
    else:
        # Never guess a pairing when goal count differs from executed UUIDs.
        goal_mapping_valid = False
        goal_mapping_status = "goal_count_mismatch"
    for g in ordered_goals:
        g["slot"] = None
        g["requested_goal"] = None
        g["requested_goal_verified"] = False
    for slot, g in enumerate(executed_goals):
        g["slot"] = slot
        if goal_mapping_valid:
            g["requested_goal"] = goal_list[slot]
            g["requested_goal_verified"] = True

    action_states = []
    legs = []
    for g in ordered_goals:
        term = g["terminal_status"]
        if term == 4:
            state = "succeeded"
        elif term == 5:
            state = "canceled"
        elif term == 6:
            state = "failed"
        elif term is None:
            state = "missing_terminal"
        else:
            state = f"terminal_status_{term}"
        if g["exec_start"] is not None and g["terminal_time"] is not None:
            duration = g["terminal_time"] - g["exec_start"]
        else:
            duration = None
        requested = (list(g["requested_goal"])
                     if g.get("requested_goal") is not None else None)
        entry = {
            "uuid": g["uuid"], "goal_stamp": g["stamp"],
            "state": state, "terminal_status": term,
            "exec_start": g["exec_start"],
            "terminal_time": g["terminal_time"],
            "duration_s": duration,
            "slots": g["slot"],
            "requested_goal": requested,
            "requested_goal_verified": bool(g.get("requested_goal_verified", False)),
            "goal_mapping_status": goal_mapping_status,
            "legacy_reference_only": g["legacy_reference_only"],
            "statuses_observed": g["observed_statuses"],
        }
        action_states.append(entry)
        if state == "succeeded" and g["exec_start"] is not None and g["terminal_time"] is not None:
            leg = dict(entry)
            leg["requested_goal"] = g.get("requested_goal")
            leg["start"] = g["exec_start"]
            leg["end"] = g["terminal_time"]
            legs.append(leg)
    if legacy_reference:
        legacy_reference = any(a["legacy_reference_only"] for a in action_states)

    plans = []
    for r in by.get("path:/plan", []):
        if r["d"].get("frame") == "map":
            xy = r["d"].get("xy") or []
            plans.append((recv_time(r, epoch_base),
                          np.asarray(xy, float).reshape(-1, 2)))
    plans.sort(key=lambda x: x[0])
    logs = by.get("log", [])
    slowdowns = parse_slowdowns(logs, epoch_base)
    tracking = []
    timeline_rows = [] if timeline_out is not None else None
    for i, leg in enumerate(legs):
        tracking.append(compute_leg_tracking(
            leg, plans, tf_map, slowdowns, i + 1, timeline_rows))
    if timeline_out is not None:
        timeline_rows.sort(key=lambda x: (x["time"], x["type"]))
        with open(timeline_out, "w") as f:
            for row in timeline_rows:
                f.write(json.dumps(row) + "\n")

    # Plan endpoint accuracy check uses the same action->goal mapping.
    endpoint_checks = []
    for i, leg in enumerate(legs):
        raw_plans = [p for p in plans if leg["start"] <= p[0] <= leg["end"]]
        leg_plans = [p for p in raw_plans if len(p[1]) >= 2]
        mapped_goal = leg.get("requested_goal")
        goal_verified = bool(leg.get("requested_goal_verified", False))
        base = {
            "leg": i + 1, "uuid": leg.get("uuid"),
            "legacy_reference_only": leg.get("legacy_reference_only", False),
            "slot": leg.get("slots"),
            "goal_mapping_status": goal_mapping_status,
            "requested_goal": (list(mapped_goal)
                               if mapped_goal is not None else None),
            "requested_goal_verified": goal_verified,
        }
        if not leg_plans:
            reason = ("empty_plan_in_leg_previous_plan_not_reused"
                      if raw_plans else
                      "no_plan_in_leg_previous_plan_not_reused")
            endpoint_checks.append({
                **base, "plan_count": len(raw_plans),
                "goal_to_plan_end_m": None, "error": reason})
            continue
        P = leg_plans[-1][1]
        entry = {
            **base, "plan_count": len(leg_plans),
            "plan_start": P[0].tolist(), "plan_end": P[-1].tolist(),
            "plan_time": leg_plans[-1][0] - leg["start"],
        }
        if goal_verified and mapped_goal is not None:
            g = np.asarray(mapped_goal, float)
            entry["goal_to_plan_end_m"] = float(np.linalg.norm(P[-1] - g))
        else:
            entry["goal_to_plan_end_m"] = None
            entry["error"] = "unverified_goal_mapping"
        endpoint_checks.append(entry)
    if malformed_action_records:
        legacy_reference = True

    cmd = by.get("twist:/cmd_vel", [])
    cmd_t = np.array([recv_time(r, epoch_base) for r in cmd], float)
    cmd_v = (np.array([[r["d"].get("vx"), r["d"].get("vy"),
                        r["d"].get("wz")] for r in cmd], float)
             if cmd else np.empty((0, 3), float))
    if len(legs) > 0 and len(cmd_t) > 0 and len(tf_odom_t) >= 2:
        stable = stable_windows_series(
            legs, cmd_t, cmd_v, tf_odom_t, tf_odom[1][:, :2],
            tf_odom_t, tf_odom[1][:, 2], ODOM_LAG_S)
    elif len(legs) > 0:
        error = ("missing_cmd_vel" if len(cmd_t) == 0 else
                 "missing_odom_tf")
        stable = [{
            "leg": i + 1, "uuid": leg.get("uuid"),
            "legacy_reference_only": leg.get("legacy_reference_only", False),
            "windows": 0, "ratio_median": None, "angle_median_deg": None,
            "items": [], "error": error} for i, leg in enumerate(legs)]
    else:
        stable = []

    return {
        "trace": str(path),
        "epoch_base": epoch_base,
        "legacy_reference_only": legacy_reference,
        "malformed_action_records": malformed_action_records,
        "goal_mapping_valid": goal_mapping_valid,
        "goal_mapping_status": goal_mapping_status,
        "executed_goal_count": len(executed_goals),
        "actions": action_states,
        "legs": [{"uuid": l.get("uuid"), "start": l["start"], "end": l["end"],
                  "slots": l.get("slots"),
                  "requested_goal": (list(l.get("requested_goal"))
                                     if l.get("requested_goal") is not None else None),
                  "requested_goal_verified": l.get("requested_goal_verified", False),
                  "terminal_status": l.get("terminal_status"),
                  "legacy_reference_only": l.get("legacy_reference_only", False),
                  "duration_s": l["end"] - l["start"]} for l in legs],
        "tracking": tracking,
        "slowdown_events": [{"start": a, "end": b, "duration_s": b - a}
                            for a, b in slowdowns],
        "stable_windows": stable,
        "plan_endpoint_checks": endpoint_checks,
    }


def analyze_legacy_telemetry(path):
    telemetry = Path(path)
    rows, cmds = [], []
    for line in open(telemetry):
        a, x, y, yaw_deg, data = line.split(maxsplit=4)
        m = ast_literal(data)
        if "cmd" in m:
            vx, vy, wz, tc = m["cmd"]
            cmds.append((float(tc), float(vx), float(vy), float(wz)))
        rows.append((float(a), float(x), float(y),
                     math.radians(float(yaw_deg))))
    rows = np.array(rows)
    cmds = np.array(cmds)
    ct, cv = dedupe_unwrap(cmds[:, 0], cmds[:, 1:])
    pt, pv = dedupe_unwrap(rows[:, 0], rows[:, 1:], yaw_cols=(2,))
    # Leg windows from .navlog like the baseline comparison.
    logpath = telemetry.with_suffix(".navlog")
    text = logpath.read_text().splitlines()
    def times(key):
        return [float(re.search(r"\[(\d+\.\d+)\]", s).group(1))
                for s in text if key in s]
    starts, ends = times("Begin navigating"), times("Goal succeeded")
    legs = [{"start": s, "end": e} for s, e in zip(starts, ends)]
    results = stable_windows_series(
        legs, ct, cv, pt, pv[:, :2], pt, pv[:, 2], LEGACY_LAG_S)
    return {"legacy_telemetry": str(path), "stable_windows": results}


def ast_literal(text):
    import ast
    return ast.literal_eval(text)


def main():
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--trace", help="record_motion_trace.py JSONL file")
    src.add_argument("--legacy-telemetry",
                     help="old .telemetry file (clue-only 0.25 s alignment)")
    ap.add_argument("--goals", help="semicolon-separated map x,y per leg")
    ap.add_argument("--out", help="write JSON summary to this path")
    ap.add_argument("--timeline-out",
                    help="write deviation + slowdown events on one time axis")
    args = ap.parse_args()
    if args.trace:
        result = analyze_trace(args.trace, args.goals, args.timeline_out)
    else:
        result = analyze_legacy_telemetry(args.legacy_telemetry)
    if args.out:
        Path(args.out).write_text(json.dumps(result, indent=2))
    if result.get("legacy_reference_only"):
        print("[reference_only] goal UUID missing/malformed in this trace; "
              "legacy status/tracking values shown for reference only")
    for action in result.get("actions", []):
        uuid = action.get("uuid")
        label = uuid if uuid else "missing(reference_only)"
        print(f"action uuid={label} state={action['state']} "
              f"terminal_status={action['terminal_status']} "
              f"exec_start={action['exec_start']} "
              f"terminal_time={action['terminal_time']} "
              f"duration_s={action['duration_s']} "
              f"legacy_reference_only={action['legacy_reference_only']}")
    for key in ("stable_windows",):
        if key in result:
            for row in result[key]:
                print(f"leg={row['leg']} uuid={row.get('uuid')} "
                      f"stable_windows={row['windows']} "
                      f"ratio_med={row['ratio_median']} "
                      f"angle_med_deg={row['angle_median_deg']} "
                      f"error={row.get('error')}")
    for tr in result.get("tracking", []):
        if not tr:
            continue
        if tr.get("error"):
            print(f"leg={tr.get('leg')} uuid={tr.get('uuid')} "
                  f"tracking_error={tr['error']}")
            continue
        print(f"leg start={tr['start']:.3f} dur={tr['duration_s']:.2f}s "
              f"uuid={tr.get('uuid')} "
              f"samples={tr['samples']} lateral_med={tr['lateral_median_m']*100:.1f}cm "
              f"abs_p95={tr['lateral_p95_abs_m']*100:.1f}cm "
              f"abs_max={tr['lateral_max_abs_m']*100:.1f}cm "
              f"nearest_med={tr['nearest_plan_median_m']*100:.1f}cm "
              f"last05m={tr['last_05m_to_arrival_s']}s "
              f"slowdowns={tr['slowdown_count']}/{tr['slowdown_total_s']:.3f}s")
        for e in tr["slowdowns"]:
            print(f"  slowdown +{e['t0_rel']:.2f}-{e['t1_rel']:.2f}s "
                  f"dur={e['duration_s']:.3f}s lateral_mid={e['lateral_mid_m']*100:+.1f}cm")
    for ep in result.get("plan_endpoint_checks", []):
        print("plan_endpoint", ep)


if __name__ == "__main__":
    main()
