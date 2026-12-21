#!/usr/bin/env python3
"""Build a clean 3D prior and a raycast 2D map from a mapping3d session.

Pipeline:
  map_3d.pcd + bag/*.db3
    -> crop / self-return filter
    -> 2D raycast Log-Odds (using /scan + /odometry or /aft_mapped_to_init)
    -> map_2d_from_3d.pgm/.yaml
    -> high-confidence free mask removes floating/dynamic 3D points
    -> map_3d_clean.pcd

If the bag has no usable /scan, the 2D map falls back to the original
"3D slice at z in [0.18, 1.20]" projection.

No ROS runtime / no nodes are started: bags are read directly via sqlite3 and
the messages are decoded from CDR. Scan/pose pairing uses header acquisition
time, never bag receive time. Zero, negative, or malformed header stamps are
rejected; an unusable raycast input must not be repaired with receive times.
"""

import argparse
import glob
import json
import math
import os
import shutil
import sqlite3
import struct
import sys
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy import ndimage

try:
    import cv2
except Exception:  # pragma: no cover - raycast falls back to slice mode
    cv2 = None


# --------------------------------------------------------------------------
# PCD I/O
# --------------------------------------------------------------------------
def read_pcd(path):
    with open(path, 'rb') as fh:
        header = {}
        while True:
            line = fh.readline()
            if not line:
                raise RuntimeError('PCD header ended before DATA')
            text = line.decode('ascii', 'replace').strip()
            if not text or text.startswith('#'):
                continue
            key, _, rest = text.partition(' ')
            header[key.upper()] = rest.strip()
            if key.upper() == 'DATA':
                break
        fields = header['FIELDS'].split()
        sizes = [int(v) for v in header['SIZE'].split()]
        types = header['TYPE'].split()
        counts = ([int(v) for v in header['COUNT'].split()]
                  if 'COUNT' in header else [1] * len(fields))
        npoints = int(header['POINTS'])
        data_kind = header['DATA'].lower()
        if data_kind != 'binary':
            raise RuntimeError('only binary PCD is supported, got %s' % data_kind)
        if not ({'x', 'y', 'z'} <= set(fields)):
            raise RuntimeError('PCD must contain x y z, got %s' % fields)
        if (npoints <= 0 or len(set(fields)) != len(fields)
                or not len(fields) == len(sizes) == len(types) == len(counts)
                or any(c != 1 for c in counts)):
            raise RuntimeError('expected a nonempty PCD with scalar fields')
        if any(t != 'F' or s != 4 for t, s in zip(types, sizes)):
            raise RuntimeError('expected float32 PCD fields')
        dtype = np.dtype([(name, '<f4') for name in fields])
        pts = np.fromfile(fh, dtype=dtype, count=npoints)
    if pts.size != npoints:
        raise RuntimeError('short PCD read: %d/%d' % (pts.size, npoints))
    xyz = np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float64)
    if not np.isfinite(xyz).all():
        raise RuntimeError('nonfinite coordinates in PCD')
    inten = (pts['intensity'].astype(np.float32)
             if 'intensity' in fields else np.zeros(npoints, dtype=np.float32))
    return xyz, inten, fields, header


def write_pcd(path, xyz, intensity):
    n = len(xyz)
    data = np.empty(n, dtype=[('x', '<f4'), ('y', '<f4'),
                              ('z', '<f4'), ('intensity', '<f4')])
    data['x'] = xyz[:, 0]
    data['y'] = xyz[:, 1]
    data['z'] = xyz[:, 2]
    data['intensity'] = intensity
    with open(path, 'wb') as fh:
        fh.write((
            '# .PCD v0.7 - Point Cloud Data file format\n'
            'VERSION 0.7\n'
            'FIELDS x y z intensity\n'
            'SIZE 4 4 4 4\n'
            'TYPE F F F F\n'
            'COUNT 1 1 1 1\n'
            'WIDTH %d\n'
            'HEIGHT 1\n'
            'VIEWPOINT 0 0 0 1 0 0 0\n'
            'POINTS %d\n'
            'DATA binary\n' % (n, n)).encode('ascii'))
        data.tofile(fh)


# --------------------------------------------------------------------------
# CDR decoding (nav_msgs/Odometry, sensor_msgs/LaserScan)
# --------------------------------------------------------------------------
def _align(offset, size):
    return (offset + size - 1) & ~(size - 1)


def _u32(buf, off):
    return struct.unpack_from('<I', buf, off)[0], off + 4


def _i32(buf, off):
    return struct.unpack_from('<i', buf, off)[0], off + 4


def _skip_string(buf, off):
    length, off = _u32(buf, off)
    off += length
    return _align(off, 4)


def _cdr_payload(data):
    if len(data) < 8:
        raise ValueError('message too short')
    encap = data[:4]
    if encap not in (b'\x00\x01\x00\x00', b'\x00\x00\x00\x00'):
        raise ValueError('unexpected CDR encapsulation %r' % encap)
    return data[4:]


def _header_stamp_ns(sec, nanosec):
    """Validate a real-hardware acquisition stamp without losing ns precision."""
    if sec < 0 or not 0 <= nanosec < 1_000_000_000 or (sec == 0 and nanosec == 0):
        raise ValueError('invalid header stamp: sec=%d nanosec=%d' % (sec, nanosec))
    return sec * 1_000_000_000 + nanosec


def decode_odom(data):
    """Return acquisition stamp_ns and x, y, z, qx, qy, qz, qw, yaw."""
    buf = _cdr_payload(data)
    off = 0
    off = _align(off, 4)
    sec, off = _i32(buf, off)
    nsec, off = _u32(buf, off)
    stamp_ns = _header_stamp_ns(sec, nsec)
    off = _skip_string(buf, off)   # header.frame_id
    off = _skip_string(buf, off)   # child_frame_id
    off = _align(off, 8)
    x, y, z = struct.unpack_from('<3d', buf, off)
    off += 24
    off = _align(off, 8)
    qx, qy, qz, qw = struct.unpack_from('<4d', buf, off)
    if (not all(math.isfinite(v) for v in (x, y, z))
            or not abs(qx*qx + qy*qy + qz*qz + qw*qw - 1.0) < 0.01):
        raise ValueError('invalid odometry pose')
    yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                     1.0 - 2.0 * (qy * qy + qz * qz))
    return {'stamp_ns': stamp_ns, 'x': x, 'y': y, 'z': z, 'qx': qx, 'qy': qy, 'qz': qz,
            'qw': qw, 'yaw': yaw}


def decode_laserscan(data):
    buf = _cdr_payload(data)
    off = 0
    off = _align(off, 4)
    sec, off = _i32(buf, off)
    nsec, off = _u32(buf, off)
    stamp_ns = _header_stamp_ns(sec, nsec)
    n, off = _u32(buf, off)
    frame = buf[off:off + n].rstrip(b'\x00').decode('utf-8', 'replace')
    off = _align(off + n, 4)
    (angle_min, angle_max, angle_increment, _time_inc, _scan_time,
     range_min, range_max) = struct.unpack_from('<7f', buf, off)
    if (not all(math.isfinite(v) for v in (angle_min, angle_max, angle_increment,
                                            range_min, range_max))
            or angle_increment <= 0 or angle_max <= angle_min or not 0 <= range_min < range_max):
        raise ValueError('invalid scan geometry')
    off += 28
    count, off = _u32(buf, off)
    off = _align(off, 4)
    ranges = np.frombuffer(buf, dtype='<f4', count=count, offset=off)
    return {'stamp_ns': stamp_ns, 'frame_id': frame, 'angle_min': angle_min,
            'angle_max': angle_max, 'angle_increment': angle_increment,
            'range_min': range_min, 'range_max': range_max,
            'ranges': ranges.astype(np.float64)}


# --------------------------------------------------------------------------
# quaternion helpers (match perception/odom_base_bridge.py)
# --------------------------------------------------------------------------
def _qnorm(q):
    n = math.sqrt(sum(v * v for v in q))
    return (0.0, 0.0, 0.0, 1.0) if n < 1e-12 else tuple(v / n for v in q)


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _qinv(q):
    return (-q[0], -q[1], -q[2], q[3])


def _qrotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def _qyaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def _qfrom_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return _qnorm((sr * cp * cy - cr * sp * sy,
                   cr * sp * cy + sr * cp * sy,
                   cr * cp * sy - sr * sp * cy,
                   cr * cp * cy + sr * sp * sy))


def bridge_pose(odom, sensor_roll, sensor_pitch, sensor_yaw,
                sensor_x, sensor_y, sensor_z):
    q_body = _qnorm((odom['qx'], odom['qy'], odom['qz'], odom['qw']))
    q_base_sensor = _qfrom_euler(sensor_roll, sensor_pitch, sensor_yaw)
    q_base = _qnorm(_qmul(q_body, _qinv(q_base_sensor)))
    yaw = _qyaw(q_base)
    rotated = _qrotate(q_base, (sensor_x, sensor_y, sensor_z))
    x = odom['x'] - rotated[0]
    y = odom['y'] - rotated[1]
    return x, y, yaw


# --------------------------------------------------------------------------
# Bag loading
# --------------------------------------------------------------------------
def load_bag(bag_dir):
    scans, odom, aft = [], [], []
    db_files = sorted(glob.glob(os.path.join(bag_dir, '*.db3')))
    for db in db_files:
        if os.path.getsize(db) == 0:
            print('      WARN: skipping empty bag file %s' % os.path.basename(db))
            continue
        con = sqlite3.connect('file:%s?mode=ro' % db, uri=True)
        try:
            try:
                rows = con.execute(
                    'select t.name, m.data from messages m '
                    'join topics t on m.topic_id = t.id '
                    'where t.name in (?, ?, ?) order by m.timestamp',
                    ('/scan', '/odometry', '/aft_mapped_to_init'))
            except sqlite3.OperationalError as exc:
                print('      WARN: skipping unreadable bag file %s (%s)' % (os.path.basename(db), exc))
                continue
            for name, blob in rows:
                try:
                    # Different DDS/bridge delays can make receive-time matching
                    # pair a scan with a pose from a different physical instant.
                    message = decode_laserscan(blob) if name == '/scan' else decode_odom(blob)
                    sample = (message['stamp_ns'], message)
                    if name == '/scan':
                        scans.append(sample)
                    elif name == '/odometry':
                        odom.append(sample)
                    else:
                        aft.append(sample)
                except Exception as exc:
                    print('      WARN: decode %s failed: %s' % (name, exc))
        finally:
            con.close()
    scans.sort(key=lambda item: item[0])
    odom.sort(key=lambda item: item[0])
    aft.sort(key=lambda item: item[0])
    return scans, odom, aft, db_files


def nearest_index(stamps, query):
    idx = int(np.searchsorted(stamps, query))
    best = None
    for candidate in (idx - 1, idx, idx + 1):
        if 0 <= candidate < len(stamps):
            dt = abs(int(stamps[candidate]) - int(query))
            if best is None or dt < best[0]:
                best = (dt, candidate)
    return best if best is not None else (None, None)


# --------------------------------------------------------------------------
# 2D helpers
# --------------------------------------------------------------------------
def build_2d_from_slice(xy, z_map, traj_xy, resolution, corridor_radius,
                        occ_z_lo, occ_z_hi, occ_min_count, ground_z_lo,
                        ground_z_hi, pad=0.5):
    """Original 3D-slice projection (fallback when no usable bag scan)."""
    all_xy = np.vstack([xy, traj_xy])
    lo = all_xy.min(axis=0) - pad
    hi = all_xy.max(axis=0) + pad
    origin = np.floor(lo / resolution) * resolution
    extent = np.ceil((hi - origin) / resolution) * resolution
    width = int(round(extent[0] / resolution))
    height = int(round(extent[1] / resolution))
    ix = np.floor((xy[:, 0] - origin[0]) / resolution).astype(np.int64)
    iy = np.floor((xy[:, 1] - origin[1]) / resolution).astype(np.int64)
    valid = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
    ix, iy, zz = ix[valid], iy[valid], z_map[valid]

    occ_counts = np.zeros((height, width), dtype=np.int32)
    occ_sel = (zz >= occ_z_lo) & (zz <= occ_z_hi)
    np.add.at(occ_counts, (iy[occ_sel], ix[occ_sel]), 1)
    occupied = occ_counts >= occ_min_count

    free = np.zeros((height, width), dtype=bool)
    ground_sel = (zz >= ground_z_lo) & (zz <= ground_z_hi)
    free[iy[ground_sel], ix[ground_sel]] = True

    tix = np.floor((traj_xy[:, 0] - origin[0]) / resolution).astype(np.int64)
    tiy = np.floor((traj_xy[:, 1] - origin[1]) / resolution).astype(np.int64)
    tv = (tix >= 0) & (tix < width) & (tiy >= 0) & (tiy < height)
    traj_cells = np.zeros((height, width), dtype=bool)
    traj_cells[tiy[tv], tix[tv]] = True
    dist_m = ndimage.distance_transform_edt(~traj_cells) * resolution
    free |= dist_m <= corridor_radius

    free = ndimage.binary_closing(
        free, structure=np.ones((3, 3), dtype=bool))
    grid = np.full((height, width), 205, dtype=np.uint8)
    grid[free] = 254
    grid[occupied] = 0
    return grid, origin, width, height, None


def _majority(values):
    vals, counts = np.unique(values, return_counts=True)
    return int(vals[int(np.argmax(counts))])


def _isolated_count(grid):
    occ = (grid == 0)
    neigh = ndimage.convolve(occ.astype(np.uint8),
                             np.ones((3, 3), dtype=np.uint8),
                             mode='constant') - occ.astype(np.uint8)
    return int(np.count_nonzero(occ & (neigh == 0)))


def _clean_isolated(grid):
    occ = (grid == 0)
    neigh = ndimage.convolve(occ.astype(np.uint8),
                             np.ones((3, 3), dtype=np.uint8),
                             mode='constant') - occ.astype(np.uint8)
    isolated = np.argwhere(occ & (neigh == 0))
    h, w = grid.shape
    for y, x in isolated:
        y0, y1 = max(0, y - 1), min(h, y + 2)
        x0, x1 = max(0, x - 1), min(w, x + 2)
        patch = grid[y0:y1, x0:x1].ravel()
        patch = patch[patch != 0]
        if patch.size:
            grid[y, x] = _majority(patch)
    return len(isolated)


def _revisit_ground_spread(xyz, voxel=0.10):
    """Median ground-height spread for XY cells visited more than once."""
    ground = (xyz[:, 2] >= -0.15) & (xyz[:, 2] <= 0.15)
    if np.count_nonzero(ground) < 2:
        return float('nan')
    pts = xyz[ground]
    keys = np.floor(pts[:, :2] / voxel).astype(np.int64)
    off = 1 << 20
    packed = ((keys[:, 0] + off) << 32) | (keys[:, 1] + off)
    uniq, inv, counts = np.unique(packed, return_inverse=True,
                                  return_counts=True)
    zmin = np.full(uniq.size, np.inf, dtype=np.float64)
    zmax = np.full(uniq.size, -np.inf, dtype=np.float64)
    np.minimum.at(zmin, inv, pts[:, 2])
    np.maximum.at(zmax, inv, pts[:, 2])
    spread = (zmax - zmin)[counts >= 3]
    if spread.size == 0:
        return float('nan')
    return float(np.median(spread))


def _world_box_counts(grid, origin, res, box):
    x0, y0, x1, y1 = box
    ix0 = max(0, int(math.floor((x0 - origin[0]) / res)))
    iy0 = max(0, int(math.floor((y0 - origin[1]) / res)))
    ix1 = min(grid.shape[1], int(math.ceil((x1 - origin[0]) / res)))
    iy1 = min(grid.shape[0], int(math.ceil((y1 - origin[1]) / res)))
    sub = grid[iy0:iy1, ix0:ix1]
    if sub.size == 0:
        return {'cells': 0, 'occupied': 0, 'free': 0, 'unknown': 0,
                'occ_ratio': 0.0, 'free_ratio': 0.0,
                'largest_free_frac': 0.0}
    occupied = int(np.count_nonzero(sub == 0))
    free = int(np.count_nonzero(sub == 254))
    unknown = int(np.count_nonzero(sub == 205))
    labels, nlabels = ndimage.label(sub == 254)
    largest = 0
    if nlabels:
        largest = int(np.bincount(labels.ravel())[1:].max())
    return {
        'cells': int(sub.size), 'occupied': occupied, 'free': free,
        'unknown': unknown,
        'occ_ratio': occupied / float(sub.size),
        'free_ratio': free / float(sub.size),
        'largest_free_frac': (largest / float(free)) if free else 0.0,
    }


# --------------------------------------------------------------------------
# Raycast Log-Odds
# --------------------------------------------------------------------------
def _pose_list(odom, aft, sensor):
    if odom:
        return np.array([[v['x'], v['y'], v['yaw']] for _, v in odom]), \
            np.array([ts for ts, _ in odom], dtype=np.int64), 'odometry'
    poses = []
    for _, v in aft:
        x, y, yaw = bridge_pose(v, sensor['roll'], sensor['pitch'],
                                sensor['yaw'], sensor['x'],
                                sensor['y'], sensor['z'])
        poses.append([x, y, yaw])
    return np.array(poses), np.array([ts for ts, _ in aft], dtype=np.int64), \
        'aft_mapped_to_init'


def raycast_map(scans, poses, pose_ts, traj_xy, candidate_xy, resolution,
                stride, free_delta, hit_delta, lo_min, lo_max,
                occ_thresh, free_thresh, corridor_radius,
                strong_wall_logodds, max_range, free_closing=3):
    """Return grid, origin, log_odds, sampled_scan_count."""
    if cv2 is None:
        raise RuntimeError('OpenCV is required for raycast mode')
    h_pose = poses.shape[0]
    if h_pose == 0 or not scans:
        raise RuntimeError('no poses/scans for raycast')

    sampled = []
    min_x = min_y = float('inf')
    max_x = max_y = float('-inf')
    for i in range(0, len(scans), stride):
        ts, scan = scans[i]
        dt, pi = nearest_index(pose_ts, ts)
        if dt is None or dt > 150_000_000:  # 150 ms
            continue
        px, py, yaw = poses[pi]
        r = scan['ranges']
        if r.size == 0:
            continue
        angles = scan['angle_min'] + np.arange(r.size) * scan['angle_increment']
        rmin = max(scan['range_min'], 0.35)
        rmax = min(scan['range_max'], max_range)
        finite = np.isfinite(r)
        valid = finite & (r >= rmin) & (r <= rmax)
        free_r = r
        # No-return beams are NOT carved to max range: at this beam spacing
        # an inf reading is usually a gap between beams at a wall and would
        # carve a 10 m hole through the map.
        keep = valid
        if np.count_nonzero(keep) < 20:
            continue
        ang = angles[keep]
        fr = free_r[keep]
        ex = px + fr * np.cos(yaw + ang)
        ey = py + fr * np.sin(yaw + ang)
        sampled.append((px, py, yaw, ang, fr, valid[keep]))
        min_x, max_x = min(min_x, ex.min()), max(max_x, ex.max())
        min_y, max_y = min(min_y, ey.min()), max(max_y, ey.max())

    if not sampled:
        raise RuntimeError('no usable scan poses')

    all_xy = np.vstack([candidate_xy, traj_xy, np.array([[min_x, min_y],
                                                        [max_x, max_y]])])
    pad = 0.5
    lo = all_xy.min(axis=0) - pad
    hi = all_xy.max(axis=0) + pad
    origin = np.floor(lo / resolution) * resolution
    extent = np.ceil((hi - origin) / resolution) * resolution
    width = int(round(extent[0] / resolution))
    height = int(round(extent[1] / resolution))
    if width * height > 12_000_000:
        raise RuntimeError('raycast grid too large: %dx%d' % (width, height))

    free_visits = np.zeros((height, width), dtype=np.uint32)
    hit_counts = np.zeros((height, width), dtype=np.uint32)
    mask = np.zeros((height, width), dtype=np.uint8)

    for px, py, yaw, ang, fr, hit_flag in sampled:
        mask.fill(0)
        ox = int(np.clip(np.floor((px - origin[0]) / resolution),
                         0, width - 1))
        oy = int(np.clip(np.floor((py - origin[1]) / resolution),
                         0, height - 1))
        ex = px + fr * np.cos(yaw + ang)
        ey = py + fr * np.sin(yaw + ang)
        ix = np.clip(np.floor((ex - origin[0]) / resolution).astype(np.int32),
                     0, width - 1)
        iy = np.clip(np.floor((ey - origin[1]) / resolution).astype(np.int32),
                     0, height - 1)
        segs = np.stack([
            np.stack([np.full(ix.size, ox, dtype=np.int32),
                      np.full(iy.size, oy, dtype=np.int32)], axis=1),
            np.stack([ix, iy], axis=1),
        ], axis=1)
        cv2.polylines(mask, segs, False, 1, 1)
        free_visits += mask
        if np.any(hit_flag):
            hit_cells = np.unique(
                iy[hit_flag].astype(np.int64) * width +
                ix[hit_flag].astype(np.int64))
            hit_y, hit_x = np.divmod(hit_cells, width)
            np.add.at(hit_counts, (hit_y, hit_x), 1)

    log_odds = (free_delta * free_visits.astype(np.float32)
                + (hit_delta - free_delta) * hit_counts.astype(np.float32))
    np.clip(log_odds, lo_min, lo_max, out=log_odds)

    occupied = log_odds >= occ_thresh
    free = log_odds <= free_thresh
    # Fill the sub-pixel gaps between adjacent beams without touching walls.
    free = ndimage.binary_closing(
        free, structure=np.ones((free_closing, free_closing), dtype=bool))
    grid = np.full((height, width), 205, dtype=np.uint8)
    grid[free] = 254
    grid[occupied] = 0

    # Isolated single-pixel black specks: restore to the neighborhood mode.
    _clean_isolated(grid)

    # Trajectory corridor must be free unless there is a strong wall there.
    tix = np.floor((traj_xy[:, 0] - origin[0]) / resolution).astype(np.int64)
    tiy = np.floor((traj_xy[:, 1] - origin[1]) / resolution).astype(np.int64)
    tv = (tix >= 0) & (tix < width) & (tiy >= 0) & (tiy < height)
    traj_cells = np.zeros((height, width), dtype=bool)
    traj_cells[tiy[tv], tix[tv]] = True
    dist_m = ndimage.distance_transform_edt(~traj_cells) * resolution
    strong = log_odds >= strong_wall_logodds
    force_free = (dist_m <= corridor_radius) & ~strong & ~occupied
    grid[force_free] = 254

    return grid, origin, width, height, log_odds, len(sampled)


def write_pgm(path, grid):
    height, width = grid.shape
    image = np.flipud(grid).astype(np.uint8)
    with open(path, 'wb') as fh:
        fh.write(b'P5\n%d %d\n255\n' % (width, height))
        image.tofile(fh)


def read_pgm(path):
    with open(path, 'rb') as fh:
        if fh.readline().strip() != b'P5':
            raise RuntimeError('not a binary PGM: %s' % path)
        width, height = map(int, fh.readline().split())
        fh.readline()
        data = np.frombuffer(fh.read(), dtype=np.uint8).reshape(height, width)
    return np.flipud(data)  # internal y-up orientation


def write_yaml(path, image_name, resolution, origin):
    with open(path, 'w') as fh:
        fh.write('image: %s\n' % image_name)
        fh.write('mode: trinary\n')
        fh.write('resolution: %.6g\n' % resolution)
        fh.write('origin: [%.6f, %.6f, 0]\n' % (origin[0], origin[1]))
        fh.write('negate: 0\n')
        fh.write('occupied_thresh: 0.65\n')
        fh.write('free_thresh: 0.196\n')


def render_compare(path, old_grid, old_origin, new_grid, new_origin,
                   traj_xy, resolution):
    if cv2 is None:
        return False

    def render(grid, origin, label):
        h, w = grid.shape
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        rgb[grid == 205] = (35, 35, 35)
        rgb[grid == 254] = (245, 245, 245)
        rgb[grid == 0] = (0, 0, 0)
        ix = np.floor((traj_xy[:, 0] - origin[0]) / resolution).astype(int)
        iy = np.floor((traj_xy[:, 1] - origin[1]) / resolution).astype(int)
        for x, y in zip(ix, iy):
            yy = h - 1 - y
            if 1 <= x < w - 1 and 1 <= yy < h - 1:
                rgb[yy - 1:yy + 2, x - 1:x + 2] = (30, 30, 220)
        return rgb

    left = render(old_grid, old_origin, 'before')
    right = render(new_grid, new_origin, 'after')
    h = 520
    def fit(img):
        scale = h / float(img.shape[0])
        return cv2.resize(img, (int(img.shape[1] * scale), h),
                          interpolation=cv2.INTER_NEAREST)
    left, right = fit(left), fit(right)
    canvas = np.full((h + 30, left.shape[1] + right.shape[1] + 20, 3),
                     20, dtype=np.uint8)
    canvas[:h, :left.shape[1]] = left
    canvas[:h, left.shape[1] + 20:] = right
    cv2.putText(canvas, 'BEFORE slice', (8, h + 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1,
                cv2.LINE_AA)
    cv2.putText(canvas, 'AFTER raycast', (left.shape[1] + 28, h + 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1,
                cv2.LINE_AA)
    cv2.imwrite(path, canvas)
    return True


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('session', nargs='?',
                    default='/home/myself/nav2027_real/maps3d/'
                            'corridor_20261203_205222')
    ap.add_argument('--sensor-z', type=float, default=0.53)
    ap.add_argument('--sensor-roll', type=float, default=math.pi)
    ap.add_argument('--sensor-pitch', type=float, default=0.0)
    ap.add_argument('--sensor-yaw', type=float, default=-1.5019)
    ap.add_argument('--sensor-x', type=float, default=0.0)
    ap.add_argument('--sensor-y', type=float, default=0.0)
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--crop-radius', type=float, default=12.0)
    ap.add_argument('--z-min', type=float, default=-0.15)
    ap.add_argument('--z-max', type=float, default=2.60)
    ap.add_argument('--ground-check-radius', type=float, default=2.0)
    ap.add_argument('--corridor-radius', type=float, default=0.45)
    ap.add_argument('--self-filter-radius', type=float, default=0.35)
    ap.add_argument('--occ-z-min', type=float, default=0.18)
    ap.add_argument('--occ-z-max', type=float, default=1.20)
    ap.add_argument('--occ-min-count', type=int, default=2)
    ap.add_argument('--raycast', choices=('auto', 'on', 'off'),
                    default='auto')
    ap.add_argument('--scan-stride', type=int, default=4)
    ap.add_argument('--max-range', type=float, default=10.0)
    ap.add_argument('--free-logodds', type=float, default=-0.4)
    ap.add_argument('--hit-logodds', type=float, default=1.2)
    ap.add_argument('--logodds-min', type=float, default=-4.0)
    ap.add_argument('--logodds-max', type=float, default=6.0)
    ap.add_argument('--occ-thresh', type=float, default=0.8)
    ap.add_argument('--free-thresh', type=float, default=-0.4)
    ap.add_argument('--high-free-thresh', type=float, default=-1.2)
    ap.add_argument('--corridor-free-radius', type=float, default=0.35)
    ap.add_argument('--strong-wall-logodds', type=float, default=2.0)
    ap.add_argument('--free-closing', type=int, default=3,
                    help='odd kernel size for the free-mask closing')
    ap.add_argument('--hall-box', default='-14,-8,2,8',
                    help='x0,y0,x1,y1 world box used for clarity metrics')
    ap.add_argument('--backup-dir', default='backup_before_raycast')
    ap.add_argument('--no-render', action='store_true')
    args = ap.parse_args()

    session = os.path.abspath(args.session)
    pcd_in = os.path.join(session, 'map_3d.pcd')
    bag_dir = os.path.join(session, 'bag')
    pcd_out = os.path.join(session, 'map_3d_clean.pcd')
    pgm_out = os.path.join(session, 'map_2d_from_3d.pgm')
    yaml_out = os.path.join(session, 'map_2d_from_3d.yaml')
    stats_out = os.path.join(session, 'map_3d_clean_stats.json')
    compare_out = os.path.join(session, 'raycast_compare.png')
    backup_dir = os.path.join(session, args.backup_dir)

    # Preserve the pre-raycast map for a fair before/after comparison.
    os.makedirs(backup_dir, exist_ok=True)
    backed_up = []
    for name in ('map_3d_clean.pcd', 'map_2d_from_3d.pgm',
                 'map_2d_from_3d.yaml', 'map_3d_clean_stats.json'):
        src = os.path.join(session, name)
        dst = os.path.join(backup_dir, name)
        if os.path.isfile(src) and not os.path.isfile(dst):
            shutil.copy2(src, dst)
            backed_up.append(name)
    if backed_up:
        print('[0/6] backed up pre-raycast files: %s' % ', '.join(backed_up))

    print('[1/6] reading %s' % pcd_in)
    xyz, intensity, fields, _header = read_pcd(pcd_in)
    print('      points=%d fields=%s' % (len(xyz), fields))

    print('[2/6] reading trajectory and bag topics')
    traj_xyz, _traj_yaw, db_files = load_trajectory(bag_dir)
    traj_xy = traj_xyz[:, :2]
    print('      trajectory=%d samples, xy_bbox=%s' % (
        len(traj_xyz), np.round([traj_xy[:, 0].min(), traj_xy[:, 1].min(),
                                 traj_xy[:, 0].max(), traj_xy[:, 1].max()], 3)))

    z_map = xyz[:, 2] + args.sensor_z
    tree = cKDTree(traj_xy)
    dist2, _ = tree.query(xyz[:, :2], k=1,
                          distance_upper_bound=args.ground_check_radius)
    near = np.isfinite(dist2)
    near_z = z_map[near]
    ground_p05 = float(np.percentile(near_z, 5.0))
    ground_band = near_z[(near_z >= args.z_min) & (near_z <= 0.15)]
    ground_band_median = (float(np.median(ground_band))
                          if ground_band.size else float('nan'))
    print('      ground p05=%.4f m  ground-band median=%.4f m'
          % (ground_p05, ground_band_median))

    print('[3/6] cropping / self-return filter')
    dist12, _ = tree.query(xyz[:, :2], k=1,
                           distance_upper_bound=args.crop_radius)
    self_hits = dist12 <= args.self_filter_radius
    keep = (np.isfinite(dist12) & (z_map >= args.z_min)
            & (z_map <= args.z_max) & ~self_hits)
    cand_xyz = np.column_stack([xyz[keep, 0], xyz[keep, 1], z_map[keep]])
    cand_int = intensity[keep]
    print('      candidates=%d (removed %d self points)'
          % (len(cand_xyz), int(self_hits.sum())))

    # Bag topics
    scans, odom, aft, db_files = load_bag(bag_dir) if db_files else ([], [], [], [])
    sensor = {'roll': args.sensor_roll, 'pitch': args.sensor_pitch,
              'yaw': args.sensor_yaw, 'x': args.sensor_x,
              'y': args.sensor_y, 'z': args.sensor_z}
    consistency = {}
    if odom and aft:
        ots = np.array([ts for ts, _ in odom], dtype=np.int64)
        atts = np.array([ts for ts, _ in aft], dtype=np.int64)
        da = []
        for ts, o in odom:
            dt, i = nearest_index(atts, ts)
            if dt is None or dt > 50_000_000:
                continue
            bx, by, byaw = bridge_pose(aft[i][1], sensor['roll'],
                                       sensor['pitch'], sensor['yaw'],
                                       sensor['x'], sensor['y'], sensor['z'])
            da.append([o['x'] - bx, o['y'] - by,
                       math.atan2(math.sin(o['yaw'] - byaw),
                                  math.cos(o['yaw'] - byaw))])
        if da:
            da = np.array(da)
            dxy = np.hypot(da[:, 0], da[:, 1])
            consistency = {
                'pairs': int(len(da)),
                'median_xy_m': float(np.median(dxy)),
                'p95_xy_m': float(np.percentile(dxy, 95)),
                'max_xy_m': float(np.max(dxy)),
                'median_yaw_deg': float(np.degrees(np.median(np.abs(da[:, 2])))),
            }
            print('      /odometry vs bridge: median=%.4f m p95=%.4f m '
                  'max=%.4f m (yaw median %.3f deg)'
                  % (consistency['median_xy_m'], consistency['p95_xy_m'],
                     consistency['max_xy_m'], consistency['median_yaw_deg']))

    use_raycast = (args.raycast == 'on')
    if args.raycast == 'auto':
        use_raycast = bool(scans and (odom or aft) and cv2 is not None)
    if args.raycast == 'off':
        use_raycast = False

    if use_raycast:
        print('[4/6] raycast Log-Odds map (stride=%d, scans=%d)'
              % (args.scan_stride, len(scans)))
        poses, pose_ts, pose_source = _pose_list(odom, aft, sensor)
        print('      pose source=%s (%d poses)' % (pose_source, len(poses)))
        t0 = time.time()
        grid, origin, width, height, log_odds, used = raycast_map(
            scans, poses, pose_ts, traj_xy, cand_xyz[:, :2],
            args.resolution, args.scan_stride, args.free_logodds,
            args.hit_logodds, args.logodds_min, args.logodds_max,
            args.occ_thresh, args.free_thresh,
            args.corridor_radius, args.strong_wall_logodds, args.max_range,
            args.free_closing)
        raycast_elapsed = time.time() - t0
        print('      raycast: %d scans in %.2fs -> %dx%d'
              % (used, raycast_elapsed, width, height))

        # Clean floating / dynamic 3D points that rays proved free.
        gx = np.floor((cand_xyz[:, 0] - origin[0]) / args.resolution).astype(np.int64)
        gy = np.floor((cand_xyz[:, 1] - origin[1]) / args.resolution).astype(np.int64)
        inside = (gx >= 0) & (gx < width) & (gy >= 0) & (gy < height)
        high_free = np.zeros((height, width), dtype=bool)
        high_free[log_odds <= args.high_free_thresh] = True
        dynamic = np.zeros(len(cand_xyz), dtype=bool)
        dynamic[inside] = (high_free[gy[inside], gx[inside]]
                           & (cand_xyz[inside, 2] >= 0.15)
                           & (cand_xyz[inside, 2] <= 2.00))
        clean_xyz = cand_xyz[~dynamic]
        clean_int = cand_int[~dynamic]
        print('      dynamic 3D points removed: %d' % int(dynamic.sum()))
        mode = 'raycast'
    else:
        print('[4/6] bag/scan unavailable -> fallback 3D slice projection')
        grid, origin, width, height, log_odds = build_2d_from_slice(
            cand_xyz[:, :2], cand_xyz[:, 2], traj_xy, args.resolution,
            args.corridor_radius, args.occ_z_min, args.occ_z_max,
            args.occ_min_count, args.z_min, 0.15)
        clean_xyz = cand_xyz
        clean_int = cand_int
        dynamic = np.zeros(0, dtype=bool)
        used = 0
        raycast_elapsed = 0.0
        mode = 'slice'

    print('[5/6] writing outputs')
    write_pcd(pcd_out, clean_xyz, clean_int)
    write_pgm(pgm_out, grid)
    write_yaml(yaml_out, os.path.basename(pgm_out), args.resolution, origin)

    isolated = _isolated_count(grid)
    hall_box = tuple(float(v) for v in args.hall_box.split(','))
    hall = _world_box_counts(grid, origin, args.resolution, hall_box)
    counts = {
        'occupied': int(np.count_nonzero(grid == 0)),
        'free': int(np.count_nonzero(grid == 254)),
        'unknown': int(np.count_nonzero(grid == 205)),
        'isolated_occupied': isolated,
    }

    # Before/after comparison against the backup (if present).
    old_grid = None
    old_origin = None
    old_stats = {}
    backup_pgm = os.path.join(backup_dir, 'map_2d_from_3d.pgm')
    backup_yaml = os.path.join(backup_dir, 'map_2d_from_3d.yaml')
    if os.path.isfile(backup_pgm) and os.path.isfile(backup_yaml):
        try:
            import yaml as _yaml
            meta = _yaml.safe_load(open(backup_yaml))
            old_grid = read_pgm(backup_pgm)
            old_origin = (float(meta['origin'][0]), float(meta['origin'][1]))
            old_stats = {
                'occupied': int(np.count_nonzero(old_grid == 0)),
                'free': int(np.count_nonzero(old_grid == 254)),
                'unknown': int(np.count_nonzero(old_grid == 205)),
                'isolated_occupied': _isolated_count(old_grid),
                'hall': _world_box_counts(old_grid, old_origin,
                                          float(meta['resolution']),
                                          hall_box),
            }
        except Exception as exc:
            print('      WARN: could not load backup map: %s' % exc)

    old_pcd = os.path.join(backup_dir, 'map_3d_clean.pcd')
    old_points = None
    if os.path.isfile(old_pcd):
        try:
            old_points = len(read_pcd(old_pcd)[0])
        except Exception:
            pass

    stats = {
        'session': session,
        'mode': mode,
        'sensor_z': args.sensor_z,
        'source_points': int(len(xyz)),
        'clean_points': int(len(clean_xyz)),
        'old_clean_points': old_points,
        'dynamic_removed': int(dynamic.sum()),
        'self_filter_radius_m': args.self_filter_radius,
        'removed_self_points': int(self_hits.sum()),
        'clean_bbox_min': [float(v) for v in clean_xyz.min(axis=0)],
        'clean_bbox_max': [float(v) for v in clean_xyz.max(axis=0)],
        'trajectory_messages': int(len(traj_xyz)),
        'ground_p05_z_m': ground_p05,
        'ground_band_median_z_m': ground_band_median,
        'revisit_ground_z_spread_median_m':
            _revisit_ground_spread(clean_xyz),
        'odometry_bridge_consistency': consistency,
        'raycast': {
            'scans_used': int(used),
            'elapsed_s': raycast_elapsed,
            'scan_stride': args.scan_stride,
            'free_logodds': args.free_logodds,
            'hit_logodds': args.hit_logodds,
            'logodds_min': args.logodds_min,
            'logodds_max': args.logodds_max,
            'occ_thresh': args.occ_thresh,
            'free_thresh': args.free_thresh,
            'high_free_thresh': args.high_free_thresh,
        } if mode == 'raycast' else None,
        'resolution': args.resolution,
        'grid_width': width,
        'grid_height': height,
        'grid_origin': [float(origin[0]), float(origin[1])],
        'grid_counts': counts,
        'hall_box': list(hall_box),
        'hall': hall,
        'before': old_stats,
        'outputs': [os.path.basename(pcd_out), os.path.basename(pgm_out),
                    os.path.basename(yaml_out)],
    }
    with open(stats_out, 'w') as fh:
        json.dump(stats, fh, indent=2)
        fh.write('\n')

    if old_grid is not None and not args.no_render and cv2 is not None:
        try:
            render_compare(compare_out, old_grid, old_origin, grid, origin,
                           traj_xy, args.resolution)
            stats['outputs'].append(os.path.basename(compare_out))
            with open(stats_out, 'w') as fh:
                json.dump(stats, fh, indent=2)
                fh.write('\n')
        except Exception as exc:
            print('      WARN: comparison render failed: %s' % exc)

    print('[6/6] summary')
    print('      mode=%s  source points %d -> %d  dynamic_removed=%d'
          % (mode, len(xyz), len(clean_xyz), int(dynamic.sum())))
    print('      grid %dx%d origin=(%.3f, %.3f) res=%.3f'
          % (width, height, origin[0], origin[1], args.resolution))
    print('      occupied=%d free=%d unknown=%d isolated=%d'
          % (counts['occupied'], counts['free'], counts['unknown'], isolated))
    if old_stats:
        print('      before: occupied=%d free=%d isolated=%d'
              % (old_stats['occupied'], old_stats['free'],
                 old_stats['isolated_occupied']))
    print('      hall occ=%.3f free=%.3f largest_free=%.3f'
          % (hall['occ_ratio'], hall['free_ratio'],
             hall['largest_free_frac']))
    if old_stats.get('hall'):
        oh = old_stats['hall']
        print('      hall before: occ=%.3f free=%.3f largest_free=%.3f'
              % (oh['occ_ratio'], oh['free_ratio'],
                 oh['largest_free_frac']))
    print('done: %s' % stats_out)


def load_trajectory(bag_dir):
    """Read /aft_mapped_to_init (camera_init/odom numeric XY)."""
    db_files = sorted(glob.glob(os.path.join(bag_dir, '*.db3')))
    rows = []
    for db in db_files:
        if os.path.getsize(db) == 0:
            print('      WARN: skipping empty bag file %s' % os.path.basename(db))
            continue
        con = sqlite3.connect('file:%s?mode=ro' % db, uri=True)
        try:
            try:
                cur = con.execute(
                    'select id from topics where name=?', ('/aft_mapped_to_init',))
            except sqlite3.OperationalError as exc:
                print('      WARN: skipping unreadable bag file %s (%s)' % (os.path.basename(db), exc))
                continue
            found = cur.fetchone()
            if not found:
                continue
            for (blob,) in con.execute(
                    'select data from messages where topic_id=? order by timestamp',
                    (found[0],)):
                try:
                    m = decode_odom(blob)
                except (ValueError, struct.error) as exc:
                    print('      WARN: decode trajectory odometry failed: %s' % exc)
                    continue
                rows.append((m['x'], m['y'], m['z'], m['yaw']))
        finally:
            con.close()
    if not rows:
        raise RuntimeError('no /aft_mapped_to_init messages found')
    traj = np.asarray(rows, dtype=np.float64)
    finite = np.isfinite(traj).all(axis=1)
    sane = np.all(np.abs(traj[:, :3]) < 1e4, axis=1)
    keep = finite & sane
    if not keep.all():
        print('      dropped %d invalid trajectory samples' % int((~keep).sum()))
        traj = traj[keep]
    if not len(traj):
        raise RuntimeError('no usable trajectory samples')
    return traj[:, :3], traj[:, 3], db_files


if __name__ == '__main__':
    main()
