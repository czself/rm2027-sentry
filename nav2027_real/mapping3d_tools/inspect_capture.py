#!/usr/bin/env python3
"""Offline integrity and trajectory checks; never opens a running bag."""
import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import sys
import time

import numpy as np
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

session = Path(sys.argv[1]).resolve()
manifest = json.loads((session / 'processes.json').read_text())
for name in ('bag', 'cloud', 'mapping'):
    cmd = Path('/proc') / str(manifest.get(name)) / 'cmdline'
    if cmd.exists() and cmd.read_bytes():
        raise SystemExit(f'Refusing offline inspection: {name} still running')

result = {'session': str(session), 'checked_unix': time.time(),
          'user_report': {'end_at_start': False, 'same_floor_flat': True},
          'integrity': {}, 'topics': {}, 'limitations': []}
counts = collections.Counter()
topic_times = {}
poses = []
for db in sorted((session / 'bag').glob('*.db3')):
    con = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
    check = [row[0] for row in con.execute('PRAGMA quick_check')]
    result['integrity'][db.name] = check
    if check != ['ok']:
        raise RuntimeError(f'{db.name}: {check}')
    for name, count, first, last in con.execute(
            'SELECT t.name,count(m.id),min(m.timestamp),max(m.timestamp) '
            'FROM topics t LEFT JOIN messages m ON m.topic_id=t.id GROUP BY t.id'):
        counts[name] += count
        if first is not None:
            before = topic_times.get(name, (first, last))
            topic_times[name] = (min(before[0], first), max(before[1], last))
    cursor = con.execute('SELECT m.timestamp,m.data FROM messages m JOIN topics t '
                         'ON m.topic_id=t.id WHERE t.name=? ORDER BY m.timestamp',
                         ('/aft_mapped_to_init',))
    for receipt, payload in cursor:
        msg = deserialize_message(payload, Odometry)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        rzz = 1-2*(q.x*q.x+q.y*q.y)
        tilt = math.degrees(math.acos(min(1.0, abs(rzz))))
        poses.append((stamp,p.x,p.y,p.z,yaw,tilt))
    con.close()
    print('checked', db.name, flush=True)

metadata = yaml.safe_load((session / 'bag' / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
expected = {item['topic_metadata']['name']: item['message_count']
            for item in metadata['topics_with_message_count']}
result['metadata_counts_match'] = dict(counts) == expected
if not result['metadata_counts_match']:
    raise RuntimeError('Database counts differ from bag metadata')
result['bag_bytes'] = sum(p.stat().st_size for p in (session/'bag').glob('*.db3'))
result['message_count'] = sum(counts.values())
for name, count in counts.items():
    info = {'count': count}
    if name in topic_times:
        start, end = topic_times[name]
        duration = (end-start)*1e-9
        info.update(duration_s=duration, mean_rate_hz=(count-1)/duration if duration else 0)
    result['topics'][name] = info

points_path = session / 'map_3d.pcd'
blob = points_path.read_bytes()
header, binary = blob.split(b'DATA binary\n',1)
point_count = int(next(row.split()[1] for row in header.decode().splitlines()
                       if row.startswith('POINTS ')))
if len(binary) != point_count*16:
    raise RuntimeError('PCD size mismatch')
points = np.frombuffer(binary,dtype='<f4').reshape(-1,4)
if not np.isfinite(points).all():
    raise RuntimeError('Non-finite PCD coordinates')
chunk_points = 0
chunk_count = 0
for chunk in sorted((session/'chunks').glob('*.pcd')):
    with chunk.open('rb') as stream:
        declared = None
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError(f'No PCD payload in {chunk}')
            if line.startswith(b'POINTS '): declared = int(line.split()[1])
            if line == b'DATA binary\n': break
        size = stream.tell()
    if chunk.stat().st_size-size != declared*16:
        raise RuntimeError(f'Chunk size mismatch: {chunk}')
    chunk_points += declared
    chunk_count += 1
status = json.loads((session/'capture_status.json').read_text())
assert chunk_count == status['chunks']
assert chunk_points == status['raw_world_points']
assert point_count == status['map_points']
result['pcd'] = {'points':point_count,'finite':True,'chunk_count':chunk_count,
                 'raw_chunk_points':chunk_points,'chunk_counts_match':True,
                 'bbox_min':points[:,:3].min(axis=0).tolist(),
                 'bbox_max':points[:,:3].max(axis=0).tolist(),
                 'frame':'camera_init','voxel_m':status['voxel_m']}

poses = np.asarray(poses,dtype=np.float64)
order = np.argsort(poses[:,0],kind='stable')
poses = poses[order]
with (session/'trajectory_lio.csv').open('w') as stream:
    writer=csv.writer(stream);writer.writerow(('stamp','x','y','z','yaw_rad','tilt_deg'))
    writer.writerows(poses)
delta = np.diff(poses[:,:4],axis=0)
dt = delta[:,0]
dist = np.linalg.norm(delta[:,1:4],axis=1)
speed = dist[dt>0]/dt[dt>0]
result['trajectory'] = {
    'samples':len(poses),'duration_s':float(poses[-1,0]-poses[0,0]),
    'path_length_3d_m':float(dist.sum()),
    'path_length_xy_m':float(np.linalg.norm(delta[:,1:3],axis=1).sum()),
    'start_xyz':poses[0,1:4].tolist(),'end_xyz':poses[-1,1:4].tolist(),
    'z_min_m':float(poses[:,3].min()),'z_max_m':float(poses[:,3].max()),
    'z_span_m':float(np.ptp(poses[:,3])),
    'z_end_minus_start_m':float(poses[-1,3]-poses[0,3]),
    'max_sample_displacement_m':float(dist.max()),
    'speed_p95_m_s':float(np.percentile(speed,95)),
    'speed_max_m_s':float(speed.max()),'tilt_p95_deg':float(np.percentile(poses[:,5],95)),
    'tilt_max_deg':float(poses[:,5].max()),'max_lio_stamp_gap_s':float(dt.max())}
result['limitations'] += ['End location differs from start: no endpoint loop-closure error inferred.',
                          'Map is accumulated LIO output; no 3D loop closure or independent ground truth.',
                          'PCD camera_init and 2D map are separate frames; do not assume identical map origins.']
result['data_integrity'] = 'PASS'
if result['trajectory']['z_span_m'] > 0.30:
    result['localization_prior_acceptance'] = 'PARTIAL'
    result['limitations'].append('Reported flat floor but LIO vertical span exceeds 0.30 m; review vertical drift and map warp before navigation acceptance.')
else:
    result['localization_prior_acceptance'] = 'NOT_TESTED'
manifest_lines = []
for name in ('map_3d.pcd','map_2d.yaml','map_2d.pgm','trajectory_lio.csv',
             'bag/metadata.yaml','session.json','capture_status.json'):
    p = session/name
    digest=hashlib.sha256(p.read_bytes()).hexdigest()
    manifest_lines.append(f'{digest}  {name}')
(session/'SHA256SUMS_core').write_text('\n'.join(manifest_lines)+'\n')
(session/'inspection.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2),flush=True)
