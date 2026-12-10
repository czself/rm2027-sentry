#!/usr/bin/env python3
"""Save the paired 2D map and gracefully finish this capture's processes."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

root = Path(__file__).resolve().parent.parent
session = Path((root / 'maps3d' / 'active_session').read_text().strip())
processes = json.loads((session / 'processes.json').read_text())
try:
    with (session / 'save_2d.log').open('ab') as log:
        result = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f',
                                 str(session / 'map_2d'), '--ros-args', '-p', 'save_map_timeout:=10.0'],
                                stdout=log, stderr=subprocess.STDOUT, timeout=30)
        print('2D save exit:', result.returncode)
except subprocess.TimeoutExpired:
    print('2D map save timed out; still finalizing 3D data')
for name in ('bag', 'cloud', 'mapping', 'desktop', 'view_frame', 'coverage'):
    pid = processes.get(name)
    if not pid:
        continue
    try:
        os.killpg(pid, signal.SIGINT)
    except ProcessLookupError:
        pass
time.sleep(4)
meta_file = session / 'bag' / 'metadata.yaml'
if (not meta_file.exists()) or meta_file.stat().st_size == 0:
    pid = processes.get('bag')
    proc = Path('/proc') / str(pid) / 'stat'
    running = proc.exists() and proc.read_text().split(') ', 1)[1].split()[0] != 'Z'
    if not running:
        with (session / 'bag_reindex.log').open('ab') as log:
            subprocess.run(['ros2', 'bag', 'reindex', '-s', 'sqlite3', str(session / 'bag')],
                           stdout=log, stderr=subprocess.STDOUT, timeout=60)
print(session)

# Turn the raw capture into ready-to-use 3D/2D maps and print a quality report.
prepare = root / 'tools' / 'prepare_3d_map.py'
prepare_ok = False
if prepare.exists():
    print('[prepare] generating map_3d_clean.pcd + raycast map_2d_from_3d ...')
    try:
        prep_env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
        prep_env['PYTHONNOUSERSITE'] = '1'
        candidates = list(dict.fromkeys((sys.executable, '/usr/bin/python3')))
        prep_python = None
        for candidate in candidates:
            probe = subprocess.run(
                [candidate, '-c', 'import numpy, scipy, cv2; '
                 'print("numpy=%s scipy=%s cv2=%s" % '
                 '(numpy.__version__, scipy.__version__, cv2.__version__))'],
                env=prep_env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=15)
            if probe.returncode == 0:
                prep_python = candidate
                print('[prepare] compatible interpreter: %s (%s)'
                      % (candidate, probe.stdout.strip()))
                break
            print('[prepare] interpreter rejected: %s (%s)'
                  % (candidate, probe.stdout.strip().splitlines()[-1:]
                     or ['exit %d' % probe.returncode]))
        if prep_python is None:
            raise RuntimeError('no Python with compatible NumPy/SciPy/OpenCV is available')
        with (session / 'prepare_3d_map.log').open('ab') as log:
            result = subprocess.run(
                [prep_python, str(prepare), str(session), '--raycast', 'on'],
                env=prep_env, stdout=log, stderr=subprocess.STDOUT, timeout=600)
        print('[prepare] exit:', result.returncode,
              '(log: %s)' % (session / 'prepare_3d_map.log'))
        prepare_ok = result.returncode == 0
    except subprocess.TimeoutExpired:
        print('[prepare] timeout after 600s (log: %s)'
              % (session / 'prepare_3d_map.log'))
else:
    print('[prepare] MISSING:', prepare)

stats_path = session / 'map_3d_clean_stats.json'
if stats_path.exists():
    try:
        st = json.loads(stats_path.read_text())
        gc = st.get('grid_counts', {})
        bmin, bmax = st.get('clean_bbox_min'), st.get('clean_bbox_max')
        zrange = (bmax[2] - bmin[2]) if bmin and bmax else float('nan')
        hall = st.get('hall', {})
        ray = st.get('raycast') or {}
        print('===== 3D map quality report =====')
        print('mode                :', st.get('mode'))
        print('points              : source %s -> clean %s'
              % (st.get('source_points'), st.get('clean_points')))
        print('removed             : self %s, dynamic %s'
              % (st.get('removed_self_points'), st.get('dynamic_removed')))
        if bmin and bmax:
            print('clean bbox          : min %s max %s'
                  % ([round(v, 3) for v in bmin], [round(v, 3) for v in bmax]))
            print('Z range             : %.3f m' % zrange)
        print('ground p05 / median : %.3f / %.3f m'
              % (st.get('ground_p05_z_m', float('nan')),
                 st.get('ground_band_median_z_m', float('nan'))))
        print('revisit z spread    : %.3f m (median, ground cells)'
              % st.get('revisit_ground_z_spread_median_m', float('nan')))
        print('2D grid             : %sx%s @ %.3f m'
              % (st.get('grid_width'), st.get('grid_height'),
                 st.get('resolution', float('nan'))))
        print('grid states         : occupied %s free %s unknown %s isolated %s'
              % (gc.get('occupied'), gc.get('free'), gc.get('unknown'),
                 gc.get('isolated_occupied')))
        if hall:
            print('hall clarity        : occ %.1f%% free %.1f%% largest_free %.1f%%'
                  % (100.0 * hall.get('occ_ratio', 0.0),
                     100.0 * hall.get('free_ratio', 0.0),
                     100.0 * hall.get('largest_free_frac', 0.0)))
        if ray:
            print('raycast             : %s scans, %.2f s, stride %s'
                  % (ray.get('scans_used'), ray.get('elapsed_s', 0.0),
                     ray.get('scan_stride')))
        print('=================================')
    except Exception as exc:
        print('[report] failed to read %s: %s' % (stats_path, exc))
elif prepare_ok:
    print('[report] WARN: %s missing' % stats_path)

for name in ('capture_status.json', 'map_3d.pcd', 'map_3d_clean.pcd',
             'map_2d_from_3d.pgm', 'map_2d_from_3d.yaml',
             'map_2d.yaml', 'bag/metadata.yaml'):
    path = session / name
    print(name, path.stat().st_size if path.exists() else 'MISSING')
