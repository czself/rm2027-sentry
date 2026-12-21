#!/usr/bin/env python3
import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import yaml

from capture_session import PRIMARY, active_session, running_groups, stop_groups

tools = Path(__file__).resolve().parent
root = tools.parent
active = root / 'maps3d' / 'active_session'
if active.exists():
    previous, manifest = active_session(root)
    running = running_groups(previous, manifest)
    if any(name in running for name in PRIMARY):
        sys.exit(f'Capture is still running: {running}')
session = root / 'maps3d' / datetime.datetime.now().strftime('corridor_%Y%m%d_%H%M%S')
session.mkdir(parents=True, exist_ok=False)
(session / 'config').mkdir()
for name in ('point_lio_mid360_real.yaml', 'real_mapping.launch.py',
             'odom_base_bridge.py', 'slam_corridor_real.yaml'):
    shutil.copy2(root / 'perception' / name, session / 'config' / name)
lio_cfg = session / 'config' / 'point_lio_mid360_real.yaml'
lio = yaml.safe_load(lio_cfg.read_text())
lio['/**']['ros__parameters']['odometry']['publish_odometry_without_downsample'] = False
lio_cfg.write_text(yaml.safe_dump(lio, sort_keys=False))
qos = {name: {'reliability': 'best_effort', 'history': 'keep_last', 'depth': 200}
       for name in ('/livox/lidar', '/livox/imu', '/cloud_registered', '/aft_mapped_to_init',
                    '/odometry', '/scan')}
qos['/tf_static'] = {'reliability': 'reliable', 'durability': 'transient_local',
                     'history': 'keep_last', 'depth': 100}
(session / 'record_qos.yaml').write_text(yaml.safe_dump(qos))
rviz = yaml.safe_load((root / 'rviz' / 'corridor_nav.rviz').read_text())
vm = rviz['Visualization Manager']
grid = vm['Displays'][0]
cloud = dict(vm['Displays'][1])
cloud.update({'Name': '3D voxel map', 'Color Transformer': 'AxisColor',
              'Axis': 'Z', 'Style': 'Points', 'Size (Pixels)': 3,
              'Size (m)': 0.04, 'Use rainbow': True,
              'Autocompute Value Bounds': True,
              'Topic': {'Depth': 1, 'Durability Policy': 'Transient Local',
                        'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable',
                        'Value': '/mapping3d/map'}})
scan = dict(cloud)
scan.update({'Name': 'Live 3D scan', 'Color Transformer': 'FlatColor',
             'Color': '255; 240; 240', 'Decay Time': 0.2,
             'Topic': {'Depth': 2, 'Durability Policy': 'Volatile',
                       'History Policy': 'Keep Last', 'Reliability Policy': 'Best Effort',
                       'Value': '/cloud_registered'}})
vm['Displays'] = [grid, cloud, scan]
vm['Global Options']['Fixed Frame'] = 'camera_init'
vm['Global Options']['Frame Rate'] = 15
vm['Tools'] = [t for t in vm['Tools'] if t['Class'] in
               ('rviz_default_plugins/Interact', 'rviz_default_plugins/MoveCamera')]
vm['Views']['Current'] = {'Class': 'rviz_default_plugins/Orbit', 'Distance': 15.0,
                          'Pitch': 0.65, 'Yaw': 0.7, 'Name': '3D mapping',
                          'Target Frame': 'camera_init', 'Focal Point': {'X': 0, 'Y': 0, 'Z': 0}}
rviz['Window Geometry']['Hide Left Dock'] = False
(session / 'mapping3d.rviz').write_text(yaml.safe_dump(rviz, sort_keys=False))
metadata = {'started': datetime.datetime.now().astimezone().isoformat(),
            'sensor_roll': 3.141592653589793, 'sensor_yaw': -1.5019, 'sensor_z': 0.53,
            'pcd_frame': 'camera_init', 'lio_imu_origin': True,
            'map_voxel_m_initial': 0.05, 'map_voxel_m_target': 0.05,
            'self_filter_radius_m': 0.40,
            'map_kind': 'LIO accumulated map, no 3D loop closure',
            'session': str(session), 'nav2_started': False}
(session / 'session.json').write_text(json.dumps(metadata, indent=2))
processes = {}
def start(name, command):
    log = open(session / (name + '.log'), 'ab', buffering=0)
    proc = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True)
    log.close()
    processes[name] = proc.pid
    tmp = session / 'processes.json.tmp'
    tmp.write_text(json.dumps(processes, indent=2))
    tmp.replace(session / 'processes.json')
    if len(processes) == 1:
        pointer = session / 'active_session.tmp'
        pointer.write_text(str(session) + '\n')
        pointer.replace(active)
    return proc

bag = start('bag', ['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(session / 'bag'),
                    '--max-bag-size', '1073741824', '--max-cache-size', '67108864',
                    '--qos-profile-overrides-path', str(session / 'record_qos.yaml'),
                    '/livox/lidar', '/livox/imu', '/cloud_registered',
                    '/aft_mapped_to_init', '/odometry', '/scan', '/map', '/tf', '/tf_static',
                    '/nav_active'])
cloud = start('cloud', ['python3', str(tools / 'cloud_capture.py'), '--output', str(session),
                        '--voxel', '0.05', '--self-radius', '0.40',
                        '--max-map-points', '4000000'])
time.sleep(2)
mapping = start('mapping', [str(root / 'run_real_nav.sh'), 'mapping',
                             'sensor_z:=0.53', 'sensor_yaw:=-1.5019',
                             'point_lio_cfg:=' + str(lio_cfg)])
start('view_frame', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                     '--frame-id', 'camera_init', '--child-frame-id', 'mapping3d_origin'])
start('desktop', ['python3', str(tools / 'wait_desktop.py'), str(session)])
time.sleep(2)
for name, proc in (('bag', bag), ('cloud', cloud), ('mapping', mapping)):
    if proc.poll() is not None:
        stop_groups(session, processes)
        sys.exit(f'{name} exited {proc.returncode}; inspect {session}/{name}.log')
print(session)
print(json.dumps(processes))
