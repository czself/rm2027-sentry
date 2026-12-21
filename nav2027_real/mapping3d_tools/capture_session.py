"""Identify just the capture's process groups, including after a reboot."""
import json
import os
from pathlib import Path
import signal
import time

import yaml


PRIMARY = ('bag', 'cloud', 'mapping')
GROUPS = PRIMARY + ('desktop', 'view_frame', 'coverage')


def active_session(root):
    directory = (root / 'maps3d').resolve()
    session = Path((directory / 'active_session').read_text().strip()).resolve()
    if session.parent != directory or not session.is_dir():
        raise RuntimeError('invalid maps3d/active_session')
    return session, json.loads((session / 'processes.json').read_text())


def belongs_to_capture(session, name, pid):
    # start_capture starts a new session per child and gives it a unique
    # stdout log. Check the actual open inode, not a recycled numeric PID.
    if name not in GROUPS or type(pid) is not int or pid <= 1:
        return False
    proc = Path('/proc') / str(pid)
    try:
        return (os.getpgid(pid) == pid and os.getsid(pid) == pid and
                (proc / 'fd/1').samefile(session / (name + '.log')))
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return False


def running_groups(session, processes):
    return {name: processes[name] for name in GROUPS
            if belongs_to_capture(session, name, processes.get(name))}


def stop_groups(session, processes, timeout=30.0):
    for name, pid in running_groups(session, processes).items():
        try:
            if belongs_to_capture(session, name, pid):
                os.killpg(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + timeout
    while True:
        active = running_groups(session, processes)
        if not active:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(f'capture still running, refusing to read partial data: {active}')
        time.sleep(0.2)


def validate_bag(session):
    bag = session / 'bag'
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())
    info = (metadata or {}).get('rosbag2_bagfile_information') or {}
    counts = {item['topic_metadata']['name']: item['message_count']
              for item in info.get('topics_with_message_count', [])}
    for topic in ('/scan', '/aft_mapped_to_init'):
        if counts.get(topic, 0) <= 0:
            raise RuntimeError(f'missing mapping data for {topic}')
    files = info.get('relative_file_paths') or []
    if not files or any(Path(f).name != f or not (bag / f).is_file() or
                        not (bag / f).stat().st_size for f in files):
        raise RuntimeError('missing or empty bag segment')
    raw_map = session / 'map_3d.pcd'
    if not raw_map.is_file() or not raw_map.stat().st_size:
        raise RuntimeError('missing or empty map_3d.pcd')


def read_results(session):
    for filename in ('map_3d_clean.pcd', 'map_2d_from_3d.pgm', 'map_2d_from_3d.yaml'):
        path = session / filename
        if not path.is_file() or not path.stat().st_size:
            raise RuntimeError(f'missing map output: {filename}')
    stats = json.loads((session / 'map_3d_clean_stats.json').read_text())
    if (stats.get('mode') != 'raycast' or stats.get('clean_points', 0) <= 0 or
            (stats.get('raycast') or {}).get('scans_used', 0) <= 0 or
            Path(stats.get('session', '')).resolve() != session.resolve()):
        raise RuntimeError('invalid map results for current capture')
    return stats
