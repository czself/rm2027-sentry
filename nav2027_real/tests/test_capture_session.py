"""Capture cleanup uses isolated subprocesses and a temporary maps3d directory."""
import json
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import unittest

import yaml

TOOLS = Path(__file__).resolve().parents[1] / 'mapping3d_tools'
sys.path.insert(0, str(TOOLS))
from capture_session import (active_session, belongs_to_capture, read_results,
                             stop_groups, validate_bag)


class CaptureSessionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.session = self.root / 'maps3d' / 'capture'
        self.session.mkdir(parents=True)
        self.pointer = self.session.parent / 'active_session'
        self.pointer.write_text(str(self.session))
        (self.session / 'processes.json').write_text('{}')

    def child(self, filename):
        with (self.session / filename).open('w') as out:
            proc = subprocess.Popen(['sleep', '60'], start_new_session=True, stdout=out)
        self.addCleanup(proc.wait, timeout=2)
        self.addCleanup(proc.terminate)
        return proc

    def test_reused_pid_is_left_alone(self):
        proc = self.child('someone_else.log')
        (self.session / 'bag.log').touch()
        self.assertFalse(belongs_to_capture(self.session, 'bag', proc.pid))
        stop_groups(self.session, {'bag': proc.pid})
        self.assertIsNone(proc.poll())

    def test_only_own_group_is_stopped(self):
        proc = self.child('cloud.log')
        self.assertTrue(belongs_to_capture(self.session, 'cloud', proc.pid))
        stop_groups(self.session, {'cloud': proc.pid}, timeout=2)
        self.assertEqual(proc.wait(timeout=2), -signal.SIGINT)

    def test_outside_directory_is_rejected(self):
        self.pointer.write_text(str(self.root))
        with self.assertRaises(RuntimeError):
            active_session(self.root)

    def test_old_session_cannot_overwrite_existing_map(self):
        tools = self.root / 'mapping3d_tools'
        tools.mkdir()
        for file in ('stop_capture.py', 'capture_session.py'):
            shutil.copyfile(TOOLS / file, tools / file)
        pgm = self.session / 'map_2d_from_3d.pgm'
        pgm.write_bytes(b'manually edited')
        result = subprocess.run([sys.executable, str(tools / 'stop_capture.py')],
                                text=True, capture_output=True, timeout=5)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('No running capture', result.stderr)
        self.assertEqual(pgm.read_bytes(), b'manually edited')
        self.assertFalse((self.session / 'save_2d.log').exists())
        self.assertNotIn('quality report', result.stdout)

    def test_missing_scan_or_partial_bag_rejected(self):
        bag = self.session / 'bag'
        bag.mkdir()
        (self.session / 'map_3d.pcd').write_bytes(b'PCD')
        topics = []
        info = {'rosbag2_bagfile_information': {
            'relative_file_paths': ['bag_0.db3'], 'topics_with_message_count': topics}}
        meta = bag / 'metadata.yaml'
        for topic in ('/aft_mapped_to_init', '/scan'):
            topics.append({'topic_metadata': {'name': topic}, 'message_count': 2})
            meta.write_text(yaml.safe_dump(info))
            with self.assertRaises(RuntimeError):
                validate_bag(self.session)
        (bag / 'bag_0.db3').write_bytes(b'recorded')
        validate_bag(self.session)

    def test_stats_from_another_map_or_no_scan_are_rejected(self):
        for name in ('map_3d_clean.pcd', 'map_2d_from_3d.pgm', 'map_2d_from_3d.yaml'):
            (self.session / name).write_bytes(b'output')
        path = self.session / 'map_3d_clean_stats.json'
        stats = dict(session=str(self.session), mode='raycast', clean_points=30,
                     raycast=dict(scans_used=1))
        path.write_text(json.dumps(stats))
        self.assertEqual(read_results(self.session), stats)
        for change in (dict(session=str(self.root)), dict(raycast=dict(scans_used=0))):
            path.write_text(json.dumps({**stats, **change}))
            with self.assertRaises(RuntimeError):
                read_results(self.session)


if __name__ == '__main__':
    unittest.main()
