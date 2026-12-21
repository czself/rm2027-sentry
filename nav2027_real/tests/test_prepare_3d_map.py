"""Offline CDR/bag timing regressions; no ROS nodes or map files are changed."""

import contextlib
import importlib.util
import io
from pathlib import Path
import sqlite3
import struct
import tempfile
import unittest
from unittest import mock

import numpy as np


SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'prepare_3d_map.py'
SPEC = importlib.util.spec_from_file_location('prepare_3d_map', SCRIPT)
prepare = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(prepare)


def cdr_string(payload, value):
    value = value.encode() + b'\0'
    payload.extend(struct.pack('<I', len(value)) + value)
    payload.extend(b'\0' * (-len(payload) % 4))


def odometry(sec, nanosec=0, x=0.0):
    payload = bytearray(struct.pack('<iI', sec, nanosec))
    cdr_string(payload, 'odom')
    cdr_string(payload, 'base_link')
    payload.extend(b'\0' * (-len(payload) % 8))
    payload.extend(struct.pack('<7d', x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0))
    payload.extend(struct.pack('<78d', *([0.0] * 78)))
    return b'\x00\x01\x00\x00' + payload


def scan(sec, nanosec=0):
    payload = bytearray(struct.pack('<iI', sec, nanosec))
    cdr_string(payload, 'base_link')
    payload.extend(struct.pack('<7f', -0.3, 0.3, 0.02, 0.0, 0.1, 0.1, 12.0))
    payload.extend(struct.pack('<I', 31) + struct.pack('<31f', *([2.0] * 31)))
    payload.extend(struct.pack('<I', 0))
    return b'\x00\x01\x00\x00' + payload


class MapInputTest(unittest.TestCase):
    def test_non_scalar_or_nonfinite_pcd_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'map.pcd'
            xyz = np.array([[0., 1., 2.]])
            prepare.write_pcd(path, xyz, np.ones(1))
            np.testing.assert_allclose(prepare.read_pcd(path)[0], xyz)
            path.write_bytes(path.read_bytes().replace(b'COUNT 1 1 1 1', b'COUNT 1 1 1 3'))
            with self.assertRaisesRegex(RuntimeError, 'scalar'):
                prepare.read_pcd(path)
            xyz[0, 1] = np.nan
            prepare.write_pcd(path, xyz, np.ones(1))
            with self.assertRaisesRegex(RuntimeError, 'nonfinite'):
                prepare.read_pcd(path)

    def test_invalid_odometry_and_scan_cannot_enter_raycast(self):
        with self.assertRaisesRegex(ValueError, 'invalid odometry'):
            prepare.decode_odom(odometry(10, x=float('nan')))
        broken = scan(10).replace(struct.pack('<f', 0.02), bytes(4), 1)
        with self.assertRaisesRegex(ValueError, 'invalid scan geometry'):
            prepare.decode_laserscan(broken)


class BagTimingTest(unittest.TestCase):
    def load(self, messages):
        with tempfile.TemporaryDirectory() as folder:
            with sqlite3.connect(str(Path(folder) / 'recording.db3')) as conn:
                conn.execute('CREATE TABLE topics (id INTEGER, name TEXT)')
                conn.execute('CREATE TABLE messages '
                             '(topic_id INTEGER, timestamp INTEGER, data BLOB)')
                topics = {'/scan': 1, '/odometry': 2, '/aft_mapped_to_init': 3}
                conn.executemany('INSERT INTO topics VALUES (?, ?)',
                                 [(value, key) for key, value in topics.items()])
                conn.executemany('INSERT INTO messages VALUES (?, ?, ?)',
                                 [(topics[name], received, blob)
                                  for name, received, blob in messages])
            with contextlib.redirect_stdout(io.StringIO()) as output:
                result = prepare.load_bag(folder)
            return result[:3], output.getvalue()

    def test_delayed_scan_uses_acquisition_pose(self):
        (scans, odom, aft), _ = self.load([
            ('/odometry', 10_010_000_000, odometry(10, x=0.0)),
            ('/odometry', 10_810_000_000, odometry(10, 800_000_000, x=0.8)),
            ('/scan', 10_800_000_000, scan(10)),
        ])
        poses, stamps, _ = prepare._pose_list(odom, aft, {})
        delta, index = prepare.nearest_index(stamps, scans[0][0])
        self.assertEqual(delta, 0)
        self.assertEqual(poses[index, 0], 0.0,
                         '800 ms delivery lag must not shift the scan by 0.8 m')

    def test_receive_order_does_not_reorder_acquisition_time(self):
        (scans, odom, _), _ = self.load([
            ('/scan', 12_500_000_000, scan(11)),
            ('/scan', 12_010_000_000, scan(12)),
            ('/odometry', 12_600_000_000, odometry(11)),
            ('/odometry', 12_020_000_000, odometry(12)),
        ])
        expected = [11_000_000_000, 12_000_000_000]
        self.assertEqual([t for t, _ in scans], expected)
        self.assertEqual([t for t, _ in odom], expected)

    def test_aft_mapped_fallback_uses_header_time_too(self):
        (scans, odom, aft), _ = self.load([
            ('/aft_mapped_to_init', 10_010_000_000, odometry(10, x=1.0)),
            ('/aft_mapped_to_init', 10_810_000_000,
             odometry(10, 800_000_000, x=2.0)),
            ('/scan', 10_800_000_000, scan(10)),
        ])
        sensor = dict(roll=0.0, pitch=0.0, yaw=0.0, x=0.0, y=0.0, z=0.0)
        poses, stamps, source = prepare._pose_list(odom, aft, sensor)
        delta, index = prepare.nearest_index(stamps, scans[0][0])
        self.assertEqual(source, 'aft_mapped_to_init')
        self.assertEqual(delta, 0)
        self.assertEqual(poses[index, 0], 1.0)

    def test_invalid_stamps_do_not_fall_back_to_bag_receive_time(self):
        for sec, nsec in ((0, 0), (-1, 0), (10, 1_000_000_000)):
            with self.subTest(sec=sec, nanosec=nsec):
                (scans, odom, aft), log = self.load([
                    ('/scan', 10_000_000_000, scan(sec, nsec)),
                    ('/odometry', 10_000_000_000, odometry(sec, nsec)),
                    ('/aft_mapped_to_init', 10_000_000_000, odometry(sec, nsec)),
                ])
                self.assertEqual((scans, odom, aft), ([], [], []))
                self.assertIn('invalid header stamp', log)

    def test_epoch_nanoseconds_remain_exact_integers(self):
        sec = 1_796_700_000
        (scans, odom, aft), _ = self.load([
            ('/odometry', sec * 10**9 + 100, odometry(sec, 0, x=1.0)),
            ('/odometry', sec * 10**9 + 200, odometry(sec, 1, x=2.0)),
            ('/scan', sec * 10**9 + 300, scan(sec, 1)),
        ])
        poses, stamps, _ = prepare._pose_list(odom, aft, {})
        delta, index = prepare.nearest_index(stamps, scans[0][0])
        self.assertEqual(delta, 0)
        self.assertEqual(poses[index, 0], 2.0)

    def test_unpaired_scan_is_rejected_even_if_receipts_are_close(self):
        (scans, odom, aft), _ = self.load([
            ('/odometry', 10_810_000_000, odometry(10, 800_000_000)),
            ('/scan', 10_800_000_000, scan(10)),
        ])
        poses, stamps, _ = prepare._pose_list(odom, aft, {})
        delta, _ = prepare.nearest_index(stamps, scans[0][0])
        self.assertGreater(delta, 150_000_000)
        # No rendering is reached: all poses are >150 ms from acquisition.
        with mock.patch.object(prepare, 'cv2', object()):
            with self.assertRaisesRegex(RuntimeError, 'no usable scan poses'):
                prepare.raycast_map(
                    scans, poses, stamps, poses[:, :2], np.zeros((1, 2)),
                    0.05, 1, -0.4, 1.2, -4.0, 6.0, 0.8, -0.4,
                    0.45, 2.0, 10.0)


if __name__ == '__main__':
    unittest.main()
