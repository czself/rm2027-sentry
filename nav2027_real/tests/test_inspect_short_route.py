"""Geometry and offline replay checks. These tests do not start ROS."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from inspect_short_route import analyze, measure


class ShortRouteTest(unittest.TestCase):
    def test_segment_end_is_not_infinite_line(self):
        closest, hits = measure([[.6, .2], [1., .1], [-.1, 0]], [0, 0, 0], [.2, 0])
        self.assertAlmostEqual(closest, math.hypot(.4, .2))
        self.assertEqual(hits.shape, (1, 7))
        self.assertAlmostEqual(hits[0, 3], math.hypot(.6, .2))
        self.assertGreater(hits[0, 3], hits[0, 4])

    def test_bearing_is_relative_to_sensor_not_path(self):
        _, hits = measure([[1.1, 2.3]], [1., 2., math.pi/2], [1., 2.4])
        self.assertAlmostEqual(hits[0, 2], math.degrees(math.atan2(-.1, .3)))
        self.assertAlmostEqual(hits[0, 6], -.1)

    def test_fail_closed_on_empty_or_unknown_input(self):
        for points in ([], [[float('nan'), 0]], [[-.1, .1]]):
            with self.assertRaises(ValueError):
                measure(points, [0., 0., 0.], [.4, 0.])
        with self.assertRaises(ValueError):
            measure([[.4, .1]], [0., 0., 0.], [0., 0.])

    def test_isolated_hit_holds_until_three_clear(self):
        poses = np.zeros((5, 3))
        points = np.array([[.6, .1, 0]] + [[1.1, 0, i] for i in range(1, 5)])
        a = analyze(points, poses, [.3, 0.])
        self.assertEqual(a['hit_frames'], 1)
        self.assertEqual(a['hold_frames_if_three_clear_required'], 3)
        self.assertEqual(a['frames_with_repeat_or_cluster'], 0)
        self.assertEqual(a['frames_inside_42cm_now'], 0)
        self.assertIsNone(a['timestamp_gaps_over_250ms'])

    def test_clusters_and_repeats_are_not_counted_as_clear(self):
        poses = np.zeros((3, 3))
        points = np.array([[.4, .1, 0], [.41, .08, 0], [.5, .1, 1], [1., 0., 2]])
        a = analyze(points, poses, [.3, 0.])
        self.assertEqual(a['hit_frames'], 2)
        self.assertEqual(a['max_consecutive_hits'], 2)
        self.assertEqual(a['frames_with_repeat_or_cluster'], 2)
        self.assertEqual(a['frames_inside_42cm_now'], 1)

    def test_dropped_scan_does_not_create_persistence(self):
        points = np.array([[.4, .1, 0], [.5, .1, 1]])
        a = analyze(points, np.zeros((2, 3)), [.3, 0.], np.array([1, 300000001]))
        self.assertEqual(a['timestamp_gaps_over_250ms'], 1)
        self.assertEqual(a['max_consecutive_hits'], 1)

    def test_replay_cannot_silently_drop_frames_or_scramble_timestamps(self):
        points = np.array([[.4, .1, 0], [.5, .1, 1]])
        poses = np.zeros((2, 3))
        for source in (points[:1], points[::-1], points+.1):
            with self.assertRaises(ValueError):
                analyze(source, poses, [.3, 0.])
        for times in ([11, 11], [3, 2], [0, 2]):
            with self.assertRaises(ValueError):
                analyze(points, poses, [.3, 0.], np.array(times))


if __name__ == '__main__':
    unittest.main()
