#!/usr/bin/env python3
"""Run with plain python3; no ROS installation, discovery or running nodes needed."""

import io
import math
import os
import sys
import unittest
from types import SimpleNamespace
from unittest import mock

sys.dont_write_bytecode = True

import cv2
import numpy as np

with mock.patch.dict(os.environ, VISION_PREVIEW_BULLET_SPEED='21.1'):
    import mjpeg_viewer as viewer


K = np.array([[1774.223036, 0, 740.431218],
              [0, 1772.694834, 569.488977], [0, 0, 1]], dtype=float)
D = np.zeros(5)
OPTICAL_FROM_GIMBAL = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])


def target(**changes):
    value = {"tracking": True, "current_match": True, "position": (3.2, 0., 0.),
             "velocity": (0., 0., 0.), "yaw": 0., "v_yaw": 0.,
             "radius_1": .2, "radius_2": .3, "dz": .1, "armors_num": 4}
    value.update(changes)
    return value


def rotation(roll=0., pitch=0., yaw=0.):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @
            np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @
            np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


class OverlayMathTest(unittest.TestCase):
    def test_observed_i0_sign_and_no_phantom_plate(self):
        aim, current, distance, _, mode = viewer.predict_aim_point_odom(target())
        np.testing.assert_allclose(aim, [3., 0., 0.], atol=1e-12)
        np.testing.assert_allclose(current, aim)
        self.assertAlmostEqual(distance, 3.)
        self.assertEqual(mode, "LOCK")
        angle = math.radians(50)
        aim = viewer.predict_aim_point_odom(target(yaw=angle))[0]
        np.testing.assert_allclose(
            aim, [3.2 - .2 * math.cos(angle), -.2 * math.sin(angle), 0.])

    def test_stationary_noise_and_slow_turn_phase_lead(self):
        aim = viewer.predict_aim_point_odom(target(v_yaw=.1))[0]
        np.testing.assert_allclose(aim, [3., 0., 0.], atol=1e-12)
        aim = viewer.predict_aim_point_odom(target(yaw=.8, v_yaw=.8))[0]
        phase = math.atan2(-aim[1], 3.2 - aim[0])
        self.assertGreater(phase, .8)
        self.assertLessEqual(phase, .8 + .8 * viewer.MAX_PREDICT_S)
        self.assertAlmostEqual(aim[2], 0.)  # Still i=0, never adjacent r2/dz.

    def test_two_and_three_plate_geometry(self):
        for panels in (2, 3):
            with self.subTest(panels=panels):
                aim, _, _, _, mode = viewer.predict_aim_point_odom(
                    target(armors_num=panels, v_yaw=1.9, yaw=1.))
                self.assertAlmostEqual(math.hypot(aim[0] - 3.2, aim[1]), .2)
                self.assertAlmostEqual(aim[2], 0.)
                self.assertEqual(mode, "PLATE")

    def test_four_plate_center_uses_selected_radius_and_dz(self):
        aim, _, _, _, mode = viewer.predict_aim_point_odom(
            target(yaw=math.pi / 2, v_yaw=3.5))
        self.assertEqual(mode, "CENTER")
        np.testing.assert_allclose(aim, [2.9, 0., .1], atol=1e-12)
        # r_avg would produce x=2.95 and does not match the firmware.

    def test_spin_direction_and_center_threshold(self):
        for rate in (1.9, -1.9):
            aim, _, _, _, mode = viewer.predict_aim_point_odom(target(v_yaw=rate))
            self.assertEqual(mode, "PLATE")
            self.assertLess(aim[1] * rate, 0.)  # p=center-r*(cos phase,sin phase).
        for rate, expected in [(1.999, "PLATE"), (2., "CENTER"), (3.5, "CENTER")]:
            self.assertEqual(viewer.predict_aim_point_odom(target(v_yaw=rate))[-1], expected)

    def test_center_hysteresis_boundaries_and_jitter_both_directions(self):
        for direction in (1., -1.):
            spinning = center_locked = False
            for rate, expected in [(1.99, False), (2., True), (2.08, True),
                                   (2.48, True), (1.8, True), (1.4, True),
                                   (1.399, False), (1.8, False), (2., True), (.99, False)]:
                spinning, center_locked = viewer._spin_state(
                    direction * rate, spinning, center_locked)
                self.assertEqual(center_locked, expected, (direction, rate))
                mode = viewer.predict_aim_point_odom(target(
                    v_yaw=direction * rate, spinning=spinning,
                    center_locked=center_locked))[-1]
                self.assertEqual(mode == 'CENTER', expected)

    def test_spin_exit_hysteresis(self):
        self.assertEqual(viewer.predict_aim_point_odom(target(v_yaw=1.2))[-1], "LOCK")
        self.assertEqual(viewer.predict_aim_point_odom(
            target(v_yaw=1.2, spinning=True))[-1], "PLATE")
        self.assertEqual(viewer.predict_aim_point_odom(
            target(v_yaw=.99, spinning=True))[-1], "LOCK")

    def test_translation_and_prediction_clamp(self):
        moving = target(position=(4.2, 0., 0.), velocity=(3., 0., 0.))
        aim = viewer.predict_aim_point_odom(moving, bullet_speed_mps=10.)[0]
        np.testing.assert_allclose(aim, [4.2 - .2 + 3. * .35, 0., 0.], atol=1e-12)
        shifted = target(position=(4.2, 2., 1.), origin_odom=(1., 2., 1.))
        aim, _, distance, _, _ = viewer.predict_aim_point_odom(shifted)
        np.testing.assert_allclose(aim, [4., 2., 1.])
        self.assertAlmostEqual(distance, 3.)

    def test_invalid_radius_passthrough(self):
        aim, current, _, _, mode = viewer.predict_aim_point_odom(
            target(radius_1=.01, velocity=(2., 0., 0.)))
        np.testing.assert_allclose(aim, [3.2, 0., 0.])
        np.testing.assert_allclose(current, aim)
        self.assertEqual(mode, "RAW")

    def test_two_step_prediction_matches_firmware_fixtures(self):
        # GimbalAntiSpin_SolveWithBallistics, lead_s=0, mech=.035, v=19.8,
        # k=.025. Tolerance allows float32 and G=9.80665 vs preview G=9.81.
        fixtures = [
            (0., [3.44902635, .10876404, .21083097], .18300106),
            (.8, [3.46687102, .07837779, .21087065], .18394214),
            (2., [3.43208949, .17611593, .21079567], .18221995),
            (3.5, [3.32239294, .16914734, .31055012], .17675801)]
        for rate, expected, expected_tof in fixtures:
            moving = target(position=(3.2, .1, .2), velocity=(2., .4, .05),
                            yaw=.4, v_yaw=rate)
            aim, _, _, tof, _ = viewer.predict_aim_point_odom(moving, 19.8)
            np.testing.assert_allclose(aim, expected, atol=2e-6, rtol=0.)
            self.assertAlmostEqual(tof, expected_tof, delta=1e-6)

    def test_drag_tof_and_vacuum_fallback(self):
        expected = math.expm1(.025 * 3) / (.025 * 19.8)
        self.assertAlmostEqual(viewer.solve_tof_drag(3., 19.8, 1., .025), expected)
        for drag in (0., -.1):
            self.assertAlmostEqual(viewer.solve_tof_drag(3., 19.8, .9, drag), 3 / (19.8 * .9))
        with self.assertRaises(ValueError):
            viewer.solve_tof_drag(3., 0., 1., .025)

    def test_horizontal_hit_drop_and_pixel_displacement(self):
        hit = viewer.compute_barrel_hit_point_odom(np.eye(3), np.zeros(3), 3., 19.8)
        self.assertAlmostEqual(hit[2], -.12143022305476323, places=10)
        uv_hit = viewer.project_point_to_image(OPTICAL_FROM_GIMBAL @ hit, K, D)
        uv_axis = viewer.project_point_to_image(np.array([0., 0., 3.]), K, D)
        self.assertAlmostEqual(uv_hit[1] - uv_axis[1], 71.75291, places=4)

    def test_ballistic_elevation_hit_matches_aim_within_one_pixel(self):
        R = rotation(pitch=-math.radians(2.24))  # ROS +pitch is nose DOWN.
        hit = viewer.compute_barrel_hit_point_odom(R, np.zeros(3), 3., 19.8)
        aim = viewer.predict_aim_point_odom(target())[0]
        camera_from_odom = OPTICAL_FROM_GIMBAL @ R.T
        uv_hit = viewer.project_point_to_image(camera_from_odom @ hit, K, D)
        uv_aim = viewer.project_point_to_image(camera_from_odom @ aim, K, D)
        self.assertLess(math.dist(uv_hit, uv_aim), 1.)

    def test_gravity_is_world_down_under_roll_pitch_yaw(self):
        R = rotation(roll=.2, pitch=-.35, yaw=.5)
        origin = np.array([1., -2., .3])
        hit = viewer.compute_barrel_hit_point_odom(R, origin, 3., 19.8)
        tof = viewer.solve_tof_drag(3., 19.8, math.cos(.35), .025)
        np.testing.assert_allclose(hit[:2] - origin[:2],
                                   [3 * math.cos(.5), 3 * math.sin(.5)], atol=1e-12)
        self.assertAlmostEqual(hit[2] - origin[2],
                               19.8 * math.sin(.35) * tof - .5 * viewer.G * tof**2)

    def test_projection_visibility_and_distortion(self):
        self.assertIsNone(viewer.project_point_to_image([0., 0., .1], K, D))
        self.assertIsNone(viewer.project_point_to_image([0., 0., -1.], K, D))
        distortion = np.array([-.134265, .143253, .00213, -.000347, 0.])
        point = np.array([.4, .3, 3.])
        expected, _ = cv2.projectPoints(point, np.zeros(3), np.zeros(3), K, distortion)
        np.testing.assert_allclose(viewer.project_point_to_image(point, K, distortion),
                                   expected.reshape(2))

    def test_draw_dummy_frame_and_jpeg_roundtrip(self):
        image = np.zeros((1080, 1440, 3), dtype=np.uint8)
        result = viewer.draw_aim_overlay(image, K, D, OPTICAL_FROM_GIMBAL, np.zeros(3),
                                         np.eye(3), np.zeros(3), target())
        self.assertIs(result, image)
        self.assertTrue(np.any(np.all(image == (255, 255, 0), axis=2)))
        self.assertTrue(np.any(np.all(image == (0, 255, 0), axis=2)))
        ok, encoded = cv2.imencode('.jpg', np.zeros_like(image))
        self.assertTrue(ok)
        jpeg = encoded.tobytes()
        annotated = viewer.annotate_jpeg(jpeg, {"K": K, "D": D}, None,
                                         (OPTICAL_FROM_GIMBAL, np.zeros(3)),
                                         (np.eye(3), np.zeros(3)))
        self.assertNotEqual(annotated, jpeg)
        self.assertEqual(cv2.imdecode(np.frombuffer(annotated, np.uint8), 1).shape, image.shape)

    def test_no_model_markers_without_current_match(self):
        for sample in (None, target(tracking=False), target(current_match=False)):
            with self.subTest(sample=sample), mock.patch.object(
                    viewer, 'compute_barrel_hit_point_odom') as hit:
                image = np.zeros((1080, 1440, 3), dtype=np.uint8)
                viewer.draw_aim_overlay(image, K, D, OPTICAL_FROM_GIMBAL, np.zeros(3),
                                        np.eye(3), np.zeros(3), sample)
                hit.assert_not_called()
                self.assertTrue(image[:80].any())
                self.assertFalse(image[80:].any())

    def test_unready_overlay_passes_original_without_decoding(self):
        jpeg = b'original-camera-jpeg'
        with mock.patch.object(cv2, 'imdecode') as decode:
            self.assertIs(viewer.annotate_jpeg(jpeg, None, None, None, None), jpeg)
            self.assertIs(viewer.annotate_jpeg(jpeg, {"K": K, "D": D}, None, None, None), jpeg)
            decode.assert_not_called()
        self.assertEqual(viewer.annotate_jpeg(jpeg, {"K": K, "D": D}, None,
                                              (OPTICAL_FROM_GIMBAL, np.zeros(3)),
                                              (np.eye(3), np.zeros(3))), jpeg)

    def test_invalid_calibration_passes_original_without_decoding(self):
        jpeg = b'original-camera-jpeg'
        for bad_K in (np.zeros((3, 3)), K * float('nan')):
            with mock.patch.object(cv2, 'imdecode') as decode:
                self.assertIs(viewer.annotate_jpeg(
                    jpeg, {"K": bad_K, "D": D}, None,
                    (OPTICAL_FROM_GIMBAL, np.zeros(3)), (np.eye(3), np.zeros(3))), jpeg)
                decode.assert_not_called()

    def test_speed_environment_override_and_invalid_fallback(self):
        self.assertEqual(viewer.BULLET_SPEED_MPS, 21.1)
        with mock.patch.dict(viewer.os.environ, {}, clear=True):
            self.assertEqual(viewer._bullet_speed_from_env(), 21.1)
        for value, expected in [('22.3', 22.3), ('nan', 21.1), ('bad', 21.1), ('-1', 21.1)]:
            with mock.patch.dict(viewer.os.environ, VISION_PREVIEW_BULLET_SPEED=value):
                self.assertEqual(viewer._bullet_speed_from_env(), expected)

    def test_snapshot_serves_latest_jpeg_and_reports_startup(self):
        handler = viewer.Handler.__new__(viewer.Handler)
        handler.path = '/snapshot?nocache=1'
        handler.wfile = io.BytesIO()
        handler.send_response = mock.Mock()
        handler.send_header = mock.Mock()
        handler.end_headers = mock.Mock()
        handler.send_error = mock.Mock()
        with mock.patch.object(viewer, 'latest_jpeg', b'annotated-jpeg'), \
                mock.patch.object(viewer, 'latest_renderer', None):
            handler.do_GET()
        handler.send_response.assert_called_once_with(200)
        handler.send_header.assert_any_call('Content-Type', 'image/jpeg')
        self.assertEqual(handler.wfile.getvalue(), b'annotated-jpeg')
        with mock.patch.object(viewer, 'latest_jpeg', None):
            handler.do_GET()
        handler.send_error.assert_called_once_with(503, 'Waiting for first camera frame')
        handler.send_error.reset_mock()
        handler.path = '/stream'
        with mock.patch.object(viewer, 'stopping') as stop:
            stop.is_set.return_value = True
            handler.do_GET()
        handler.send_error.assert_not_called()  # Shutdown must not append a 404.

    def test_preview_renders_once_on_demand_and_uses_newest_slot(self):
        render = mock.Mock(return_value=b'annotated')
        with mock.patch.multiple(viewer, latest_jpeg=b'raw', latest_seq=10,
                                 latest_renderer=render, rendered_seq=-1, rendered_jpeg=None):
            render.assert_not_called()
            self.assertEqual(viewer.get_preview_frame(), (b'annotated', 10))
            self.assertEqual(viewer.get_preview_frame(), (b'annotated', 10))
            render.assert_called_once()
            viewer.latest_seq = 13  # Intermediate frames were replaced, never queued.
            viewer.get_preview_frame()
            self.assertEqual(render.call_count, 2)


class RosAdapterTest(unittest.TestCase):
    def test_qos_tf_dropout_and_latest_tf_fallback_without_ros(self):
        class Node:
            def __init__(self, name):
                self.subscriptions = {}

            def create_subscription(self, msg_type, topic, cb, qos):
                self.subscriptions[topic] = qos

        class Time:
            @staticmethod
            def from_msg(stamp):
                return stamp

        class TransformException(Exception):
            pass

        buffer = mock.Mock()
        sensor_qos = SimpleNamespace(depth=5, reliability='BEST_EFFORT')
        fake_modules = {
            'auto_aim_interfaces.msg': SimpleNamespace(Target=object),
            'rclpy.node': SimpleNamespace(Node=Node),
            'rclpy.qos': SimpleNamespace(QoSProfile=lambda **kw: SimpleNamespace(**kw),
                                         ReliabilityPolicy=SimpleNamespace(
                                             BEST_EFFORT='BEST_EFFORT', RELIABLE='RELIABLE'),
                                         qos_profile_sensor_data=sensor_qos),
            'rclpy.time': SimpleNamespace(Time=Time),
            'sensor_msgs.msg': SimpleNamespace(CameraInfo=object, CompressedImage=object),
            'tf2_ros': SimpleNamespace(Buffer=lambda: buffer,
                                       TransformException=TransformException,
                                       TransformListener=lambda *args: object())}
        with mock.patch.dict(sys.modules, fake_modules):
            node = viewer.create_image_subscriber()
            self.assertEqual(node.subscriptions['/tracker/target'].depth, 5)
            self.assertEqual(node.subscriptions['/tracker/target'].reliability, 'BEST_EFFORT')
            self.assertEqual(node.subscriptions['/camera_info'].reliability, 'RELIABLE')
            self.assertEqual(node.subscriptions['/camera_info'].depth, 10)
            self.assertEqual(node.subscriptions['/detector/result_img/compressed'].depth, 1)
            header = SimpleNamespace(frame_id='camera_optical_frame', stamp=object())
            node.camera_cb(SimpleNamespace(k=K.ravel(), d=D, header=header))
            ok, encoded = cv2.imencode('.jpg', np.zeros((1080, 1440, 3), np.uint8))
            self.assertTrue(ok)
            image = SimpleNamespace(header=header, data=encoded.tobytes())
            buffer.lookup_transform.side_effect = TransformException('TF not ready')
            node.cb(image)
            self.assertEqual(viewer.latest_jpeg, image.data)
            buffer.lookup_transform.assert_not_called()  # No HTTP client, no work.
            self.assertEqual(viewer.get_preview_frame()[0], image.data)

            def tf(target_frame, source_frame, stamp):
                if target_frame == 'gimbal_odom' and stamp is header.stamp:
                    raise TransformException('image slightly ahead of IMU TF')
                quat = ((.5, -.5, .5, .5) if target_frame == 'camera_optical_frame'
                        else (0., 0., 0., 1.))
                return SimpleNamespace(transform=SimpleNamespace(
                    translation=SimpleNamespace(x=0., y=0., z=0.),
                    rotation=SimpleNamespace(**dict(zip(('x', 'y', 'z', 'w'), quat)))))

            buffer.lookup_transform.reset_mock(side_effect=True)
            buffer.lookup_transform.side_effect = tf
            node.cb(image)
            self.assertNotEqual(viewer.get_preview_frame()[0], image.data)
            self.assertEqual(buffer.lookup_transform.call_count, 3)

            msg = SimpleNamespace(
                tracking=True, id='5', header=SimpleNamespace(frame_id='gimbal_odom'),
                position=SimpleNamespace(x=3.2, y=0., z=0.),
                velocity=SimpleNamespace(x=0., y=0., z=0.), yaw=0., v_yaw=2.,
                armors_num=4, radius_1=.2, radius_2=.3, dz=.1)
            node.target_cb(msg)
            self.assertTrue(node.target['spinning'])
            self.assertTrue(node.target['center_locked'])
            self.assertFalse(node.target['current_match'])
            msg.fire_advice = True
            msg.v_yaw = 1.4
            node.target_cb(msg)
            self.assertTrue(node.target['current_match'])
            self.assertTrue(node.target['spinning'])  # Hysteresis while tracking.
            self.assertTrue(node.target['center_locked'])
            node.target_received -= viewer.TARGET_STALE_S + .01
            node.target_cb(msg)
            self.assertFalse(node.target['spinning'])  # Reset after a lost stream.
            self.assertFalse(node.target['center_locked'])
            msg.v_yaw = 2.1
            node.target_cb(msg)
            self.assertTrue(node.target['center_locked'])
            msg.id = '4'
            msg.v_yaw = 1.8
            node.target_cb(msg)
            self.assertFalse(node.target['center_locked'])  # Reset on ID change.
            msg.v_yaw = 2.1
            node.target_cb(msg)
            msg.tracking = False
            node.target_cb(msg)
            self.assertFalse(node.target['center_locked'])
            msg.header.frame_id = 'gimbal_link'
            node.target_cb(msg)
            with mock.patch.object(viewer, 'annotate_jpeg', return_value=image.data) as annotate:
                node.cb(image)
                viewer.get_preview_frame()
            self.assertIsNone(annotate.call_args.args[2])  # Never treat it as odom.


if __name__ == '__main__':
    unittest.main(verbosity=2)
