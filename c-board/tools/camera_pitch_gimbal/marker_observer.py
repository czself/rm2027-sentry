#!/usr/bin/env python3
"""Measure a printed marker's vertical offset for the camera-only Pitch demo."""

import argparse
import binascii
from contextlib import nullcontext
import math
import struct
import sys
import time

import cv2


MARKER_ID = 17
BAUD_RATE = 921600
MAX_ERROR_MDEG = 20_000
MAX_FRAME_AGE_NS = 150_000_000
PREVIEW_TITLE = "Camera Pitch marker"


def marker_dictionary():
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV build must include the aruco module")
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_detector(dictionary):
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary).detectMarkers

    def detect(gray):
        return cv2.aruco.detectMarkers(gray, dictionary)

    return detect


def find_marker(frame, detect):
    gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detect(gray)
    if ids is None:
        return None
    matches = [corner for corner, marker_id in zip(corners, ids.flat)
               if int(marker_id) == MARKER_ID]
    if len(matches) != 1:
        return None
    return matches[0].reshape(4, 2)


def vertical_error_deg(center_y, fy, cy):
    return math.degrees(math.atan2(center_y - cy, fy))


def encode_observation(sequence, error_deg):
    if not math.isfinite(error_deg) or abs(error_deg) > MAX_ERROR_MDEG / 1000:
        return None
    payload = struct.pack("<2sHh", b"CP", sequence, round(error_deg * 1000))
    crc = binascii.crc_hqx(payload, 0xFFFF)
    return payload + struct.pack("<H", crc)


class MarkerObserver:
    def __init__(self, detect, args, port):
        self.detect = detect
        self.fy = args.fy
        self.cy = args.cy
        self.preview = args.preview
        self.port = port
        self.sequence = 0
        self.last_report = -math.inf

    def process(self, frame, fresh):
        if self.cy is not None and not 0 <= self.cy < frame.shape[0]:
            raise RuntimeError("Calibration cy is outside the image")
        marker = find_marker(frame, self.detect)
        label = f"No unique marker {MARKER_ID}"
        if marker is not None:
            center_x, center_y = marker.mean(axis=0)
            label = f"Marker {MARKER_ID}: y={center_y:.1f}px"
            if self.fy is not None:
                error = vertical_error_deg(center_y, self.fy, self.cy)
                label += f", error={error:+.2f} deg"
                packet = encode_observation(self.sequence, error)
                if self.port is not None and packet is not None and fresh():
                    if self.port.write(packet) != len(packet):
                        raise RuntimeError("Incomplete serial observation write")
                    self.sequence = (self.sequence + 1) & 0xFFFF
                    label += " (sent)"
                elif packet is None:
                    label += " (outside range)"

        now = time.monotonic()
        if now - self.last_report >= 1:
            print(label, flush=True)
            self.last_report = now

        if self.preview:
            shown = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR) if frame.ndim == 2 else frame.copy()
            if self.cy is not None:
                y = round(self.cy)
                cv2.line(shown, (0, y), (shown.shape[1] - 1, y), (255, 180, 0), 1)
            if marker is not None:
                cv2.polylines(shown, [marker.round().astype("int32")], True, (0, 255, 0), 2)
                cv2.circle(shown, (round(float(center_x)), round(float(center_y))),
                           4, (0, 255, 0), -1)
            cv2.putText(shown, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, (0, 255, 0), 2)
            cv2.imshow(PREVIEW_TITLE, shown)

    def quit_requested(self):
        return self.preview and (cv2.waitKey(1) & 0xFF) in (ord("q"), 27)


def observe_v4l2(index, observer):
    camera = cv2.VideoCapture(index, cv2.CAP_V4L2)
    try:
        if not camera.isOpened():
            raise RuntimeError(f"Cannot open V4L2 camera index {index}")
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        while True:
            ok, frame = camera.read()
            received = time.monotonic_ns()
            if not ok:
                raise RuntimeError("Camera stopped delivering frames")
            observer.process(frame, lambda: time.monotonic_ns() - received <= MAX_FRAME_AGE_NS)
            if observer.quit_requested():
                return
    finally:
        camera.release()


def observe_ros(topic, observer):
    import rclpy
    from cv_bridge import CvBridge, CvBridgeError
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    rclpy.init(args=[])
    node = rclpy.create_node("camera_pitch_marker_observer")
    bridge = CvBridge()
    last_stamp = 0

    def on_image(message):
        nonlocal last_stamp
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        def fresh():
            age = node.get_clock().now().nanoseconds - stamp
            return stamp > last_stamp and 0 <= age <= MAX_FRAME_AGE_NS

        if observer.port is not None and not fresh():
            return
        try:
            frame = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except CvBridgeError as exc:
            node.get_logger().warning(f"Image conversion failed: {exc}")
            return
        observer.process(frame, fresh)
        if stamp > last_stamp:
            last_stamp = stamp

    try:
        node.create_subscription(Image, topic, on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        while rclpy.ok() and not observer.quit_requested():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def write_marker(dictionary, path):
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(dictionary, MARKER_ID, 600)
    else:
        marker = cv2.aruco.drawMarker(dictionary, MARKER_ID, 600)
    print_image = cv2.copyMakeBorder(marker, 100, 100, 100, 100,
                                     cv2.BORDER_CONSTANT, value=255)
    if not cv2.imwrite(path, print_image):
        raise RuntimeError(f"Cannot write marker to {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--ros-topic", metavar="TOPIC", help="sensor_msgs/Image topic")
    source.add_argument("--camera", metavar="INDEX", type=int, help="V4L2 camera index")
    source.add_argument("--write-marker", metavar="FILE", help="generate a printable marker")
    parser.add_argument("--serial", metavar="DEVICE", help="send observations to C-board USART1")
    parser.add_argument("--fy", type=float, help="calibrated vertical focal length in pixels")
    parser.add_argument("--cy", type=float, help="calibrated vertical principal point in pixels")
    parser.add_argument("--preview", action="store_true", help="show images, q or Esc to quit")
    args = parser.parse_args()
    if (args.fy is None) != (args.cy is None):
        parser.error("provide --fy and --cy together")
    if args.fy is not None and (not math.isfinite(args.fy) or args.fy <= 0
                                or not math.isfinite(args.cy) or args.cy < 0):
        parser.error("--fy must be positive and --cy must be nonnegative and finite")
    if args.write_marker and (args.serial or args.preview or args.fy is not None):
        parser.error("--write-marker does not take observation options")
    if args.serial and args.fy is None:
        parser.error("--serial requires calibrated --fy and --cy")

    try:
        dictionary = marker_dictionary()
        if args.write_marker:
            write_marker(dictionary, args.write_marker)
            return 0

        connection = nullcontext()
        if args.serial:
            import serial

            connection = serial.Serial(args.serial, BAUD_RATE, write_timeout=0.02, exclusive=True)
        with connection as port:
            observer = MarkerObserver(marker_detector(dictionary), args, port)
            if args.ros_topic:
                observe_ros(args.ros_topic, observer)
            else:
                observe_v4l2(args.camera, observer)
        return 0
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, RuntimeError, cv2.error) as exc:
        print(exc, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
