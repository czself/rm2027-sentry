#!/usr/bin/env python3
"""MJPEG preview with a local ballistic overlay; math helpers need no ROS imports.

AIM is a preview using ToF + mechanical delay, not C-board reference telemetry.
Online BC/VL/AS changes, trims and fire authorization are not on /tracker/target.
"""

import http.server
import math
import os
import socketserver
import threading
import time

import cv2
import numpy as np


def _bullet_speed_from_env():
    try:
        speed = float(os.environ.get("VISION_PREVIEW_BULLET_SPEED", "21.1"))
        return speed if math.isfinite(speed) and 5.0 <= speed <= 100.0 else 21.1
    except ValueError:
        return 21.1


BULLET_SPEED_MPS = _bullet_speed_from_env()
AIR_DRAG_K = 0.025
MECH_DELAY_S = 0.035
G = 9.81  # Firmware uses 9.80665; this preview rounds it to 9.81.
SPIN_ENTER_RAD_S = 1.5
SPIN_EXIT_RAD_S = 1.0
CENTER_LOCK_ENTER_RAD_S = 2.0
CENTER_LOCK_EXIT_RAD_S = 1.4
PREVIEW_FPS = 30.0
MAX_PREDICT_S = 0.35
TARGET_STALE_S = 0.25


def _spin_state(rate, spinning=False, center_locked=False):
    """Match C-board's spin and center-lock hysteresis, including boundaries."""
    speed = abs(rate)
    spinning = speed >= (SPIN_EXIT_RAD_S if spinning else SPIN_ENTER_RAD_S)
    center_locked = spinning and speed >= (
        CENTER_LOCK_EXIT_RAD_S if center_locked else CENTER_LOCK_ENTER_RAD_S)
    return spinning, center_locked


def _vector3(value):
    if isinstance(value, dict):
        value = [value[axis] for axis in ("x", "y", "z")]
    vector = np.asarray(value, dtype=np.float64).reshape(3)
    if not np.isfinite(vector).all():
        raise ValueError("Non-finite vector")
    return vector


def solve_tof_drag(horiz_dist_m, speed_mps, cos_pitch, drag_k):
    """C-board horizontal-drag ToF, with its zero-drag/steep-angle guards."""
    if not all(math.isfinite(v) for v in
               (horiz_dist_m, speed_mps, cos_pitch, drag_k)):
        raise ValueError("Non-finite ballistic input")
    if horiz_dist_m < 0.0 or speed_mps <= 0.0 or cos_pitch <= 0.1:
        raise ValueError("Invalid ballistic input")
    if drag_k <= 1e-6:
        return horiz_dist_m / (speed_mps * cos_pitch)
    if drag_k * horiz_dist_m >= 2.0:
        raise ValueError("Outside firmware drag-distance range")
    return math.expm1(drag_k * horiz_dist_m) / (drag_k * speed_mps * cos_pitch)


def _ballistic_tof(relative_point, speed_mps, drag_k):
    """Match Gimbal_BallisticSolve's 12-step elevation solve and final ToF."""
    x, y, height = relative_point
    distance = math.hypot(x, y)
    if distance <= 0.05:
        raise ValueError("Target too close to ballistic origin")
    z_aim = height
    for _ in range(12):
        theta = math.atan2(z_aim, distance)
        tof = solve_tof_drag(distance, speed_mps, math.cos(theta), drag_k)
        z_hit = speed_mps * math.sin(theta) * tof - 0.5 * G * tof * tof
        dz = height - z_hit
        z_aim += dz
        if abs(dz) < 1e-4:
            break
    return solve_tof_drag(
        distance, speed_mps, math.cos(math.atan2(z_aim, distance)), drag_k)


def predict_aim_point_odom(target_dict, bullet_speed_mps=BULLET_SPEED_MPS,
                           mech_delay_s=MECH_DELAY_S, drag_k=AIR_DRAG_K):
    """Return (predicted aim, observed i=0 plate, horizontal range, ToF, mode).

    Target fields follow auto_aim_interfaces/Target; vectors may be sequences
    or x/y/z dictionaries. Optional origin_odom defaults to zero. Optional
    spinning and center_locked carry the firmware's two hysteresis states.
    All reconstruction happens in gravity-level gimbal_odom, never optical XY.
    """
    center = _vector3(target_dict["position"])
    velocity = _vector3(target_dict.get("velocity", (0.0, 0.0, 0.0)))
    origin = _vector3(target_dict.get("origin_odom", (0.0, 0.0, 0.0)))
    yaw = float(target_dict["yaw"])
    rate = float(target_dict.get("v_yaw", 0.0))
    r1 = float(target_dict.get("radius_1", target_dict.get("r1", 0.0)))
    r2 = float(target_dict.get("radius_2", target_dict.get("r2", r1)))
    dz = float(target_dict.get("dz", 0.0))
    panels = int(target_dict.get("armors_num", 4))
    if not all(math.isfinite(v) for v in (yaw, rate, r1, r2, dz, mech_delay_s)):
        raise ValueError("Non-finite target")
    if mech_delay_s < 0.0:
        raise ValueError("Negative mechanical delay")

    reconstruct = panels in (2, 3, 4) and 0.12 <= r1 <= 0.50
    spinning, center_locked = _spin_state(
        rate, target_dict.get("spinning", False), target_dict.get("center_locked", False))
    mode = "CENTER" if center_locked else "PLATE" if spinning else "LOCK"
    phase_rate = rate if spinning or abs(rate) >= 0.35 else 0.0
    current = center - np.array([r1 * math.cos(yaw), r1 * math.sin(yaw), 0.0])
    if not reconstruct:
        current = center.copy()
        mode = "RAW"

    def plate_at(prediction_s):
        if not reconstruct:
            return center.copy()
        c = center + velocity * prediction_s
        los = math.atan2(c[1] - origin[1], c[0] - origin[0])
        phase = yaw + phase_rate * prediction_s
        best = None
        for i in range(panels if spinning else 1):
            alternate = panels == 4 and i % 2 == 1
            radius = r2 if alternate and 0.12 <= r2 <= 0.50 else r1
            angle = phase + i * math.tau / panels
            diff = abs(math.remainder(angle - los, math.tau))
            if best is None or diff < best[0]:
                best = (diff, radius, angle, c[2] + (dz if alternate else 0.0))
        _, radius, angle, z = best
        if center_locked:
            angle = los  # Firmware uses the selected radius/height, NOT r_avg.
        return np.array([c[0] - radius * math.cos(angle),
                         c[1] - radius * math.sin(angle), z])

    aim = center
    for _ in range(2):
        tof = _ballistic_tof(aim - origin, bullet_speed_mps, drag_k)
        aim = plate_at(min(MAX_PREDICT_S, mech_delay_s + tof))
    tof = _ballistic_tof(aim - origin, bullet_speed_mps, drag_k)
    distance = math.hypot(*(aim - origin)[:2])
    return aim, current, distance, tof, mode


def compute_barrel_hit_point_odom(R_odom_from_gimbal, t_odom_from_gimbal,
                                  dist_m, bullet_speed_mps=BULLET_SPEED_MPS,
                                  drag_k=AIR_DRAG_K):
    """Hit on the horizontal-range plane, launching from gimbal_link's origin.

    This matches the firmware model: horizontal drag, vertical v_z*t and
    gravity along odom -Z. It does not add a separate CAD muzzle offset; the
    configured effective bullet speed already follows the C-board convention.
    """
    forward = np.asarray(R_odom_from_gimbal, dtype=np.float64).reshape(3, 3)[:, 0]
    forward = _vector3(forward)
    norm = np.linalg.norm(forward)
    if norm <= 1e-12:
        raise ValueError("Invalid barrel direction")
    forward = forward / norm
    cos_pitch = math.hypot(forward[0], forward[1])
    tof = solve_tof_drag(dist_m, bullet_speed_mps, cos_pitch, drag_k)
    displacement = np.array([dist_m * forward[0] / cos_pitch,
                             dist_m * forward[1] / cos_pitch,
                             bullet_speed_mps * forward[2] * tof - 0.5 * G * tof * tof])
    return _vector3(t_odom_from_gimbal) + displacement


def project_point_to_image(p_cam, K, D):
    point = np.asarray(p_cam, dtype=np.float64).reshape(3)
    if not np.isfinite(point).all() or point[2] <= 0.1:
        return None
    pixels, _ = cv2.projectPoints(
        point.reshape(1, 1, 3), np.zeros(3), np.zeros(3),
        np.asarray(K, dtype=np.float64).reshape(3, 3),
        None if D is None or np.size(D) == 0 else np.asarray(D, dtype=np.float64))
    uv = pixels.reshape(2)
    return tuple(uv) if np.isfinite(uv).all() else None


def draw_aim_overlay(bgr_img, K, D, R_cam_from_odom, t_cam_from_odom,
                     R_odom_from_gimbal, t_odom_from_gimbal, target_dict=None,
                     bullet_speed_mps=BULLET_SPEED_MPS):
    """Draw in place on an unscaled camera image and return that image."""
    R_cam_from_odom = np.asarray(R_cam_from_odom, dtype=np.float64).reshape(3, 3)
    t_cam_from_odom = _vector3(t_cam_from_odom)
    height, width = bgr_img.shape[:2]

    def project(point):
        return project_point_to_image(R_cam_from_odom @ point + t_cam_from_odom, K, D)

    def visible(uv):
        return uv is not None and 0 <= uv[0] < width and 0 <= uv[1] < height

    def pixel(uv):
        return tuple(int(round(v)) for v in uv)

    prediction = None
    if not target_dict or not target_dict.get("tracking"):
        status = "NO TRACK"
    elif not target_dict.get("current_match"):
        status = "PREDICTION ONLY - NO CURRENT MATCH"
    else:
        try:
            target = dict(target_dict, origin_odom=t_odom_from_gimbal)
            prediction = predict_aim_point_odom(target, bullet_speed_mps)
        except (KeyError, TypeError, ValueError, OverflowError):
            prediction = None
        status = "PREVIEW UNAVAILABLE"
    if prediction is None:
        cv2.putText(bgr_img, status, (10, 56), cv2.FONT_HERSHEY_SIMPLEX,
                    0.62, (0, 190, 255), 2, cv2.LINE_AA)
        return bgr_img
    aim, current, distance, tof, mode = prediction
    hit = compute_barrel_hit_point_odom(
        R_odom_from_gimbal, t_odom_from_gimbal, distance, bullet_speed_mps)
    hit_uv = project(hit)
    aim_uv = project(aim)
    current_uv = project(current)
    cyan, green = (255, 255, 0), (0, 255, 0)
    if visible(aim_uv) and visible(current_uv):
        if math.dist(aim_uv, current_uv) > 8.0:
            cv2.arrowedLine(bgr_img, pixel(current_uv), pixel(aim_uv), cyan,
                            1, cv2.LINE_AA, tipLength=0.12)
    if visible(hit_uv):
        u, v = pixel(hit_uv)
        cv2.circle(bgr_img, (u, v), 9, green, 2, cv2.LINE_AA)
        cv2.line(bgr_img, (u - 4, v - 4), (u + 4, v + 4), green, 1, cv2.LINE_AA)
        cv2.line(bgr_img, (u - 4, v + 4), (u + 4, v - 4), green, 1, cv2.LINE_AA)
        cv2.putText(bgr_img, "EST", (u + 12, v + 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, green, 1, cv2.LINE_AA)
    if visible(aim_uv):
        u, v = pixel(aim_uv)
        cv2.circle(bgr_img, (u, v), 13, cyan, 2, cv2.LINE_AA)
        for a, b in [((u - 21, v), (u - 7, v)), ((u + 7, v), (u + 21, v)),
                     ((u, v - 21), (u, v - 7)), ((u, v + 7), (u, v + 21))]:
            cv2.line(bgr_img, a, b, cyan, 1, cv2.LINE_AA)
        cv2.circle(bgr_img, (u, v), 2, cyan, -1, cv2.LINE_AA)
        cv2.putText(bgr_img, "AIM", (u + 17, v - 15), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, cyan, 1, cv2.LINE_AA)

    legend = (f"Red:Cam  Yel:Barrel  Grn:EST({bullet_speed_mps:.1f}m/s)  "
              "Cyn:AIM(pred)")
    delta = "--"
    if aim_uv is not None and hit_uv is not None:
        du, dv = (int(round(a - h)) for a, h in zip(aim_uv, hit_uv))
        delta = f"({du:+d},{dv:+d})"
    status = (f"MODEL d={distance:.2f}m ToF={tof * 1000:.0f}ms "
              f"vy={target_dict.get('v_yaw', 0.0):+.2f} [{mode}] dpx={delta}")
    for text, y in [(legend, 56), (status, 78)]:
        cv2.putText(bgr_img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.58, (230, 230, 230), 1, cv2.LINE_AA)
    return bgr_img


def annotate_jpeg(jpeg, camera_info, target, camera_from_gimbal,
                  odom_from_gimbal, bullet_speed_mps=BULLET_SPEED_MPS):
    """Pass through until calibration/TF are ready, including bad JPEGs."""
    if camera_info is None or camera_from_gimbal is None or odom_from_gimbal is None:
        return jpeg
    try:
        K = np.asarray(camera_info["K"], dtype=np.float64).reshape(3, 3)
        D = np.asarray(camera_info["D"], dtype=np.float64)
        if not np.isfinite(K).all() or not np.isfinite(D).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
            return jpeg
        R_cg, t_cg = camera_from_gimbal
        R_og, t_og = odom_from_gimbal
        R_co = R_cg @ R_og.T
        t_co = t_cg - R_co @ t_og
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return jpeg
        draw_aim_overlay(image, K, D,
                         R_co, t_co, R_og, t_og, target, bullet_speed_mps)
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
        return encoded.tobytes() if ok else jpeg
    except (cv2.error, KeyError, TypeError, ValueError, OverflowError):
        return jpeg


def _transform_rt(transform):
    q = transform.rotation
    x, y, z, w = np.asarray([q.x, q.y, q.z, q.w], dtype=np.float64)
    norm2 = x*x + y*y + z*z + w*w
    if not math.isfinite(norm2) or norm2 <= 1e-12:
        raise ValueError("Invalid TF quaternion")
    s = 2.0 / norm2
    rotation = np.array([
        [1 - s*(y*y + z*z), s*(x*y - z*w), s*(x*z + y*w)],
        [s*(x*y + z*w), 1 - s*(x*x + z*z), s*(y*z - x*w)],
        [s*(x*z - y*w), s*(y*z + x*w), 1 - s*(x*x + y*y)]])
    t = transform.translation
    return rotation, _vector3((t.x, t.y, t.z))

latest_jpeg = None
latest_seq = 0
latest_renderer = None
rendered_seq = -1
rendered_jpeg = None
render_lock = threading.Lock()
cond = threading.Condition()
stopping = threading.Event()


def get_preview_frame():
    """Render only on HTTP demand, sharing one JPEG across concurrent viewers.

    Take the newest slot after acquiring the render lock. A slow viewer never
    queues old frames and an idle server never decodes, projects or encodes.
    """
    global rendered_seq, rendered_jpeg
    with render_lock:
        with cond:
            jpeg, seq, render = latest_jpeg, latest_seq, latest_renderer
        if jpeg is None or render is None:
            return jpeg, seq
        if seq != rendered_seq:
            rendered_jpeg = render()
            rendered_seq = seq
        return rendered_jpeg, seq


def create_image_subscriber():
    # Keep ROS and workspace message imports out of standalone math tests.
    from auto_aim_interfaces.msg import Target
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from tf2_ros import Buffer, TransformException, TransformListener

    class ImgSub(Node):
        def __init__(self):
            super().__init__("mjpeg_web_viewer")
            self.state_lock = threading.Lock()
            self.camera_info = None
            self.target = None
            self.target_received = 0.0
            self.target_id = None
            self.spinning = False
            self.center_locked = False
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_subscription(
                CompressedImage, "/detector/result_img/compressed", self.cb,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            # tracker_node.cpp publishes SensorDataQoS: BEST_EFFORT, depth 5.
            self.create_subscription(
                Target, "/tracker/target", self.target_cb, qos_profile_sensor_data)
            # Bringup sets camera_node.use_sensor_data_qos=false: RELIABLE, depth 10.
            self.create_subscription(
                CameraInfo, "/camera_info", self.camera_cb,
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        def camera_cb(self, msg):
            with self.state_lock:
                self.camera_info = {"K": np.array(msg.k).reshape(3, 3),
                                    "D": np.array(msg.d), "frame": msg.header.frame_id}

        def target_cb(self, msg):
            with self.state_lock:
                if (not msg.tracking or msg.id != self.target_id or
                        time.monotonic() - self.target_received > TARGET_STALE_S):
                    self.spinning = False
                    self.center_locked = False
                if msg.tracking:
                    self.spinning, self.center_locked = _spin_state(
                        msg.v_yaw, self.spinning, self.center_locked)
                self.target_id = msg.id
                self.target = {
                    "tracking": msg.tracking, "frame": msg.header.frame_id,
                    # This tracker also publishes tracking=True while coasting.
                    "current_match": bool(getattr(msg, "fire_advice", False)),
                    "position": (msg.position.x, msg.position.y, msg.position.z),
                    "velocity": (msg.velocity.x, msg.velocity.y, msg.velocity.z),
                    "yaw": msg.yaw, "v_yaw": msg.v_yaw, "armors_num": msg.armors_num,
                    "radius_1": msg.radius_1, "radius_2": msg.radius_2, "dz": msg.dz,
                    "spinning": self.spinning, "center_locked": self.center_locked}
                self.target_received = time.monotonic()

        def cb(self, msg):
            global latest_jpeg, latest_seq, latest_renderer
            jpeg = bytes(msg.data)
            with self.state_lock:
                camera = self.camera_info
                target = self.target
                if time.monotonic() - self.target_received > TARGET_STALE_S:
                    target = None
            # Do not reinterpret other frames as gimbal_odom EKF centers.
            if target is not None and target["frame"] != "gimbal_odom":
                target = None
            with cond:
                latest_jpeg = jpeg
                latest_renderer = lambda: self.render_frame(jpeg, msg.header, camera, target)
                latest_seq += 1
                cond.notify_all()

        def render_frame(self, jpeg, header, camera, target):
            camera_frame = header.frame_id
            if camera is not None and camera_frame and camera["frame"] == camera_frame:
                try:
                    camera_tf = self.tf_buffer.lookup_transform(
                        camera_frame, "gimbal_link", Time())
                    try:
                        odom_tf = self.tf_buffer.lookup_transform(
                            "gimbal_odom", "gimbal_link", Time.from_msg(header.stamp))
                    except TransformException:
                        odom_tf = self.tf_buffer.lookup_transform(
                            "gimbal_odom", "gimbal_link", Time())
                    jpeg = annotate_jpeg(jpeg, camera, target,
                                         _transform_rt(camera_tf.transform),
                                         _transform_rt(odom_tf.transform))
                except (TransformException, ValueError):
                    pass  # TF startup/dropout: serve the original JPEG unchanged.
            return jpeg

    return ImgSub()


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        path = self.path.partition("?")[0]
        if path in ("/", "/index.html"):
            html = (
                "<!doctype html><html><head><meta charset=utf-8>"
                "<title>RM Vision Live</title>"
                "<style>body{margin:0;background:#111;display:flex;"
                "justify-content:center;align-items:center;height:100vh;}"
                "img{max-width:100vw;max-height:100vh;object-fit:contain;}</style></head>"
                '<body><img src="/stream"></body></html>'
            ).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return
        if path == "/snapshot":
            frame, _ = get_preview_frame()
            if frame is None:
                self.send_error(503, "Waiting for first camera frame")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(frame)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(frame)
            except (BrokenPipeError, ConnectionResetError):
                pass
            return
        if path == "/stream":
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace; boundary=frame"
            )
            self.end_headers()
            last_sent = -1
            next_frame_at = 0.0
            try:
                while not stopping.is_set():
                    # Wait before taking the newest slot, never buffer frames.
                    if stopping.wait(max(0.0, next_frame_at - time.monotonic())):
                        break
                    with cond:
                        cond.wait_for(lambda: stopping.is_set() or (
                            latest_jpeg is not None and latest_seq != last_sent), timeout=1.0)
                        if stopping.is_set():
                            break
                    next_frame_at = time.monotonic() + 1.0 / PREVIEW_FPS
                    frame, seq = get_preview_frame()
                    if frame is None or seq == last_sent:
                        continue
                    last_sent = seq
                    header = (
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(frame)).encode()
                        + b"\r\n\r\n"
                    )
                    self.wfile.write(header + frame + b"\r\n")
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass
            return
        self.send_error(404)


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException

    cv2.setNumThreads(1)
    rclpy.init()
    node = server = thread = None
    stopping.clear()
    try:
        node = create_image_subscriber()
        server = ThreadedHTTPServer(("0.0.0.0", 8080), Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stopping.set()
        with cond:
            cond.notify_all()
        if server is not None:
            server.shutdown()
            server.server_close()
        if thread is not None:
            thread.join(timeout=2.0)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
