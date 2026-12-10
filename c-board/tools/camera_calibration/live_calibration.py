#!/usr/bin/env python3
"""Live calibration from the MVS-backed /image_raw topic; no second camera open.

The physical board is 9x6 INNER corners with 19 mm squares by default.
PNG images, observations, camera_info YAML and honest per-corner RMS are saved
in a new session directory. Existing camera configuration is never overwritten.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml


def detect(frame, cols, rows):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    # Downscaled search avoids long full-resolution searches on empty scenes.
    scale = min(1.0, 900.0 / frame.shape[1])
    small = cv2.resize(gray, None, fx=scale, fy=scale)
    found, corners = cv2.findChessboardCorners(
        small, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH |
        cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
    if not found:
        return None, 0.0
    corners /= scale
    corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1),
                              (cv2.TERM_CRITERIA_EPS |
                               cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    mask = np.zeros(gray.shape, np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(corners).astype(np.int32), 255)
    sharpness = float(cv2.Laplacian(gray, cv2.CV_64F)[mask > 0].var())
    return corners, sharpness


def descriptor(corners, size, cols, rows):
    h, w = size
    grid = corners.reshape(rows, cols, 2)
    quad = np.array([grid[0, 0], grid[0, -1], grid[-1, -1], grid[-1, 0]])
    normalized = quad / [w, h]
    # Pose signature includes position, scale, in-plane angle and perspective.
    center = normalized.mean(axis=0)
    area = abs(cv2.contourArea(quad.astype(np.float32))) / (w * h)
    cell = (min(2, int(center[0] * 3)), min(2, int(center[1] * 3)))
    return normalized, area, cell


def reprojection(objects, points, k, d, rvecs=None, tvecs=None):
    per_view, all_errors = [], []
    for i, (obj, pts) in enumerate(zip(objects, points)):
        if rvecs is None:
            ok, rv, tv = cv2.solvePnP(obj, pts, k, d)
            if not ok:
                raise RuntimeError('Validation pose estimation failed')
        else:
            rv, tv = rvecs[i], tvecs[i]
        projected, _ = cv2.projectPoints(obj, rv, tv, k, d)
        errors = np.linalg.norm(pts.reshape(-1, 2) - projected.reshape(-1, 2), axis=1)
        all_errors.extend(errors.tolist())
        per_view.append({'rms_px': float(np.sqrt(np.mean(errors ** 2))),
                         'max_px': float(errors.max())})
    return float(np.sqrt(np.mean(np.square(all_errors)))), per_view


def calibrate(records, object_points, size, output, board, baseline=None):
    if len(records) < 15:
        raise ValueError('Need at least 15 distinct accepted views')
    objects = [object_points.copy() for _ in records]
    points = [np.array(r['corners'], np.float32).reshape(-1, 1, 2) for r in records]
    # Reserve every fifth view before fitting, to check generalization.
    train = [i for i in range(len(records)) if i % 5 != 0]
    valid = [i for i in range(len(records)) if i % 5 == 0]
    _, kt, dt, _, _ = cv2.calibrateCamera(
        [objects[i] for i in train], [points[i] for i in train], size, None, None)
    holdout, _ = reprojection([objects[i] for i in valid],
                             [points[i] for i in valid], kt, dt)
    rms, k, d, rv, tv = cv2.calibrateCamera(objects, points, size, None, None)
    measured, per_view = reprojection(objects, points, k, d, rv, tv)
    if not np.isfinite(k).all() or not np.isfinite(d).all() or min(k[0, 0], k[1, 1]) <= 0:
        raise ValueError('Invalid calibration result')
    cells = sorted(set(tuple(r['cell']) for r in records))
    report = {'board': board, 'opencv': cv2.__version__, 'size': size,
              'views': len(records), 'covered_cells': cells,
              'rms_px': float(rms), 'recomputed_rms_px': measured,
              'held_out_rms_px': holdout,
              'status': 'CANDIDATE' if rms <= 0.5 and holdout <= 0.8 and len(cells) >= 6
              else 'NEEDS_REVIEW',
              'note': 'RMS thresholds are project heuristics; inspect coverage and independent distance tests.',
              'per_view': [dict(file=r['file'], **e) for r, e in zip(records, per_view)]}
    if baseline:
        old = yaml.safe_load(Path(baseline).read_text())
        ko = np.array(old['camera_matrix']['data']).reshape(3, 3)
        do = np.array(old['distortion_coefficients']['data'])
        if (old['image_width'], old['image_height']) == size:
            report['existing_intrinsics_rms_px'], _ = reprojection(objects, points, ko, do)
    def mat(a):
        return {'rows': a.shape[0], 'cols': a.shape[1], 'data': a.ravel().tolist()}
    info = {'image_width': size[0], 'image_height': size[1], 'camera_name': 'hik_calibrated',
            'distortion_model': 'plumb_bob', 'camera_matrix': mat(k),
            'distortion_coefficients': mat(d.reshape(1, -1)),
            'rectification_matrix': mat(np.eye(3)),
            'projection_matrix': mat(np.column_stack((k, np.zeros(3))))}
    (output / 'camera_info.yaml').write_text(yaml.safe_dump(info, sort_keys=False))
    (output / 'report.json').write_text(json.dumps(report, indent=2))
    return report


def main():
    import tkinter as tk
    from PIL import Image as PILImage, ImageTk
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--topic', default='/image_raw')
    parser.add_argument('--cols', type=int, default=9)
    parser.add_argument('--rows', type=int, default=6)
    parser.add_argument('--square-mm', type=float, default=19)
    parser.add_argument('--baseline')
    parser.add_argument('--min-sharpness', type=float, default=50.0)
    parser.add_argument('--max-views', type=int, default=80)
    parser.add_argument('--preview-only', action='store_true')
    parser.add_argument('--preview-gain', type=float, default=1.0,
                        help='Display-only brightness multiplier; saved images stay unchanged')
    parser.add_argument('--resume', help='Existing calibration session directory')
    args = parser.parse_args()
    if args.cols < 3 or args.rows < 3 or args.square_mm <= 0:
        parser.error('Invalid board dimensions')
    output = Path(args.resume) if args.resume else Path(args.output) / datetime.now().strftime('session_%Y%m%d_%H%M%S_%f')
    if args.resume:
        if not (output / 'board.json').is_file():
            parser.error('Resume directory is missing board.json')
    else:
        output.mkdir(parents=True, exist_ok=False)
    obj = np.zeros((args.cols * args.rows, 3), np.float32)
    obj[:, :2] = np.mgrid[:args.cols, :args.rows].T.reshape(-1, 2) * args.square_mm / 1000
    board = {'type': 'chessboard', 'cols': args.cols, 'rows': args.rows,
             'square_mm': args.square_mm, 'source': args.topic,
             'acquisition': 'ros2_hik_camera/MVS SDK'}
    if args.resume:
        previous = json.loads((output / 'board.json').read_text())
        if any(previous.get(k) != board[k] for k in ('type', 'cols', 'rows', 'square_mm')):
            parser.error('Resume board does not match current board settings')
    else:
        (output / 'board.json').write_text(json.dumps(board, indent=2))
    rclpy.init()
    node = rclpy.create_node('shaobing_live_calibration')
    latest = [None, 0.0]

    def receive(msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        frame = raw[:, :msg.width * 3].reshape(msg.height, msg.width, 3).copy()
        latest[:] = [cv2.cvtColor(frame, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8'
                     else frame, time.monotonic()]
        if not getattr(receive, 'seen', False):
            print(f'LIVE FRAME {msg.width}x{msg.height} {msg.encoding}', flush=True)
            receive.seen = True

    node.create_subscription(Image, args.topic, receive, qos_profile_sensor_data)
    root = tk.Tk()
    root.title('Shaobing - LIVE HIK Camera Calibration - 9x6 / 19mm')
    root.geometry('1100x780+30+30')
    label = tk.Label(root, text='Waiting for /image_raw ...', bg='black', fg='white')
    label.pack(fill='both', expand=True)
    status = tk.StringVar(value='Waiting for camera')
    tk.Label(root, textvariable=status, font=('Sans', 13), wraplength=1050).pack()
    observations = output / 'observations.json'
    records = json.loads(observations.read_text()) if args.resume and observations.exists() else []
    size = None
    signatures = []
    if records:
        image = cv2.imread(str(output / records[0]['file']))
        if image is None:
            parser.error('Saved image missing; cannot resume')
        height, width = image.shape[:2]
        size = (width, height)
        signatures = [descriptor(np.array(r['corners'], np.float32), (height, width), args.cols, args.rows)[0] for r in records]
    state = {'auto': not args.preview_only, 'last_save': 0.0, 'last_frame': 0.0, 'size': size}
    worker = ThreadPoolExecutor(max_workers=1)
    detection = {'future': None, 'frame': None, 'last_submit': 0.0, 'corners': None,
                 'reason': 'Show the complete board; avoid glare and hold still'}

    def pause():
        state['auto'] = not state['auto']

    def calculate():
        state['auto'] = False
        status.set('Calculating; please wait ...')
        root.update_idletasks()
        try:
            report = calibrate(records, obj, state['size'], output, board, args.baseline)
            status.set(f"{report['status']}: RMS={report['rms_px']:.3f}px; "
                       f"held-out={report['held_out_rms_px']:.3f}px; saved {output}")
            print(json.dumps(report), flush=True)
        except Exception as exc:
            status.set(str(exc))
        state['result_until'] = time.monotonic() + 15

    buttons = tk.Frame(root)
    buttons.pack()
    tk.Button(buttons, text='Pause / Resume sampling', command=pause).pack(side='left')
    tk.Button(buttons, text='Calculate K / D (15+ views)', command=calculate).pack(side='left')
    tk.Button(buttons, text='Close', command=root.destroy).pack(side='left')

    def tick():
        rclpy.spin_once(node, timeout_sec=0)
        frame, stamp = latest
        now = time.monotonic()
        if frame is not None and stamp != state['last_frame']:
            state['last_frame'] = stamp
            h, w = frame.shape[:2]
            reason = detection['reason']
            vis = cv2.convertScaleAbs(frame, alpha=args.preview_gain) if args.preview_gain != 1.0 else frame.copy()
            future = detection['future']
            corners, sharp = None, 0.0
            if future is not None and future.done():
                corners, sharp = future.result()
                detection['future'] = None
                detection['corners'] = corners
                detection['result_frame'] = detection['frame']
                if corners is None:
                    reason = 'Board not detected: show all corners and avoid glare'
                    detection['reason'] = reason
            if detection['future'] is None and now - detection['last_submit'] >= 0.4:
                detection['frame'] = frame.copy()
                detection['future'] = worker.submit(detect, detection['frame'], args.cols, args.rows)
                detection['last_submit'] = now
            if detection['corners'] is not None:
                cv2.drawChessboardCorners(vis, (args.cols, args.rows), detection['corners'], True)
            if corners is not None:
                signature, area, cell = descriptor(corners, (h, w), args.cols, args.rows)
                duplicate = any(np.sqrt(np.mean((signature - old) ** 2)) < 0.045
                                for old in signatures)
                reason = f'Corners={len(corners)} Sharpness={sharp:.0f} Area={area:.1%}'
                if sharp < args.min_sharpness:
                    reason += ' | BLUR: hold still / focus'
                elif area < 0.025:
                    reason += ' | Too far: move closer'
                elif duplicate:
                    reason += ' | Duplicate: change position / tilt / distance'
                elif state['size'] and state['size'] != (w, h):
                    reason += ' | Resolution changed: start a new session'
                elif state['auto'] and now - state['last_save'] >= 1.0 and len(records) < args.max_views:
                    name = f'view_{len(records):03d}.png'
                    if not cv2.imwrite(str(output / name), detection['result_frame']):
                        raise RuntimeError('Could not save image')
                    records.append({'file': name, 'corners': corners.tolist(), 'cell': cell,
                                    'sharpness': sharp, 'coverage': area})
                    signatures.append(signature)
                    state['size'], state['last_save'] = (w, h), now
                    (output / 'observations.json').write_text(json.dumps(records))
                    print(f'SAVED {len(records)} {name} {reason}', flush=True)
                    reason += ' | SAVED'
                detection['reason'] = reason
                print(reason, flush=True)
            if now > state.get('result_until', 0):
                cells = len(set(tuple(r['cell']) for r in records))
                status.set(f"{'AUTO' if state['auto'] else 'PAUSED'} | {len(records)}/{args.max_views} saved | "
                           f"coverage {cells}/9 cells | {w}x{h}\n{reason}")
            rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
            picture = PILImage.fromarray(rgb)
            picture.thumbnail((1060, 650))
            photo = ImageTk.PhotoImage(picture)
            label.configure(image=photo, text='')
            label.image = photo
        elif now - stamp > 3:
            status.set('No camera frames for >3s; check camera_node')
        root.after(40, tick)

    root.after(20, tick)
    root.lift()
    root.mainloop()
    worker.shutdown(wait=False)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
