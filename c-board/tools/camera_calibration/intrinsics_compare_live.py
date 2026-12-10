#!/usr/bin/env python3
"""Compare two intrinsic models using a real ROS camera image and chessboard.

Read-only with respect to the vision stack. Space saves evidence in a new /tmp
directory. Both models see identical raw image points; display gain is cosmetic.
"""
import argparse
import json
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from datetime import datetime

import cv2
import numpy as np
import yaml


def load_models(current_file, report_file):
    raw = yaml.safe_load(Path(current_file).read_text())
    if (raw['image_width'], raw['image_height']) != (1440, 1080):
        raise ValueError('Existing camera info has unexpected image size')
    candidate = json.loads(Path(report_file).read_text())['filtered']
    return [('CURRENT', np.array(raw['camera_matrix']['data']).reshape(3, 3),
             np.array(raw['distortion_coefficients']['data'])),
            ('CANDIDATE', np.array(candidate['K']), np.array(candidate['D']))]


def analyze(frame, models):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ok, pts = cv2.findChessboardCornersSB(gray, (9, 6), cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    pts = pts.reshape(-1, 1, 2)
    obj = np.zeros((54, 3), np.float32)
    obj[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * 0.019
    results = []
    for name, k, d in models:
        ok, rv, tv = cv2.solvePnP(obj, pts, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        rot, _ = cv2.Rodrigues(rv)
        center = rot @ np.array([0.076, 0.0475, 0.0]) + tv.ravel()
        proj, _ = cv2.projectPoints(obj, rv, tv, k, d)
        delta = np.linalg.norm(pts.reshape(-1, 2) - proj.reshape(-1, 2), axis=1)
        results.append({'model': name, 'center_z_m': float(center[2]),
                        'center_range_m': float(np.linalg.norm(center)),
                        'rms_px': float(np.sqrt(np.mean(delta**2)))})
    mask = np.zeros(gray.shape, np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(pts).astype(np.int32), 255)
    sharpness = float(cv2.Laplacian(gray, cv2.CV_64F)[mask > 0].var())
    return pts, results, sharpness


def main():
    import tkinter as tk
    from PIL import Image as PILImage, ImageTk
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    ap = argparse.ArgumentParser()
    ap.add_argument('--current', required=True)
    ap.add_argument('--report', required=True)
    ap.add_argument('--preview-gain', type=float, default=2.5)
    ap.add_argument('--output', default='/tmp/shaobing-intrinsics-check')
    args = ap.parse_args()
    models = load_models(args.current, args.report)
    output = Path(args.output) / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True, exist_ok=False)
    print('EVIDENCE_DIR', output, flush=True)
    rclpy.init()
    node = rclpy.create_node('shaobing_intrinsics_compare')
    latest = [None, 0.0]

    def on_image(msg):
        if msg.encoding not in ('rgb8', 'bgr8') or (msg.width, msg.height) != (1440, 1080):
            return
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        a = a[:, :msg.width*3].reshape(msg.height, msg.width, 3).copy()
        latest[:] = [cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a,
                     time.monotonic()]

    node.create_subscription(Image, '/image_raw', on_image, qos_profile_sensor_data)
    root = tk.Tk()
    root.title('ShaoBing | Camera Intrinsics Comparison | 9x6 19mm')
    root.geometry('1100x780+30+30')
    pic = tk.Label(root, bg='black', fg='white', text='Waiting for camera ...')
    pic.pack(fill='both', expand=True)
    status = tk.StringVar(value='Waiting for /image_raw')
    tk.Label(root, textvariable=status, font=('Sans', 12), wraplength=1050).pack()
    state = {'future': None, 'last_submit': 0., 'frame': None, 'result': None,
             'result_frame': None, 'result_at': 0., 'stamp': 0., 'count': 0}
    worker = ThreadPoolExecutor(max_workers=1)

    def save():
        if state['result'] is None or time.monotonic() - state['result_at'] > 2.5:
            status.set('No recent detected board: hold board still before saving')
            return
        pts, results, sharp = state['result']
        index = state['count']
        path = output / f'sample_{index:03d}.png'
        if not cv2.imwrite(str(path), state['result_frame']):
            status.set('Could not save evidence')
            return
        record = {'file': path.name, 'models': results, 'sharpness': sharp,
                  'units': 'metres', 'note': 'z is optical axis depth; range is lens to board center; ruler reference is approximate.'}
        with (output / 'samples.jsonl').open('a') as f:
            f.write(json.dumps(record) + '\n')
        state['count'] += 1
        print('SAVED', json.dumps(record), flush=True)

    bar = tk.Frame(root); bar.pack()
    tk.Button(bar, text='Save measurement (SPACE)', command=save).pack(side='left')
    tk.Button(bar, text='Close', command=root.destroy).pack(side='left')
    root.bind('<space>', lambda event: save())

    def tick():
        rclpy.spin_once(node, timeout_sec=0)
        frame, stamp = latest
        now = time.monotonic()
        if frame is not None and stamp != state['stamp']:
            state['stamp'] = stamp
            f = state['future']
            if f is not None and f.done():
                state['result'] = f.result()
                state['result_frame'] = state['frame']
                state['result_at'] = now
                state['future'] = None
                if state['result']:
                    print('MEASURE',json.dumps(state['result'][1]),'sharpness',round(state['result'][2],1),flush=True)
            if state['future'] is None and now - state['last_submit'] > 0.5:
                state['frame'] = frame.copy()
                state['future'] = worker.submit(analyze, state['frame'], models)
                state['last_submit'] = now
            vis = cv2.convertScaleAbs(frame, alpha=args.preview_gain)
            if state['result'] and now - state['result_at'] < 2:
                pts, results, sharp = state['result']
                cv2.drawChessboardCorners(vis, (9,6), pts, True)
                lines = [f"{r['model']}: depth {r['center_z_m']:.3f} m | range {r['center_range_m']:.3f} m | RMS {r['rms_px']:.2f} px" for r in results]
                status.set('  |  '.join(lines) + f'\nSharpness {sharp:.0f} | saved {state["count"]} | Hold still; use ruler to measure distance')
            else:
                status.set('Board not detected yet: show all 54 corners and hold still')
            im = PILImage.fromarray(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)); im.thumbnail((1060, 640))
            photo = ImageTk.PhotoImage(im); pic.configure(image=photo, text=''); pic.image = photo
        elif now - stamp > 3:
            status.set('No image received for >3 seconds')
        root.after(40, tick)
    root.after(20, tick); root.lift(); root.mainloop()
    worker.shutdown(wait=False); node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
