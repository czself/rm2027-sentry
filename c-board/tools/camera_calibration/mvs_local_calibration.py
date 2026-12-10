#!/usr/bin/env python3
"""Local Hikrobot MVS live camera and 9x6 chessboard calibration.

Space toggles sampling; c computes an uninstalled candidate; q exits.
The first local USB camera is used. Raw images and observations are kept.
"""
import argparse
import json
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from ctypes import byref, c_ubyte, cast, POINTER
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

from live_calibration import detect, descriptor, calibrate

sys.path.insert(0, '/opt/MVS/Samples/64/Python/MvImport')
os.environ.setdefault('MVCAM_COMMON_RUNENV', '/opt/MVS/lib')
from MvCameraControl_class import (MvCamera, MV_CC_DEVICE_INFO_LIST,
    MV_CC_DEVICE_INFO, MV_FRAME_OUT, MV_CC_PIXEL_CONVERT_PARAM_EX,
    MVCC_FLOATVALUE,
    MV_USB_DEVICE, MV_ACCESS_Exclusive, MV_TRIGGER_MODE_OFF,
    PixelType_Gvsp_RGB8_Packed)


def check(code, operation):
    if code != 0:
        raise RuntimeError(f'{operation} failed: 0x{code & 0xffffffff:08x}')


def main():
    import tkinter as tk
    from PIL import Image, ImageTk
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', default='tools/camera_calibration/local_sessions')
    p.add_argument('--baseline', default='/tmp/shaobing-existing-camera-info.yaml')
    p.add_argument('--min-sharpness', type=float, default=50.)
    p.add_argument('--max-grid-error', type=float, default=5.0,
                   help='Reject large planar-grid residual (pixels); 0 disables this initial screening')
    p.add_argument('--exposure-us', type=float)
    p.add_argument('--gain', type=float)
    p.add_argument('--compare', help='Candidate camera_info.yaml for a live measurement comparison')
    args = p.parse_args()
    compare_models = None
    if args.compare:
        compare_models = []
        for name, path in [('CURRENT', args.baseline), ('CANDIDATE', args.compare)]:
            data = yaml.safe_load(Path(path).read_text())
            if (data['image_width'], data['image_height']) != (1440, 1080):
                raise ValueError(f'{name} calibration is not 1440x1080')
            compare_models.append((name, np.asarray(data['camera_matrix']['data'],dtype=np.float64).reshape(3,3),
                                   np.asarray(data['distortion_coefficients']['data'],dtype=np.float64)))
    output = Path(args.output) / datetime.now().strftime('session_%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True, exist_ok=False)
    board = {'type': 'chessboard', 'cols': 9, 'rows': 6, 'square_mm': 19,
             'acquisition': 'local Hikrobot MVS SDK'}
    (output / 'board.json').write_text(json.dumps(board, indent=2))
    cv2.setNumThreads(2)
    check(MvCamera.MV_CC_Initialize(), 'MVS initialize')
    cam = None
    grabbing = False
    capture_worker = ThreadPoolExecutor(max_workers=1)
    detection_worker = ThreadPoolExecutor(max_workers=1)
    try:
        devices = MV_CC_DEVICE_INFO_LIST()
        check(MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE, devices), 'enumerate USB cameras')
        if devices.nDeviceNum != 1:
            raise RuntimeError(f'Expected exactly one USB MVS camera, found {devices.nDeviceNum}')
        info = cast(devices.pDeviceInfo[0], POINTER(MV_CC_DEVICE_INFO)).contents
        model = bytes(info.SpecialInfo.stUsb3VInfo.chModelName).split(b'\0')[0].decode(errors='replace')
        serial = bytes(info.SpecialInfo.stUsb3VInfo.chSerialNumber).split(b'\0')[0].decode(errors='replace')
        print('CAMERA', model, serial, 'SESSION', output, flush=True)
        board.update(model=model, serial=serial)
        (output / 'board.json').write_text(json.dumps(board, indent=2))
        cam = MvCamera()
        check(cam.MV_CC_CreateHandle(info), 'create camera handle')
        check(cam.MV_CC_OpenDevice(MV_ACCESS_Exclusive, 0), 'open camera')
        for key, value in [('ExposureTime', args.exposure_us), ('Gain', args.gain)]:
            previous = MVCC_FLOATVALUE()
            code = cam.MV_CC_GetFloatValue(key, previous)
            if code == 0:
                print('CAMERA_SETTING_BEFORE', key, previous.fCurValue, flush=True)
            if value is not None:
                check(cam.MV_CC_SetFloatValue(key, value), f'set {key}')
                print('CAMERA_SETTING_SET', key, value, flush=True)
        check(cam.MV_CC_SetEnumValue('TriggerMode', MV_TRIGGER_MODE_OFF), 'continuous acquisition')
        check(cam.MV_CC_StartGrabbing(), 'start acquisition')
        grabbing = True

        def acquire():
            out = MV_FRAME_OUT()
            code = cam.MV_CC_GetImageBuffer(out, 300)
            if code != 0:
                return None
            try:
                w, h = out.stFrameInfo.nWidth, out.stFrameInfo.nHeight
                buf = (c_ubyte * (w*h*3))()
                conv = MV_CC_PIXEL_CONVERT_PARAM_EX()
                conv.nWidth, conv.nHeight = w, h
                conv.enSrcPixelType = out.stFrameInfo.enPixelType
                conv.pSrcData, conv.nSrcDataLen = out.pBufAddr, out.stFrameInfo.nFrameLen
                conv.enDstPixelType = PixelType_Gvsp_RGB8_Packed
                conv.pDstBuffer, conv.nDstBufferSize = buf, w*h*3
                check(cam.MV_CC_ConvertPixelTypeEx(conv), 'convert frame')
                return cv2.cvtColor(np.frombuffer(buf, np.uint8).reshape(h,w,3), cv2.COLOR_RGB2BGR)
            finally:
                cam.MV_CC_FreeImageBuffer(out)

        root = tk.Tk(); root.title('Hikrobot | LIVE CURRENT vs CANDIDATE' if compare_models else 'Hikrobot local camera | Chessboard 9x6 19mm')
        root.geometry('1100x780+30+30')
        image_label = tk.Label(root, bg='black', fg='white', text='Waiting for MVS camera...')
        image_label.pack(fill='both', expand=True)
        status = tk.StringVar(value='Preview: check focus first. Space starts sampling.')
        tk.Label(root, textvariable=status, font=('Sans', 12), wraplength=1080).pack()
        rec, signatures = [], []
        state = {'sampling': False, 'latest': None, 'future': None, 'future_frame': None,
                 'last_submit': 0., 'last_save': 0., 'reason': 'Show full board',
                 'size': None, 'running': True, 'capture': None,
                 'frames': 0, 'fps_mark': time.monotonic(), 'fps_count': 0, 'fps': 0.}
        obj = np.zeros((54,3), np.float32); obj[:,:2] = np.mgrid[:9,:6].T.reshape(-1,2)*.019

        def toggle(): state['sampling'] = not state['sampling']
        def compare_corners(corners):
            pts=np.asarray(corners,dtype=np.float32).reshape(-1,1,2)
            values=[]
            for name,k,d in compare_models:
                ok,rv,tv=cv2.solvePnP(obj,pts,k,d,flags=cv2.SOLVEPNP_ITERATIVE)
                if not ok:
                    return 'PnP failed'
                rot,_=cv2.Rodrigues(rv)
                center=rot@np.array([.076,.0475,0.])+tv.ravel()
                proj,_=cv2.projectPoints(obj,rv,tv,k,d)
                err=np.linalg.norm(pts.reshape(-1,2)-proj.reshape(-1,2),axis=1)
                values.append(f'{name} range={np.linalg.norm(center):.3f}m RMS={np.sqrt(np.mean(err**2)):.2f}px')
            line=' | '.join(values)
            print('COMPARE',line,flush=True)
            return line
        def calculate():
            state['sampling'] = False
            status.set('Calculating camera parameters, please wait...'); root.update_idletasks()
            try:
                baseline = args.baseline if Path(args.baseline).is_file() else None
                report = calibrate(rec, obj, state['size'], output, board, baseline)
                status.set(f"{report['status']} RMS={report['rms_px']:.3f}px "
                           f"held-out={report['held_out_rms_px']:.3f}px | {output}")
                state['result_until'] = time.monotonic() + 20
                print('RESULT',json.dumps(report),flush=True)
            except Exception as e:
                status.set(str(e)); state['result_until'] = time.monotonic() + 10
        def close():
            state['running'] = False
            root.destroy()
        controls = tk.Frame(root); controls.pack()
        tk.Button(controls,text='Start / Pause (SPACE)',command=toggle).pack(side='left')
        tk.Button(controls,text='Calculate K/D (15+)',command=calculate).pack(side='left')
        tk.Button(controls,text='Close',command=close).pack(side='left')
        root.bind('<space>', lambda e: toggle()); root.bind('c',lambda e: calculate()); root.bind('q',lambda e: close())

        def tick():
            if not state['running']: return
            now=time.monotonic()
            capture=state['capture']
            if capture is None:
                state['capture']=capture_worker.submit(acquire)
            elif capture.done():
                frame=capture.result(); state['capture']=None
                if frame is not None:
                    state['latest']=frame
                    state['frames'] += 1
                    state['fps_count'] += 1
                    if now-state['fps_mark'] >= 3.0:
                        state['fps'] = state['fps_count'] / (now-state['fps_mark'])
                        print(f"FRAME_HEARTBEAT frames={state['frames']} fps={state['fps']:.1f}", flush=True)
                        state['fps_mark'], state['fps_count'] = now, 0
                    if state['size'] is None:
                        print('LIVE',frame.shape[1],frame.shape[0],flush=True)
                        state['size']=(frame.shape[1],frame.shape[0])
            f=state['future']
            if f is not None and f.done():
                corners,sharp=f.result(); frame=state['future_frame']; state['future']=None
                if corners is None:
                    state['reason']='Board not detected: keep all 54 corners visible'
                else:
                    h,w=frame.shape[:2]; sig,area,cell=descriptor(corners,(h,w),9,6)
                    duplicate=any(np.sqrt(np.mean((sig-x)**2))<0.045 for x in signatures)
                    grid=obj[:,:2].reshape(-1,1,2)
                    grid_corners=np.asarray(corners,dtype=np.float32).reshape(-1,1,2)
                    homography,_=cv2.findHomography(grid,grid_corners,0)
                    if homography is None:
                        grid_error=float('inf')
                    else:
                        estimate=cv2.perspectiveTransform(grid,homography)
                        grid_error=float(np.sqrt(np.mean(np.sum((estimate-grid_corners)**2,axis=-1))))
                    state['reason']=f'corners=54 sharpness={sharp:.0f} grid={grid_error:.1f}px area={area:.1%}'
                    if compare_models:
                        state['reason']=compare_corners(corners)+f' | sharpness={sharp:.0f}'
                    elif sharp < args.min_sharpness: state['reason']+=' | BLUR / focus'
                    elif area < .025: state['reason']+=' | board too small'
                    elif args.max_grid_error > 0 and grid_error > args.max_grid_error: state['reason']+=' | GRID ERROR: check board flatness'
                    elif duplicate: state['reason']+=' | change pose'
                    elif state['sampling'] and now-state['last_save']>=1:
                        name=f'view_{len(rec):03d}.png'
                        if not cv2.imwrite(str(output/name),frame): raise RuntimeError('save failed')
                        rec.append({'file':name,'corners':corners.tolist(),'cell':cell,
                                    'sharpness':sharp,'coverage':area,'grid_rms_px':grid_error})
                        signatures.append(sig); state['last_save']=now
                        (output/'observations.json').write_text(json.dumps(rec))
                        state['reason']+=' | SAVED';print('SAVED',len(rec),state['reason'],flush=True)
                    state['corners']=corners; state['corners_at']=now
            if state['latest'] is not None:
                frame=state['latest']; h,w=frame.shape[:2]
                if (w,h)!=state['size']:
                    status.set('Camera resolution changed; restart session'); close(); return
                if (state['sampling'] or compare_models) and state['future'] is None and now-state['last_submit']>.7:
                    state['future_frame']=frame.copy()
                    state['future']=detection_worker.submit(detect,state['future_frame'],9,6)
                    state['last_submit']=now
                vis=frame.copy()
                if state.get('corners') is not None and now-state.get('corners_at',0)<1.0:
                    cv2.drawChessboardCorners(vis,(9,6),state['corners'],True)
                im=Image.fromarray(cv2.cvtColor(vis,cv2.COLOR_BGR2RGB)); im.thumbnail((1060,640))
                photo=ImageTk.PhotoImage(im); image_label.configure(image=photo,text=''); image_label.image=photo
                if now>state.get('result_until',0):
                    cells=len(set(tuple(x['cell']) for x in rec))
                    status.set(f"{'SAMPLING' if state['sampling'] else 'PREVIEW'} | {len(rec)} saved | {cells}/9 regions | {w}x{h} | {state['fps']:.1f} fps\n{state['reason']}")
            root.after(40,tick)
        root.after(20,tick);root.lift();root.mainloop()
    finally:
        capture_worker.shutdown(wait=True)
        detection_worker.shutdown(wait=True)
        if cam is not None:
            if grabbing: cam.MV_CC_StopGrabbing()
            cam.MV_CC_CloseDevice(); cam.MV_CC_DestroyHandle()
        MvCamera.MV_CC_Finalize()


if __name__ == '__main__':
    main()
