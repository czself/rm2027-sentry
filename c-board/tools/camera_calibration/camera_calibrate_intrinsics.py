#!/usr/bin/env python3
"""相机内参标定 —— 棋盘格法。

标定板: 9 × 6 内角点, 方格 19 mm
用法:
    采集图像到目录后:
        python camera_calibrate_intrinsics.py --image-dir ./calib_images

    实时从摄像头采集:
        python camera_calibrate_intrinsics.py --camera 0 --capture

输出:
    camera_intrinsics.yaml  相机矩阵 + 畸变参数
    reprojection_report.txt 每图重投影误差明细
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

PATTERN_COLS = 9
PATTERN_ROWS = 6
SQUARE_SIZE_M = 0.019

CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

MIN_IMAGES = 15
RECOMMENDED_IMAGES = 25
RMS_OK_PX = 0.5
RMS_ACCEPT_PX = 1.0


def build_object_points():
    """生成 9×6 棋盘格内角点的物理坐标, z=0."""
    pts = np.zeros((PATTERN_COLS * PATTERN_ROWS, 3), np.float32)
    pts[:, :2] = np.mgrid[0:PATTERN_COLS, 0:PATTERN_ROWS].T.reshape(-1, 2)
    pts *= SQUARE_SIZE_M
    return pts


def find_corners(img, pattern_size):
    """检测棋盘角点并做亚像素优化。

    返回:
        (corners, vis): corners 是 (N,1,2) 或 None; vis 是绘制后的 BGR 图。
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ret, corners = cv2.findChessboardCorners(gray, pattern_size, None)
    if not ret:
        return None, cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), CRITERIA)
    vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    cv2.drawChessboardCorners(vis, pattern_size, corners, ret)
    return corners, vis


def process_image_dir(image_dir):
    """从目录读取图像, 返回目标点、角点列表和图像尺寸。"""
    ext = ('.jpg', '.jpeg', '.png', '.bmp', '.tiff')
    paths = sorted(
        p for p in Path(image_dir).iterdir() if p.suffix.lower() in ext
    )
    if len(paths) < MIN_IMAGES:
        print(f"错误: 最少需要 {MIN_IMAGES} 张图片, 当前只有 {len(paths)} 张")
        print(f"       建议采集 {RECOMMENDED_IMAGES}~40 张多姿态图片")
        sys.exit(1)
    print(f"找到 {len(paths)} 张图片")

    obj_points = build_object_points()
    pattern_size = (PATTERN_COLS, PATTERN_ROWS)

    objp_list, imgp_list = [], []
    img_size = None
    failures = []

    os.makedirs("calib_output", exist_ok=True)

    for i, p in enumerate(paths):
        img = cv2.imread(str(p))
        if img is None:
            failures.append(f"{p.name}: 无法读取")
            continue
        if img_size is None:
            img_size = (img.shape[1], img.shape[0])
        corners, vis = find_corners(img, pattern_size)
        if corners is None:
            failures.append(f"{p.name}: 角点未检测到")
        else:
            objp_list.append(obj_points)
            imgp_list.append(corners)
        out = os.path.join("calib_output", f"corners_{i:03d}.jpg")
        cv2.imwrite(out, vis)

    n_found = len(objp_list)
    n_total = len(paths)
    print(f"角点检测: {n_found}/{n_total} 通过 ({100*n_found/max(1,n_total):.0f}%)")
    for f in failures:
        print(f"  跳过: {f}")
    if n_found < MIN_IMAGES:
        print(f"错误: 有效图片 {n_found} < 最低要求 {MIN_IMAGES}")
        sys.exit(1)
    return objp_list, imgp_list, img_size, paths


def calibrate(objp_list, imgp_list, img_size):
    """OpenCV calibrateCamera, 返回重投影误差和结果字典。"""
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
        objp_list, imgp_list, img_size, None, None
    )
    print(f"\n重投影 RMS 误差: {ret:.4f} px")
    if ret <= RMS_OK_PX:
        print(f"  => 优秀 (<={RMS_OK_PX} px)")
    elif ret <= RMS_ACCEPT_PX:
        print(f"  => 可接受 (<={RMS_ACCEPT_PX} px)")
    else:
        print(f"  => 超标 ({RMS_ACCEPT_PX} px), 请检查图像质量或重新采集")

    fx, fy = mtx[0, 0], mtx[1, 1]
    cx, cy = mtx[0, 2], mtx[1, 2]
    w2, h2 = img_size[0] / 2.0, img_size[1] / 2.0
    print(f"\n相机矩阵:")
    print(f"  fx={fx:.2f}  fy={fy:.2f}")
    print(f"  cx={cx:.2f} (中心={w2:.1f}, 偏差={cx-w2:+.1f})")
    print(f"  cy={cy:.2f} (中心={h2:.1f}, 偏差={cy-h2:+.1f})")
    k = dist[0]
    print(f"\n畸变参数: k1={k[0,0]:.6f}, k2={k[0,1]:.6f}, "
          f"p1={k[0,2]:.6f}, p2={k[0,3]:.6f}, k3={k[0,4]:.6f}")
    return ret, mtx, dist, rvecs, tvecs


def per_image_errors(objp_list, imgp_list, rvecs, tvecs, mtx, dist, paths):
    """计算每张图的重投影误差并写出报告。"""
    total_err, count = 0.0, 0
    lines = []
    lines.append("image,mean_px,std_px,max_px")
    for i in range(len(objp_list)):
        pimg, _ = cv2.projectPoints(
            objp_list[i], rvecs[i], tvecs[i], mtx, dist
        )
        err = cv2.norm(imgp_list[i], pimg, cv2.NORM_L2) / len(pimg)
        total_err += err
        count += 1
        name = paths[i].name if i < len(paths) else f"img_{i}"
        lines.append(f"{name},{err:.4f}")
    mean_err = total_err / max(count, 1)
    print(f"\n每图误差已写入 calib_output/reprojection_report.csv")
    print(f"  均值: {mean_err:.4f} px ({count} 张)")
    out = os.path.join("calib_output", "reprojection_report.csv")
    with open(out, "w") as f:
        f.write("\n".join(lines) + "\n")


def save_result(img_size, mtx, dist, rms):
    """保存 YAML 格式标定结果。"""
    import yaml  # pip install pyyaml
    data = {
        "image_width": img_size[0],
        "image_height": img_size[1],
        "pattern_cols": PATTERN_COLS,
        "pattern_rows": PATTERN_ROWS,
        "square_size_m": SQUARE_SIZE_M,
        "camera_matrix": {
            "rows": 3,
            "cols": 3,
            "data": mtx.tolist(),
        },
        "distortion_coefficients": {
            "rows": 1,
            "cols": 5,
            "data": dist.tolist()[0],
        },
        "reprojection_error_rms_px": float(rms),
    }
    out = os.path.join("calib_output", "camera_intrinsics.yaml")
    with open(out, "w") as f:
        yaml.dump(data, f, default_flow_style=False, allow_unicode=True)
    print(f"\n标定结果已保存: {out}")

    # 同时输出一个可直接复制的 ROS camera_info 片段
    fx, fy = mtx[0, 0], mtx[1, 1]
    cx, cy = mtx[0, 2], mtx[1, 2]
    k = dist[0]
    print(f"\n===== ROS camera_info 片段 (可直接粘贴到 .yaml) =====")
    print(f"image_width: {img_size[0]}")
    print(f"image_height: {img_size[1]}")
    print(f"camera_name: rm_camera")
    print(f"camera_matrix:")
    print(f"  rows: 3")
    print(f"  cols: 3")
    print(f"  data: [{fx:.6f}, 0.0, {cx:.6f}, 0.0, {fy:.6f}, {cy:.6f}, 0.0, 0.0, 1.0]")
    print(f"distortion_model: plumb_bob")
    print(f"distortion_coefficients:")
    print(f"  rows: 1")
    print(f"  cols: 5")
    print(f"  data: [{k[0]:.6f}, {k[1]:.6f}, {k[2]:.6f}, {k[3]:.6f}, {k[4]:.6f}]")


def capture_live(camera_id, resolution):
    """实时采集模式：按空格保存，按 q 结束。"""
    cap = cv2.VideoCapture(camera_id)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, resolution[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, resolution[1])

    os.makedirs("calib_images", exist_ok=True)
    idx = 0
    print(f"实时采集模式 (分辨率 {resolution[0]}x{resolution[1]})")
    print("  SPACE = 保存当前帧")
    print("  q     = 结束采集")
    print(f"  图片保存到 calib_images/")
    print()

    while True:
        ret, frame = cap.read()
        if not ret:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ret_cb, corners = cv2.findChessboardCorners(
            gray, (PATTERN_COLS, PATTERN_ROWS), None
        )

        vis = frame.copy()
        h, w = vis.shape[:2]
        cv2.putText(vis, f"Saved: {idx}", (10, h - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(vis, "SPACE=save  q=quit", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        if ret_cb:
            cv2.drawChessboardCorners(
                vis, (PATTERN_COLS, PATTERN_ROWS), corners, ret_cb
            )
            cv2.putText(vis, "DETECTED", (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        cv2.imshow("Camera Calibration Capture", vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord(' ') and ret_cb:
            fname = os.path.join("calib_images", f"calib_{idx:04d}.jpg")
            cv2.imwrite(fname, frame)
            print(f"  [{idx}] 保存: {fname}")
            idx += 1

    cap.release()
    cv2.destroyAllWindows()
    print(f"\n共保存 {idx} 张图片于 calib_images/")
    print(f"如需标定, 运行:")
    print(f"  python camera_calibrate_intrinsics.py --image-dir calib_images")


def main():
    parser = argparse.ArgumentParser(description="相机内参标定")
    parser.add_argument("--image-dir", default="calib_images",
                        help="标定图片目录 (默认 calib_images)")
    parser.add_argument("--camera", type=int, default=0,
                        help="摄像头设备号 (默认 0)")
    parser.add_argument("--capture", action="store_true",
                        help="实时采集模式")
    parser.add_argument("--width", type=int, default=1280,
                        help="图像宽度 (默认 1280)")
    parser.add_argument("--height", type=int, default=720,
                        help="图像高度 (默认 720)")
    args = parser.parse_args()

    if args.capture:
        capture_live(args.camera, (args.width, args.height))
        return

    if not os.path.isdir(args.image_dir):
        print(f"错误: 目录不存在: {args.image_dir}")
        print(f"  使用 --capture 先采集图片")
        sys.exit(1)

    objp_list, imgp_list, img_size, paths = process_image_dir(args.image_dir)
    rms, mtx, dist, rvecs, tvecs = calibrate(objp_list, imgp_list, img_size)
    per_image_errors(objp_list, imgp_list, rvecs, tvecs, mtx, dist, paths)
    save_result(img_size, mtx, dist, rms)

    print("\n使用一张图做去畸变验证...")
    sample = cv2.imread(str(paths[0]))
    if sample is not None:
        undist = cv2.undistort(sample, mtx, dist)
        out = os.path.join("calib_output", "undistorted_sample.jpg")
        cv2.imwrite(out, undist)
        print(f"  去畸变样本: {out}")


if __name__ == "__main__":
    main()