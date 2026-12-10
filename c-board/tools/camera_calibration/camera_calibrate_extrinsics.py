#!/usr/bin/env python3
"""相机到云台的外参标定 —— hand-eye calibration。

将棋盘格固定在墙上。在不同云台 Yaw/Pitch 角度拍摄棋盘，每张图记录 IMU 角度。

原理:
    棋盘在相机坐标系的位置 ← solvePnP(内参, 棋盘物理点, 图像角点)
    云台在世界系的姿态 ← 记录 Yaw/Pitch (假定 roll=0)
    相机在云台系的安装位姿 ← 多组 hand-eye calibration 求解

输出:
    camera_to_gimbal.yaml  translation_m + rotation_rpy_rad
    可直接填入 rm_vision_bringup 的 gimbal2camera 参数。

用法:

    python camera_calibrate_extrinsics.py                  \\
        --intrinsics calib_output/camera_intrinsics.yaml   \\
        --poses poses.csv

   poses.csv 格式:
        image,yaw_deg,pitch_deg
        pose_00.jpg,0.0,0.0
        pose_01.jpg,30.0,0.0
        ...

   或者接入 IMU 遥测串口自动记录角度:
        python camera_calibrate_extrinsics.py                  \\
            --intrinsics calib_output/camera_intrinsics.yaml   \\
            --imu-serial /dev/ttyUSB0                          \\
            --capture
"""

import argparse
import csv
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

PATTERN_COLS = 9
PATTERN_ROWS = 6
SQUARE_SIZE_M = 0.019

CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

MIN_POSES = 5
RECOMMENDED_POSES = 15

DEG2RAD = np.pi / 180.0
RAD2DEG = 180.0 / np.pi


def build_object_points():
    pts = np.zeros((PATTERN_COLS * PATTERN_ROWS, 3), np.float32)
    pts[:, :2] = np.mgrid[0:PATTERN_COLS, 0:PATTERN_ROWS].T.reshape(-1, 2)
    pts *= SQUARE_SIZE_M
    return pts


def load_intrinsics(path):
    """从 YAML 加载 camera_matrix 和 dist_coeffs."""
    import yaml
    with open(path, "r") as f:
        d = yaml.safe_load(f)
    mtx = np.array(d["camera_matrix"]["data"]).reshape(3, 3)
    dist = np.array(d["distortion_coefficients"]["data"]).reshape(1, 5)
    return mtx, dist


def pnp_chessboard(img, mtx, dist):
    """求解棋盘在相机坐标系下的位姿 (R, t) —— solvePnP 返回 camera→board."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ret, corners = cv2.findChessboardCorners(
        gray, (PATTERN_COLS, PATTERN_ROWS), None
    )
    if not ret:
        return None, None
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), CRITERIA)
    objp = build_object_points()
    ret, rvec, tvec = cv2.solvePnP(objp, corners, mtx, dist)
    R_cam2board, _ = cv2.Rodrigues(rvec)
    t_cam2board = tvec.reshape(3)
    return R_cam2board, t_cam2board


def gimbal_rotation_matrix(yaw_deg, pitch_deg):
    """从 Yaw/Pitch 角度计算 gimbal_link 在世界系中的旋转矩阵。

    约定: gimbal_link 在零位时 X=正前, Z=向上。
    Yaw 绕 Z 轴, Pitch 绕 Y 轴 (随 Yaw 旋转后的 Y')。
    """
    yaw = yaw_deg * DEG2RAD
    pitch = pitch_deg * DEG2RAD
    R_yaw = R.from_euler("z", yaw).as_matrix()
    R_pitch = R.from_euler("y", pitch).as_matrix()
    return R_yaw @ R_pitch


def hand_eye_solve(poses_data, method=cv2.CALIB_HAND_EYE_TSAI):
    """多组 hand-eye 求解 camera_optical_frame → gimbal_link 的变换。

    poses_data: [(R_cam2board, t_cam2board, yaw_deg, pitch_deg), ...]

    问题形式 AX = XB:
    - A: gimbal 相对运动 (从 pose_i 到 pose_j 的旋转)
    - B: 相机观测到的相对运动 (从 pose_i 到 pose_j 的棋盘观测变化)
    - X: 相机在云台系中的安装位姿 (待求)

    实际上更直观的公式:
    T_cam_in_gimbal 是把 camera_optical_frame 映射到 gimbal_link 的变换。
    对任意一个棋盘角点 P_world:
      P_board = P_world (棋盘在世界系)
      在云台系零位: P_gimbal = R_gimbal^T * P_world
      在相机系: P_cam = R_cam2board * P_board + t_cam2board

    我们需要 T_cam_in_gimbal 使得:
      P_gimbal = R_cam_in_gimbal * P_cam + t_cam_in_gimbal

    由于 P_board 也未知, 采用多姿态优化求解。
    """
    n = len(poses_data)
    if n < 2:
        raise ValueError("至少需要 2 组姿态")

    R_gripper2base = []
    t_gripper2base = []
    R_target2cam = []
    t_target2cam = []

    for i, j in [(k, k + 1) for k in range(n - 1)]:
        Ri = gimbal_rotation_matrix(poses_data[i][2], poses_data[i][3])
        Rj = gimbal_rotation_matrix(poses_data[j][2], poses_data[j][3])

        # A: gimbal relative motion (from i to j)
        A_R = Rj.T @ Ri
        A_t = np.zeros(3)  # gimbal_link rotates about origin

        # B: camera observation relative motion
        # board_in_cam_i = R_i_c2b * P + t_i_c2b
        # board_in_cam_j = R_j_c2b * P + t_j_c2b
        # board relative motion in camera frame:
        B_R = poses_data[j][0] @ poses_data[i][0].T
        B_t = poses_data[j][1] - B_R @ poses_data[i][1]

        R_gripper2base.append(A_R)
        t_gripper2base.append(A_t)
        R_target2cam.append(B_R)
        t_target2cam.append(B_t)

    R_g2b = np.array(R_gripper2base)
    t_g2b = np.array(t_gripper2base)
    R_t2c = np.array(R_target2cam)
    t_t2c = np.array(t_target2cam)

    R_cam2gimbal, t_cam2gimbal = cv2.calibrateHandEye(
        R_g2b, t_g2b, R_t2c, t_t2c, method=method
    )
    return R_cam2gimbal, t_cam2gimbal


def optimize_extrinsics(poses_data, R_init, t_init):
    """对初解做非线性优化, 最小化重投影误差。

    优化变量: 相机在云台系的旋转(rvec)和平移(tvec),
              棋盘在世界系的位置(用第一帧的观测+初解推算)
    """
    from scipy.optimize import least_squares

    n = len(poses_data)
    objp = build_object_points()
    n_pts = len(objp)

    def params_to_R_t(p):
        rvec = p[:3]
        tvec = p[3:6]
        R_c2g, _ = cv2.Rodrigues(rvec)
        return R_c2g, tvec

    def R_t_to_params(R_c2g, t_c2g):
        rvec, _ = cv2.Rodrigues(R_c2g)
        return np.concatenate([rvec.ravel(), t_c2g.ravel()])

    # 初始值: 外参 + 棋盘在世界系的位置
    init = R_t_to_params(R_init, t_init)

    def residuals(params):
        R_c2g, t_c2g = params_to_R_t(params)

        # 使用第一帧推算棋盘在世界系的位置
        R_c2b_0 = poses_data[0][0]
        t_c2b_0 = poses_data[0][1]
        R_gimbal_0 = gimbal_rotation_matrix(poses_data[0][2], poses_data[0][3])

        # board in world = gimbal_0 * (R_c2g * cam_sees_board + t_c2g)
        R_board_in_world = R_gimbal_0 @ R_c2g @ R_c2b_0
        t_board_in_world = R_gimbal_0 @ (R_c2g @ t_c2b_0 + t_c2g)

        errs = []
        for i in range(n):
            R_c2b = poses_data[i][0]
            t_c2b = poses_data[i][1]
            R_g = gimbal_rotation_matrix(poses_data[i][2], poses_data[i][3])

            # 预测: camera 应该观测到的棋盘位姿
            R_c2b_pred = R_c2g.T @ R_g.T @ R_board_in_world
            t_c2b_pred = R_c2g.T @ (R_g.T @ t_board_in_world - t_c2g)

            # 误差: 棋盘点在 camera 系下的 3D 位置误差
            for k in range(n_pts):
                p_pred = R_c2b_pred @ objp[k] + t_c2b_pred
                p_obs = R_c2b @ objp[k] + t_c2b
                errs.extend((p_obs - p_pred).tolist())

        return np.array(errs)

    result = least_squares(residuals, init, method="lm", max_nfev=2000)
    R_opt, t_opt = params_to_R_t(result.x)
    return R_opt, t_opt


def rotation_to_rpy(R_mat):
    """旋转矩阵 → RPY (rad)."""
    rpy = R.from_matrix(R_mat).as_euler("xyz", degrees=False)
    return rpy[0], rpy[1], rpy[2]


def test_poses():
    """推荐的 gimbal 姿态序列 (Yaw, Pitch 角度)。"""
    poses = []
    for yaw in [-30, -15, 0, 15, 30]:
        for pitch in [-15, 0, 15]:
            poses.append((yaw, pitch))
    # 再加一些非均匀采样
    for yaw in [-20, -10, 10, 20]:
        for pitch in [-10, -5, 5, 10]:
            poses.append((yaw, pitch))
    return poses


def load_poses_csv(path):
    """从 CSV 加载姿态列表。列: image, yaw_deg, pitch_deg"""
    rows = []
    with open(path, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append((
                row["image"],
                float(row["yaw_deg"]),
                float(row["pitch_deg"]),
            ))
    return rows


def process_poses(pose_rows, mtx, dist):
    """处理每张图, 返回 solves 列表。"""
    objp = build_object_points()
    solves = []
    failures = []

    for fname, yaw, pitch in pose_rows:
        img = cv2.imread(fname)
        if img is None:
            failures.append(f"{fname}: 无法读取")
            continue
        R_c2b, t_c2b = pnp_chessboard(img, mtx, dist)
        if R_c2b is None:
            failures.append(f"{fname}: PnP 失败")
            continue
        solves.append((R_c2b, t_c2b, yaw, pitch))
        # 计算重投影误差
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(
            gray, (PATTERN_COLS, PATTERN_ROWS), None
        )
        if ret:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), CRITERIA)
            rvec, _ = cv2.Rodrigues(R_c2b)
            pimg, _ = cv2.projectPoints(objp, rvec, t_c2b, mtx, dist)
            # OpenCV 5 下 corners 与 pimg 的形状/通道可能不同，统一成 Nx2 float32
            _c = np.asarray(corners, dtype=np.float32).reshape(-1, 2)
            _p = np.asarray(pimg, dtype=np.float32).reshape(-1, 2)
            err = cv2.norm(_c, _p, cv2.NORM_L2) / len(_p)
            print(f"  {fname}: yaw={yaw:+.0f} pitch={pitch:+.0f}  "
                  f"PnP重投影={err:.3f}px  "
                  f"t=[{t_c2b[0]:.3f},{t_c2b[1]:.3f},{t_c2b[2]:.3f}]m")

    for f in failures:
        print(f"  跳过: {f}")
    return solves


def capture_with_imu(camera_id, serial_port, mtx, dist, width, height):
    """通过 IMU 遥测获取 Yaw/Pitch, 手动拍摄棋盘。

    读取下位机遥测帧获取当前 Yaw/Pitch, 按空格保存当前帧。
    遥测帧格式: 5A 12 ... (22 字节, 含 roll/pitch/yaw 各 4B float)
    """
    import serial

    cap = cv2.VideoCapture(camera_id)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    ser = serial.Serial(serial_port, 921600, timeout=0.1)
    os.makedirs("extrinsic_images", exist_ok=True)

    idx = 0
    yaw_deg, pitch_deg = 0.0, 0.0
    print(f"外参标定采集模式")
    print(f"  SPACE = 保存当前帧 (记录 Yaw={yaw_deg:.1f}, Pitch={pitch_deg:.1f})")
    print(f"  q     = 结束采集")
    print()

    while True:
        # 读取遥测
        try:
            raw = ser.read(256)
            # 遥测帧: 5A 12 [roll:4B][pitch:4B][yaw:4B]...[CRC]
            for i in range(len(raw) - 6):
                if raw[i] == 0x5A and raw[i + 1] == 18:
                    roll, pitch, yaw = struct.unpack(
                        "<fff", raw[i + 2:i + 14]
                    )
                    yaw_deg = yaw
                    pitch_deg = pitch
        except Exception:
            pass

        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ret_cb, corners = cv2.findChessboardCorners(
            gray, (PATTERN_COLS, PATTERN_ROWS), None
        )

        vis = frame.copy()
        h, w = vis.shape[:2]
        cv2.putText(vis, f"Saved: {idx}", (10, h - 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(vis, f"Yaw={yaw_deg:.1f} Pitch={pitch_deg:.1f}",
                    (10, h - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.putText(vis, "SPACE=save  q=quit", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        if ret_cb and mtx is not None:
            cv2.drawChessboardCorners(
                vis, (PATTERN_COLS, PATTERN_ROWS), corners, ret_cb
            )
            cv2.putText(vis, "CHESSBOARD DETECTED", (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        cv2.imshow("Extrinsic Calibration Capture", vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord(' '):
            ts = datetime.now().strftime("%H%M%S")
            fname = f"extrinsic_{idx:03d}_{ts}.jpg"
            fpath = os.path.join("extrinsic_images", fname)
            cv2.imwrite(fpath, frame)
            with open("extrinsic_images/poses.csv", "a") as f:
                if idx == 0:
                    f.write("image,yaw_deg,pitch_deg\n")
                f.write(f"{fname},{yaw_deg:.2f},{pitch_deg:.2f}\n")
            print(f"  [{idx}] {fname}  Yaw={yaw_deg:.1f}  Pitch={pitch_deg:.1f}")
            idx += 1

    cap.release()
    cv2.destroyAllWindows()
    if ser:
        ser.close()
    print(f"\n共保存 {idx} 帧, poses 写入 extrinsic_images/poses.csv")
    print(f"标定命令:")
    print(f"  python camera_calibrate_extrinsics.py \\")
    print(f"    --intrinsics calib_output/camera_intrinsics.yaml \\")
    print(f"    --poses extrinsic_images/poses.csv")


def save_result(R_c2g, t_c2g, output_path):
    """保存外参标定结果。"""
    import yaml

    rpy = R.from_matrix(R_c2g).as_euler("xyz", degrees=False)
    data = {
        "camera_to_gimbal": {
            "description": (
                "camera_optical_frame → gimbal_link 的固定变换。"
            ),
            "translation_m": t_c2g.tolist(),
            "rotation_rpy_rad": rpy.tolist(),
            "rotation_rpy_deg": [float(v * RAD2DEG) for v in rpy],
        },
    }
    os.makedirs("calib_output", exist_ok=True)
    out = os.path.join("calib_output", output_path)
    with open(out, "w") as f:
        yaml.dump(data, f, default_flow_style=False, allow_unicode=True)

    # 同时输出 launch_params.yaml 可直接粘贴的片段
    print(f"\n===== launch_params.yaml gimbal2camera 片段 =====")
    print(f"gimbal2camera:")
    print(f"  xyz: [{t_c2g[0]:.4f}, {t_c2g[1]:.4f}, {t_c2g[2]:.4f}]")
    print(f"  rpy: [{rpy[0]:.6f}, {rpy[1]:.6f}, {rpy[2]:.6f}]  # rad")
    print(f"\n  对应角度: roll={rpy[0]*RAD2DEG:.2f}°  "
          f"pitch={rpy[1]*RAD2DEG:.2f}°  yaw={rpy[2]*RAD2DEG:.2f}°")

    print(f"\n结果已保存: {out}")


def main():
    parser = argparse.ArgumentParser(description="相机外参标定 (hand-eye)")
    parser.add_argument("--intrinsics", required=True,
                        help="内参 YAML (camera_intrinsics.yaml)")
    parser.add_argument("--poses", default="extrinsic_images/poses.csv",
                        help="姿态 CSV (image, yaw_deg, pitch_deg)")
    parser.add_argument("--capture", action="store_true",
                        help="实时采集模式")
    parser.add_argument("--imu-serial", default="/dev/ttyUSB0",
                        help="IMU 遥测串口 (默认 /dev/ttyUSB0)")
    parser.add_argument("--camera", type=int, default=0,
                        help="摄像头设备号 (默认 0)")
    parser.add_argument("--width", type=int, default=1280,
                        help="图像宽度 (默认 1280)")
    parser.add_argument("--height", type=int, default=720,
                        help="图像高度 (默认 720)")
    args = parser.parse_args()

    mtx, dist = load_intrinsics(args.intrinsics)
    print(f"内参加载: fx={mtx[0,0]:.1f} fy={mtx[1,1]:.1f} "
          f"cx={mtx[0,2]:.1f} cy={mtx[1,2]:.1f}")

    if args.capture:
        capture_with_imu(args.camera, args.imu_serial, mtx, dist,
                         args.width, args.height)
        return

    if not os.path.exists(args.poses):
        print(f"错误: poses 文件不存在: {args.poses}")
        print(f"  请先准备姿态 CSV 或使用 --capture 采集")
        print(f"\n  推荐采集姿态序列:")
        for yaw, pitch in test_poses():
            print(f"    Yaw={yaw:+4.0f}  Pitch={pitch:+3.0f}")
        sys.exit(1)

    pose_rows = load_poses_csv(args.poses)
    print(f"加载 {len(pose_rows)} 组姿态")

    print("\nPnP 求解中...")
    solves = process_poses(pose_rows, mtx, dist)

    if len(solves) < MIN_POSES:
        print(f"\n错误: 有效姿态 {len(solves)} < {MIN_POSES}")
        sys.exit(1)
    print(f"\n有效姿态: {len(solves)} 组")

    print("\nHand-Eye 标定 (Tsai 方法)...")
    R_c2g, t_c2g = hand_eye_solve(solves, method=cv2.CALIB_HAND_EYE_TSAI)
    rpy_init = R.from_matrix(R_c2g).as_euler("xyz", degrees=False)
    print(f"  初解: t=[{t_c2g[0]:.4f},{t_c2g[1]:.4f},{t_c2g[2]:.4f}]m  "
          f"rpy=[{rpy_init[0]*RAD2DEG:.1f},{rpy_init[1]*RAD2DEG:.1f},{rpy_init[2]*RAD2DEG:.1f}]°")

    print("\n非线性优化中...")
    R_opt, t_opt = optimize_extrinsics(solves, R_c2g, t_c2g)
    rpy_opt = R.from_matrix(R_opt).as_euler("xyz", degrees=False)
    print(f"  优化解: t=[{t_opt[0]:.4f},{t_opt[1]:.4f},{t_opt[2]:.4f}]m  "
          f"rpy=[{rpy_opt[0]*RAD2DEG:.1f},{rpy_opt[1]*RAD2DEG:.1f},{rpy_opt[2]*RAD2DEG:.1f}]°")

    save_result(R_opt, t_opt, "camera_to_gimbal.yaml")


if __name__ == "__main__":
    main()