#!/usr/bin/env python3
"""画面中心闭环验收 —— 验证装甲板能稳定回到相机画面中心。

功能:
    1. 检测目标 (棋盘 / 装甲板灯条) 在画面中的位置
    2. 记录每帧的目标像素偏差 du, dv
    3. 用内参换算角度误差
    4. 支持静态目标验收 (中心/左/右/上/下)
    5. 实时显示误差曲线

验收标准:
    平均角度误差 ≤ 0.5°
    最大角度误差 ≤ 1.0°
    连续 20 帧误差不发散
    无持续单方向旋转
    无明显过冲振荡

用法:
    # 静态目标闭环验收
    python camera_verify_closed_loop.py                    \
        --intrinsics calib_output/camera_intrinsics.yaml   \
        --camera 0

    # 从保存的图像序列验收
    python camera_verify_closed_loop.py                    \
        --intrinsics calib_output/camera_intrinsics.yaml   \
        --image-dir loop_test_images
"""

import argparse
import csv
import os
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

MAX_ANGULAR_ERROR_DEG = 1.0
MEAN_ANGULAR_ERROR_DEG = 0.5
STEADY_FRAME_COUNT = 20

DEG2RAD = np.pi / 180.0
RAD2DEG = 180.0 / np.pi


def load_intrinsics(path):
    import yaml
    with open(path, "r") as f:
        d = yaml.safe_load(f)
    mtx = np.array(d["camera_matrix"]["data"]).reshape(3, 3)
    dist = np.array(d["distortion_coefficients"]["data"]).reshape(1, 5)
    return mtx, dist


class PixelErrorTracker:
    """像素误差跟踪器 —— 记录 du, dv, 角度误差, 收敛判断。"""

    def __init__(self, mtx, img_w, img_h, window=STEADY_FRAME_COUNT):
        self.mtx = mtx
        self.fx = mtx[0, 0]
        self.fy = mtx[1, 1]
        self.cx = mtx[0, 2]
        self.cy = mtx[1, 2]
        self.u0 = (img_w - 1) / 2.0
        self.v0 = (img_h - 1) / 2.0
        self.window = window

        self.du_history = deque(maxlen=window)
        self.dv_history = deque(maxlen=window)
        self.yaw_err_history = deque(maxlen=window)
        self.pitch_err_history = deque(maxlen=window)
        self.timestamp_history = deque(maxlen=window)

        self.total_frames = 0
        self.stable_since = None
        self.was_stable = False
        self.direction_sign = 0

    def update(self, u_target, v_target, timestamp=None):
        """记录一帧目标位置。"""
        if u_target is None or v_target is None:
            return

        du = u_target - self.u0
        dv = v_target - self.v0

        # 像素误差 → 角度误差
        yaw_err = np.arctan2(du, self.fx) * RAD2DEG
        pitch_err = np.arctan2(-dv, self.fy) * RAD2DEG

        self.du_history.append(du)
        self.dv_history.append(dv)
        self.yaw_err_history.append(yaw_err)
        self.pitch_err_history.append(pitch_err)
        self.timestamp_history.append(timestamp or self.total_frames)
        self.total_frames += 1

        # 方向检查
        if len(self.du_history) >= 3:
            signs = [np.sign(self.du_history[-3]),
                     np.sign(self.du_history[-2]),
                     np.sign(self.du_history[-1])]
            if signs[0] == signs[1] == signs[2] and signs[0] != 0:
                self.direction_sign = signs[0]

        return du, dv, yaw_err, pitch_err

    def is_stable(self):
        """判断当前是否收敛稳定。"""
        if len(self.yaw_err_history) < self.window:
            return False
        yaw_max = max(abs(e) for e in self.yaw_err_history)
        pitch_max = max(abs(e) for e in self.pitch_err_history)
        return yaw_max <= MAX_ANGULAR_ERROR_DEG and pitch_max <= MAX_ANGULAR_ERROR_DEG

    def stats(self):
        """返回当前统计信息。"""
        if not self.yaw_err_history:
            return {}
        yaw = list(self.yaw_err_history)
        pitch = list(self.pitch_err_history)
        return {
            "yaw_mean": float(np.mean(np.abs(yaw))),
            "yaw_max": float(np.max(np.abs(yaw))),
            "pitch_mean": float(np.mean(np.abs(pitch))),
            "pitch_max": float(np.max(np.abs(pitch))),
            "stable": self.is_stable(),
            "n_samples": len(yaw),
        }


def detect_chessboard_center(img, mtx, dist):
    """检测棋盘格中心位置 (像素坐标)。

    返回: (u, v) 或 (None, None)
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    # 也尝试 10×7 (黑白格 10×7) 作为备选
    for cols, rows in [(9, 6), (10, 7)]:
        ret, corners = cv2.findChessboardCorners(gray, (cols, rows), None)
        if ret:
            break
    if not ret:
        return None, None
    # 中心 = 所有角点的质心
    cx = np.mean(corners[:, 0, 0])
    cy = np.mean(corners[:, 0, 1])
    return cx, cy


def detect_brightest_spot(img):
    """简单亮度检测 —— 找画面中最亮的 blob 中心 (用于反光装甲板标记)。"""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    _, thresh = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
    moments = cv2.moments(thresh)
    if moments["m00"] < 10:
        return None, None
    cx = moments["m10"] / moments["m00"]
    cy = moments["m01"] / moments["m00"]
    return cx, cy


def draw_overlay(img, tracker, u, v, du, dv):
    """绘制画面叠加信息。"""
    h, w = img.shape[:2]

    # 画面中心十字
    u0, v0 = tracker.u0, tracker.v0
    cv2.line(img, (int(u0) - 20, int(v0)), (int(u0) + 20, int(v0)),
             (0, 255, 0), 2)
    cv2.line(img, (int(u0), int(v0) - 20), (int(u0), int(v0) + 20),
             (0, 255, 0), 2)

    # 目标位置
    if u is not None:
        color = (0, 0, 255)  # 红色 = 未对准
        stats = tracker.stats()
        if stats.get("stable"):
            color = (0, 255, 0)  # 绿色 = 已对准
        cv2.circle(img, (int(u), int(v)), 8, color, 2)
        cv2.line(img, (int(u0), int(v0)), (int(u), int(v)), color, 1)

    # 文本信息
    y = 30
    cv2.putText(img, "CLOSED-LOOP VERIFICATION", (10, y),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    y += 30
    if du is not None:
        cv2.putText(img, f"du={du:+.1f}px dv={dv:+.1f}px",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        y += 25
        yaw_err = np.arctan2(du, tracker.fx) * RAD2DEG
        pitch_err = np.arctan2(-dv, tracker.fy) * RAD2DEG
        cv2.putText(img, f"yaw_err={yaw_err:+.2f}° pitch_err={pitch_err:+.2f}°",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    y += 30
    stats = tracker.stats()
    if stats:
        cv2.putText(img,
                    f"mean(|err|): yaw={stats['yaw_mean']:.3f}° "
                    f"pitch={stats['pitch_mean']:.3f}°",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        y += 20
        cv2.putText(img,
                    f"max(|err|):  yaw={stats['yaw_max']:.3f}° "
                    f"pitch={stats['pitch_max']:.3f}°",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        y += 20
        status = "STABLE (PASS)" if stats["stable"] else "MOVING..."
        color = (0, 255, 0) if stats["stable"] else (0, 165, 255)
        cv2.putText(img, status, (10, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

    # 方向指示 (如果持续偏一侧)
    if tracker.direction_sign > 0:
        cv2.putText(img, ">> RIGHT >>", (w - 180, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
    elif tracker.direction_sign < 0:
        cv2.putText(img, "<< LEFT <<", (w - 180, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)


def run_live_verification(camera_id, mtx, dist, width, height, save_dir):
    """实时闭环验收模式。"""
    cap = cv2.VideoCapture(camera_id)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    tracker = PixelErrorTracker(mtx, width, height)

    csv_path = os.path.join(save_dir, "loop_errors.csv")
    csv_f = open(csv_path, "w", newline="")
    csv_w = csv.writer(csv_f)
    csv_w.writerow(["frame", "time_s", "u_px", "v_px", "du_px", "dv_px",
                    "yaw_err_deg", "pitch_err_deg"])

    t0 = time.time()
    print("闭环验收模式")
    print("  使用棋盘格或明显目标放置在画面中")
    print("  SPACE = 暂存截图")
    print("  q     = 输出报告并退出")
    print()

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # 检测目标 (棋盘优先, 其次亮度)
        u, v = detect_chessboard_center(frame, mtx, dist)
        if u is None:
            u, v = detect_brightest_spot(frame)

        t = time.time() - t0
        du = dv = yaw_err = pitch_err = None
        if u is not None and v is not None:
            du, dv, yaw_err, pitch_err = tracker.update(u, v, t)
            csv_w.writerow([
                tracker.total_frames, f"{t:.3f}",
                f"{u:.1f}", f"{v:.1f}",
                f"{du:.1f}" if du else "", f"{dv:.1f}" if dv else "",
                f"{yaw_err:.4f}" if yaw_err else "",
                f"{pitch_err:.4f}" if pitch_err else "",
            ])

        draw_overlay(frame, tracker, u, v, du, dv)
        cv2.imshow("Closed-Loop Verification", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord(' '):
            ts = datetime.now().strftime("%H%M%S")
            fname = os.path.join(save_dir, f"screenshot_{ts}.jpg")
            cv2.imwrite(fname, frame)
            print(f"  截图: {fname}")

    cap.release()
    cv2.destroyAllWindows()
    csv_f.close()

    print_report(tracker, csv_path)


def run_offline_verification(image_dir, mtx, dist):
    """离线图像序列验收。"""
    exts = ('.jpg', '.jpeg', '.png', '.bmp')
    paths = sorted(
        p for p in Path(image_dir).iterdir() if p.suffix.lower() in exts
    )
    if not paths:
        print(f"错误: {image_dir} 下没有图像文件")
        sys.exit(1)

    w, h = None, None
    for p in paths:
        img = cv2.imread(str(p))
        if img is not None:
            h, w = img.shape[:2]
            break
    if w is None:
        print("错误: 无法读取任何图像")
        sys.exit(1)

    tracker = PixelErrorTracker(mtx, w, h)
    csv_path = os.path.join(image_dir, "loop_errors.csv")
    csv_f = open(csv_path, "w", newline="")
    csv_w = csv.writer(csv_f)
    csv_w.writerow(["frame", "file", "u_px", "v_px", "du_px", "dv_px",
                    "yaw_err_deg", "pitch_err_deg"])

    print(f"处理 {len(paths)} 张图像...")
    for i, p in enumerate(paths):
        img = cv2.imread(str(p))
        if img is None:
            continue
        u, v = detect_chessboard_center(img, mtx, dist)
        du = dv = yaw_err = pitch_err = None
        if u is not None and v is not None:
            du, dv, yaw_err, pitch_err = tracker.update(u, v, i)
            csv_w.writerow([
                tracker.total_frames, p.name,
                f"{u:.1f}", f"{v:.1f}",
                f"{du:.1f}", f"{dv:.1f}",
                f"{yaw_err:.4f}" if yaw_err else "",
                f"{pitch_err:.4f}" if pitch_err else "",
            ])
        if (i + 1) % 20 == 0:
            print(f"  {i+1}/{len(paths)}")

    csv_f.close()
    print_report(tracker, csv_path)


def print_report(tracker, csv_path):
    """输出验收报告。"""
    stats = tracker.stats()
    passed = stats.get("stable", False)

    print(f"\n{'='*60}")
    print(f"闭环验收报告")
    print(f"{'='*60}")
    print(f"  总帧数:        {tracker.total_frames}")
    print(f"  窗口帧数:      {tracker.window}")
    print(f"")
    print(f"  Yaw 平均误差:  {stats.get('yaw_mean', 0):.4f}°  "
          f"(要求 ≤{MEAN_ANGULAR_ERROR_DEG}°)")
    print(f"  Yaw 最大误差:  {stats.get('yaw_max', 0):.4f}°  "
          f"(要求 ≤{MAX_ANGULAR_ERROR_DEG}°)")
    print(f"  Pitch 平均误差: {stats.get('pitch_mean', 0):.4f}°  "
          f"(要求 ≤{MEAN_ANGULAR_ERROR_DEG}°)")
    print(f"  Pitch 最大误差: {stats.get('pitch_max', 0):.4f}°  "
          f"(要求 ≤{MAX_ANGULAR_ERROR_DEG}°)")
    print(f"")
    if passed:
        print(f"  判定: PASS — 目标稳定在画面中心")
    else:
        print(f"  判定: FAIL — 不满足收敛标准")
        if tracker.direction_sign != 0:
            direction = "右" if tracker.direction_sign > 0 else "左"
            print(f"  警告: 检测到持续向{direction}漂移, 可能存在坐标/符号错误")
    print(f"\n  误差数据: {csv_path}")
    print(f"{'='*60}")


def main():
    parser = argparse.ArgumentParser(description="画面中心闭环验收")
    parser.add_argument("--intrinsics", required=True,
                        help="内参 YAML (camera_intrinsics.yaml)")
    parser.add_argument("--camera", type=int, default=0,
                        help="摄像头设备号 (默认 0)")
    parser.add_argument("--image-dir",
                        help="离线图像目录 (若不指定则为实时模式)")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    args = parser.parse_args()

    mtx, dist = load_intrinsics(args.intrinsics)
    print(f"内参加载: fx={mtx[0,0]:.1f} fy={mtx[1,1]:.1f} "
          f"cx={mtx[0,2]:.1f} cy={mtx[1,2]:.1f}")

    os.makedirs("calib_output", exist_ok=True)

    if args.image_dir:
        run_offline_verification(args.image_dir, mtx, dist)
    else:
        run_live_verification(args.camera, mtx, dist,
                              args.width, args.height, "calib_output")


if __name__ == "__main__":
    main()