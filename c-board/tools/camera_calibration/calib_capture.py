#!/usr/bin/env python3
"""标定采集 —— 支持本地摄像头 + 远程ROS2图像。

用法:
    # 本地摄像头 (现在就能用)
    python calib_capture.py --local --camera 0

    # 远程ROS2 (小主机SSH通后)
    python calib_capture.py --ros2 --host 10.101.4.69 --topic /image_raw

操作:
    1. 拿棋盘格在镜头前慢慢转动/倾斜/移近移远
    2. 脚本自动检测角点、判断姿态多样性
    3. SPACE = 手动强制保存
    4. q = 结束采集
"""

import argparse
import os
import sys
import time
from collections import defaultdict

import cv2
import numpy as np

PATTERN_COLS = 9
PATTERN_ROWS = 6
TARGET_COUNT = 30
MIN_BLUR = 200
CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


class SmartCollector:
    """智能采集器: 自动分类姿态, 避免重复。"""

    def __init__(self, output_dir="calib_images"):
        self.output_dir = output_dir
        os.makedirs(output_dir, exist_ok=True)
        self.saved = 0
        self.bins = defaultdict(int)
        self.last_save_time = 0
        self.min_interval = 0.5

    def classify_pose(self, corners, img_w, img_h, blur):
        """分类棋盘位姿, 返回 (bin_key, should_save, reason)。"""
        if corners is None:
            return None, False, "未检测到棋盘"

        if blur < MIN_BLUR:
            return None, False, f"模糊 ({blur:.0f}<{MIN_BLUR})"

        # 位置
        cx = np.mean(corners[:, 0, 0])
        cy = np.mean(corners[:, 0, 1])

        h_pos = "left" if cx < img_w * 0.35 else \
                "right" if cx > img_w * 0.65 else "center"
        v_pos = "top" if cy < img_h * 0.35 else \
                "bottom" if cy > img_h * 0.65 else "center"

        # 尺寸
        xs, ys = corners[:, 0, 0], corners[:, 0, 1]
        area = (xs.max() - xs.min()) * (ys.max() - ys.min())
        cov = area / (img_w * img_h)
        size = "small" if cov < 0.15 else "medium" if cov < 0.45 else "large"

        bin_key = f"{h_pos}_{v_pos}_{size}"
        max_per_bin = 3

        if self.bins[bin_key] >= max_per_bin:
            return bin_key, False, f"该姿态已有{self.bins[bin_key]}张"

        return bin_key, True, ""

    def try_save(self, frame, corners, img_w, img_h, blur, force=False):
        """尝试保存一帧。返回 (saved, message)。"""
        now = time.time()
        bin_key, should, reason = self.classify_pose(
            corners, img_w, img_h, blur
        )

        if force and corners is not None:
            fname = f"calib_{self.saved:04d}_manual.jpg"
            fpath = os.path.join(self.output_dir, fname)
            cv2.imwrite(fpath, frame)
            if bin_key:
                self.bins[bin_key] += 1
            self.saved += 1
            return True, f"[手动] {fname}"

        if not should:
            return False, f"跳过: {reason}" if reason else "跳过"

        if now - self.last_save_time < self.min_interval:
            return False, "等待间隔..."

        fname = f"calib_{self.saved:04d}.jpg"
        fpath = os.path.join(self.output_dir, fname)
        cv2.imwrite(fpath, frame)
        self.bins[bin_key] += 1
        self.saved += 1
        self.last_save_time = now
        return True, f"[自动] {fname} (#{self.saved})"

    def draw_overlay(self, vis, corners, blur, msg, img_w, img_h):
        """绘制叠加信息。"""
        y = 30
        cv2.putText(vis, f"SAVED: {self.saved}/{TARGET_COUNT}",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 0) if self.saved >= 15 else (0, 165, 255), 2)

        y += 28
        cv2.putText(vis, f"Blur: {blur:.0f}",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)

        if corners is not None:
            cv2.drawChessboardCorners(
                vis, (PATTERN_COLS, PATTERN_ROWS), corners, True
            )

        y += 25
        color = (0, 255, 0) if "自动" in msg or "手动" in msg else \
                (0, 165, 255) if "跳过" in msg else (0, 0, 255)
        cv2.putText(vis, msg, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        # 进度条
        progress = min(self.saved / TARGET_COUNT, 1.0)
        bar_w = int((img_w - 20) * progress)
        cv2.rectangle(vis, (10, img_h - 30), (img_w - 10, img_h - 10),
                      (100, 100, 100), -1)
        if bar_w > 0:
            c = (0, 255, 0) if self.saved >= TARGET_COUNT else (0, 165, 255)
            cv2.rectangle(vis, (10, img_h - 30), (10 + bar_w, img_h - 10),
                          c, -1)
        cv2.putText(vis, f"{self.saved}/{TARGET_COUNT}",
                    (img_w // 2 - 40, img_h - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)


def run_local(camera_id, width, height, collector):
    """从本地摄像头采集。"""
    cap = cv2.VideoCapture(camera_id)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    ret, test = cap.read()
    if not ret:
        print("错误: 无法打开摄像头")
        return
    h, w = test.shape[:2]
    print(f"摄像头已打开: {w}×{h}")

    print("\n操作说明:")
    print("  • 把棋盘格放在镜头前")
    print("  • 慢慢改变角度/距离/位置")
    print("  • 脚本自动筛选存图")
    print("  • SPACE = 手动强制保存")
    print("  • q = 结束\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.Laplacian(gray, cv2.CV_64F).var()

        ret_cb, corners = cv2.findChessboardCorners(
            gray, (PATTERN_COLS, PATTERN_ROWS), None
        )
        if ret_cb and corners is not None:
            corners = cv2.cornerSubPix(
                gray, corners, (11, 11), (-1, -1), CRITERIA
            )

        saved, msg = collector.try_save(frame, corners, w, h, blur)
        vis = frame.copy()
        collector.draw_overlay(vis, corners, blur, msg, w, h)

        if collector.saved >= TARGET_COUNT:
            cv2.putText(vis, "TARGET REACHED! Press q to exit",
                        (w // 2 - 180, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 3)

        cv2.imshow("Calibration Capture", vis)
        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break
        if key == ord(' '):
            saved, msg = collector.try_save(
                frame, corners, w, h, blur, force=True
            )
            print(f"  {msg}")

    cap.release()
    cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="标定图片采集")
    parser.add_argument("--local", action="store_true",
                        help="使用本地摄像头")
    parser.add_argument("--camera", type=int, default=0,
                        help="本地摄像头设备号")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--output", default="calib_images",
                        help="输出目录")
    args = parser.parse_args()

    collector = SmartCollector(args.output)

    if args.local:
        run_local(args.camera, args.width, args.height, collector)
    else:
        print("请指定 --local 使用本地摄像头")
        print("或等待小主机SSH就绪后使用 --ros2 模式")
        sys.exit(1)

    # 输出统计
    print(f"\n{'='*60}")
    print(f"采集完成: {collector.saved} 张 → {args.output}/")
    print(f"{'='*60}")
    print(f"\n姿态分布:")
    for k in sorted(collector.bins.keys()):
        print(f"  {k}: {collector.bins[k]} 张")

    if collector.saved >= 15:
        print(f"\n✅ 可以开始标定:")
        print(f"   python camera_calibrate_intrinsics.py --image-dir {args.output}")
        print(f"\n或先质检:")
        print(f"   python check_calib_images.py --image-dir {args.output}")
    else:
        print(f"\n❌ 只采集了 {collector.saved} 张 (<15), 请继续")


if __name__ == "__main__":
    main()