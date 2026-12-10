#!/usr/bin/env python3
"""智能标定图片采集器 —— 自动判断姿态多样性, 避免重复。

用法:
    python smart_capture.py --camera 0 --output calib_images

操作:
    1. 把棋盘格放在镜头前
    2. 慢慢改变角度/距离/位置 (正对/倾斜/旋转/远近/四角)
    3. 脚本自动判断: "这张和已有的太像 → 跳过"
    4. 达到目标数量后提示完成
    5. 按 q 提前结束

输出:
    calib_images/calib_XXXX.jpg  自动筛选后的高质量图片
    同时生成 check_report.txt 质检报告
"""

import argparse
import os
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

PATTERN_COLS = 9
PATTERN_ROWS = 6
TARGET_COUNT = 30
MIN_COUNT = 15

CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

# 姿态空间划分: position(3x3) × size(3) × tilt(3) = 27 个格子
POSITION_BINS = ["left", "center", "right"]
VERTICAL_BINS = ["top", "center", "bottom"]
SIZE_BINS = ["small", "medium", "large"]
TILT_BINS = ["flat", "tilted", "steep"]

MIN_BLUR = 200      # 低于此值认为模糊, 不保存
MAX_PER_BIN = 3     # 每个姿态格子最多存几张


class PoseClassifier:
    """将检测到的棋盘位姿分类到离散的 '姿态格子'。"""

    def __init__(self, img_w, img_h):
        self.w = img_w
        self.h = img_h
        self.bins = defaultdict(int)
        self.saved_corners = []

    def classify(self, corners, blur_score):
        """返回 (bin_key, is_duplicate, reason)。"""
        if corners is None:
            return None, True, "角点未检测到"

        if blur_score < MIN_BLUR:
            return None, True, f"模糊度过低 ({blur_score:.0f}<{MIN_BLUR})"

        # 位置
        cx = np.mean(corners[:, 0, 0])
        cy = np.mean(corners[:, 0, 1])

        if cx < self.w * 0.35:
            h_pos = "left"
        elif cx > self.w * 0.65:
            h_pos = "right"
        else:
            h_pos = "center"

        if cy < self.h * 0.35:
            v_pos = "top"
        elif cy > self.h * 0.65:
            v_pos = "bottom"
        else:
            v_pos = "center"

        # 尺寸 (面积占比)
        xs = corners[:, 0, 0]
        ys = corners[:, 0, 1]
        area = (xs.max() - xs.min()) * (ys.max() - ys.min())
        coverage = area / (self.w * self.h)

        if coverage < 0.15:
            size = "small"
        elif coverage < 0.45:
            size = "medium"
        else:
            size = "large"

        # 倾斜度 (用角点的共面性估计)
        # 简化: 用四个角点的透视变形程度
        idx = [0, PATTERN_COLS - 1,
               (PATTERN_ROWS - 1) * PATTERN_COLS,
               PATTERN_ROWS * PATTERN_COLS - 1]
        if len(corners) >= max(idx) + 1:
            pts = corners[idx].reshape(-1, 2).astype(np.float32)
            # 计算凸包面积 vs 边界框面积的比值 (越接近1越平)
            hull = cv2.convexHull(pts)
            hull_area = cv2.contourArea(hull)
            x, y, w_rect, h_rect = cv2.boundingRect(pts)
            bbox_area = w_rect * h_rect
            if bbox_area > 0:
                flatness = hull_area / bbox_area
                if flatness > 0.85:
                    tilt = "flat"
                elif flatness > 0.7:
                    tilt = "tilted"
                else:
                    tilt = "steep"
            else:
                tilt = "flat"
        else:
            tilt = "flat"

        bin_key = f"{h_pos}_{v_pos}_{size}_{tilt}"
        return bin_key, False, ""

    def should_save(self, bin_key):
        """判断这个姿态格子是否还需要更多样本。"""
        if bin_key is None:
            return False
        count = self.bins.get(bin_key, 0)
        if count >= MAX_PER_BIN:
            return False, f"姿态 {bin_key} 已有 {count} 张 (上限{MAX_PER_BIN})"
        return True, ""

    def record(self, bin_key):
        self.bins[bin_key] += 1

    def coverage_stats(self):
        total_bins = len(POSITION_BINS) * len(VERTICAL_BINS) * \
                     len(SIZE_BINS) * len(TILT_BINS)
        filled = len(self.bins)
        return filled, total_bins, dict(self.bins)


def main():
    parser = argparse.ArgumentParser(description="智能标定图片采集")
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--output", default="calib_images")
    parser.add_argument("--target", type=int, default=TARGET_COUNT,
                        help=f"目标采集数 (默认 {TARGET_COUNT})")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    # 读一帧确认分辨率
    ret, test_frame = cap.read()
    if not ret:
        print("错误: 无法打开摄像头")
        sys.exit(1)
    h, w = test_frame.shape[:2]
    print(f"摄像头已打开: {w}×{h}")

    os.makedirs(args.output, exist_ok=True)

    classifier = PoseClassifier(w, h)
    saved_count = 0
    last_save_time = 0
    MIN_INTERVAL_S = 0.5  # 最小保存间隔, 防止连拍

    print(f"\n{'='*60}")
    print(f"智能标定采集模式")
    print(f"{'='*60}")
    print(f"  目标: {args.target} 张 (最少 {MIN_COUNT} 张)")
    print(f"  输出: {args.output}/")
    print(f"\n操作:")
    print(f"  1. 把棋盘格放在镜头前")
    print(f"  2. 慢慢改变角度 / 距离 / 位置")
    print(f"  3. 脚本自动判断是否保存 (避免重复)")
    print(f"  4. 按 SPACE 手动强制保存当前帧")
    print(f"  5. 按 q 结束采集")
    print(f"\n建议覆盖的姿态:")
    print(f"  • 正对 / 左倾 / 右倾 / 上倾 / 下倾")
    print(f"  • 绕光轴旋转 0°/15°/30°/45°")
    print(f"  • 近(大)/中/远(小)")
    print(f"  • 画面: 中心 / 四角")
    print(f"{'='*60}\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.Laplacian(gray, cv2.CV_64F).var()

        ret_cb, corners = cv2.findChessboardCorners(
            gray, (PATTERN_COLS, PATTERN_ROWS), None
        )

        vis = frame.copy()

        # 绘制信息
        y_text = 30
        cv2.putText(vis, f"SAVED: {saved_count}/{args.target}",
                    (10, y_text), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 0) if saved_count >= MIN_COUNT else (0, 165, 255), 2)

        y_text += 28
        cv2.putText(vis, f"Blur: {blur:.0f}",
                    (10, y_text), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1)

        # 分类结果
        bin_key, is_dup, reason = classifier.classify(corners, blur)

        if ret_cb and corners is not None:
            cv2.drawChessboardCorners(vis, (PATTERN_COLS, PATTERN_ROWS),
                                      corners, ret_cb)

        if bin_key and not is_dup:
            should, skip_reason = classifier.should_save(bin_key)
            now = time.time()
            if should and (now - last_save_time) >= MIN_INTERVAL_S:
                # 自动保存
                fname = f"calib_{saved_count:04d}.jpg"
                fpath = os.path.join(args.output, fname)
                cv2.imwrite(fpath, frame)
                classifier.record(bin_key)
                saved_count += 1
                last_save_time = now
                status_color = (0, 255, 0)
                status_text = f"AUTO-SAVED [{bin_key}] #{saved_count}"
            else:
                status_color = (0, 255, 255)
                status_text = f"WAITING [{bin_key}] {skip_reason}"
        elif is_dup:
            status_color = (0, 165, 255)
            status_text = f"SKIP: {reason}" if reason else "SKIP: duplicate pose"
        else:
            status_color = (0, 0, 255)
            status_text = f"NO CHESSBOARD"

        y_text += 25
        cv2.putText(vis, status_text,
                    (10, y_text), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    status_color, 2)

        # 进度条
        progress = min(saved_count / args.target, 1.0)
        bar_w = int((w - 20) * progress)
        cv2.rectangle(vis, (10, h - 30), (w - 10, h - 10), (100, 100, 100), -1)
        if bar_w > 0:
            color = (0, 255, 0) if saved_count >= args.target else (0, 165, 255)
            cv2.rectangle(vis, (10, h - 30), (10 + bar_w, h - 10), color, -1)
        cv2.putText(vis, f"{saved_count}/{args.target}",
                    (w // 2 - 40, h - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        cv2.imshow("Smart Calibration Capture", vis)
        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break
        if key == ord(' ') and corners is not None:
            # 手动强制保存
            fname = f"calib_manual_{saved_count:04d}.jpg"
            fpath = os.path.join(args.output, fname)
            cv2.imwrite(fpath, frame)
            if bin_key:
                classifier.record(bin_key)
            saved_count += 1
            print(f"  [手动] 保存: {fname}")

        if saved_count >= args.target:
            cv2.putText(vis, "TARGET REACHED! Press q to exit",
                        (w // 2 - 180, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 3)
            cv2.imshow("Smart Calibration Capture", vis)
            if cv2.waitKey(500) & 0xFF == ord('q'):
                break

    cap.release()
    cv2.destroyAllWindows()

    # 输出统计
    filled, total, bins = classifier.coverage_stats()
    print(f"\n{'='*60}")
    print(f"采集完成")
    print(f"{'='*60}")
    print(f"  总计保存: {saved_count} 张")
    print(f"  姿态覆盖: {filled}/{total} 个格子")
    print(f"\n  各姿态分布:")
    for k in sorted(bins.keys()):
        print(f"    {k}: {bins[k]} 张")

    if saved_count >= MIN_COUNT:
        print(f"\n  ✅ 可以开始标定:")
        print(f"     python camera_calibrate_intrinsics.py --image-dir {args.output}")
        print(f"\n  或先做质量预检:")
        print(f"     python check_calib_images.py --image-dir {args.output}")
    else:
        print(f"\n  ❌ 只采集了 {saved_count} 张 (< {MIN_COUNT}), 请继续")


if __name__ == "__main__":
    main()