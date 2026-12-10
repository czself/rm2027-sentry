#!/usr/bin/env python3
"""远程ROS2摄像头标定采集器。

通过SSH -X 在小主机上运行，图像显示在本地屏幕。
用法:
    # 先建立 X11 转发 SSH 连接:
    ssh -X myself@10.101.4.69

    # 然后在小主机上运行:
    python3 calib_capture_remote.py --topic /image_raw --output calib_images

操作:
    1. 拿棋盘格在机器人镜头前慢慢转动/倾斜/移近移远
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
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

PATTERN_COLS = 9
PATTERN_ROWS = 6
TARGET_COUNT = 30
MIN_BLUR = 200
CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


class CalibCaptureNode(Node):
    """ROS2 节点: 订阅图像话题 + 智能采集。"""

    def __init__(self, topic, output_dir):
        super().__init__("calib_capture")
        self.output_dir = output_dir
        os.makedirs(output_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.saved = 0
        self.bins = defaultdict(int)
        self.last_save_time = 0
        self.min_interval = 0.5
        self.latest_frame = None
        self.latest_corners = None
        self.latest_blur = 0

        self.sub = self.create_subscription(
            Image, topic, self.image_callback, 10
        )
        self.get_logger().info(f"订阅话题: {topic}")
        self.get_logger().info("等待图像...")

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().warn(f"图像转换失败: {e}")
            return

        self.latest_frame = frame
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        self.latest_blur = cv2.Laplacian(gray, cv2.CV_64F).var()

        ret, corners = cv2.findChessboardCorners(
            gray, (PATTERN_COLS, PATTERN_ROWS), None
        )
        if ret and corners is not None:
            corners = cv2.cornerSubPix(
                gray, corners, (11, 11), (-1, -1), CRITERIA
            )
            self.latest_corners = corners
        else:
            self.latest_corners = None

    def classify_pose(self):
        """分类当前帧姿态。"""
        if self.latest_frame is None or self.latest_corners is None:
            return None, False, "无有效帧"

        blur = self.latest_blur
        if blur < MIN_BLUR:
            return None, False, f"模糊 ({blur:.0f})"

        h, w = self.latest_frame.shape[:2]
        corners = self.latest_corners

        cx = np.mean(corners[:, 0, 0])
        cy = np.mean(corners[:, 0, 1])

        h_pos = "left" if cx < w * 0.35 else \
                "right" if cx > w * 0.65 else "center"
        v_pos = "top" if cy < h * 0.35 else \
                "bottom" if cy > h * 0.65 else "center"

        xs, ys = corners[:, 0, 0], corners[:, 0, 1]
        area = (xs.max() - xs.min()) * (ys.max() - ys.min())
        cov = area / (w * h)
        size = "small" if cov < 0.15 else "medium" if cov < 0.45 else "large"

        bin_key = f"{h_pos}_{v_pos}_{size}"
        max_per_bin = 3

        if self.bins[bin_key] >= max_per_bin:
            return bin_key, False, f"该姿态已有{self.bins[bin_key]}张"

        return bin_key, True, ""

    def try_save(self, force=False):
        """尝试保存当前帧。"""
        now = time.time()
        bin_key, should, reason = self.classify_pose()

        if force and self.latest_corners is not None:
            fname = f"calib_{self.saved:04d}_manual.jpg"
            fpath = os.path.join(self.output_dir, fname)
            cv2.imwrite(fpath, self.latest_frame)
            if bin_key:
                self.bins[bin_key] += 1
            self.saved += 1
            self.last_save_time = now
            return True, f"[手动] {fname}"

        if not should:
            return False, f"跳过: {reason}" if reason else "跳过"

        if now - self.last_save_time < self.min_interval:
            return False, "间隔中..."

        fname = f"calib_{self.saved:04d}.jpg"
        fpath = os.path.join(self.output_dir, fname)
        cv2.imwrite(fpath, self.latest_frame)
        self.bins[bin_key] += 1
        self.saved += 1
        self.last_save_time = now
        return True, f"[自动] {fname} (#{self.saved})"

    def draw_overlay(self, vis):
        """绘制叠加信息。"""
        h, w = vis.shape[:2]
        y = 30
        cv2.putText(vis, f"SAVED: {self.saved}/{TARGET_COUNT}",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 0) if self.saved >= 15 else (0, 165, 255), 2)

        y += 28
        cv2.putText(vis, f"Blur: {self.latest_blur:.0f}",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)

        if self.latest_corners is not None:
            cv2.drawChessboardCorners(
                vis, (PATTERN_COLS, PATTERN_ROWS), self.latest_corners, True
            )

        saved, msg = self.try_save()
        y += 25
        color = (0, 255, 0) if saved else \
                (0, 165, 255) if "跳过" in msg or "间隔" in msg else \
                (0, 0, 255)
        cv2.putText(vis, msg, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        progress = min(self.saved / TARGET_COUNT, 1.0)
        bar_w = int((w - 20) * progress)
        cv2.rectangle(vis, (10, h - 30), (w - 10, h - 10), (100, 100, 100), -1)
        if bar_w > 0:
            c = (0, 255, 0) if self.saved >= TARGET_COUNT else (0, 165, 255)
            cv2.rectangle(vis, (10, h - 30), (10 + bar_w, h - 10), c, -1)
        cv2.putText(vis, f"{self.saved}/{TARGET_COUNT}",
                    (w // 2 - 40, h - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    def run_gui(self):
        """GUI 主循环。"""
        print("\n" + "="*60)
        print("标定采集模式 (远程ROS2)")
        print("="*60)
        print("操作:")
        print("  • 把棋盘格放在机器人镜头前")
        print("  • 慢慢改变角度 / 距离 / 位置")
        print("  • SPACE = 手动强制保存")
        print("  • q = 结束采集\n")

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            if self.latest_frame is None:
                time.sleep(0.05)
                continue

            vis = self.latest_frame.copy()
            self.draw_overlay(vis)

            if self.saved >= TARGET_COUNT:
                h, w = vis.shape[:2]
                cv2.putText(vis, "TARGET REACHED! Press q to exit",
                            (w // 2 - 180, h // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 3)

            cv2.imshow("Calibration Capture (Remote)", vis)
            key = cv2.waitKey(1) & 0xFF

            if key == ord('q'):
                break
            if key == ord(' '):
                saved, msg = self.try_save(force=True)
                print(f"  {msg}")

        cv2.destroyAllWindows()

        print(f"\n{'='*60}")
        print(f"采集完成: {self.saved} 张 → {self.output_dir}/")
        print(f"{'='*60}")
        print(f"\n姿态分布:")
        for k in sorted(self.bins.keys()):
            print(f"  {k}: {self.bins[k]} 张")

        if self.saved >= 15:
            print(f"\n✅ 可以开始标定:")
            print(f"   python camera_calibrate_intrinsics.py --image-dir {self.output_dir}")


def main():
    parser = argparse.ArgumentParser(description="远程ROS2标定采集")
    parser.add_argument("--topic", default="/image_raw",
                        help="图像话题 (默认 /image_raw)")
    parser.add_argument("--output", default="calib_images",
                        help="输出目录")
    args = parser.parse_args()

    rclpy.init()
    node = CalibCaptureNode(args.topic, args.output)
    node.run_gui()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()