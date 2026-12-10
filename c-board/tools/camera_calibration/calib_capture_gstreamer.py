#!/usr/bin/env python3
"""跨机标定采集 —— 通过 GStreamer SSH 管道获取远程摄像头。

用法:
    python calib_capture_gstreamer.py --host 10.101.4.69

操作:
    1. 拿棋盘格在机器人镜头前慢慢转动/倾斜/移近移远
    2. 脚本自动检测角点、判断姿态多样性
    3. SPACE = 手动强制保存
    4. q = 结束采集
"""

import argparse
import os
import subprocess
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


class GStreamerRemoteCamera:
    """通过 SSH + GStreamer 获取远程摄像头画面。"""

    def __init__(self, host, user="myself", width=1280, height=720):
        self.host = host
        self.user = user
        self.width = width
        self.height = height
        self.process = None

    def start(self):
        """启动 GStreamer 远程视频流。"""
        # GStreamer pipeline: v4l2src -> jpegenc -> fdsink (stdout)
        gst_cmd = (
            f"gst-launch-1.0 -q "
            f"v4l2src device=/dev/video0 ! "
            f"video/x-raw,width={self.width},height={self.height},framerate=30/1 ! "
            f"jpegenc quality=80 ! "
            f"fdsink fd=1"
        )

        ssh_cmd = (
            f"ssh {self.user}@{self.host} '{gst_cmd}'"
        )

        print(f"连接: {self.user}@{self.host}")
        print(f"分辨率: {self.width}x{self.height}")
        print("启动 GStreamer 视频流...")

        self.process = subprocess.Popen(
            ssh_cmd,
            shell=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0
        )

        time.sleep(2)  # 等 GStreamer 初始化
        if self.process.poll() is not None:
            print("错误: 无法启动远程视频流")
            return False

        print("✅ 连接成功!")
        return True

    def read_frame(self):
        """读取一帧 JPEG 图像。"""
        if self.process is None or self.process.poll() is not None:
            return False, None

        try:
            # 找到 JPEG SOI 标记
            raw = b""
            while True:
                byte = self.process.stdout.read(1)
                if not byte:
                    return False, None
                if byte == b'\xff':
                    next_byte = self.process.stdout.read(1)
                    if next_byte == b'\xd8':  # JPEG SOI
                        raw = b'\xff\xd8'
                        break

            # 读取直到 EOI
            while len(raw) < 100000:  # 安全限制
                chunk = self.process.stdout.read(4096)
                if not chunk:
                    break
                raw += chunk
                if raw[-2:] == b'\xff\xd9':  # JPEG EOI
                    break

            # 解码
            arr = np.frombuffer(raw, dtype=np.uint8)
            frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if frame is not None:
                return True, frame
            return False, None

        except Exception as e:
            print(f"读取错误: {e}")
            return False, None

    def stop(self):
        """停止连接。"""
        if self.process is not None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
            self.process = None


class SmartCollector:
    """智能采集器。"""

    def __init__(self, output_dir="calib_images"):
        self.output_dir = output_dir
        os.makedirs(output_dir, exist_ok=True)
        self.saved = 0
        self.bins = defaultdict(int)
        self.last_save_time = 0
        self.min_interval = 0.5

    def classify_pose(self, corners, img_w, img_h, blur):
        if corners is None:
            return None, False, "未检测到棋盘"
        if blur < MIN_BLUR:
            return None, False, f"模糊 ({blur:.0f})"

        cx = np.mean(corners[:, 0, 0])
        cy = np.mean(corners[:, 0, 1])

        h_pos = "left" if cx < img_w * 0.35 else \
                "right" if cx > img_w * 0.65 else "center"
        v_pos = "top" if cy < img_h * 0.35 else \
                "bottom" if cy > img_h * 0.65 else "center"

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
            self.last_save_time = now
            return True, f"[手动] {fname}"

        if not should:
            return False, f"跳过: {reason}" if reason else "跳过"

        if now - self.last_save_time < self.min_interval:
            return False, "间隔中..."

        fname = f"calib_{self.saved:04d}.jpg"
        fpath = os.path.join(self.output_dir, fname)
        cv2.imwrite(fpath, frame)
        self.bins[bin_key] += 1
        self.saved += 1
        self.last_save_time = now
        return True, f"[自动] {fname} (#{self.saved})"

    def draw_overlay(self, vis, corners, blur, msg, img_w, img_h):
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
        color = (0, 255, 0) if ("自动" in msg or "手动" in msg) else \
                (0, 165, 255) if ("跳过" in msg or "间隔" in msg) else \
                (0, 0, 255)
        cv2.putText(vis, msg, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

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


def main():
    parser = argparse.ArgumentParser(description="GStreamer 远程标定采集")
    parser.add_argument("--host", default="10.101.4.69",
                        help="远程主机IP")
    parser.add_argument("--user", default="myself",
                        help="SSH用户名")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--output", default="calib_images",
                        help="输出目录")
    args = parser.parse_args()

    camera = GStreamerRemoteCamera(args.host, args.user, args.width, args.height)
    collector = SmartCollector(args.output)

    print("\n" + "="*60)
    print("标定采集模式 (GStreamer + SSH)")
    print("="*60)
    print(f"远程: {args.user}@{args.host}")
    print(f"\n操作:")
    print("  • 把棋盘格放在机器人镜头前")
    print("  • 慢慢改变角度 / 距离 / 位置")
    print("  • SPACE = 手动强制保存")
    print("  • q = 结束采集\n")

    if not camera.start():
        sys.exit(1)

    try:
        while True:
            ret, frame = camera.read_frame()
            if not ret:
                # 尝试重新同步
                time.sleep(0.05)
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            blur = cv2.Laplacian(gray, cv2.CV_64F).var()

            ret_cb, corners = cv2.findChessboardCorners(
                gray, (PATTERN_COLS, PATTERN_ROWS), None
            )
            if ret_cb and corners is not None:
                corners = cv2.cornerSubPix(
                    gray, corners, (11, 11), (-1, -1), CRITERIA
                )

            saved, msg = collector.try_save(
                frame, corners, args.width, args.height, blur
            )

            h, w = frame.shape[:2]
            vis = frame.copy()
            collector.draw_overlay(vis, corners, blur, msg, w, h)

            if collector.saved >= TARGET_COUNT:
                cv2.putText(vis, "TARGET REACHED! Press q to exit",
                            (w // 2 - 180, h // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 3)

            cv2.imshow("Calibration Capture (Remote)", vis)
            key = cv2.waitKey(30) & 0xFF

            if key == ord('q'):
                break
            if key == ord(' '):
                saved, msg = collector.try_save(
                    frame, corners, w, h, blur, force=True
                )
                print(f"  {msg}")

    except KeyboardInterrupt:
        pass
    finally:
        camera.stop()
        cv2.destroyAllWindows()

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


if __name__ == "__main__":
    main()