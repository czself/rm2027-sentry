#!/usr/bin/env python3
"""跨机标定采集 —— 从远程小主机拉取摄像头画面，在本地显示+采集。

原理:
    通过 SSH 在远程执行 ffmpeg/v4l2 命令,
    将 MJPEG 视频流通过 stdin 管道传回本地解码显示。

用法:
    python calib_capture_remote_v2.py --host 10.101.4.69 --user myself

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


class RemoteCamera:
    """通过 SSH 从远程主机获取摄像头画面。"""

    def __init__(self, host, user, width=1280, height=720):
        self.host = host
        self.user = user
        self.width = width
        self.height = height
        self.process = None

    def start(self):
        """启动远程摄像头流。"""
        # 用 ffmpeg 从 /dev/video0 读取, 输出 MJPEG 到 stdout
        cmd = (
            f"ssh {self.user}@{self.host} "
            f"'ffmpeg -f v4l2 -i /dev/video0 "
            f"-video_size {self.width}x{height} "
            f"-framerate 30 -f mjpeg -q:v 2 pipe:1' 2>/dev/null"
        )
        print(f"连接远程摄像头: {self.user}@{self.host}")
        print(f"分辨率: {self.width}x{self.height}")

        self.process = subprocess.Popen(
            cmd, shell=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0
        )
        time.sleep(1)  # 等待连接建立
        return self.process.poll() is None

    def read(self):
        """读取一帧。返回 (ret, frame)。"""
        if self.process is None or self.process.poll() is not None:
            return False, None

        # MJPEG 解码
        try:
            raw = b""
            # 找到 JPEG 起始标记
            while True:
                byte = self.process.stdout.read(1)
                if not byte:
                    return False, None
                if byte == b'\xff':
                    next_byte = self.process.stdout.read(1)
                    if next_byte == b'\xd8':  # SOI
                        raw = b'\xff\xd8'
                        break

            # 读取直到 JPEG 结束标记
            while True:
                chunk = self.process.stdout.read(4096)
                if not chunk:
                    return False, None
                raw += chunk
                if raw[-2:] == b'\xff\xd9':  # EOI
                    break

            frame = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                return True, frame
            return False, None

        except Exception as e:
            print(f"读取错误: {e}")
            return False, None

    def stop(self):
        """停止远程连接。"""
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
    parser = argparse.ArgumentParser(description="跨机标定采集")
    parser.add_argument("--host", default="10.101.4.69",
                        help="远程主机IP")
    parser.add_argument("--user", default="myself",
                        help="SSH用户名")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--output", default="calib_images",
                        help="输出目录")
    args = parser.parse_args()

    camera = RemoteCamera(args.host, args.user, args.width, args.height)
    collector = SmartCollector(args.output)

    print("\n" + "="*60)
    print("标定采集模式 (远程摄像头)")
    print("="*60)
    print(f"远程: {args.user}@{args.host}")
    print(f"\n操作:")
    print("  • 把棋盘格放在机器人镜头前")
    print("  • 慢慢改变角度 / 距离 / 位置")
    print("  • SPACE = 手动强制保存")
    print("  • q = 结束采集\n")

    if not camera.start():
        print("错误: 无法连接远程摄像头")
        sys.exit(1)

    print("✅ 连接成功! 开始采集...\n")

    try:
        while True:
            ret, frame = camera.read()
            if not ret:
                print("警告: 读取帧失败, 重试...")
                time.sleep(0.1)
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
            key = cv2.waitKey(1) & 0xFF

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