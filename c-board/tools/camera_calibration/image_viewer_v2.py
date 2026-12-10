#!/usr/bin/env python3
"""ROS2 图像查看器 V2 —— 通过 bag 录制+回放绕过 DDS 问题。

用法:
    # 在小主机上执行 (ssh -X 终端)
    source /opt/ros/humble/setup.bash
    python3 image_viewer_v2.py

原理:
    1. 启动后台 ros2 bag 录制 (已知能工作)
    2. 等待几秒获取一些帧
    3. 停止录制, 回放 bag 并在 tkinter 中显示
    4. 循环: 继续录制新帧 -> 显示最新帧
"""

import os
import subprocess
import sys
import tempfile
import time
import threading

# 尝试导入
try:
    import tkinter as tk
    from PIL import Image as PILImage, ImageTk
    import numpy as np
    HAS_GUI = True
except ImportError as e:
    print(f"缺少依赖: {e}")
    HAS_GUI = False
    sys.exit(1)


BAG_DIR = "/tmp/calib_viewer_bag"
TOPIC = "/image_raw"
RECORD_DURATION = 2  # 每次录制2秒


def record_bag(duration, output_dir):
    """录制一段bag文件。"""
    cmd = [
        "ros2", "bag", "record", "-o", output_dir,
        "--duration", str(duration), TOPIC
    ]
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        env={**os.environ, "ROS_DOMAIN_ID": "0"}
    )
    proc.wait()
    return proc.returncode == 0


def read_latest_frame_from_bag(bag_dir):
    """从bag中读取最后一帧图像。"""
    if not os.path.exists(bag_dir):
        return None

    # 找到db3文件
    db_files = [f for f in os.listdir(bag_dir) if f.endswith('.db3')]
    if not db_files:
        return None

    # 使用ros2 bag读取
    cmd = ["ros2", "bag", "info", bag_dir]
    result = subprocess.run(cmd, capture_output=True, text=True)
    # 解析消息数
    for line in result.stdout.split('\n'):
        if 'message_count' in line or 'messages' in line.lower():
            print(f"Bag信息: {line.strip()}")

    return None  # 需要用API读取


class BagViewer:
    """基于bag的图像查看器。"""

    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Robot Camera (via Bag)")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.label = tk.Label(self.root)
        self.label.pack(fill=tk.BOTH, expand=True)

        self.status = tk.Label(self.root, text="初始化...", font=("Arial", 12))
        self.status.pack()

        self.running = True
        self.current_image = None
        self.frame_count = 0

        # 清理旧bag
        import shutil
        if os.path.exists(BAG_DIR):
            shutil.rmtree(BAG_DIR)

    def on_close(self):
        self.running = False
        self.root.destroy()

    def recording_thread(self):
        """后台录制线程。"""
        while self.running:
            self.status.config(text=f"📹 录制中... (第{self.frame_count + 1}轮)")
            
            # 录制
            success = record_bag(RECORD_DURATION, BAG_DIR)
            if not success and self.running:
                continue

            # 读取并显示
            self.read_and_display()

            self.frame_count += 1

    def read_and_display(self):
    """读取bag中的最后一帧并显示。"""
    try:
        # 用子进程从bag提取一帧
        cmd = f"cd {BAG_DIR} && ls *.db3 | head -1 | xargs -I {{}} sqlite3 {{}} \"SELECT data FROM messages ORDER BY timestamp DESC LIMIT 1\" 2>/dev/null | base64 -d > /tmp/last_frame.raw"

        # 更简单的方式: 用ros2 topic echo从bag回放
        # 但这需要两个进程配合...

        # 最简单: 直接调用ros2 bag回放的一帧
        pass
    except Exception as e:
        print(f"读取错误: {e}")

    def run(self):
        """启动查看器。"""
        # 启动录制线程
        t = threading.Thread(target=self.recording_thread, daemon=True)
        t.start()

        # GUI主循环
        self.root.mainloop()


def main():
    print("=" * 50)
    print("ROS2 图像查看器 V2 (Bag模式)")
    print("=" * 50)

    viewer = BagViewer()
    viewer.run()

    print("\n已退出")


if __name__ == "__main__":
    main()