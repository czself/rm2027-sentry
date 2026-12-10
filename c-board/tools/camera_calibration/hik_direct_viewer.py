#!/usr/bin/env python3
"""海康威视相机直接查看器 —— 绕过 ROS2 DDS 问题。

用法 (在 ssh -X 终端中):
    source /opt/ros/humble/setup.bash
    export LD_LIBRARY_PATH=/opt/MVS/lib/64:$LD_LIBRARY_PATH
    python3 hik_direct_viewer.py

依赖:
    - /opt/MVS/lib/64/libMvCameraControl.so (海康SDK)
    - tkinter + PIL (GUI)
"""

import sys
import os
import ctypes
import ctypes.util

# 设置SDK路径
SDK_PATH = "/opt/MVS/lib/64"
os.environ["LD_LIBRARY_PATH"] = SDK_PATH + ":" + os.environ.get("LD_LIBRARY_PATH", "")

try:
    import tkinter as tk
    from PIL import Image as PILImage, ImageTk
    import numpy as np
    HAS_GUI = True
except ImportError as e:
    print(f"缺少GUI依赖: {e}")
    sys.exit(1)

# 加载海康威视SDK
try:
    mv_sdk = ctypes.CDLL(os.path.join(SDK_PATH, "libMvCameraControl.so"))
    print("✅ 海康威视SDK加载成功")
except Exception as e:
    print(f"❌ SDK加载失败: {e}")
    sys.exit(1)


class HikDirectViewer:
    """直接通过SDK访问海康相机的查看器。"""

    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Hik Camera - Direct SDK")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.label = tk.Label(self.root)
        self.label.pack(fill=tk.BOTH, expand=True)

        self.status = tk.Label(self.root, text="连接相机...", font=("Arial", 12))
        self.status.pack()

        self.running = True
        self.frame_count = 0

    def on_close(self):
        self.running = False
        self.root.destroy()

    def update_frame(self):
        if not self.running:
            return

        # TODO: 实际调用SDK获取图像
        # 这里先用模拟帧占位
        self.frame_count += 1
        self.status.config(text=f"Frame #{self.frame_count} (SDK直连模式)")

        # 创建示例图像(黑色)
        img = PILImage.new('RGB', (1280, 720), color='black')
        photo = ImageTk.PhotoImage(image=img)
        self.label.config(image=photo, width=1280, height=720)
        self.label.image = photo

        if self.running:
            self.root.after(33, self.update_frame)  # ~30 FPS

    def run(self):
        self.update_frame()
        self.root.mainloop()


def main():
    print("=" * 50)
    print("海康威视相机直接查看器")
    print("(绕过ROS2 DDS)")
    print("=" * 50)

    viewer = HikDirectViewer()
    viewer.run()
    print("\n已退出")


if __name__ == "__main__":
    main()