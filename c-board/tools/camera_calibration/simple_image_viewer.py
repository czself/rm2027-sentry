#!/usr/bin/env python3
"""简易 ROS2 图像查看器 —— 通过 X11 在本地显示远程摄像头画面。

用法 (在SSH -X 终端中执行):
    source /opt/ros/humble/setup.bash
    python3 simple_image_viewer.py

操作:
    • 实时显示 /image_raw 话题
    • 按 q 或关闭窗口退出
"""

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

# 尝试导入 GUI
try:
    import tkinter as tk
    from PIL import Image as PILImage, ImageTk
    HAS_TK = True
except ImportError:
    HAS_TK = False
    print("警告: 无 tkinter/PIL, 尝试使用 OpenCV...")
    try:
        import cv2
        HAS_CV2 = True
    except ImportError:
        HAS_CV2 = False
        print("错误: 无可用的 GUI 库")
        sys.exit(1)


class ImageViewerNode(Node):
    """ROS2 图像订阅节点。"""

    def __init__(self, topic="/image_raw/compressed"):
        super().__init__("simple_image_viewer")
        self.latest_image = None
        self.new_frame = False

        from sensor_msgs.msg import CompressedImage

        # 使用 BEST_EFFORT 匹配相机驱动
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(
            CompressedImage, topic, self.callback_compressed, qos
        )
        self.get_logger().info(f"订阅: {topic} (Compressed, QoS: BEST_EFFORT)")

    def callback_compressed(self, msg):
        """处理压缩图像。"""
        import numpy as np
        import cv2
        try:
            nparr = np.frombuffer(msg.data, np.uint8)
            img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            if img is not None:
                self.latest_image = img
                self.new_frame = True
        except Exception as e:
            pass

    def callback(self, msg):
        self.latest_image = msg
        self.new_frame = True


def get_image_array(node):
    """获取当前图像数组(BGR格式)。"""
    if node.latest_image is not None:
        return node.latest_image
    return None


def run_tkinter(node):
    """使用 tkinter 显示图像。"""
    root = tk.Tk()
    root.title("Robot Camera - Live View")

    label = tk.Label(root)
    label.pack()

    status_label = tk.Label(root, text="等待图像...", font=("Arial", 12))
    status_label.pack()

    frame_count = 0
    start_time = time.time()

    def update():
        nonlocal frame_count
        if node.new_frame and node.latest_image is not None:
            node.new_frame = False
            try:
                img_array = get_image_array(node)  # 已经是BGR numpy数组
                # BGR → RGB for PIL
                rgb_array = img_array[:, :, ::-1]
                pil_img = PILImage.fromarray(rgb_array)
                photo = ImageTk.PhotoImage(image=pil_img)

                label.config(image=photo, width=img_array.shape[1],
                             height=img_array.shape[0])
                label.image = photo  # 保持引用

                frame_count += 1
                elapsed = time.time() - start_time
                fps = frame_count / elapsed if elapsed > 0 else 0
                size = f"{img_array.shape[1]}x{img_array.shape[0]}"
                status_label.config(text=f"{size} | {fps:.1f} FPS | Frame #{frame_count}")
            except Exception as e:
                status_label.config(text=f"显示错误: {e}")

        root.after(30, update)  # ~33ms ≈ 30 FPS

    update()
    root.mainloop()


def run_opencv(node):
    """使用 OpenCV 显示图像。"""
    import cv2

    print("按 q 键退出")

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)

        if node.new_frame and node.latest_image is not None:
            node.new_frame = False
            try:
                # latest_image 已经是BGR格式，直接显示
                cv2.imshow("Robot Camera - Live View", node.latest_image)
            except Exception as e:
                print(f"显示错误: {e}")

        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            break

    cv2.destroyAllWindows()


def main():
    print("="*50)
    print("简易 ROS2 图像查看器")
    print("="*50)
    print("等待摄像头画面...\n")

    rclpy.init()
    node = ImageViewerNode("/image_raw")

    try:
        if HAS_TK:
            run_tkinter(node)
        elif HAS_CV2:
            run_opencv(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print("\n已退出")


if __name__ == "__main__":
    main()