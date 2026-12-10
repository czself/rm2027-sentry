#!/usr/bin/env python3
"""分析标定图片的姿态分布，生成详细的补拍建议。"""

import argparse
import os
import sys
from pathlib import Path

import cv2
import numpy as np

PATTERN_COLS = 9
PATTERN_ROWS = 6


def laplacian_variance(gray):
    return cv2.Laplacian(gray, cv2.CV_64F).var()


def chessboard_coverage(corners, img_w, img_h):
    if corners is None or len(corners) == 0:
        return 0.0
    try:
        if corners.ndim == 3:
            xs = corners[:, 0, 0]
            ys = corners[:, 0, 1]
        elif corners.ndim == 2:
            xs = corners[:, 0]
            ys = corners[:, 1]
        else:
            return 0.0
    except (IndexError, TypeError):
        return 0.0
    w = xs.max() - xs.min()
    h = ys.max() - ys.min()
    return float((w * h) / (img_w * img_h))


def estimate_pose_type(corners, img_w, img_h):
    if corners is None or len(corners) == 0:
        return "unknown", "unknown", "none"
    try:
        if corners.ndim == 3:
            cx = np.mean(corners[:, 0, 0])
            cy = np.mean(corners[:, 0, 1])
        elif corners.ndim == 2:
            cx = np.mean(corners[:, 0])
            cy = np.mean(corners[:, 1])
        else:
            return "unknown", "unknown", "none"
    except (IndexError, TypeError):
        return "unknown", "unknown", "none"

    coverage = chessboard_coverage(corners, img_w, img_h)

    if cx < img_w * 0.35:
        h = "left"
    elif cx > img_w * 0.65:
        h = "right"
    else:
        h = "center"

    if cy < img_h * 0.35:
        v = "top"
    elif cy > img_h * 0.65:
        v = "bottom"
    else:
        v = "center"

    if coverage < 0.15:
        s = "small"
    elif coverage < 0.45:
        s = "medium"
    else:
        s = "large"

    return h, v, s


def analyze_all_images(image_dir):
    image_dir = Path(image_dir)
    images = sorted(image_dir.glob("*.ppm")) + sorted(image_dir.glob("*.png")) + sorted(image_dir.glob("*.jpg"))

    results = []
    for img_path in images:
        img = cv2.imread(str(img_path))
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        h, w = img.shape[:2]

        ret, corners = cv2.findChessboardCorners(gray, (PATTERN_COLS, PATTERN_ROWS), None)
        blur = laplacian_variance(gray)

        if ret:
            cov = chessboard_coverage(corners, w, h)
            horiz, vert, size = estimate_pose_type(corners, w, h)
            results.append({
                "name": img_path.name,
                "position": f"{horiz}-{vert}",
                "size": size,
                "coverage": cov * 100,
                "blur": blur
            })

    return results


def print_distribution_report(results):
    print("=" * 80)
    print("📊 标定图片姿态分布详细分析")
    print("=" * 80)

    positions = ["left-top", "left-center", "left-bottom",
                  "center-top", "center-center", "center-bottom",
                  "right-top", "right-center", "right-bottom"]
    sizes = ["small", "medium", "large"]

    pos_count = {p: [] for p in positions}
    size_count = {s: [] for s in sizes}

    for r in results:
        pos = r["position"]
        sz = r["size"]
        if pos in pos_count:
            pos_count[pos].append(r["name"])
        if sz in size_count:
            size_count[sz].append(r["name"])

    print("\n📍 位置分布矩阵 (画面3×3分区)")
    print("-" * 80)
    print(f"{'':15} | {'左(L)':^12} | {'中(C)':^12} | {'右(R)':^12}")
    print("-" * 80)

    for row_name, rows in [("上(T)", ["left-top", "center-top", "right-top"]),
                           ("中(M)", ["left-center", "center-center", "right-center"]),
                           ("下(B)", ["left-bottom", "center-bottom", "right-bottom"])]:
        cells = []
        for pos in rows:
            count = len(pos_count[pos])
            if count == 0:
                cells.append(f"❌ {count:^8}")
            elif count >= 5:
                cells.append(f"✅ {count:^8}")
            else:
                cells.append(f"⚠️ {count:^8}")
        print(f"{row_name:^15} | {cells[0]} | {cells[1]} | {cells[2]}")

    print("-" * 80)

    print("\n📏 距离分布 (棋盘格占画面比例)")
    print("-" * 80)
    for sz in sizes:
        count = len(size_count[sz])
        bar = "█" * count
        if sz == "small":
            desc = "远距离 (占比<15%)"
        elif sz == "medium":
            desc = "中距离 (占比15-45%)"
        else:
            desc = "近距离 (占比>45%)"
        status = "✅" if count >= 3 else "❌" if count == 0 else "⚠️"
        print(f"  {status} {sz:8} : {count:2}张 {bar:<20} {desc}")

    print("-" * 80)

    print("\n🎯 缺失姿态清单 (需要补拍)")
    print("-" * 80)

    missing_positions = [p for p in positions if len(pos_count[p]) == 0]
    low_positions = [(p, len(pos_count[p])) for p in positions if 0 < len(pos_count[p]) < 3]
    missing_sizes = [s for s in sizes if len(size_count[s]) == 0]

    if missing_positions:
        print("\n  ❌ 完全缺失的位置 (0张):")
        for p in missing_positions:
            print(f"     • {p}")

    if low_positions:
        print("\n  ⚠️ 数量不足的位置 (<3张):")
        for p, c in low_positions:
            print(f"     • {p}: 仅{c}张")

    if missing_sizes:
        print("\n  ❌ 完全缺失的距离:")
        for s in missing_sizes:
            if s == "small":
                print(f"     • 远距离图片 (棋盘格小，占画面<15%)")
            elif s == "medium":
                print(f"     • 中距离图片")
            else:
                print(f"     • 近距离图片 (棋盘格大，占画面>45%)")

    print("\n" + "=" * 80)
    print("📋 具体补拍指南")
    print("=" * 80)

    print("""
┌─────────────────────────────────────────────────────────────────┐
│  🎯 补拍目标：再拍 10-15 张，重点覆盖以下姿态                    │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│  1️⃣ 左侧区域 (3-4张)                                           │
│     • 将棋盘格移到画面左侧边缘附近                               │
│     • 分别拍摄：左上、左中、左下各1张                            │
│     • 再倾斜棋盘格拍1-2张                                       │
│                                                                 │
│  2️⃣ 底部区域 (2-3张)                                           │
│     • 将棋盘格移到画面底部边缘                                   │
│     • 分别拍摄：左下、中下、右下各1张                            │
│                                                                 │
│  3️⃣ 近距离大尺寸 (3-4张) ⭐重要                                │
│     • 靠近相机，让棋盘格占画面50%以上                           │
│     • 分别在画面中心、四角各拍1张                               │
│     • 这对焦距标定非常关键！                                    │
│                                                                 │
│  4️⃣ 远距离小尺寸 (2张)                                         │
│     • 远离相机，让棋盘格占画面10%左右                          │
│     • 确保角点清晰可检测                                        │
│                                                                 │
│  5️⃣ 倾斜角度 (2-3张)                                           │
│     • 绕X轴倾斜（上下俯仰）                                     │
│     • 绕Y轴倾斜（左右旋转）                                     │
│     • 倾斜角度约15-30度                                        │
│                                                                 │
├─────────────────────────────────────────────────────────────────┤
│  💡 拍摄技巧：                                                   │
│     • 每张保持静止1秒，避免运动模糊                             │
│     • 棋盘格要平整，不要弯曲                                     │
│     • 光线均匀，避免反光                                        │
│     • 不同深度多拍几张（前后移动）                             │
└─────────────────────────────────────────────────────────────────┘
""")

    print("\n📈 现有图片详细列表")
    print("-" * 80)
    print(f"{'文件名':<20} | {'位置':<15} | {'尺寸':<8} | {'占比':<6} | {'模糊度'}")
    print("-" * 80)
    for r in sorted(results, key=lambda x: (x["position"], x["size"])):
        print(f"{r['name']:<20} | {r['position']:<15} | {r['size']:<8} | {r['coverage']:<6.1f}% | {r['blur']:.1f}")
    print("-" * 80)


def main():
    parser = argparse.ArgumentParser(description="分析标定图片姿态分布")
    parser.add_argument("--image-dir", required=True, help="图片目录")
    args = parser.parse_args()

    results = analyze_all_images(args.image_dir)

    if not results:
        print("❌ 未找到有效图片！")
        sys.exit(1)

    print(f"\n✅ 共检测到 {len(results)} 张有效图片\n")
    print_distribution_report(results)


if __name__ == "__main__":
    main()