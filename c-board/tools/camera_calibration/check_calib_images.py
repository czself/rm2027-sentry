#!/usr/bin/env python3
"""内参标定图片质量预检 —— 逐张分析角点检测、模糊度、姿态分布。

用法:
    python check_calib_images.py --image-dir calib_images

输出:
    每张图的: 角点检测结果 / 模糊度评分 / 棋盘占比 / 姿态估计
    整体统计: 通过率 / 建议补充的姿态
"""

import argparse
import os
import sys
from pathlib import Path

import cv2
import numpy as np

PATTERN_COLS = 9
PATTERN_ROWS = 6


def laplacian_variance(gray):
    """Laplacian 方差作为模糊度指标。越大越清晰。"""
    return cv2.Laplacian(gray, cv2.CV_64F).var()


def chessboard_coverage(corners, img_w, img_h):
    """棋盘格占画面的面积比例 (0~1)。"""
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
    area = w * h
    total = img_w * img_h
    return float(area / total)


def estimate_pose_type(corners, img_w, img_h):
    """粗略估计棋盘在画面中的位置类型。

    返回: (horizontal, vertical, size)
      horizontal: left/center/right
      vertical:   top/center/bottom
      size:       small/medium/large
    """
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


def analyze_image(path):
    """分析单张图, 返回结果字典。"""
    name = path.name
    img = cv2.imread(str(path))
    if img is None:
        return {"name": name, "ok": False, "reason": "无法读取"}

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h, w = img.shape[:2]

    # 角点检测
    ret, corners = cv2.findChessboardCorners(
        gray, (PATTERN_COLS, PATTERN_ROWS), None
    )

    # 模糊度
    blur_score = laplacian_variance(gray)

    result = {
        "name": name,
        "w": w, "h": h,
        "ok": bool(ret),
        "blur": round(blur_score, 1),
        "corners": int(PATTERN_COLS * PATTERN_ROWS) if ret else 0,
    }

    if ret:
        cov = chessboard_coverage(corners, w, h)
        horiz, vert, sz = estimate_pose_type(corners, w, h)
        result["coverage"] = f"{cov*100:.0f}%"
        result["position"] = f"{horiz}-{vert}"
        result["size"] = sz
        result["reason"] = ""
    else:
        result["coverage"] = "N/A"
        result["position"] = "N/A"
        result["size"] = "none"
        result["reason"] = "角点未检测到"

    # 模糊度判断
    if blur_score < 100:
        result["blur_level"] = "严重模糊"
    elif blur_score < 300:
        result["blur_level"] = "较模糊"
    elif blur_score < 800:
        result["blur_level"] = "正常"
    else:
        result["blur_level"] = "清晰"

    return result


def main():
    parser = argparse.ArgumentParser(description="标定图片质量预检")
    parser.add_argument("--image-dir", default="calib_images",
                        help="标定图片目录")
    args = parser.parse_args()

    d = Path(args.image_dir)
    if not d.is_dir():
        print(f"错误: 目录不存在: {d}")
        sys.exit(1)

    exts = ('.jpg', '.jpeg', '.png', '.bmp', '.ppm')
    paths = sorted(p for p in d.iterdir() if p.suffix.lower() in exts)

    if not paths:
        print(f"错误: {d} 下没有图片文件")
        sys.exit(1)

    print(f"{'='*80}")
    print(f"标定图片质量预检 — {len(paths)} 张")
    print(f"{'='*80}")
    print()

    results = []
    for p in paths:
        r = analyze_image(p)
        results.append(r)

        status = "OK" if r["ok"] else "FAIL"
        print(f"[{status}] {r['name']}")
        print(f"       尺寸: {r['w']}×{r['h']}  "
              f"角点: {r['corners']}/{PATTERN_COLS*PATTERN_ROWS}  "
              f"模糊度: {r['blur']} ({r['blur_level']})")
        if r["ok"]:
            print(f"       占比: {r['coverage']}  "
                  f"位置: {r['position']}  大小: {r['size']}")
        else:
            print(f"       原因: {r['reason']}")
        print()

    # 统计汇总
    n_ok = sum(1 for r in results if r["ok"])
    n_total = len(results)
    n_blurry = sum(1 for r in results if r["blur"] < 300 and r["ok"])

    positions = {}
    sizes = {}
    for r in results:
        if r["ok"]:
            pos = r.get("position", "?")
            sz = r.get("size", "?")
            positions[pos] = positions.get(pos, 0) + 1
            sizes[sz] = sizes.get(sz, 0) + 1

    print(f"{'='*80}")
    print(f"统计汇总")
    print(f"{'='*80}")
    print(f"  总数:     {n_total}")
    print(f"  角点通过: {n_ok} ({100*n_ok/max(1,n_total):.0f}%)")
    print(f"  较模糊:   {n_blurry} (建议删除重拍)")
    print(f"\n  位置分布:")
    for k, v in sorted(positions.items()):
        print(f"    {k}: {v} 张")
    print(f"\n  尺寸分布:")
    for k, v in sorted(sizes.items()):
        print(f"    {k}: {v} 张")

    # 建议
    print(f"\n{'='*80}")
    print(f"建议")
    print(f"{'='*80}")

    missing_pos = set(["left-center", "center-top", "center-bottom",
                       "right-center"]) - set(positions.keys())
    if missing_pos:
        print(f"  ⚠ 缺少以下位置的图片: {', '.join(missing_pos)}")

    if sizes.get("small", 0) < 3:
        print(f"  ⚠ 小尺寸(远距离)图片偏少 (<3张), 建议多拍几张远的")
    if sizes.get("large", 0) < 3:
        print(f"  ⚠ 大尺寸(近距离)图片偏少 (<3张), 建议多拍几张近的")

    if n_ok >= 15:
        print(f"\n  ✅ 有效图片 {n_ok} ≥ 15, 可以开始标定")
        print(f"     运行: python camera_calibrate_intrinsics.py --image-dir {args.image_dir}")
    else:
        print(f"\n  ❌ 有效图片 {n_ok} < 15, 请继续采集")

    if n_blurry > 0:
        print(f"\n  ⚠ 有 {n_blurry} 张较模糊的图片, 标定前考虑删除")


if __name__ == "__main__":
    main()