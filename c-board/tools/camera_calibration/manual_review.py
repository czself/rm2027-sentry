#!/usr/bin/env python3
"""人工逐张审查标定图片，判断是否包含有效棋盘格。"""

import cv2
import numpy as np
from pathlib import Path
import shutil

IMAGE_DIR = Path("calib_images_run7")
OUTPUT_DIR = Path("calib_images_run7_valid")
PATTERN_SIZE = (9, 6)


def analyze_image(img_path):
    """分析单张图片，返回详细信息。"""
    img = cv2.imread(str(img_path))
    if img is None:
        return None

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h, w = img.shape[:2]

    # 基本统计
    brightness = np.mean(gray)
    contrast = np.std(gray)
    blur_score = cv2.Laplacian(gray, cv2.CV_64F).var()

    # 角点检测
    ret, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, None)

    # 判断图像内容类型
    content_type = "UNKNOWN"
    if ret:
        content_type = "CHESSBOARD_FOUND"
    elif brightness < 30:
        content_type = "TOO_DARK"
    elif brightness > 200:
        content_type = "TOO_BRIGHT"
    elif contrast < 20:
        content_type = "LOW_CONTRAST"  # 可能是纯色或模糊
    elif blur_score < 50:
        content_type = "VERY_BLURRY"
    else:
        content_type = "NO_CHESSBOARD"  # 有内容但无棋盘格

    result = {
        "path": img_path.name,
        "size": f"{w}x{h}",
        "brightness": round(brightness, 1),
        "contrast": round(contrast, 1),
        "blur": round(blur_score, 1),
        "has_chessboard": bool(ret),
        "content_type": content_type,
        "corners": 54 if ret else 0,
    }

    return result


def main():
    OUTPUT_DIR.mkdir(exist_ok=True)

    images = sorted(IMAGE_DIR.glob("*.ppm"))
    print(f"\n{'='*80}")
    print(f"📋 人工审查报告 - 共 {len(images)} 张图片")
    print(f"{'='*80}\n")

    valid_count = 0
    invalid_count = 0
    valid_images = []
    invalid_details = {}

    for i, img_path in enumerate(images, 1):
        result = analyze_image(img_path)
        if result is None:
            continue

        status = "✅" if result["has_chessboard"] else "❌"
        print(f"[{i:3d}] {status} {result['path']:<20} | "
              f"亮度:{result['brightness']:5.1f} | "
              f"对比度:{result['contrast']:5.1f} | "
              f"清晰度:{result['blur']:6.1f} | "
              f"{result['content_type']}")

        if result["has_chessboard"]:
            valid_count += 1
            valid_images.append(img_path)
            # 复制到有效目录
            shutil.copy2(img_path, OUTPUT_DIR / img_path.name)
        else:
            invalid_count += 1
            ctype = result["content_type"]
            if ctype not in invalid_details:
                invalid_details[ctype] = []
            invalid_details[ctype].append(result["path"])

    # 统计汇总
    print(f"\n{'='*80}")
    print(f"📊 审查结果汇总")
    print(f"{'='*80}")
    print(f"✅ 有效图片（含棋盘格）: {valid_count} 张 ({valid_count/len(images)*100:.1f}%)")
    print(f"❌ 无效图片: {invalid_count} 张 ({invalid_count/len(images)*100:.1f}%)")

    if invalid_details:
        print(f"\n❌ 无效图片分类:")
        for ctype, files in invalid_details.items():
            print(f"\n  {ctype}: {len(files)} 张")
            for f in files[:5]:  # 只显示前5个
                print(f"    - {f}")
            if len(files) > 5:
                print(f"    ... 还有 {len(files)-5} 张")

    print(f"\n✅ 有效图片已复制到: {OUTPUT_DIR}/")
    print(f"   共 {valid_count} 张可用于标定")

    if valid_count >= 15:
        print(f"\n🎉 有效图片数量充足！可以开始内参标定。")
        print(f"   运行: python3 camera_calibrate_intrinsics.py --image-dir {OUTPUT_DIR}")
    else:
        print(f"\n⚠️ 有效图片不足15张，建议继续采集。")


if __name__ == "__main__":
    main()