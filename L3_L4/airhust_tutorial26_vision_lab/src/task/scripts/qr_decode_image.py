#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""qr_decode_image.py —— 离线解一张图（不用起飞，先确认 OpenCV 认得这个码）

用法：
    python3 scripts/qr_decode_image.py qr.png
    python3 scripts/qr_decode_image.py assets/*.png

它会打印解出来的内容，并把画了框的结果存成 <原文件名>_qr_result.png。
调不通仿真的时候，先拿仿真地图里的贴图试：

    python3 scripts/qr_decode_image.py \
        ~/airhust_tutorial26_vision_lab/src/lab_vision_sim_task4/models/qr_pad/materials/textures/qr.png

这里的解码逻辑和 task2_qr.py 里是同一套（多码接口 → 单码接口 → 放大 → 二值化），
故意抄了一份，是为了这个脚本不依赖 rospy，随便哪个 Python 环境都能跑。
"""

import os
import sys

import cv2
import numpy as np

MIN_SIDE_PX = 30


def variants(gray):
    yield gray, 1.0
    big = cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
    yield big, 2.0
    binary = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 10)
    yield binary, 1.0


def detect(detector, image):
    found = []
    # detectAndDecodeMulti 要 OpenCV 4.3 以上才有，老版本直接跳过
    try:
        if hasattr(detector, "detectAndDecodeMulti"):
            ok, texts, points, _ = detector.detectAndDecodeMulti(image)
            if ok and points is not None and len(texts) > 0:
                for text, quad in zip(texts, points):
                    if text:
                        found.append((text, quad))
                if found:
                    return found
    except cv2.error:
        pass

    text, quad, _ = detector.detectAndDecode(image)
    if text and quad is not None:
        found.append((text, quad))
    return found


def decode(image):
    """返回 [(text, points), ...]，points 是原图坐标系下的 4x2 数组。"""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    detector = cv2.QRCodeDetector()
    results = []

    for variant, scale in variants(gray):
        for text, quad in detect(detector, variant):
            points = np.asarray(quad, dtype=np.float32).reshape(4, 2) / scale
            edges = [np.linalg.norm(points[i] - points[(i + 1) % 4]) for i in range(4)]
            if float(np.mean(edges)) < MIN_SIDE_PX:
                continue
            results.append((text, points))
        if results:
            break
    return results


def annotate(image, results):
    canvas = image.copy()
    for text, points in results:
        pts = points.astype(np.int32)
        cv2.polylines(canvas, [pts], True, (0, 0, 255), 2)
        cv2.putText(canvas, str(text), (int(pts[0][0]), max(int(pts[0][1]) - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2, cv2.LINE_AA)
    return canvas


def main(paths):
    if not paths:
        print("用法: python3 scripts/qr_decode_image.py 图片1.png [图片2.png ...]")
        return 1

    for path in paths:
        image = cv2.imread(path)
        if image is None:
            print("[失败] 读不到图片: %s" % path)
            continue

        results = decode(image)
        print("\n图片: %s（%dx%d）" % (path, image.shape[1], image.shape[0]))
        if not results:
            print("  没解出二维码")
            continue
        for text, points in results:
            cx, cy = points.mean(axis=0)
            print("  内容: %s" % text)
            print("  中心: (%.0f, %.0f)" % (cx, cy))

        base, _ = os.path.splitext(path)
        out = base + "_qr_result.png"
        cv2.imwrite(out, annotate(image, results))
        print("  标注图: %s" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
