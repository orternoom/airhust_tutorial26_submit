#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ocr_test_image.py —— 离线读一张图里的文字（不开 Gazebo，先把 OCR 调通）

用法：
    python3 scripts/ocr_test_image.py 图片.png

它会把每种预处理、每个方向、每个 psm 的尝试都打印出来，最后给出识别结果，
并把真正送进 tesseract 的那张图存成 <原文件名>_ocr_input.png。
调不出字的时候，先看这张图：黑底白字、字太小、方向不对，一眼就能看出来。

先拿仿真地图里的贴图试（注意这张贴图本身转了 90°，脚本会自动转回来）：

    python3 scripts/ocr_test_image.py \
        ~/airhust_tutorial26_vision_lab/src/lab_vision_sim_task4/models/text_pad/materials/textures/airhust_text.png

这里的预处理和 task4_ocr.py 是同一套，故意抄了一份，为了让脚本不依赖 rospy。
"""

import os
import sys

import cv2
import numpy as np

try:
    import pytesseract
except ImportError:
    print("没装 pytesseract。先执行：")
    print("  sudo apt install tesseract-ocr")
    print("  pip install pytesseract")
    sys.exit(1)

TARGET_TEXT_HEIGHT = 80
MIN_CHARS = 3


def find_pad_rect(gray):
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    _, bright = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(biggest) < 0.02 * gray.size:
        return None
    return cv2.boundingRect(biggest)


def text_strip_rect(binary):
    dark = cv2.bitwise_not(binary)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    ys, xs = np.nonzero(dark)
    if len(xs) < 200:
        return None
    x0, x1 = int(xs.min()), int(xs.max())
    y0, y1 = int(ys.min()), int(ys.max())
    w, h = x1 - x0 + 1, y1 - y0 + 1
    if h == 0 or w / float(h) < 2.0:
        return None
    return x0, y0, w, h


def scale_to_height(image, target):
    height = image.shape[0]
    if height <= 0:
        return image
    scale = max(1.0, min(target / float(height), 6.0))
    if abs(scale - 1.0) < 0.01:
        return image
    return cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)


def scale_to_width(image, target):
    width = image.shape[1]
    if width <= 0:
        return image
    scale = max(1.0, min(target / float(width), 3.0))
    if abs(scale - 1.0) < 0.01:
        return image
    return cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)


def clean_text(raw):
    text = " ".join(raw.split())
    text = "".join(ch for ch in text if ch.isalnum() or ch == " ")
    return text.strip()


def candidates(gray, psm=7):
    rect = find_pad_rect(gray)
    if rect is None:
        pad = gray
    else:
        x, y, w, h = rect
        pad = gray[y:y + h, x:x + w]

    blur = cv2.GaussianBlur(pad, (3, 3), 0)
    _, binary = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    strip = text_strip_rect(binary)
    if strip is not None:
        x, y, w, h = strip
        # 往外扩一圈白边，和 task4_ocr.py 保持完全一致
        mx = max(8, int(0.03 * w))
        my = max(8, int(0.15 * h))
        x0, y0 = max(0, x - mx), max(0, y - my)
        x1 = min(binary.shape[1], x + w + mx)
        y1 = min(binary.shape[0], y + h + my)
        yield "strip-bin", scale_to_height(binary[y0:y1, x0:x1], TARGET_TEXT_HEIGHT), psm
        yield "strip-gray", scale_to_height(pad[y0:y1, x0:x1], TARGET_TEXT_HEIGHT), psm

    yield "pad-bin", scale_to_width(binary, 800), 6


def main(argv):
    if not argv:
        print("用法: python3 scripts/ocr_test_image.py 图片.png")
        return 1

    path = argv[0]
    image = cv2.imread(path)
    if image is None:
        print("[失败] 读不到图片: %s" % path)
        return 1

    try:
        pytesseract.get_tesseract_version()
    except pytesseract.TesseractNotFoundError:
        print("找不到 tesseract，先执行： sudo apt install tesseract-ocr")
        return 1

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    print("\n图片: %s（%dx%d）" % (path, image.shape[1], image.shape[0]))

    for direction, rot in (("0", None),
                           ("90ccw", cv2.ROTATE_90_COUNTERCLOCKWISE),
                           ("90cw", cv2.ROTATE_90_CLOCKWISE)):
        rotated = gray if rot is None else cv2.rotate(gray, rot)
        for label, img, psm in candidates(rotated):
            raw = pytesseract.image_to_string(img, lang="eng", config="--psm %d" % psm)
            text = clean_text(raw)
            print("  [方向 %-5s / %-10s psm=%d] %r" % (direction, label, psm, text))
            if len(text.replace(" ", "")) >= MIN_CHARS:
                print("\n识别结果: %s" % text)

                base, _ = os.path.splitext(path)
                out = base + "_ocr_input.png"
                cv2.imwrite(out, img)
                print("送进 tesseract 的图: %s" % out)
                return 0

    print("\n没读出文字。看上面每次的原始输出，再检查预处理图/方向/字号")
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
