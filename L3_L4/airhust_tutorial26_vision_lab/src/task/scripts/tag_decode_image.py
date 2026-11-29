#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tag_decode_image.py —— 离线解一张 AprilTag 图片（不用起飞，先确认家族和编号）

用法：
    python3 scripts/tag_decode_image.py 图片.png
    python3 scripts/tag_decode_image.py 图片.png 36h11

第一个参数是图片，第二个参数可选，是家族（16h5 / 25h9 / 36h11），默认 36h11。
配的家族找不到时，会自动再试另外两个，并在输出里告诉你——这就是在提醒：
**家族配错不会报错，只会静默地什么都检不到。**

先拿仿真地图里的贴图试：

    python3 scripts/tag_decode_image.py \
        ~/airhust_tutorial26_vision_lab/src/lab_vision_sim_task4/models/tag_pad/materials/textures/tag36h11_1.png

这里的检测逻辑和 task3_tag.py 是同一套（字典 + 放大兜底），
故意抄一份，是为了这个脚本不依赖 rospy。
"""

import os
import sys

import cv2
import numpy as np

MIN_SIDE_PX = 40

FAMILIES = {
    "16h5": cv2.aruco.DICT_APRILTAG_16H5,
    "25h9": cv2.aruco.DICT_APRILTAG_25H9,
    "36h11": cv2.aruco.DICT_APRILTAG_36H11,
}


def make_detector(family):
    """兼容 OpenCV 新旧 aruco 接口，返回 detect(gray) -> (corners, ids, rejected)。"""
    if hasattr(cv2.aruco, "ArucoDetector"):
        dictionary = cv2.aruco.getPredefinedDictionary(FAMILIES[family])
        aruco = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return lambda gray: aruco.detectMarkers(gray)

    dictionary = cv2.aruco.Dictionary_get(FAMILIES[family])
    params = cv2.aruco.DetectorParameters_create()
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def detect_tags(detect, gray):
    corners, ids, _ = detect(gray)
    if ids is None:
        return []
    return [(int(tag_id), np.asarray(corner, dtype=np.float32).reshape(4, 2))
            for tag_id, corner in zip(ids.flatten(), corners)]


def variants(gray):
    yield gray, 1.0
    yield cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC), 2.0


def decode(image, families):
    """返回 (family, [{id, corners, side}])；没找到返回 (None, [])。"""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    for family in families:
        detect = make_detector(family)
        for variant, scale in variants(gray):
            found = []
            for tag_id, corners in detect_tags(detect, variant):
                points = corners / scale
                edges = [np.linalg.norm(points[i] - points[(i + 1) % 4]) for i in range(4)]
                side = float(np.mean(edges))
                if side < MIN_SIDE_PX:
                    continue
                found.append({"id": tag_id, "corners": points, "side": side})
            if found:
                return family, found
    return None, []


def annotate(image, results):
    canvas = image.copy()
    for item in results:
        pts = item["corners"].astype(np.int32)
        cv2.polylines(canvas, [pts], True, (0, 255, 0), 2)
        cv2.putText(canvas, "id=%d" % item["id"],
                    (int(pts[0][0]), max(int(pts[0][1]) - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2, cv2.LINE_AA)
    return canvas


def main(argv):
    if not argv:
        print("用法: python3 scripts/tag_decode_image.py 图片.png [家族]")
        return 1

    path = argv[0]
    family = argv[1] if len(argv) > 1 else "36h11"
    if family not in FAMILIES:
        print("未知家族 %s（可选：%s）" % (family, ", ".join(FAMILIES.keys())))
        return 1

    image = cv2.imread(path)
    if image is None:
        print("[失败] 读不到图片: %s" % path)
        return 1

    families = [family] + [name for name in FAMILIES if name != family]
    found_family, results = decode(image, families)

    print("\n图片: %s（%dx%d）" % (path, image.shape[1], image.shape[0]))
    if not results:
        print("  没检测到标签（家族 %s，也试了另外两个）" % family)
        return 0

    if found_family != family:
        print("  注意：配置的家族 %s 没检到，用 %s 才检到！" % (family, found_family))
    print("  家族: %s" % found_family)
    for item in results:
        cx, cy = item["corners"].mean(axis=0)
        print("  编号: %d" % item["id"])
        print("  中心: (%.0f, %.0f)，边长 %.0f px" % (cx, cy, item["side"]))

    base, _ = os.path.splitext(path)
    out = base + "_tag_result.png"
    cv2.imwrite(out, annotate(image, results))
    print("  标注图: %s" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
