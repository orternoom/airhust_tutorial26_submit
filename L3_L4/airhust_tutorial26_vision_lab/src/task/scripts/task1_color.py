#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""task1_color.py —— 颜色识别服务（HSV 版）

HSV 比 BGR 稳：亮度 V 变了不影响判定，背景灰色 S≈0 会被 S>100 直接排除。
"""

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger, TriggerResponse


# HSV 范围（OpenCV：H 0~179，S/V 0~255）
# 每种颜色可以有多段——红色跨 0 度，所以要两段
COLOR_RANGES = {
    "red":   (((0, 100, 50), (10, 255, 255)),
              ((170, 100, 50), (180, 255, 255))),
    "green": (((40, 100, 50), (80, 255, 255)),),
    "blue":  (((100, 100, 50), (140, 255, 255)),),
}
MIN_AREA = 500


def color_mask(hsv, ranges):
    """把多段范围合并成一张掩膜，再做开运算去噪、闭运算补洞"""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lower, upper in ranges:
        mask |= cv2.inRange(hsv, np.array(lower, np.uint8), np.array(upper, np.uint8))

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def find_blobs(mask, min_area=MIN_AREA):
    """返回 [(cx, cy, radius, area), ...]，面积小于 min_area 的丢掉"""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    blobs = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area:
            continue
        (cx, cy), radius = cv2.minEnclosingCircle(cnt)
        blobs.append((int(cx), int(cy), int(radius), int(area)))
    return blobs


class ColorService(object):
    def __init__(self):
        self.bridge = CvBridge()
        self.latest = None          # 最新一帧，订阅回调只负责更新它

        topic = rospy.get_param("~image_topic", "/usb_cam/image_raw")
        rospy.Subscriber(topic, Image, self.image_cb, queue_size=1)

        self.srv = rospy.Service("/vision/recognize", Trigger, self.handle_recognize)
        rospy.loginfo("颜色识别服务已就绪: /vision/recognize")

    def image_cb(self, msg):
        try:
            self.latest = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logerr("cv_bridge 转换失败: %s", e)

    def handle_recognize(self, req):
        if self.latest is None:
            return TriggerResponse(success=False, message="no_frame")

        hsv = cv2.cvtColor(self.latest, cv2.COLOR_BGR2HSV)
        h, w = hsv.shape[:2]
        cx0, cy0 = w / 2.0, h / 2.0

        # 取"离画面中心最近"的色块：无人机正下方就是画面中心，
        # 比"取面积最大"可靠（旁边那块可能更大）
        best = None                  # (距离, 颜色名, cx, cy, 面积)
        for name, ranges in COLOR_RANGES.items():
            for cx, cy, radius, area in find_blobs(color_mask(hsv, ranges)):
                dist = ((cx - cx0) ** 2 + (cy - cy0) ** 2) ** 0.5
                if best is None or dist < best[0]:
                    best = (dist, name, cx, cy, area)

        if best is None:
            rospy.logwarn("没找到色块，画面中心像素 BGR=%s",
                          self.latest[h // 2, w // 2])
            return TriggerResponse(success=False, message="no_color")

        dist, name, cx, cy, area = best
        rospy.loginfo("识别: %s  中心=(%d,%d)  距中心=%.0f px  面积=%d",
                      name, cx, cy, dist, area)
        return TriggerResponse(success=True, message=name)


if __name__ == "__main__":
    rospy.init_node("task1_color_service")
    ColorService()
    rospy.spin()
