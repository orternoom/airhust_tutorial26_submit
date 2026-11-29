#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""task2_qr.py —— 板块四 第二关：二维码识别服务

C++（src/task2.cpp）负责飞，本节点负责看。两者通过 std_srvs/Trigger 通信：

    C++: vision_client.call(srv)
             |
             v
         /vision/qr_decode  ──> 本节点：从最近几帧下视图像里解码
             |
             v
    C++: srv.response.message  <──  解出来的字符串
                                    success=True；失败时 success=False，
                                    message 是 "no_qr" / "no_frame"

为什么还用 Trigger？第一关就是这么写的，够用：
success 表示"这次解没解出来"，message 装字符串内容，不用再定义新消息。

解码策略（由易到难，任何一步成功就返回）：
    1. 灰度图，先 detectAndDecodeMulti（一帧里可能不止一个码），
       没结果再退回 detectAndDecode（单码接口）
    2. 原图解不出 → 放大 2 倍再解（无人机飞得高时码只有几十像素）
    3. 还不行 → 自适应二值化再解（光照不均 / 阴影）
另外缓存最近 5 帧，一次请求里从新到旧挨个试，单帧糊了也不至于失败。
"""

import collections

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger, TriggerResponse

MAX_FRAMES = 5     # 缓存最近 5 帧
MIN_SIDE_PX = 30   # 二维码边长小于这个像素数就不信它：太小容易解出错字


def normalize_text(text):
    """把 OpenCV 返回的 str 还原成正确的 UTF-8。

    OpenCV 的 Python 接口有时用 latin-1 解释二维码里的字节，
    中文内容会变成乱码；这里按 UTF-8 再解一次，解不动就原样返回。
    """
    try:
        raw = text.encode("latin-1")
    except UnicodeEncodeError:
        return text  # 已经是正常字符串，不用动
    try:
        return raw.decode("utf-8")
    except UnicodeDecodeError:
        return text


def quad_side(points):
    """四边形四条边的平均长度（像素）。"""
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    return float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))


class QrService(object):
    def __init__(self):
        self.bridge = CvBridge()
        self.frames = collections.deque(maxlen=MAX_FRAMES)  # 只留最新的几帧
        self.detector = cv2.QRCodeDetector()

        # 参数和 C++ 读的是同一份 config/task2.yaml
        image_topic = rospy.get_param("image_topic", "/usb_cam/image_raw")
        service_name = rospy.get_param("vision_service", "/vision/qr_decode")
        self.min_side = rospy.get_param("qr_min_side_px", MIN_SIDE_PX)
        self.debug_image = rospy.get_param("qr_debug_image", "")

        rospy.Subscriber(image_topic, Image, self.image_cb, queue_size=1)
        rospy.Service(service_name, Trigger, self.handle)
        rospy.loginfo("二维码识别服务已就绪: %s（图像话题 %s）", service_name, image_topic)

    def image_cb(self, msg):
        """回调只做一件事：把最新一帧转成 numpy 数组存起来。"""
        try:
            self.frames.append(self.bridge.imgmsg_to_cv2(msg, "bgr8"))
        except Exception as e:
            rospy.logerr("cv_bridge 转换失败: %s", e)

    @staticmethod
    def _variants(gray):
        """三种"看法"：原图 / 放大 2 倍 / 自适应二值化，返回 (图, 缩放倍数)。"""
        yield gray, 1.0
        big = cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        yield big, 2.0
        binary = cv2.adaptiveThreshold(
            gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 10)
        yield binary, 1.0

    def _detect(self, image):
        """在单张灰度图上找码，返回 [(text, quad), ...]。

        先试多码接口，没结果再退回单码接口——板块三第二关就是这么写的。
        """
        found = []
        # detectAndDecodeMulti 要 OpenCV 4.3 以上才有；老版本没有就跳过，直接用单码接口
        try:
            if hasattr(self.detector, "detectAndDecodeMulti"):
                ok, texts, points, _ = self.detector.detectAndDecodeMulti(image)
                if ok and points is not None and len(texts) > 0:
                    for text, quad in zip(texts, points):
                        if text:
                            found.append((text, quad))
                    if found:
                        return found
        except cv2.error as e:  # 某些 OpenCV 版本对异常输入会抛错
            rospy.logdebug("detectAndDecodeMulti 异常: %s", e)

        try:
            text, quad, _ = self.detector.detectAndDecode(image)
            if text and quad is not None:
                found.append((text, quad))
        except cv2.error as e:
            rospy.logdebug("detectAndDecode 异常: %s", e)
        return found

    def decode_frame(self, frame):
        """解一帧，返回 [{text, points, side, dist}, ...]，没有就返回 []。"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape[:2]
        center = np.array([w / 2.0, h / 2.0], dtype=np.float32)

        results = []
        for image, scale in self._variants(gray):
            for text, quad in self._detect(image):
                # 放大图上找到的坐标要除回原图尺寸，后面画框、算偏差才准
                points = np.asarray(quad, dtype=np.float32).reshape(4, 2) / scale
                side = quad_side(points)
                if side < self.min_side:
                    rospy.logwarn("解出一个码，但边长只有 %.0f px，太小，忽略", side)
                    continue
                results.append({
                    "text": normalize_text(text),
                    "points": points,
                    "side": side,
                    # 无人机就在码正上方，所以"离画面中心越近"越可信
                    "dist": float(np.linalg.norm(points.mean(axis=0) - center)),
                })
            if results:
                break  # 原图就解出来了，不用再放大/二值化

        return results

    def handle(self, req):
        """服务回调：C++ 每次请求，就把缓存里的帧从新到旧试着解一遍。"""
        if not self.frames:
            return TriggerResponse(success=False, message="no_frame")

        for frame in reversed(self.frames):
            results = self.decode_frame(frame)
            if not results:
                continue

            best = min(results, key=lambda item: item["dist"])
            h, w = frame.shape[:2]
            rospy.loginfo("解出二维码: %s（边长 %.0f px，离画面中心 %.0f px，画面 %dx%d）",
                          best["text"], best["side"], best["dist"], w, h)
            return TriggerResponse(success=True, message=best["text"])

        # 全部失败：把最后一帧存下来，方便回看是不是画面里根本没有码
        if self.debug_image:
            try:
                cv2.imwrite(self.debug_image, self.frames[-1])
                rospy.logwarn("没解出来，最后一帧已存到 %s", self.debug_image)
            except Exception as e:
                rospy.logwarn("存调试图失败: %s", e)
        else:
            rospy.logwarn("缓存里这几帧都没有解出二维码")
        return TriggerResponse(success=False, message="no_qr")


if __name__ == "__main__":
    rospy.init_node("task2_qr_service")
    QrService()
    rospy.spin()
