#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""task3_tag.py —— 板块四 第三关：AprilTag 识别服务

C++（src/task3.cpp）负责飞，本节点负责看。两者通过 std_srvs/Trigger 通信：

    C++: vision_client.call(srv)
             |
             v
         /vision/tag_id  ──> 本节点：用 36h11 字典在最近几帧里找标签
             |
             v
    C++: srv.response.message  <──  标签编号（十进制字符串，如 "1"）
                                    success=True；失败时 message 是
                                    "no_tag" / "no_frame"

这一关最容易踩的坑是**家族选错**：地图里是 36h11，你却用 25h9，
detectMarkers 一个都不会报错，只是静默返回空。所以本节点做了两件事：
  1. 家族从 config/task3.yaml 的 tag_family 读，默认 36h11；
  2. 配的家族找不到时，会再试另外两个家族，并在日志里明确提醒
     "用 xxx 才检到，家族配错了？"——不报错不等于没错，得有人告诉你。

检测策略：
  1. 灰度图，用对应家族的字典 detectMarkers（内部自带自适应阈值）
  2. 原图找不到 → 放大 2 倍再找（飞得高时标签只有几十像素）
  3. 缓存最近 5 帧，一次请求从新到旧挨个试
"""

import collections

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger, TriggerResponse

MAX_FRAMES = 5     # 缓存最近 5 帧
MIN_SIDE_PX = 40   # 标签边长小于这个像素数就不信它

# 三种 AprilTag 家族。地图里用的是 36h11（6×6 数据格 + 边框 = 8×8）
FAMILIES = {
    "16h5": cv2.aruco.DICT_APRILTAG_16H5,
    "25h9": cv2.aruco.DICT_APRILTAG_25H9,
    "36h11": cv2.aruco.DICT_APRILTAG_36H11,
}


def make_detector(family):
    """按家族造一个"检测函数"，兼容 OpenCV 新旧两套 aruco 接口。

    OpenCV 4.7 起推荐 cv2.aruco.ArucoDetector 对象；
    4.2 ~ 4.6 只有 cv2.aruco.Dictionary_get + 函数式 detectMarkers。
    统一成 callable：detect(gray) -> (corners, ids, rejected)
    """
    if hasattr(cv2.aruco, "ArucoDetector"):
        dictionary = cv2.aruco.getPredefinedDictionary(FAMILIES[family])
        aruco = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return lambda gray: aruco.detectMarkers(gray)

    dictionary = cv2.aruco.Dictionary_get(FAMILIES[family])
    params = cv2.aruco.DetectorParameters_create()
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def detect_tags(detect, gray):
    """检测一张灰度图，返回 [(tag_id, corners), ...]，corners 是 4×2 数组。"""
    corners, ids, _ = detect(gray)
    if ids is None:
        return []
    return [(int(tag_id), np.asarray(corner, dtype=np.float32).reshape(4, 2))
            for tag_id, corner in zip(ids.flatten(), corners)]


def quad_side(points):
    """四边形四条边的平均长度（像素）。"""
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    return float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))


class TagService(object):
    def __init__(self):
        self.bridge = CvBridge()
        self.frames = collections.deque(maxlen=MAX_FRAMES)

        image_topic = rospy.get_param("image_topic", "/usb_cam/image_raw")
        service_name = rospy.get_param("vision_service", "/vision/tag_id")
        family = rospy.get_param("tag_family", "36h11")
        self.min_side = rospy.get_param("tag_min_side_px", MIN_SIDE_PX)
        self.debug_image = rospy.get_param("tag_debug_image", "")

        if family not in FAMILIES:
            rospy.logwarn("未知家族 %s，退回 36h11（可选：%s）",
                          family, ", ".join(FAMILIES.keys()))
            family = "36h11"
        self.family = family

        # 先按配置的家族找；找不到再试另外两个，用来提示"家族配错了"
        ordered = [family] + [name for name in FAMILIES if name != family]
        self.detectors = [(name, make_detector(name)) for name in ordered]

        rospy.Subscriber(image_topic, Image, self.image_cb, queue_size=1)
        rospy.Service(service_name, Trigger, self.handle)
        rospy.loginfo("AprilTag 识别服务已就绪: %s（家族 %s，图像话题 %s）",
                      service_name, self.family, image_topic)

    def image_cb(self, msg):
        """回调只做一件事：把最新一帧转成 numpy 数组存起来。"""
        try:
            self.frames.append(self.bridge.imgmsg_to_cv2(msg, "bgr8"))
        except Exception as e:
            rospy.logerr("cv_bridge 转换失败: %s", e)

    @staticmethod
    def _variants(gray):
        """两种"看法"：原图 / 放大 2 倍。返回 (图, 缩放倍数)。"""
        yield gray, 1.0
        yield cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC), 2.0

    def decode_frame(self, frame):
        """解一帧，返回 {id, family, side, dist}，没有就返回 None。"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape[:2]
        center = np.array([w / 2.0, h / 2.0], dtype=np.float32)

        for family, detect in self.detectors:
            for image, scale in self._variants(gray):
                found = []
                for tag_id, corners in detect_tags(detect, image):
                    # 放大图上找到的角点要除回原图尺寸
                    points = corners / scale
                    side = quad_side(points)
                    if side < self.min_side:
                        continue
                    found.append({
                        "id": tag_id,
                        "family": family,
                        "side": side,
                        # 无人机就在标签正上方，取离画面中心最近的那个
                        "dist": float(np.linalg.norm(points.mean(axis=0) - center)),
                    })
                if not found:
                    continue

                if family != self.family:
                    rospy.logwarn("配置的家族 %s 没检到，但用 %s 检到了标签；检查 tag_family",
                                  self.family, family)
                return min(found, key=lambda item: item["dist"])

        return None

    def handle(self, req):
        """服务回调：C++ 每次请求，就把缓存里的帧从新到旧试着解一遍。"""
        if not self.frames:
            return TriggerResponse(success=False, message="no_frame")

        for frame in reversed(self.frames):
            result = self.decode_frame(frame)
            if result is None:
                continue

            h, w = frame.shape[:2]
            rospy.loginfo("检测到 AprilTag: family=%s id=%d（边长 %.0f px，"
                          "离画面中心 %.0f px，画面 %dx%d）",
                          result["family"], result["id"], result["side"],
                          result["dist"], w, h)
            return TriggerResponse(success=True, message=str(result["id"]))

        # 全部失败：把最后一帧存下来，方便回看
        if self.debug_image:
            try:
                cv2.imwrite(self.debug_image, self.frames[-1])
                rospy.logwarn("没检测到标签，最后一帧已存到 %s", self.debug_image)
            except Exception as e:
                rospy.logwarn("存调试图失败: %s", e)
        else:
            rospy.logwarn("缓存里这几帧都没有检测到 AprilTag（家族 %s）", self.family)
        return TriggerResponse(success=False, message="no_tag")


if __name__ == "__main__":
    rospy.init_node("task3_tag_service")
    TagService()
    rospy.spin()
