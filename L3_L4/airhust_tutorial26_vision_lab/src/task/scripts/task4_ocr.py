#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""task4_ocr.py —— 板块四 第四关：文字识别服务（Tesseract）

C++（src/task4.cpp）负责飞，本节点负责看。两者通过 std_srvs/Trigger 通信：

    C++: vision_client.call(srv)
             |
             v
         /vision/ocr  ──> 本节点：预处理 + pytesseract 读字
             |
             v
    C++: srv.response.message  <──  识别出的文字（如 "AIRHUST"）
                                    success=True；失败时 "no_text" / "no_frame"

为什么这一关不能像前两关那样"把整帧丢进去"？
Tesseract 对输入很挑：黑字白底、字够大、方向水平。直接喂整帧，
地面灰、靶标边、字又小，读出来多半是空的。所以这里做四步预处理：

    1. Otsu 二值化，找最大的白色块 —— 那是靶标，顺手把地面裁掉
    2. 在靶标里找黑字的外接矩形 —— 只留文字那一条
    3. 把文字高度缩放到固定值（默认 80 px）—— 这样飞多高都能认
    4. 依次试 psm 7（一行字）/ psm 6（一整块）/ 转 90° 再试

另外整次请求有时间预算（默认 0.25 s）：OCR 比二维码慢得多，
一次服务调用要是拖到 0.5 s 以上，PX4 会以为 OFFBOARD 断流，自己退出模式。
所以宁可返回失败让 C++ 重试，也不能一直占着服务。
"""

import time

import cv2
import numpy as np
import pytesseract
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger, TriggerResponse

TARGET_TEXT_HEIGHT = 80   # 预处理后文字的高度（px）
MIN_CHARS = 3             # 少于这么多个字符就当没读出来
TIME_BUDGET = 0.25        # 一次服务请求最多花多久（秒）


def find_pad_rect(gray):
    """Otsu 二值化后找最大的亮块（白色靶标），返回它的外接矩形 (x, y, w, h)。

    找不到（比如整帧都是地面）就返回 None，后面退回整帧处理。
    """
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    _, bright = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    biggest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(biggest) < 0.02 * gray.size:   # 太小，不像靶标
        return None
    return cv2.boundingRect(biggest)


def text_strip_rect(binary):
    """在靶标的二值图里找"黑字"的外接矩形，只认横向长条（一行字）。

    返回 (x, y, w, h)；找不到、或者选框不像一行字，返回 None（退回整张靶标）。
    """
    dark = cv2.bitwise_not(binary)                     # 黑字变白，方便找连通域
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    ys, xs = np.nonzero(dark)
    if len(xs) < 200:
        return None

    x0, x1 = int(xs.min()), int(xs.max())
    y0, y1 = int(ys.min()), int(ys.max())
    w, h = x1 - x0 + 1, y1 - y0 + 1
    if h == 0 or w / float(h) < 2.0:                  # 宽高比不对，多半不是横排的字
        return None
    return x0, y0, w, h


def scale_to_height(image, target):
    """把图放大到高度 target（只放大不缩小，最多 6 倍）。"""
    height = image.shape[0]
    if height <= 0:
        return image
    scale = max(1.0, min(target / float(height), 6.0))
    if abs(scale - 1.0) < 0.01:
        return image
    return cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)


def scale_to_width(image, target):
    """把图放大到宽度 target（只放大不缩小，最多 3 倍）。"""
    width = image.shape[1]
    if width <= 0:
        return image
    scale = max(1.0, min(target / float(width), 3.0))
    if abs(scale - 1.0) < 0.01:
        return image
    return cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)


def clean_text(raw):
    """把 tesseract 的输出洗干净：压掉换行/多余空格，只留字母数字和空格。"""
    text = " ".join(raw.split())
    text = "".join(ch for ch in text if ch.isalnum() or ch == " ")
    return text.strip()


class OcrService(object):
    def __init__(self):
        self.bridge = CvBridge()
        self.latest = None          # 只要最新一帧：OCR 慢，缓存多帧没意义

        image_topic = rospy.get_param("image_topic", "/usb_cam/image_raw")
        service_name = rospy.get_param("vision_service", "/vision/ocr")
        self.lang = rospy.get_param("ocr_lang", "eng")
        self.psm = int(rospy.get_param("ocr_psm", 7))
        self.min_chars = int(rospy.get_param("ocr_min_chars", MIN_CHARS))
        self.time_budget = float(rospy.get_param("ocr_time_budget", TIME_BUDGET))
        self.target_height = int(rospy.get_param("ocr_text_height", TARGET_TEXT_HEIGHT))
        self.debug_image = rospy.get_param("ocr_debug_image", "")

        rospy.Subscriber(image_topic, Image, self.image_cb, queue_size=1)
        rospy.Service(service_name, Trigger, self.handle)
        rospy.loginfo("文字识别服务已就绪: %s（lang=%s，图像话题 %s）",
                      service_name, self.lang, image_topic)

    def image_cb(self, msg):
        try:
            self.latest = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logerr("cv_bridge 转换失败: %s", e)

    def _candidates(self, gray):
        """针对一个方向，按"最可能成功"的顺序给出待 OCR 的图。

        每项是 (名字, 图, psm)。
        """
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
            # 往外扩一圈白边：字贴着图片边缘时，tesseract 容易把笔画切掉
            mx = max(8, int(0.03 * w))
            my = max(8, int(0.15 * h))
            x0, y0 = max(0, x - mx), max(0, y - my)
            x1 = min(binary.shape[1], x + w + mx)
            y1 = min(binary.shape[0], y + h + my)

            strip_bin = scale_to_height(binary[y0:y1, x0:x1], self.target_height)
            strip_gray = scale_to_height(pad[y0:y1, x0:x1], self.target_height)
            yield "strip-bin", strip_bin, self.psm
            yield "strip-gray", strip_gray, self.psm

        # 兜底：整张靶标当一整块文本（psm 6），字小的时候也能读
        yield "pad-bin", scale_to_width(binary, 800), 6

    def _run_ocr(self, image, psm):
        config = "--psm %d" % psm
        try:
            return pytesseract.image_to_string(image, lang=self.lang, config=config)
        except Exception as e:
            rospy.logerr("tesseract 调用失败: %s", e)
            return ""

    def handle(self, req):
        """服务回调：预处理 → OCR → 洗结果 → 合格就返回。"""
        if self.latest is None:
            return TriggerResponse(success=False, message="no_frame")

        gray = cv2.cvtColor(self.latest, cv2.COLOR_BGR2GRAY)
        start = time.time()
        last_raw = ""
        out_of_time = False

        # 先按正常方向试，不行再转 90°（万一贴图方向不对）
        for direction, rot in (("0", None),
                               ("90ccw", cv2.ROTATE_90_COUNTERCLOCKWISE),
                               ("90cw", cv2.ROTATE_90_CLOCKWISE)):
            rotated = gray if rot is None else cv2.rotate(gray, rot)
            for label, image, psm in self._candidates(rotated):
                if time.time() - start > self.time_budget:
                    out_of_time = True
                    break

                raw = self._run_ocr(image, psm)
                last_raw = raw
                text = clean_text(raw)
                rospy.logdebug("[%s/%s psm=%d] %r", direction, label, psm, text)

                if len(text.replace(" ", "")) >= self.min_chars:
                    rospy.loginfo("识别到文字: %s（%s，方向 %s，psm=%d）",
                                  text, label, direction, psm)
                    return TriggerResponse(success=True, message=text)

            if out_of_time:
                break

        if out_of_time:
            rospy.logwarn("OCR 时间预算用完了，本次返回失败，交给 C++ 重试")
        elif self.debug_image:
            try:
                cv2.imwrite(self.debug_image, self.latest)
                rospy.logwarn("没读出文字（最后一次原始输出 %r），最后一帧已存到 %s",
                              last_raw.strip(), self.debug_image)
            except Exception as e:
                rospy.logwarn("存调试图失败: %s", e)
        else:
            rospy.logwarn("没读出文字（最后一次原始输出 %r）", last_raw.strip())

        return TriggerResponse(success=False, message="no_text")


if __name__ == "__main__":
    rospy.init_node("task4_ocr_service")

    # 先确认 tesseract 装了没有，给一句人话提示，别让用户猜 ImportError
    try:
        pytesseract.get_tesseract_version()
    except pytesseract.TesseractNotFoundError:
        rospy.logfatal("找不到 tesseract，请先安装：sudo apt install tesseract-ocr")
        raise SystemExit(1)

    OcrService()
    rospy.spin()
