#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""超轻量深度彩色热力图 ROS 节点（Python 2.7 / 3.6+ 双兼容）。

订阅 /gemini_camera/depth/image_raw（16UC1，单位 mm；兼容 32FC1 米），
在回调入口限频为 5 Hz 且无订阅者时跳过渲染，将 0.3m~3.5m 有效深度
归一化并映射为伪彩色（近暖色/红黄，远冷色/蓝紫，无效 0 值严格置黑），
以 bgr8 发布到 /roslander_upgrade/depth_colormap，供 8080 端口 MJPEG 直播。

安全不变量：纯视觉只读转换节点，零底盘/舵机发布器。
"""
from __future__ import print_function

import math
import sys
import time

try:
    import numpy as np
except ImportError:  # pragma: no cover - 离线 CI 无 numpy 环境
    np = None

try:
    import rospy
    from sensor_msgs.msg import Image
except ImportError:  # pragma: no cover - 离线 CI 无 ROS 环境
    rospy = None
    Image = None


# 伪彩色关键色标（RGB 顺序，最后统一转为 BGR）：
# 近距(1.0) 红 -> 橙黄 -> 青绿 -> 天蓝 -> 远距(0.0) 蓝紫
_COLOR_STOPS_RGB = (
    (0.00, (115, 25, 190)),   # 远距 3.5m：蓝紫
    (0.28, (30, 95, 245)),    # 中远：亮蓝
    (0.55, (25, 210, 170)),   # 中距：青绿
    (0.78, (255, 215, 35)),   # 中近：暖黄
    (1.00, (255, 45, 20)),    # 近距 0.3m：炽红
)


def _clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


class RateLimiter(object):
    """按固定最高频率放行消息回调，避免拖慢 Jetson Nano CPU。"""

    def __init__(self, max_hz=5.0):
        hz = float(max_hz)
        if hz <= 0.0:
            hz = 5.0
        self.min_interval = 1.0 / hz
        self.last_accept_time = None

    def allow(self, now):
        """若距离上次放行已达最小周期则返回 True 并更新时间戳。"""
        now_f = float(now)
        if self.last_accept_time is None:
            self.last_accept_time = now_f
            return True
        if (now_f - self.last_accept_time) + 1e-9 >= self.min_interval:
            self.last_accept_time = now_f
            return True
        return False


def normalize_depth_mm(depth_mm, min_mm=300.0, max_mm=3500.0):
    """将单个深度值（mm）归一化并反转为 [0, 255]（近=255，远=0）。

    无效值（0、负数、NaN/Inf）返回 None，后续严格置黑。
    """
    if depth_mm is None:
        return None
    try:
        d = float(depth_mm)
    except (TypeError, ValueError):
        return None
    if math.isnan(d) or math.isinf(d) or d <= 0.0:
        return None
    span = float(max_mm) - float(min_mm)
    if span <= 0.0:
        return 0
    ratio = _clamp((d - float(min_mm)) / span, 0.0, 1.0)
    # 反转：近距离 -> 1.0（255 暖色），远距离 -> 0.0（0 冷色）
    return int(round((1.0 - ratio) * 255.0))


def pseudo_color_bgr(norm_val):
    """将归一化值（0~255 或 None）映射为 BGR 三元组。

    - None -> (0, 0, 0) 纯黑
    - 255（近）-> 红色/暖色
    - 0（远）-> 蓝紫色/冷色
    """
    if norm_val is None:
        return (0, 0, 0)
    t = _clamp(float(norm_val) / 255.0, 0.0, 1.0)
    r, g, b = _COLOR_STOPS_RGB[-1][1]
    for idx in range(len(_COLOR_STOPS_RGB) - 1):
        t0, c0 = _COLOR_STOPS_RGB[idx]
        t1, c1 = _COLOR_STOPS_RGB[idx + 1]
        if t <= t1:
            local = 0.0 if (t1 - t0) <= 0.0 else (t - t0) / (t1 - t0)
            r = int(round(c0[0] + (c1[0] - c0[0]) * local))
            g = int(round(c0[1] + (c1[1] - c0[1]) * local))
            b = int(round(c0[2] + (c1[2] - c0[2]) * local))
            break
    # OpenCV / ROS bgr8 像素顺序为 (B, G, R)
    return (b, g, r)


def build_lut_bgr_list():
    """构建长度 256 的 BGR 查表列表（纯 Python，不依赖 OpenCV）。"""
    return [pseudo_color_bgr(i) for i in range(256)]


def build_lut_bgr_numpy(np_mod=None):
    """构建 shape=(256, 3), dtype=uint8 的 NumPy 查表数组。"""
    mod = np_mod if np_mod is not None else np
    return mod.array(build_lut_bgr_list(), dtype=mod.uint8)


def convert_depth_grid_python(depth_rows, min_mm=300.0, max_mm=3500.0):
    """纯 Python 二维深度数组转换（供无 numpy/cv2 环境单测验证）。"""
    lut = build_lut_bgr_list()
    out = []
    for row in depth_rows:
        out_row = []
        for val in row:
            nv = normalize_depth_mm(val, min_mm=min_mm, max_mm=max_mm)
            out_row.append((0, 0, 0) if nv is None else lut[nv])
        out.append(out_row)
    return out


def convert_depth_array_to_bgr(depth_arr, min_mm=300.0, max_mm=3500.0,
                               lut_bgr=None, np_mod=None):
    """将 2D 深度 NumPy 数组（mm）高效向量化转换为 bgr8 图像。"""
    mod = np_mod if np_mod is not None else np
    if lut_bgr is None:
        lut_bgr = build_lut_bgr_numpy(np_mod=mod)

    depth_f = depth_arr.astype(mod.float32, copy=False)
    valid = mod.isfinite(depth_f) & (depth_f > 0.0)
    span = float(max_mm) - float(min_mm)
    if span <= 0.0:
        span = 1.0
    ratio = mod.clip((depth_f - float(min_mm)) / span, 0.0, 1.0)
    idx = mod.rint((1.0 - ratio) * 255.0).astype(mod.uint8)
    bgr = lut_bgr[idx]
    bgr[~valid] = 0
    return bgr


def decode_depth_image_mm(msg, np_mod=None):
    """将 ROS sensor_msgs/Image 解码为 2D 深度数组（单位 mm）。"""
    mod = np_mod if np_mod is not None else np
    height = int(msg.height)
    width = int(msg.width)
    encoding = str(msg.encoding).lower()

    if encoding in ("16uc1", "mono16"):
        dtype = mod.dtype(">u2") if msg.is_bigendian else mod.dtype("<u2")
        expected = height * width * 2
        raw = msg.data
        if len(raw) < expected:
            return None
        row_elems = int(msg.step) // 2 if int(msg.step) >= width * 2 else width
        arr = mod.frombuffer(raw, dtype=dtype, count=height * row_elems)
        arr = arr.reshape((height, row_elems))[:, :width]
        return arr

    if encoding == "32fc1":
        dtype = mod.dtype(">f4") if msg.is_bigendian else mod.dtype("<f4")
        expected = height * width * 4
        raw = msg.data
        if len(raw) < expected:
            return None
        row_elems = int(msg.step) // 4 if int(msg.step) >= width * 4 else width
        arr = mod.frombuffer(raw, dtype=dtype, count=height * row_elems)
        arr = arr.reshape((height, row_elems))[:, :width]
        # 32FC1 单位为米，转为 mm
        return arr * 1000.0

    return None


class DepthColormapNode(object):
    """订阅原始深度图并低开销发布伪彩色热力图话题。"""

    def __init__(self):
        self.depth_topic = rospy.get_param(
            "~depth_topic", "/gemini_camera/depth/image_raw")
        self.output_topic = rospy.get_param(
            "~output_topic", "/roslander_upgrade/depth_colormap")
        self.max_hz = float(rospy.get_param("~max_hz", 5.0))
        self.min_depth_m = float(rospy.get_param("~min_depth_m", 0.3))
        self.max_depth_m = float(rospy.get_param("~max_depth_m", 3.5))

        self.min_mm = self.min_depth_m * 1000.0
        self.max_mm = self.max_depth_m * 1000.0
        self.limiter = RateLimiter(self.max_hz)
        self.lut_bgr = build_lut_bgr_numpy(np_mod=np)
        self.warned_enc = False

        self.pub = rospy.Publisher(self.output_topic, Image, queue_size=1)
        self.sub = rospy.Subscriber(
            self.depth_topic,
            Image,
            self.depth_cb,
            queue_size=1,
            buff_size=2 ** 21,
        )
        rospy.loginfo(
            "depth_colormap 已启动: %s -> %s (%.1f Hz, %.2fm~%.2fm)",
            self.depth_topic,
            self.output_topic,
            self.max_hz,
            self.min_depth_m,
            self.max_depth_m,
        )

    def depth_cb(self, msg):
        """无订阅者或未到限频周期时直接返回，最小化 CPU 占用。"""
        if self.pub.get_num_connections() == 0:
            return
        if not self.limiter.allow(time.time()):
            return
        try:
            depth_mm = decode_depth_image_mm(msg, np_mod=np)
            if depth_mm is None:
                if not self.warned_enc:
                    self.warned_enc = True
                    rospy.logwarn(
                        "不支持的深度图像编码或数据长度异常: encoding=%s",
                        msg.encoding,
                    )
                return

            bgr = convert_depth_array_to_bgr(
                depth_mm,
                min_mm=self.min_mm,
                max_mm=self.max_mm,
                lut_bgr=self.lut_bgr,
                np_mod=np,
            )
            out_msg = Image()
            out_msg.header.stamp = msg.header.stamp if msg.header.stamp.to_sec() > 0 else rospy.Time.now()
            out_msg.header.frame_id = msg.header.frame_id or "gemini_depth_colormap"
            out_msg.height = int(bgr.shape[0])
            out_msg.width = int(bgr.shape[1])
            out_msg.encoding = "bgr8"
            out_msg.is_bigendian = 0
            out_msg.step = out_msg.width * 3
            out_msg.data = bgr.tobytes()
            self.pub.publish(out_msg)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "深度热力图转换异常: %s", str(exc))


def main():
    if np is None or rospy is None or Image is None:
        sys.stderr.write(
            "错误: 运行 depth_colormap_node.py 需要 numpy、rospy 与 sensor_msgs。\n"
        )
        return 1
    rospy.init_node("depth_colormap_node", anonymous=False)
    DepthColormapNode()
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
