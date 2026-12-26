#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TensorRT YOLOv5n + depth-camera 3D target tracker for ROSLander.

Reuses the factory-proven TensorRT bottom layer from the original workspace
(``example/scripts/yolov5_detect/yolov5_trt_7_0.py``) instead of rewriting the
inference code. The original ``yolov5_node.py`` was not launched directly
because it requires a manual ``/yolov5/start`` service call and lives in a
sub-directory that ``roslaunch`` cannot resolve as a bare ``type=``; importing
``YoLov5TRT`` here is the more stable reuse path.

Control:
  * lateral: PD on (box centre x - image centre x) -> angular.z, dead-band and
    clamped to +/-0.6 rad/s;
  * longitudinal: median depth of a 7x7 patch at the box centre (auto handles
    uint16 mm and float32 m), holding target_distance with a dead-band;
  * safety: /scan front range < 0.35 m forbids forward; target lost for more
    than 0.8 s forces a zero Twist.
"""
from __future__ import print_function

import math
import os
import sys
import threading
import time
import queue

import numpy as np
import cv2
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan

# Reuse the original TensorRT inference class.
_YOLO_DIR = "/home/ubuntu/ros_ws/src/example/scripts/yolov5_detect"
if _YOLO_DIR not in sys.path:
    sys.path.insert(0, _YOLO_DIR)

# pycuda autoinit is required before TensorRT/pycuda use (same as the original
# factory YOLOv5 node).
import pycuda.autoinit  # noqa: E402,F401
from yolov5_trt_7_0 import YoLov5TRT  # noqa: E402

COCO_CLASSES = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train",
    "truck", "boat", "traffic light", "fire hydrant", "stop sign",
    "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
    "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag",
    "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard",
    "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon",
    "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
    "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant",
    "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
    "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
]


def _norm_angle(a):
    while a >= math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class YoloDepthTracker(object):
    def __init__(self):
        engine = rospy.get_param(
            "~engine", os.path.join(_YOLO_DIR, "yolov5n.engine"))
        lib = rospy.get_param(
            "~lib", os.path.join(_YOLO_DIR, "libmyplugins_640.so"))
        self.classes = rospy.get_param("~classes", COCO_CLASSES)
        self.conf_thresh = float(rospy.get_param("~conf_thresh", 0.5))
        self.target_class = rospy.get_param("~target_class", "person")

        self.rgb_topic = rospy.get_param(
            "~rgb_topic", "/gemini_camera/rgb/image_raw")
        self.depth_topic = rospy.get_param(
            "~depth_topic", "/gemini_camera/depth/image_raw")
        self.scan_topic = rospy.get_param("~scan_topic", "/scan")
        self.cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")
        self.debug_topic = rospy.get_param(
            "~debug_image_topic", "/yolo_tracker/debug_image")

        self.target_distance = float(rospy.get_param("~target_distance", 0.85))
        self.dist_deadzone = float(rospy.get_param("~dist_deadzone", 0.12))
        self.max_forward = float(rospy.get_param("~max_forward", 0.22))
        self.max_backward = float(rospy.get_param("~max_backward", 0.15))
        self.max_angular = float(rospy.get_param("~max_angular", 0.6))
        self.lat_kp = float(rospy.get_param("~lat_kp", 0.0018))
        self.lat_kd = float(rospy.get_param("~lat_kd", 0.0006))
        self.lat_deadzone_px = float(rospy.get_param("~lat_deadzone_px", 20.0))
        self.scan_block_distance = float(
            rospy.get_param("~scan_block_distance", 0.35))
        self.scan_timeout = float(rospy.get_param("~scan_timeout", 0.5))
        self.front_angle_deg = float(rospy.get_param("~front_angle_deg", 30.0))
        self.loss_timeout = float(rospy.get_param("~loss_timeout", 0.8))
        self.rate = float(rospy.get_param("~rate", 20.0))

        self.rgb_queue = queue.Queue(maxsize=1)
        self.lock = threading.Lock()
        self.latest_depth = None
        self.front_distance = None
        self.last_scan_time = None
        self.scan_blocked = False
        self.scan_block_reason = ""

        self.pub_cmd = rospy.Publisher(self.cmd_vel_topic, Twist, queue_size=1)
        self.pub_debug = rospy.Publisher(self.debug_topic, Image, queue_size=1)

        rospy.Subscriber(self.rgb_topic, Image, self.rgb_cb, queue_size=1,
                         buff_size=2 ** 24)
        rospy.Subscriber(self.depth_topic, Image, self.depth_cb, queue_size=1,
                         buff_size=2 ** 24)
        rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb, queue_size=10)

        # Park the chassis at zero on startup.
        self.pub_cmd.publish(Twist())

        rospy.loginfo("Loading YOLOv5n TensorRT engine: %s", engine)
        self.detector = YoLov5TRT(engine, lib, self.classes, self.conf_thresh)
        rospy.loginfo(
            "YOLO tracker ready: target=%s rgb=%s depth=%s cmd=%s",
            self.target_class, self.rgb_topic, self.depth_topic,
            self.cmd_vel_topic)

        self.last_detect_time = 0.0
        self.last_twist = Twist()
        self.prev_err = 0.0
        self.last_err_time = None

    # ------------------------------------------------------------------ #
    # callbacks
    # ------------------------------------------------------------------ #
    def rgb_cb(self, msg):
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3)
            if msg.encoding in ("bgr8", "8UC3"):
                bgr = img
            else:
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            if self.rgb_queue.full():
                try:
                    self.rgb_queue.get_nowait()
                except queue.Empty:
                    pass
            self.rgb_queue.put_nowait(bgr)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "rgb_cb error: %s", str(exc))

    def depth_cb(self, msg):
        try:
            enc = msg.encoding
            if enc in ("16UC1", "mono16"):
                arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                    msg.height, msg.width).copy()
            elif enc == "32FC1":
                arr = np.frombuffer(msg.data, dtype=np.float32).reshape(
                    msg.height, msg.width).copy()
            else:
                rospy.logwarn_throttle(
                    5.0, "unsupported depth encoding: %s", enc)
                return
            with self.lock:
                self.latest_depth = arr
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "depth_cb error: %s", str(exc))

    def scan_cb(self, msg):
        # 无论前向是否有有效回波都刷新接收时间戳，便于区分断流与无回波。
        self.last_scan_time = time.time()
        try:
            self.front_distance = self._front_distance(msg)
        except Exception:  # noqa: BLE001
            self.front_distance = None

    def _is_scan_blocking(self, now=None):
        """激光雷达断流、超时、前向无有效点或近距有障碍时返回 True（Fail-Safe）。"""
        ts = time.time() if now is None else now
        if self.last_scan_time is None or (ts - self.last_scan_time) > self.scan_timeout:
            self.scan_block_reason = "SCAN STALE"
            return True
        if self.front_distance is None:
            self.scan_block_reason = "SCAN EMPTY"
            return True
        if self.front_distance < self.scan_block_distance:
            self.scan_block_reason = "OBSTACLE"
            return True
        self.scan_block_reason = ""
        return False

    def _front_distance(self, msg):
        if not msg.ranges:
            return None
        half = math.radians(self.front_angle_deg)
        min_valid = msg.range_min if (msg.range_min and msg.range_min > 0.0) else 0.15
        vals = []
        angle = msg.angle_min
        for r in msg.ranges:
            # 实机 URDF 中 lidar_joint 旋转 180° (rpy="0 0 pi")，车头正前方为 ±pi rad。
            if abs(_norm_angle(angle)) >= math.pi - half:
                if r is not None and math.isfinite(r) and r > min_valid:
                    vals.append(r)
            angle += msg.angle_increment
        if not vals:
            return None
        return min(vals)

    # ------------------------------------------------------------------ #
    # helpers
    # ------------------------------------------------------------------ #
    def _select_target(self, boxes, scores, classids):
        candidates = []
        for box, sc, cid in zip(boxes, scores, classids):
            cid = int(cid)
            if cid < 0 or cid >= len(self.classes):
                continue
            if self.classes[cid] != self.target_class:
                continue
            if sc < self.conf_thresh:
                continue
            x1, y1, x2, y2 = [float(v) for v in box[:4]]
            area = max(0.0, x2 - x1) * max(0.0, y2 - y1)
            candidates.append((float(sc), area, [x1, y1, x2, y2]))
        if not candidates:
            return None
        # Highest confidence first, largest area as tie-breaker.
        candidates.sort(key=lambda t: (-t[0], -t[1]))
        return candidates[0]

    def _box_depth(self, bgr, box):
        with self.lock:
            depth = self.latest_depth
        if depth is None:
            return None
        x1, y1, x2, y2 = box
        rh, rw = bgr.shape[:2]
        dh, dw = depth.shape[:2]
        cx = 0.5 * (x1 + x2)
        cy = 0.5 * (y1 + y2)
        px = int(round(cx * dw / float(rw)))
        py = int(round(cy * dh / float(rh)))
        r = 3  # 7x7 patch
        y0 = max(0, py - r)
        y1c = min(dh, py + r + 1)
        x0 = max(0, px - r)
        x1c = min(dw, px + r + 1)
        region = depth[y0:y1c, x0:x1c]
        if depth.dtype == np.uint16:
            valid = region[region > 0]
            if valid.size == 0:
                return None
            return float(np.median(valid)) / 1000.0
        valid = region[np.isfinite(region) & (region > 0.0)]
        if valid.size == 0:
            return None
        return float(np.median(valid))

    def _compute_control(self, bgr, sel):
        _score, _area, box = sel
        x1, y1, x2, y2 = box
        h, w = bgr.shape[:2]
        cx = 0.5 * (x1 + x2)

        err = cx - 0.5 * w
        now = time.time()
        dt = 1.0 / self.rate
        if self.last_err_time is not None:
            dt = max(1e-3, now - self.last_err_time)
        derr = (err - self.prev_err) / dt
        self.prev_err = err
        self.last_err_time = now

        angular = 0.0
        if abs(err) > self.lat_deadzone_px:
            angular = -(self.lat_kp * err + self.lat_kd * derr)
            angular = max(-self.max_angular, min(self.max_angular, angular))

        dist = self._box_depth(bgr, box)
        linear = 0.0
        if dist is not None:
            err_d = dist - self.target_distance
            if err_d > self.dist_deadzone:
                linear = min(self.max_forward, 0.5 * err_d)
            elif err_d < -self.dist_deadzone:
                linear = max(-self.max_backward, 0.5 * err_d)
            else:
                linear = 0.0

        # Laser scan safety (Fail-Safe): /scan 断流/超时/无有效点/近距障碍均禁止前进。
        self.scan_blocked = False
        if linear > 0.0 and self._is_scan_blocking(now):
            linear = 0.0
            self.scan_blocked = True

        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        self._dist_text = ("%.2f m" % dist) if dist is not None else "n/a"
        return twist

    def _publish_debug(self, bgr, sel, twist, status):
        try:
            img = bgr.copy()
            if sel is not None:
                score, _area, box = sel
                x1, y1, x2, y2 = [int(v) for v in box]
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                label = "%s %.2f d=%s" % (
                    self.target_class, score, getattr(self, "_dist_text", "n/a"))
                cv2.putText(img, label, (x1, max(0, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            status_txt = "status=%s vx=%.2f wz=%.2f" % (
                status, twist.linear.x, twist.angular.z)
            if self.scan_blocked:
                status_txt += " [SCAN BLOCK]"
            cv2.putText(img, status_txt, (5, 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)

            msg = Image()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "yolo_tracker"
            msg.height, msg.width = img.shape[:2]
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = img.tobytes()
            self.pub_debug.publish(msg)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "debug publish error: %s", str(exc))

    # ------------------------------------------------------------------ #
    # main loop
    # ------------------------------------------------------------------ #
    def run(self):
        rate = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            try:
                bgr = self.rgb_queue.get(timeout=0.05)
            except queue.Empty:
                bgr = None

            now = time.time()
            twist = Twist()
            status = "idle"

            if bgr is not None:
                sel = None
                try:
                    boxes, scores, classids = self.detector.infer(bgr)
                    sel = self._select_target(boxes, scores, classids)
                except Exception as exc:  # noqa: BLE001
                    rospy.logwarn_throttle(5.0, "infer error: %s", str(exc))

                if sel is not None:
                    self.last_detect_time = now
                    twist = self._compute_control(bgr, sel)
                    status = "tracking"
                else:
                    # 目标丢失立即清零停车，禁止惯性续发旧速度（P0-03 修复）。
                    twist = Twist()
                    status = "lost"
                self._publish_debug(bgr, sel, twist, status)
            else:
                if self.last_detect_time <= 0.0 or (now - self.last_detect_time) > self.loss_timeout:
                    twist = Twist()
                    status = "lost"
                else:
                    # 未收到新图像帧时同样不续发旧前进速度，安全置零。
                    twist = Twist()
                    status = "no-frame-stop"

            self.pub_cmd.publish(twist)
            self.last_twist = twist
            rate.sleep()


def main():
    rospy.init_node("yolo_depth_tracker")
    tracker = YoloDepthTracker()
    try:
        tracker.run()
    except rospy.ROSInterruptException:
        pass
    finally:
        # Safety stop on shutdown.
        try:
            tracker.pub_cmd.publish(Twist())
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
