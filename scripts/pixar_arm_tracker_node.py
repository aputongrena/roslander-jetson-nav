#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROSLander 皮克斯台灯 3D 盯人互动节点（Python 3 + TensorRT YOLOv5n）。

设计要点：
1. 复用原厂已验证可用的 ``yolov5_detect/yolov5_trt_7_0.YoLov5TRT`` 推理引擎；
2. 底盘全程保持静止（启动、运行中及退出时均只发送零速度 Twist）；
3. 直接发布 ``/ros_robot_controller/bus_servo/set_state``（``SetBusServoState``），
   避开 ``servo_io.py`` 对 ``duration`` 执行 ``int()`` 截断导致 ``0.08s`` 变 ``0ms`` 猛甩的原厂隐患；
4. 所有舵机脉宽严格限制在原厂实测安全范围内，并采用带死区、限速、阻尼的平滑 PD 控制。
"""
from __future__ import print_function

import os
import queue
import signal
import sys
import threading
import time

import cv2
import numpy as np

# 兼容 custom_ws/devel/setup.bash 覆盖 ros_ws PYTHONPATH 的实机环境
for _extra_py in (
    "/home/ubuntu/ros_ws/devel/lib/python2.7/dist-packages",
    "/opt/ros/melodic/lib/python2.7/dist-packages",
):
    if os.path.isdir(_extra_py) and _extra_py not in sys.path:
        sys.path.insert(0, _extra_py)

import rospy
from geometry_msgs.msg import Twist
from ros_robot_controller.msg import BusServoState, SetBusServoState
from sensor_msgs.msg import Image
from std_msgs.msg import Empty

# 复用原厂 TensorRT 推理目录（保持只读引用）
_YOLO_DIR = "/home/ubuntu/ros_ws/src/example/scripts/yolov5_detect"
if _YOLO_DIR not in sys.path:
    sys.path.insert(0, _YOLO_DIR)

# TensorRT / pycuda 运行时上下文初始化（与原厂节点保持一致）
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

# 总线舵机脉宽转角度比例（源自 servo_controllers/joint_position_controller.py：240度/1000）
DEG_PER_PULSE = 0.24

# 合法总线舵机硬限位与黑名单（严禁向未映射的 6 号舵机发送任何指令）
SERVO_HARD_LIMITS = {
    1: (220.0, 780.0),
    2: (600.0, 820.0),
    3: (0.0, 250.0),
    4: (220.0, 590.0),
    5: (300.0, 700.0),
    10: (200.0, 700.0),
}
BLOCKED_SERVO_IDS = frozenset((6,))

# 互动状态机常量
STATE_TRACKING = "TRACKING"
STATE_GREETING = "GREETING"


def build_greet_sequence(pan_pulse, tilt_pulse,
                         pan_min=220.0, pan_max=780.0,
                         tilt_min=220.0, tilt_max=590.0,
                         shoulder_neutral=750.0, elbow_neutral=15.0,
                         roll_neutral=500.0, gripper_neutral=500.0,
                         pan_id=1, tilt_id=4):
    """对齐 FPV 驾驶舱手动「挥手打招呼」的抬臂挥手关节角，生成原地挥手序列（总时长 3.60s）。

    阶段 1–2 统一使用抬臂基础姿态 ID2=600、ID3=240（稳稳抬离车壳向前伸展），
    仅将 ID1 相对 500 的偏置（0, +130, -130, +110, -110, 0）叠加到当前盯人 pan 上；
    阶段 3 平滑收回姿态严格对齐 move_to_neutral()（默认 ID2=750, ID3=15,
    ID4=tilt, ID5=500, ID10=500）。全部值严格走硬限位且绝不含 ID 6。
    """
    pan_lo, pan_hi = max(float(pan_min), SERVO_HARD_LIMITS[1][0]), min(float(pan_max), SERVO_HARD_LIMITS[1][1])
    sh_lo, sh_hi = SERVO_HARD_LIMITS[2]
    el_lo, el_hi = SERVO_HARD_LIMITS[3]
    ti_lo, ti_hi = max(float(tilt_min), SERVO_HARD_LIMITS[4][0]), min(float(tilt_max), SERVO_HARD_LIMITS[4][1])
    ro_lo, ro_hi = SERVO_HARD_LIMITS[5]
    gr_lo, gr_hi = SERVO_HARD_LIMITS[10]

    base_pan = clamp(float(pan_pulse), pan_lo, pan_hi)
    base_tilt = clamp(float(tilt_pulse), ti_lo, ti_hi)

    sh_home = clamp(float(shoulder_neutral), sh_lo, sh_hi)
    el_home = clamp(float(elbow_neutral), el_lo, el_hi)
    ro_home = clamp(float(roll_neutral), ro_lo, ro_hi)
    gr_home = clamp(float(gripper_neutral), gr_lo, gr_hi)

    # 抬臂基础姿态：ID2=600, ID3=240（稳稳抬离车壳向前伸展，避免折在车壳 H 标上）
    wave_sh = clamp(600.0, sh_lo, sh_hi)
    wave_el = clamp(240.0, el_lo, el_hi)
    wave_ro = clamp(500.0, ro_lo, ro_hi)

    # 严格对应 web/fpv_cockpit.html 手动「挥手打招呼」预设的抬臂关节角与 ID1 ±130 偏置
    return [
        (0.90, (
            (pan_id, base_pan), (2, wave_sh), (3, wave_el),
            (tilt_id, clamp(490.0, ti_lo, ti_hi)), (5, wave_ro), (10, clamp(260.0, gr_lo, gr_hi)),
        )),
        (0.45, (
            (pan_id, clamp(base_pan + 130.0, pan_lo, pan_hi)), (2, wave_sh), (3, wave_el),
            (tilt_id, clamp(520.0, ti_lo, ti_hi)), (5, wave_ro), (10, clamp(420.0, gr_lo, gr_hi)),
        )),
        (0.45, (
            (pan_id, clamp(base_pan - 130.0, pan_lo, pan_hi)), (2, wave_sh), (3, wave_el),
            (tilt_id, clamp(470.0, ti_lo, ti_hi)), (5, wave_ro), (10, clamp(260.0, gr_lo, gr_hi)),
        )),
        (0.45, (
            (pan_id, clamp(base_pan + 110.0, pan_lo, pan_hi)), (2, wave_sh), (3, wave_el),
            (tilt_id, clamp(520.0, ti_lo, ti_hi)), (5, wave_ro), (10, clamp(420.0, gr_lo, gr_hi)),
        )),
        (0.45, (
            (pan_id, clamp(base_pan - 110.0, pan_lo, pan_hi)), (2, wave_sh), (3, wave_el),
            (tilt_id, clamp(470.0, ti_lo, ti_hi)), (5, wave_ro), (10, clamp(260.0, gr_lo, gr_hi)),
        )),
        # 阶段 3：严格对齐 move_to_neutral()（ID2=750, ID3=15, ID4=tilt, ID5=500, ID10=500）
        (0.90, (
            (pan_id, base_pan), (2, sh_home), (3, el_home),
            (tilt_id, base_tilt), (5, ro_home), (10, gr_home),
        )),
    ]


class GreetStateMachine(object):
    """TRACKING <-> GREETING 纯状态机（无 ROS 依赖，便于离线单测）。"""

    def __init__(self, auto_greet=True, lock_sec=1.5, cooldown_sec=15.0,
                 settle_margin_sec=0.15):
        self.auto_greet = bool(auto_greet)
        self.lock_sec = float(lock_sec)
        self.cooldown_sec = float(cooldown_sec)
        self.settle_margin_sec = max(0.0, float(settle_margin_sec))
        self.state = STATE_TRACKING
        self.centered_since = None
        self.last_greet_time = None
        self.manual_pending = False
        self.steps = []
        self.step_idx = 0
        self.next_step_time = 0.0
        self.greet_end_time = 0.0

    def request_manual_greet(self):
        """标记一次手动打招呼请求；动作执行中忽略重复触发。"""
        if self.state == STATE_GREETING:
            return False
        self.manual_pending = True
        return True

    def should_trigger(self, now, centered):
        """判断当前是否应从 TRACKING 切入 GREETING。"""
        if self.state == STATE_GREETING:
            self.manual_pending = False
            return False
        if self.manual_pending:
            return True
        if not self.auto_greet:
            self.centered_since = None
            return False
        if not centered:
            self.centered_since = None
            return False
        if self.centered_since is None:
            self.centered_since = float(now)
        locked_long = (float(now) - self.centered_since) >= self.lock_sec
        cooldown_ready = (
            self.last_greet_time is None
            or (float(now) - self.last_greet_time) >= self.cooldown_sec
        )
        return locked_long and cooldown_ready

    def start_greet(self, now, steps):
        """切入 GREETING 状态并装载动作帧序列。"""
        now_f = float(now)
        self.state = STATE_GREETING
        self.steps = list(steps)
        self.step_idx = 0
        self.next_step_time = now_f
        total_dur = 0.0
        for dur, _pairs in self.steps:
            total_dur += float(dur)
        self.greet_end_time = now_f + total_dur + self.settle_margin_sec
        self.centered_since = None
        self.manual_pending = False
        self.last_greet_time = now_f

    def step_greet(self, now):
        """推进 GREETING 动作帧；返回 (frame_or_none, finished_bool)。

        关键防截断：发出最后一帧时按【当前实际发出时刻】动态重算
        greet_end_time = now + dur + settle_margin_sec，避免推理或调度抖动导致
        收臂尚未落位就提前切回 TRACKING 被 PD 抢权打断。
        """
        if self.state != STATE_GREETING:
            return None, False
        now_f = float(now)
        if self.step_idx < len(self.steps) and now_f >= self.next_step_time:
            dur, pairs = self.steps[self.step_idx]
            dur_f = float(dur)
            self.step_idx += 1
            self.next_step_time = now_f + dur_f
            if self.step_idx >= len(self.steps):
                self.greet_end_time = now_f + dur_f + self.settle_margin_sec
            return (dur_f, pairs), False
        if self.step_idx >= len(self.steps) and now_f >= self.greet_end_time:
            self.state = STATE_TRACKING
            self.steps = []
            self.step_idx = 0
            self.centered_since = None
            self.manual_pending = False
            self.last_greet_time = now_f
            return None, True
        return None, False


def clamp(val, low, high):
    """把数值严格限制在 [low, high] 安全区间内。"""
    if val < low:
        return low
    if val > high:
        return high
    return val


def pulse_to_deg(pulse):
    """把 0..1000 脉宽粗略换算为相对中位(500)的角度（度），仅供调试画面显示。"""
    return (float(pulse) - 500.0) * DEG_PER_PULSE


def build_servo_msg(duration_sec, id_pulse_pairs):
    """构造 SetBusServoState 消息：浮点秒级 duration，强制拦截 ID 6 并按分 ID 硬限位钳制。"""
    msg = SetBusServoState()
    msg.duration = float(clamp(duration_sec, 0.02, 5.0))
    items = []
    for servo_id, pulse in id_pulse_pairs:
        safe_id = int(servo_id)
        if safe_id in BLOCKED_SERVO_IDS or safe_id not in SERVO_HARD_LIMITS:
            # 底层强制丢弃 ID 6 及任何未授权舵机编号，杜绝越权发令（P0-04 修复）。
            continue
        low, high = SERVO_HARD_LIMITS[safe_id]
        safe_pulse = int(round(clamp(float(pulse), low, high)))
        state = BusServoState()
        state.present_id = [1, safe_id]
        state.position = [1, safe_pulse]
        items.append(state)
    msg.state = items
    return msg


class PixarArmTracker(object):
    """机械臂腕部相机闭环 3D 盯人互动控制器（底盘全程静止）。"""

    def __init__(self):
        engine = rospy.get_param(
            "~engine", os.path.join(_YOLO_DIR, "yolov5n.engine"))
        lib = rospy.get_param(
            "~lib", os.path.join(_YOLO_DIR, "libmyplugins_640.so"))
        self.classes = rospy.get_param("~classes", COCO_CLASSES)
        self.conf_thresh = float(rospy.get_param("~conf_thresh", 0.45))
        self.target_class = str(rospy.get_param("~target_class", "person"))

        self.rgb_topic = rospy.get_param(
            "~rgb_topic", "/gemini_camera/rgb/image_raw")
        self.debug_topic = rospy.get_param(
            "~debug_image_topic", "/pixar_arm/debug_image")
        self.servo_topic = rospy.get_param(
            "~servo_topic", "/ros_robot_controller/bus_servo/set_state")
        self.dry_run = bool(rospy.get_param("~dry_run", False))

        # 源自实机侦察（camera_up.d6a / horizontal.d6a / color_track_node.py）的安全参数
        self.pan_id = int(rospy.get_param("~pan_id", 1))
        self.tilt_id = int(rospy.get_param("~tilt_id", 4))
        self.pan_neutral = float(rospy.get_param("~pan_neutral", 500.0))
        self.tilt_neutral = float(rospy.get_param("~tilt_neutral", 440.0))
        self.shoulder_neutral = float(rospy.get_param("~shoulder_neutral", 750.0))
        self.elbow_neutral = float(rospy.get_param("~elbow_neutral", 15.0))
        self.roll_neutral = float(rospy.get_param("~roll_neutral", 500.0))
        self.gripper_neutral = float(rospy.get_param("~gripper_neutral", 500.0))

        # 严格安全上下限（二次对齐 SERVO_HARD_LIMITS，防止 launch 误传越界参数）
        pan_lo, pan_hi = SERVO_HARD_LIMITS[1]
        tilt_lo, tilt_hi = SERVO_HARD_LIMITS[4]
        if self.pan_id in BLOCKED_SERVO_IDS or self.pan_id not in SERVO_HARD_LIMITS:
            raise ValueError("非法 pan_id=%s，严禁控制 ID 6 或未授权舵机" % self.pan_id)
        if self.tilt_id in BLOCKED_SERVO_IDS or self.tilt_id not in SERVO_HARD_LIMITS:
            raise ValueError("非法 tilt_id=%s，严禁控制 ID 6 或未授权舵机" % self.tilt_id)
        self.pan_min = clamp(float(rospy.get_param("~pan_min", pan_lo)), pan_lo, pan_hi)
        self.pan_max = clamp(float(rospy.get_param("~pan_max", pan_hi)), self.pan_min, pan_hi)
        self.tilt_min = clamp(float(rospy.get_param("~tilt_min", tilt_lo)), tilt_lo, tilt_hi)
        self.tilt_max = clamp(float(rospy.get_param("~tilt_max", tilt_hi)), self.tilt_min, tilt_hi)

        # 平滑带阻尼 PD 控制参数（图像偏差 -> 脉宽增量）
        self.pan_kp = float(rospy.get_param("~pan_kp", 0.055))
        self.pan_kd = float(rospy.get_param("~pan_kd", 0.015))
        self.tilt_kp = float(rospy.get_param("~tilt_kp", 0.045))
        self.tilt_kd = float(rospy.get_param("~tilt_kd", 0.012))
        self.deadzone_x_px = float(rospy.get_param("~deadzone_x_px", 24.0))
        self.deadzone_y_px = float(rospy.get_param("~deadzone_y_px", 20.0))
        self.max_step_pan = float(rospy.get_param("~max_step_pan", 16.0))
        self.max_step_tilt = float(rospy.get_param("~max_step_tilt", 12.0))
        self.smooth_alpha = float(rospy.get_param("~smooth_alpha", 0.65))
        self.min_cmd_delta = float(rospy.get_param("~min_cmd_delta", 2.0))
        self.servo_cmd_dur = float(rospy.get_param("~servo_cmd_dur", 0.09))
        self.neutral_move_dur = float(rospy.get_param("~neutral_move_dur", 1.5))
        self.loss_timeout = float(rospy.get_param("~loss_timeout", 3.0))
        self.return_neutral_on_loss = bool(
            rospy.get_param("~return_neutral_on_loss", True))
        self.rate_hz = float(rospy.get_param("~rate", 15.0))

        # 对着人打招呼状态机参数（默认自动触发 + 1.5s 锁定 + 15.0s 冷却）
        self.greet_topic = rospy.get_param("~greet_topic", "/pixar_arm/greet")
        self.auto_greet = bool(rospy.get_param("~auto_greet", True))
        self.greet_lock_sec = float(rospy.get_param("~greet_lock_sec", 1.5))
        self.greet_cooldown_sec = float(rospy.get_param("~greet_cooldown_sec", 15.0))
        self.greet_lock = threading.Lock()
        self.greet_sm = GreetStateMachine(
            auto_greet=self.auto_greet,
            lock_sec=self.greet_lock_sec,
            cooldown_sec=self.greet_cooldown_sec,
        )
        self.last_status_label = STATE_TRACKING

        # 当前目标脉宽与上次下发脉宽
        self.pan_target = clamp(self.pan_neutral, self.pan_min, self.pan_max)
        self.tilt_target = clamp(self.tilt_neutral, self.tilt_min, self.tilt_max)
        self.last_sent_pan = None
        self.last_sent_tilt = None

        # PD 误差记忆
        self.prev_err_x = 0.0
        self.prev_err_y = 0.0
        self.filt_d_err_x = 0.0
        self.filt_d_err_y = 0.0
        self.last_ctrl_time = None
        self.last_detect_time = 0.0
        self.returned_to_neutral = True

        self.rgb_queue = queue.Queue(maxsize=1)
        self.running = True

        self.pub_servo = rospy.Publisher(
            self.servo_topic, SetBusServoState, queue_size=5)
        self.pub_debug = rospy.Publisher(
            self.debug_topic, Image, queue_size=1)
        # 底盘零速保护发布者（同时覆盖 /controller/cmd_vel 和 /cmd_vel）
        self.pub_zero_ctrl = rospy.Publisher(
            "/controller/cmd_vel", Twist, queue_size=1)
        self.pub_zero_app = rospy.Publisher(
            "/cmd_vel", Twist, queue_size=1)

        rospy.Subscriber(
            self.rgb_topic, Image, self.rgb_cb, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber(
            self.greet_topic, Empty, self.greet_cb, queue_size=1)

        rospy.loginfo("正在加载 YOLOv5n TensorRT 引擎: %s", engine)
        self.detector = YoLov5TRT(engine, lib, self.classes, self.conf_thresh)
        rospy.loginfo(
            "皮克斯台灯盯人节点已就绪: target=%s rgb=%s servo=%s greet=%s auto_greet=%s dry_run=%s",
            self.target_class, self.rgb_topic, self.servo_topic,
            self.greet_topic, self.auto_greet, self.dry_run)

    def greet_cb(self, _msg):
        """接收 /pixar_arm/greet 手动触发指令，原地对着人挥手打招呼。"""
        with self.greet_lock:
            accepted = self.greet_sm.request_manual_greet()
        if accepted:
            rospy.loginfo("收到 /pixar_arm/greet，准备原地打招呼。")
        else:
            rospy.loginfo("当前正在执行打招呼动作，忽略重复触发。")

    def send_zero_twist(self):
        """发布底盘零速保护指令，确保轮子全程绝对静止。"""
        zero = Twist()
        self.pub_zero_ctrl.publish(zero)
        self.pub_zero_app.publish(zero)

    def send_servo_positions(self, duration_sec, id_pulse_pairs):
        """下发舵机位置指令（dry_run 模式或全部被安全拦截时不发布空消息）。"""
        if self.dry_run:
            return
        msg = build_servo_msg(duration_sec, id_pulse_pairs)
        if not msg.state:
            rospy.logwarn_throttle(2.0, "舵机指令均被安全规则拦截，未发送。")
            return
        self.pub_servo.publish(msg)

    def move_to_neutral(self, wait_done=True):
        """平滑回到安全的抬头观望中立姿态（ID 6 保持禁用不发指令）。"""
        self.pan_target = clamp(self.pan_neutral, self.pan_min, self.pan_max)
        self.tilt_target = clamp(self.tilt_neutral, self.tilt_min, self.tilt_max)
        pose = (
            (self.pan_id, self.pan_target),
            (2, clamp(self.shoulder_neutral, 600.0, 820.0)),
            (3, clamp(self.elbow_neutral, 0.0, 250.0)),
            (self.tilt_id, self.tilt_target),
            (5, clamp(self.roll_neutral, 300.0, 700.0)),
            (10, clamp(self.gripper_neutral, 200.0, 700.0)),
        )
        rospy.loginfo(
            "平滑移动到安全观望中立姿态 (ID1=%.0f, ID4=%.0f, duration=%.2fs)",
            self.pan_target, self.tilt_target, self.neutral_move_dur)
        self.send_servo_positions(self.neutral_move_dur, pose)
        self.last_sent_pan = self.pan_target
        self.last_sent_tilt = self.tilt_target
        self.prev_err_x = 0.0
        self.prev_err_y = 0.0
        self.filt_d_err_x = 0.0
        self.filt_d_err_y = 0.0
        self.last_ctrl_time = None
        self.returned_to_neutral = True
        if wait_done and not self.dry_run:
            rospy.sleep(min(self.neutral_move_dur + 0.15, 2.2))

    def rgb_cb(self, msg):
        """接收彩色相机图像并始终保留最新一帧，避免推理排队延迟。"""
        try:
            if msg.encoding in ("bgr8", "8UC3"):
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                    msg.height, msg.width, 3)
                bgr = img
            elif msg.encoding in ("rgb8",):
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                    msg.height, msg.width, 3)
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            else:
                rospy.logwarn_throttle(5.0, "不支持的图像编码格式: %s", msg.encoding)
                return

            if self.rgb_queue.full():
                try:
                    self.rgb_queue.get_nowait()
                except queue.Empty:
                    pass
            self.rgb_queue.put_nowait(bgr)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "rgb_cb 异常: %s", str(exc))

    def select_target(self, boxes, scores, classids):
        """筛选置信度最高且面积最大的目标框。"""
        candidates = []
        for box, sc, cid in zip(boxes, scores, classids):
            cid = int(cid)
            if cid < 0 or cid >= len(self.classes):
                continue
            if self.classes[cid] != self.target_class:
                continue
            if float(sc) < self.conf_thresh:
                continue
            x1, y1, x2, y2 = [float(v) for v in box[:4]]
            area = max(0.0, x2 - x1) * max(0.0, y2 - y1)
            candidates.append((float(sc), area, [x1, y1, x2, y2]))
        if not candidates:
            return None
        # 按置信度降序、面积降序选取主目标
        candidates.sort(key=self._candidate_sort_key)
        return candidates[0]

    def _candidate_sort_key(self, item):
        return (-item[0], -item[1])

    def update_tracking(self, img_w, img_h, sel, now):
        """根据目标中心偏差计算平滑带阻尼的 PD 舵机脉宽增量。"""
        _score, _area, box = sel
        x1, y1, x2, y2 = box
        cx = 0.5 * (x1 + x2)
        cy = 0.5 * (y1 + y2)

        err_x = cx - 0.5 * img_w
        err_y = cy - 0.5 * img_h

        dt = 1.0 / max(1.0, self.rate_hz)
        if self.last_ctrl_time is not None:
            dt = clamp(now - self.last_ctrl_time, 0.015, 0.25)
        self.last_ctrl_time = now

        raw_dx = (err_x - self.prev_err_x) / dt
        raw_dy = (err_y - self.prev_err_y) / dt
        # 对微分项做一阶低通滤波，抑制检测框轻微跳动导致的抖动
        self.filt_d_err_x = 0.4 * raw_dx + 0.6 * self.filt_d_err_x
        self.filt_d_err_y = 0.4 * raw_dy + 0.6 * self.filt_d_err_y
        self.prev_err_x = err_x
        self.prev_err_y = err_y

        delta_pan = 0.0
        if abs(err_x) > self.deadzone_x_px:
            # 经原厂 color_track_node.py 核实：目标在画面左侧(err_x<0)时 ID1 脉宽增大
            raw_pan = -(self.pan_kp * err_x + self.pan_kd * self.filt_d_err_x)
            delta_pan = clamp(raw_pan, -self.max_step_pan, self.max_step_pan)

        delta_tilt = 0.0
        if abs(err_y) > self.deadzone_y_px:
            # 经 init/horizontal/camera_up.d6a 核实：抬头时 ID4 脉宽增大（目标在画面上方 err_y<0）
            raw_tilt = -(self.tilt_kp * err_y + self.tilt_kd * self.filt_d_err_y)
            delta_tilt = clamp(raw_tilt, -self.max_step_tilt, self.max_step_tilt)

        next_pan = clamp(self.pan_target + delta_pan, self.pan_min, self.pan_max)
        next_tilt = clamp(self.tilt_target + delta_tilt, self.tilt_min, self.tilt_max)

        # 指数平滑滤波让动作更像“皮克斯台灯”一样柔顺有灵性
        a = clamp(self.smooth_alpha, 0.15, 1.0)
        self.pan_target = a * next_pan + (1.0 - a) * self.pan_target
        self.tilt_target = a * next_tilt + (1.0 - a) * self.tilt_target

        cmds = []
        if self.last_sent_pan is None or abs(self.pan_target - self.last_sent_pan) >= self.min_cmd_delta:
            cmds.append((self.pan_id, self.pan_target))
            self.last_sent_pan = self.pan_target
        if self.last_sent_tilt is None or abs(self.tilt_target - self.last_sent_tilt) >= self.min_cmd_delta:
            cmds.append((self.tilt_id, self.tilt_target))
            self.last_sent_tilt = self.tilt_target

        if cmds:
            self.send_servo_positions(self.servo_cmd_dur, cmds)
            self.returned_to_neutral = False

    def _is_target_centered(self, img_w, img_h, sel):
        """判定目标中心是否稳定落在画面死区中心内。"""
        if sel is None:
            return False
        _score, _area, box = sel
        x1, y1, x2, y2 = box
        err_x = 0.5 * (x1 + x2) - 0.5 * img_w
        err_y = 0.5 * (y1 + y2) - 0.5 * img_h
        return abs(err_x) <= self.deadzone_x_px and abs(err_y) <= self.deadzone_y_px

    def _begin_greeting(self, now):
        """基于当前盯人 pan/tilt 角度启动一次原地打招呼动作。"""
        seq = build_greet_sequence(
            self.pan_target,
            self.tilt_target,
            pan_min=self.pan_min,
            pan_max=self.pan_max,
            tilt_min=self.tilt_min,
            tilt_max=self.tilt_max,
            shoulder_neutral=self.shoulder_neutral,
            elbow_neutral=self.elbow_neutral,
            roll_neutral=self.roll_neutral,
            gripper_neutral=self.gripper_neutral,
            pan_id=self.pan_id,
            tilt_id=self.tilt_id,
        )
        self.greet_sm.start_greet(now, seq)
        self.returned_to_neutral = False
        rospy.loginfo(
            "进入 GREETING 状态：锁定底座 ID%d=%.0f，ID%d=%.0f 原地挥手打招呼。",
            self.pan_id, self.pan_target, self.tilt_id, self.tilt_target)

    def _reset_pd_memory(self):
        """打招呼结束恢复 TRACKING 前清零微分记忆，避免恢复瞬间猛甩。"""
        self.prev_err_x = 0.0
        self.prev_err_y = 0.0
        self.filt_d_err_x = 0.0
        self.filt_d_err_y = 0.0
        self.last_ctrl_time = None

    def publish_debug(self, bgr, sel, status):
        """发布带识别框、死区框、追踪向量、状态字样与舵机角度的调试图像。"""
        try:
            img = bgr.copy()
            h, w = img.shape[:2]
            cx0 = int(w * 0.5)
            cy0 = int(h * 0.5)
            dz_x = int(self.deadzone_x_px)
            dz_y = int(self.deadzone_y_px)

            # 绘制画面中心与死区矩形
            cv2.rectangle(
                img, (cx0 - dz_x, cy0 - dz_y), (cx0 + dz_x, cy0 + dz_y),
                (255, 220, 0), 1)
            cv2.drawMarker(
                img, (cx0, cy0), (255, 220, 0), cv2.MARKER_CROSS, 18, 1)

            if sel is not None:
                score, _area, box = sel
                x1, y1, x2, y2 = [int(v) for v in box]
                tx = int(0.5 * (x1 + x2))
                ty = int(0.5 * (y1 + y2))
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 128), 2)
                cv2.line(img, (cx0, cy0), (tx, ty), (0, 200, 255), 2)
                cv2.circle(img, (tx, ty), 4, (0, 200, 255), -1)
                label = "%s %.2f" % (self.target_class, score)
                cv2.putText(
                    img, label, (x1, max(16, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 128), 2)

            is_greet = (status == STATE_GREETING)
            state_badge = "GREETING!" if is_greet else "TRACKING"
            badge_color = (0, 140, 255) if is_greet else (0, 255, 255)
            info1 = "%s | target=%s%s" % (
                state_badge, self.target_class, " (DRY)" if self.dry_run else "")
            info2 = "ID1(pan)=%d (%.1f deg)  ID4(tilt)=%d (%.1f deg)" % (
                int(round(self.pan_target)), pulse_to_deg(self.pan_target),
                int(round(self.tilt_target)), pulse_to_deg(self.tilt_target))
            cv2.putText(
                img, info1, (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, badge_color, 2)
            cv2.putText(
                img, info2, (8, 46),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

            msg = Image()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "pixar_arm_debug"
            msg.height, msg.width = img.shape[:2]
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = img.tobytes()
            self.pub_debug.publish(msg)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "调试图像发布异常: %s", str(exc))

    def request_stop(self, signum, _frame):
        """响应 Ctrl+C / SIGTERM，触发优雅停机与回正。"""
        rospy.loginfo("收到退出信号 (%s)，准备平滑回正并退出。", signum)
        self.running = False

    def run(self):
        """主循环：底盘锁零 -> 启动抬头 -> 视觉追踪 -> 丢失回中 -> 退出回正。"""
        rospy.sleep(0.3)
        self.send_zero_twist()
        self.move_to_neutral(wait_done=True)

        rate = rospy.Rate(self.rate_hz)
        last_zero_pub = time.time()

        while not rospy.is_shutdown() and self.running:
            now = time.time()
            # 周期性维持底盘零速保护（每秒一次），防止外部误留速度
            if now - last_zero_pub >= 1.0:
                self.send_zero_twist()
                last_zero_pub = now

            # 先推进 GREETING 动作状态机（即使暂无新图像帧也能按时完成挥手并恢复 TRACKING）
            with self.greet_lock:
                in_greet = (self.greet_sm.state == STATE_GREETING)
                if in_greet:
                    frame, finished = self.greet_sm.step_greet(now)
                else:
                    frame, finished = None, False
                    if self.greet_sm.manual_pending:
                        self._begin_greeting(now)
                        frame, finished = self.greet_sm.step_greet(now)
                        in_greet = True

            if frame is not None:
                dur_s, pairs = frame
                self.send_servo_positions(dur_s, pairs)
            if finished:
                self._reset_pd_memory()
                self.last_detect_time = now
                in_greet = False
                rospy.loginfo("GREETING 完成，平滑恢复 TRACKING。")

            try:
                bgr = self.rgb_queue.get(timeout=0.05)
            except queue.Empty:
                bgr = None

            if bgr is not None:
                if in_greet:
                    # GREETING 期间跳过 YOLOv5 推理，仅转发带 GREETING! 角标的实时画面，避免拖慢挥手节奏
                    sel = None
                    self.last_detect_time = now
                    status = STATE_GREETING
                else:
                    sel = None
                    try:
                        boxes, scores, classids = self.detector.infer(bgr)
                        sel = self.select_target(boxes, scores, classids)
                    except Exception as exc:  # noqa: BLE001
                        rospy.logwarn_throttle(5.0, "YOLOv5 推理异常: %s", str(exc))

                    h, w = bgr.shape[:2]
                    centered = self._is_target_centered(w, h, sel)
                    trigger_auto = False
                    with self.greet_lock:
                        if self.greet_sm.should_trigger(now, centered):
                            self._begin_greeting(now)
                            frame_now, _fin = self.greet_sm.step_greet(now)
                            trigger_auto = True
                        else:
                            frame_now = None
                    if trigger_auto:
                        if frame_now is not None:
                            self.send_servo_positions(frame_now[0], frame_now[1])
                        if sel is not None:
                            self.last_detect_time = now
                        status = STATE_GREETING
                    elif sel is not None:
                        self.last_detect_time = now
                        self.update_tracking(w, h, sel, now)
                        status = STATE_TRACKING
                    elif self.return_neutral_on_loss and \
                            self.last_detect_time > 0.0 and \
                            (now - self.last_detect_time) > self.loss_timeout and \
                            not self.returned_to_neutral:
                        self.move_to_neutral(wait_done=False)
                        status = STATE_TRACKING
                    else:
                        status = STATE_TRACKING

                self.last_status_label = status
                self.publish_debug(bgr, sel, status)

            rate.sleep()


def main():
    rospy.init_node("pixar_arm_tracker", disable_signals=True)
    node = PixarArmTracker()
    signal.signal(signal.SIGINT, node.request_stop)
    signal.signal(signal.SIGTERM, node.request_stop)
    try:
        node.run()
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        pass
    finally:
        try:
            node.send_zero_twist()
            if not node.dry_run:
                node.move_to_neutral(wait_done=True)
            node.send_zero_twist()
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn("退出回正异常: %s", str(exc))
        rospy.signal_shutdown("pixar_arm_tracker exit")


if __name__ == "__main__":
    main()
