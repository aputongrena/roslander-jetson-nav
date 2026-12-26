#!/usr/bin/python2
# -*- coding: utf-8 -*-
"""IMU-assisted heading hold node for ROSLander.

The node sits between a raw velocity source and the chassis velocity topic.
When the operator commands a near-straight translation with negligible yaw
rate, it locks the current IMU yaw and applies a bounded PD yaw correction.
Manual rotation or zero translation releases the lock and passes commands
through unchanged.

Icon-3 extension (obstacle stop): when ``enable_obstacle_stop`` is true, the
node also subscribes to ``/scan`` and, while a forward command is active,
forces a full-zero Twist when the median of the nearest valid front-sector
ranges drops below ``stop_distance``. It resumes only after the distance rises
above ``resume_distance`` (hysteresis), re-locking the heading at the current
yaw.
"""
from __future__ import print_function

import math

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Trigger


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    while angle >= math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(x, y, z, w):
    """Extract yaw from a quaternion without requiring tf transformations."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class HeadingHoldNode(object):
    def __init__(self):
        self.cmd_in_topic = rospy.get_param("~cmd_vel_in", "/cmd_vel_raw")
        self.cmd_out_topic = rospy.get_param("~cmd_vel_out", "/cmd_vel")
        self.imu_topic = rospy.get_param("~imu_topic", "/imu_corrected")

        self.kp = float(rospy.get_param("~kp", 1.2))
        self.kd = float(rospy.get_param("~kd", 0.15))
        self.max_wz_corr = float(rospy.get_param("~max_wz_corr", 0.4))

        self.move_threshold = float(rospy.get_param("~move_threshold", 0.02))
        self.turn_release_threshold = float(
            rospy.get_param("~turn_release_threshold", 0.01)
        )
        self.cmd_timeout = float(rospy.get_param("~cmd_timeout", 0.5))
        self.calibrate_service = rospy.get_param(
            "~calibrate_service", "/controller/load_calibrate_param"
        )
        self.call_calibrate_on_start = bool(
            rospy.get_param("~call_calibrate_on_start", True)
        )

        # Icon-3 obstacle stop parameters (defaults keep icon-2 logic unchanged).
        self.enable_obstacle_stop = bool(
            rospy.get_param("~enable_obstacle_stop", False)
        )
        self.stop_distance = float(rospy.get_param("~stop_distance", 0.38))
        self.resume_distance = float(rospy.get_param("~resume_distance", 0.48))
        self.front_angle_deg = float(rospy.get_param("~front_angle_deg", 30.0))
        self.scan_topic = rospy.get_param("~scan_topic", "/scan")
        self.scan_timeout = float(rospy.get_param("~scan_timeout", 0.5))
        self.watchdog_zero_rounds = int(
            rospy.get_param("~watchdog_zero_rounds", 3)
        )

        self.yaw = None
        self.yaw_rate = 0.0
        self.locked = False
        self.lock_yaw = 0.0

        self.last_cmd_time = None
        self.zero_timeout_sent = False

        self.front_distance = None
        self.last_scan_time = None
        self.obstacle_stopped = False
        self.no_scan_warned = False

        self.pub = rospy.Publisher(self.cmd_out_topic, Twist, queue_size=10)
        rospy.Subscriber(self.imu_topic, Imu, self.imu_callback, queue_size=50)
        rospy.Subscriber(self.cmd_in_topic, Twist, self.cmd_callback, queue_size=10)

        if self.enable_obstacle_stop:
            rospy.Subscriber(
                self.scan_topic, LaserScan, self.scan_callback, queue_size=10
            )

        # Watchdog only sends one zero command after the input goes silent.
        self.watchdog_timer = rospy.Timer(
            rospy.Duration(0.1), self.watchdog_callback
        )

        self.maybe_load_calibration()

        rospy.loginfo(
            "heading_hold_node ready: %s -> %s, imu=%s, kp=%.3f, kd=%.3f, "
            "max_wz_corr=%.3f, obstacle_stop=%s",
            self.cmd_in_topic,
            self.cmd_out_topic,
            self.imu_topic,
            self.kp,
            self.kd,
            self.max_wz_corr,
            self.enable_obstacle_stop,
        )
        if self.enable_obstacle_stop:
            rospy.loginfo(
                "obstacle stop: scan=%s stop=%.3f m resume=%.3f m front=%.1f deg",
                self.scan_topic,
                self.stop_distance,
                self.resume_distance,
                self.front_angle_deg,
            )

    def maybe_load_calibration(self):
        if not self.call_calibrate_on_start:
            return

        rospy.loginfo(
            "Waiting once for calibration service %s ...",
            self.calibrate_service,
        )
        try:
            rospy.wait_for_service(self.calibrate_service, timeout=2.0)
            load_calibrate = rospy.ServiceProxy(self.calibrate_service, Trigger)
            response = load_calibrate()
            if response.success:
                rospy.loginfo("Calibration parameters loaded: %s", response.message)
            else:
                rospy.logwarn(
                    "Calibration service reported failure: %s", response.message
                )
        except rospy.ROSException:
            rospy.loginfo(
                "Calibration service %s is unavailable; continuing without it.",
                self.calibrate_service,
            )
        except rospy.ServiceException as exc:
            rospy.logwarn("Calibration service call failed: %s", str(exc))

    def imu_callback(self, msg):
        q = msg.orientation
        self.yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.yaw_rate = msg.angular_velocity.z

    def scan_callback(self, msg):
        """记录激光帧到达时间并计算前向扇区（±pi）最近有效障碍中位数。"""
        self.last_scan_time = rospy.Time.now()
        try:
            self.front_distance = self._front_distance(msg)
        except Exception:
            self.front_distance = None

    def _front_distance(self, msg):
        if not msg.ranges:
            return None

        half = math.radians(self.front_angle_deg)
        min_valid = msg.range_min if (msg.range_min and msg.range_min > 0.0) else 0.15
        values = []
        angle = msg.angle_min
        for r in msg.ranges:
            # 实机 URDF 中 lidar_joint 旋转 180° (rpy="0 0 pi")，车头正前方为 ±pi rad。
            if abs(normalize_angle(angle)) >= math.pi - half:
                if r is not None and not math.isnan(r) and not math.isinf(r):
                    if r > min_valid:  # 按 range_min (0.15 m) 过滤盲区噪声
                        values.append(r)
            angle += msg.angle_increment

        if not values:
            return None

        values.sort()
        nearest = values[:5]
        n = len(nearest)
        if n % 2 == 1:
            return nearest[n // 2]
        return 0.5 * (nearest[n // 2 - 1] + nearest[n // 2])

    def _scan_is_fresh(self):
        """判断 /scan 是否在超时窗口内收到新帧（Fail-Safe 依据）。"""
        if self.last_scan_time is None:
            return False
        age = (rospy.Time.now() - self.last_scan_time).to_sec()
        return age <= self.scan_timeout

    def _front_is_blocking(self):
        """当 /scan 缺失、超时、无有效回波或距离小于阈值时安全拦停（Fail-Safe）。"""
        if not self._scan_is_fresh():
            rospy.logwarn_throttle(
                1.0,
                "Obstacle stop Fail-Safe: /scan missing or stale (> %.2fs); blocking forward motion.",
                self.scan_timeout,
            )
            return True
        if self.front_distance is None:
            rospy.logwarn_throttle(
                1.0,
                "Obstacle stop Fail-Safe: no valid front /scan readings (all NaN/inf/out-of-range); blocking forward motion.",
            )
            return True
        return self.front_distance < self.stop_distance

    def _front_is_clear(self):
        """仅在 /scan 新鲜有效且距离大于恢复阈值时才允许恢复前进。"""
        if not self._scan_is_fresh():
            return False
        if self.front_distance is None:
            return False
        return self.front_distance > self.resume_distance

    def cmd_callback(self, msg):
        self.last_cmd_time = rospy.Time.now()
        self.zero_timeout_sent = False

        output = Twist()
        output.linear.x = msg.linear.x
        output.linear.y = msg.linear.y
        output.linear.z = msg.linear.z
        output.angular.x = msg.angular.x
        output.angular.y = msg.angular.y
        output.angular.z = msg.angular.z

        vx = msg.linear.x
        vy = msg.linear.y
        wz_in = msg.angular.z

        translating = (
            abs(vx) > self.move_threshold or abs(vy) > self.move_threshold
        )
        driver_commanding_rotation = abs(wz_in) >= self.turn_release_threshold
        forward_requested = vx > self.move_threshold

        # --- Obstacle emergency stop (icon 3, Fail-Safe) ---
        if self.enable_obstacle_stop and forward_requested:
            if self._front_is_blocking():
                self.obstacle_stopped = True
                self.locked = False
                front_txt = (
                    "%.3f m" % self.front_distance
                    if self.front_distance is not None
                    else "invalid/stale"
                )
                rospy.logwarn_throttle(
                    1.0,
                    "Obstacle stop: front=%s (stop=%.3f m); forcing zero Twist.",
                    front_txt,
                    self.stop_distance,
                )
                self.pub.publish(Twist())
                return
            # Hysteresis: stay stopped until the range rises above resume_distance.
            if self.obstacle_stopped and not self._front_is_clear():
                self.pub.publish(Twist())
                return
            if self.obstacle_stopped and self._front_is_clear():
                self.obstacle_stopped = False
                self.locked = False  # force a fresh heading lock on resume
                front = self.front_distance
                rospy.loginfo(
                    "Obstacle cleared (front=%.3f m); resuming and re-locking heading.",
                    front if front is not None else -1.0,
                )

        if translating and not driver_commanding_rotation:
            if self.yaw is None:
                if self.locked:
                    self.locked = False
                rospy.logwarn_throttle(
                    1.0,
                    "Heading hold requested but no IMU yaw is available; "
                    "passing angular.z through.",
                )
            else:
                if not self.locked:
                    self.lock_yaw = self.yaw
                    self.locked = True
                    rospy.loginfo(
                        "Heading locked at yaw=%.3f rad while translating.",
                        self.lock_yaw,
                    )

                yaw_error = normalize_angle(self.lock_yaw - self.yaw)

                # For a fixed target yaw, d(error)/dt = -yaw_rate. Using the
                # IMU angular velocity avoids differentiating wrapped angles.
                wz_corr = self.kp * yaw_error - self.kd * self.yaw_rate
                wz_corr = max(
                    -self.max_wz_corr, min(self.max_wz_corr, wz_corr)
                )
                output.angular.z = wz_corr
        else:
            if self.locked:
                self.locked = False
                reason = "rotation input" if driver_commanding_rotation else "stop"
                rospy.loginfo("Heading lock released (%s).", reason)

        self.pub.publish(output)

    def watchdog_callback(self, _event):
        if self.last_cmd_time is None or self.zero_timeout_sent:
            return

        elapsed = (rospy.Time.now() - self.last_cmd_time).to_sec()
        if elapsed > self.cmd_timeout:
            self.locked = False
            self.zero_timeout_sent = True
            rounds = max(1, int(getattr(self, "watchdog_zero_rounds", 3)))
            zero = Twist()
            for _ in range(rounds):
                self.pub.publish(zero)
            rospy.logwarn(
                "No velocity input for %.2fs; publishing %d zero Twist frame(s).",
                elapsed,
                rounds,
            )


def main():
    rospy.init_node("heading_hold_node")
    HeadingHoldNode()
    rospy.spin()


if __name__ == "__main__":
    main()
