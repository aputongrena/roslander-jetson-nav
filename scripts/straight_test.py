#!/usr/bin/python2
# -*- coding: utf-8 -*-
"""Offline safe straight-line comparison test for ROSLander.

Publishes only geometry_msgs/Twist with angular.z = 0.0 after preflight and
the visible countdown.  Every normal exit, exception and signal path sends
five zero Twist messages to the active command topic, plus direct zero
fallback topics.

Python 2.7 / ROS Melodic compatible.
"""
from __future__ import print_function

import argparse
import csv
import datetime
import math
import os
import re
import signal
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


HEADER = [
    "ros_time_sec",
    "wall_time_sec",
    "elapsed_sec",
    "yaw_source",
    "primary_yaw0_rad",
    "primary_yaw_abs_rad",
    "primary_yaw_rel_deg",
    "corrected_orientation_valid",
    "corrected_orientation_rel_deg",
    "corrected_gyro_rel_deg",
    "imu_gyro_z_rps",
    "odom_x_m",
    "odom_y_m",
    "odom_x_rel_m",
    "odom_y_rel_m",
    "odom_yaw_rel_deg",
    "cmd_linear_x",
    "cmd_angular_z",
]


BIG_DIGITS = {
    "1": [
        "   ##    ",
        "  ###    ",
        " # ##    ",
        "    ##   ",
        "    ##   ",
        "    ##   ",
        " ######  ",
    ],
    "2": [
        " ######  ",
        "##    ## ",
        "      ## ",
        "  #####  ",
        " ##      ",
        "##       ",
        "######## ",
    ],
    "3": [
        " ######  ",
        "##    ## ",
        "      ## ",
        "  #####  ",
        "      ## ",
        "##    ## ",
        " ######  ",
    ],
}


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    while angle >= math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(x, y, z, w):
    """Extract yaw from a quaternion without tf dependencies."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def sanitize_tag(tag):
    tag = (tag or "").strip()
    if not tag:
        tag = "open_loop"
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", tag)


def print_big_countdown(number):
    lines = BIG_DIGITS.get(str(number), [str(number)])
    print("\n" + "=" * 72)
    for line in lines:
        print(line.center(72))
    print("=" * 72)
    print("                    {} 秒后开始，请勿遮挡车轮".format(number))
    sys.stdout.flush()


class ImuOdomState(object):
    def __init__(self):
        self.lock = threading.RLock()

        self.imu_count = 0
        self.orientation_ever_valid = False
        self.orient_yaw = None
        self.orient_last = None
        self.orient_unwrapped = 0.0
        self.orient_yaw0 = 0.0

        self.gyro_yaw = 0.0
        self.gyro_last_stamp = None
        self.gyro_last_wall = None
        self.gyro_z = 0.0

        self.odom_count = 0
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_x0 = 0.0
        self.odom_y0 = 0.0
        self.odom_yaw = None
        self.odom_last = None
        self.odom_unwrapped = 0.0
        self.odom_yaw0 = 0.0

    def imu_callback(self, msg):
        with self.lock:
            now = rospy.Time.now()
            stamp = msg.header.stamp
            if stamp is None or stamp.to_sec() <= 0.0:
                stamp = now

            q = msg.orientation
            norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
            orientation_valid = norm2 > 0.5
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            wall_now = time.time()

            self.imu_count += 1
            self.gyro_z = msg.angular_velocity.z

            if orientation_valid:
                if not self.orientation_ever_valid or self.orient_last is None:
                    self.orientation_ever_valid = True
                    self.orient_yaw0 = yaw
                    self.orient_unwrapped = yaw
                else:
                    self.orient_unwrapped += wrap_angle(yaw - self.orient_last)
                self.orient_last = yaw
                self.orient_yaw = yaw

            dt = 0.0
            if self.gyro_last_stamp is not None:
                dt = (stamp - self.gyro_last_stamp).to_sec()
                wall_dt = wall_now - self.gyro_last_wall
                if dt <= 0.0 or dt > 0.1:
                    dt = wall_dt
                if dt <= 0.0 or dt > 0.1:
                    dt = 0.02
                self.gyro_yaw += msg.angular_velocity.z * dt

            self.gyro_last_stamp = stamp
            self.gyro_last_wall = wall_now

    def odom_callback(self, msg):
        with self.lock:
            q = msg.pose.pose.orientation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)

            self.odom_count += 1
            self.odom_x = msg.pose.pose.position.x
            self.odom_y = msg.pose.pose.position.y

            if self.odom_yaw is None:
                self.odom_yaw0 = yaw
                self.odom_unwrapped = yaw
            else:
                self.odom_unwrapped += wrap_angle(yaw - self.odom_last)
            self.odom_last = yaw
            self.odom_yaw = yaw

    def capture_baselines(self):
        """Set relative-zero baselines immediately before motion starts."""
        with self.lock:
            if self.orientation_ever_valid:
                self.orient_yaw0 = self.orient_unwrapped
            self.gyro_yaw = 0.0
            self.odom_x0 = self.odom_x
            self.odom_y0 = self.odom_y
            self.odom_yaw0 = self.odom_unwrapped

    def snapshot(self):
        with self.lock:
            return {
                "imu_count": self.imu_count,
                "orientation_ever_valid": self.orientation_ever_valid,
                "orient_yaw0": self.orient_yaw0,
                "orient_unwrapped": self.orient_unwrapped,
                "gyro_yaw": self.gyro_yaw,
                "gyro_z": self.gyro_z,
                "odom_count": self.odom_count,
                "odom_x": self.odom_x,
                "odom_y": self.odom_y,
                "odom_x0": self.odom_x0,
                "odom_y0": self.odom_y0,
                "odom_yaw0": self.odom_yaw0,
                "odom_unwrapped": self.odom_unwrapped,
            }


def wait_until(predicate, timeout_sec, label):
    deadline = time.time() + timeout_sec
    while time.time() < deadline and not rospy.is_shutdown():
        if predicate():
            return True
        time.sleep(0.05)
    result = predicate()
    if not result:
        rospy.logwarn("Timed out waiting for %s after %.1fs", label, timeout_sec)
    return result


def wait_for_publisher_connection(publisher, timeout_sec, label):
    return wait_until(
        lambda: publisher.get_num_connections() > 0,
        timeout_sec,
        label,
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="ROSLander safe 2 m straight-line comparison test."
    )
    parser.add_argument("--topic", default="/cmd_vel",
                        help="Velocity topic to publish to (default: /cmd_vel)")
    parser.add_argument("--speed", type=float, default=0.20,
                        help="Forward linear.x in m/s (default: 0.20)")
    parser.add_argument("--duration", type=float, default=10.0,
                        help="Motion duration in seconds (default: 10.0)")
    parser.add_argument("--countdown", type=int, default=3,
                        help="Visible countdown seconds before motion (default: 3)")
    parser.add_argument("--tag", default="open_loop",
                        help="Log tag, e.g. open_loop or heading_hold")
    parser.add_argument("--imu-topic", default="/imu_corrected",
                        help="IMU topic to wait for and record")
    parser.add_argument("--odom-topic", default="/odom",
                        help="Odometry topic to record")
    parser.add_argument("--rate", type=float, default=20.0,
                        help="Command/record rate in Hz (default: 20)")
    parser.add_argument("--imu-timeout", type=float, default=10.0)
    parser.add_argument("--odom-timeout", type=float, default=8.0)
    parser.add_argument("--connect-timeout", type=float, default=6.0)
    parser.add_argument("--stop-only", action="store_true",
                        help="Only send five zero Twist messages and exit")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)

    if not args.topic.startswith("/"):
        print("ERROR: topic must be a ROS topic name starting with '/'.")
        return 2
    # Upper bound raised from 0.20 to 0.25 so the icon-3 smart demo can run its
    # requested 0.22 m/s while keeping a hard safety cap below the sim maximum.
    if args.speed < 0.0 or args.speed > 0.25:
        print("ERROR: for this ROSLander chassis, --speed must be within [0, 0.25] m/s.")
        return 2
    if args.duration <= 0.0 or args.duration > 30.0:
        print("ERROR: --duration must be within (0, 30] seconds for this safety test.")
        return 2
    if args.countdown < 0 or args.countdown > 10:
        print("ERROR: --countdown must be within [0, 10] seconds.")
        return 2
    if args.rate < 1.0 or args.rate > 50.0:
        print("ERROR: --rate must be within [1, 50] Hz.")
        return 2

    tag = sanitize_tag(args.tag)
    log_dir = os.path.expanduser("~/straight_test_logs")
    try:
        if not os.path.isdir(log_dir):
            os.makedirs(log_dir)
    except OSError as exc:
        print("ERROR: cannot create log directory {}: {}".format(log_dir, exc))
        return 2

    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(log_dir, "{}_{}.csv".format(tag, timestamp))

    rospy.init_node("straight_test_{}".format(tag), anonymous=True)

    state = ImuOdomState()
    cmd_pub = rospy.Publisher(args.topic, Twist, queue_size=10)

    # Direct chassis-topic fallbacks make the final brake effective even when
    # the heading_hold node or its raw input path is unhealthy.
    fallback_pubs = []
    for fallback_topic in ("/cmd_vel", "/controller/cmd_vel"):
        if fallback_topic != args.topic:
            fallback_pubs.append(
                rospy.Publisher(fallback_topic, Twist, queue_size=10)
            )

    rospy.Subscriber(args.imu_topic, Imu, state.imu_callback, queue_size=100)
    rospy.Subscriber(args.odom_topic, Odometry, state.odom_callback, queue_size=100)

    stop_state = {"done": False, "signal": None}

    def force_stop():
        if stop_state["done"]:
            return
        stop_state["done"] = True
        zero = Twist()
        targets = [cmd_pub] + fallback_pubs
        for _ in range(5):
            for publisher in targets:
                try:
                    publisher.publish(zero)
                except Exception:
                    pass
            time.sleep(0.1)
        try:
            rospy.loginfo(
                "SAFETY_STOP: five zero Twist rounds sent to %s and %d fallback topic(s).",
                args.topic, len(fallback_pubs)
            )
        except Exception:
            print("SAFETY_STOP: five zero Twist rounds sent.")

    rospy.on_shutdown(force_stop)

    def signal_handler(signum, _frame):
        stop_state["signal"] = signum
        try:
            rospy.logwarn("Received signal %s; forcing stop.", signum)
        except Exception:
            print("Received signal {}; forcing stop.".format(signum))
        raise KeyboardInterrupt()

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        try:
            signal.signal(sig, signal_handler)
        except (ValueError, OSError):
            pass

    if args.stop_only:
        rospy.loginfo("Stop-only mode: preparing zero publishers for 1.0s.")
        time.sleep(1.0)
        force_stop()
        print("STOP_ONLY_DONE")
        return 0

    csv_file = None
    writer = None
    yaw_source = "unknown"
    primary_yaw0 = 0.0
    completed = False
    interrupted = False
    error_message = ""
    exit_code = 0
    stats = {
        "samples": 0,
        "initial_rel_deg": 0.0,
        "last_rel_deg": 0.0,
        "max_abs_deg": 0.0,
        "max_rel_deg": 0.0,
        "min_rel_deg": 0.0,
        "last_odom_x": 0.0,
        "last_odom_y": 0.0,
        "last_odom_rel_x": 0.0,
        "last_odom_rel_y": 0.0,
        "last_odom_yaw_rel_deg": 0.0,
    }

    try:
        rospy.loginfo("Waiting for first %s message ...", args.imu_topic)
        if not wait_until(lambda: state.imu_count > 0, args.imu_timeout, args.imu_topic):
            raise RuntimeError("did not receive {}".format(args.imu_topic))

        # Collect a short window so a valid orientation arriving just after
        # the first message is not misclassified as invalid.
        time.sleep(0.6)

        rospy.loginfo("Waiting for first %s message ...", args.odom_topic)
        if not wait_until(lambda: state.odom_count > 0, args.odom_timeout, args.odom_topic):
            raise RuntimeError("did not receive {}".format(args.odom_topic))

        if not wait_for_publisher_connection(
            cmd_pub, args.connect_timeout, "subscriber for {}".format(args.topic)
        ):
            raise RuntimeError(
                "no subscriber connected to {}; refusing to publish nonzero velocity".format(
                    args.topic
                )
            )

        for publisher in fallback_pubs:
            wait_for_publisher_connection(publisher, 2.0, "fallback velocity topic")

        if state.orientation_ever_valid:
            yaw_source = "imu_corrected_orientation"
        else:
            yaw_source = "imu_corrected_gyro_integration_fallback"
            rospy.logwarn(
                "%s orientation quaternion is invalid/all-zero; "
                "using corrected angular_velocity.z integration for relative yaw.",
                args.imu_topic
            )

        print("\n预检通过：IMU、odom 和速度话题订阅者均已就绪。")
        print("测试参数：topic={}, speed={:.2f} m/s, duration={:.1f} s, tag={}".format(
            args.topic, args.speed, args.duration, tag
        ))
        sys.stdout.flush()

        for remaining in range(args.countdown, 0, -1):
            print_big_countdown(remaining)
            time.sleep(1.0)

        # Baselines are captured after the countdown, immediately before motion.
        state.capture_baselines()
        if yaw_source == "imu_corrected_orientation":
            primary_yaw0 = state.snapshot()["orient_yaw0"]
        else:
            primary_yaw0 = 0.0

        csv_file = open(log_path, "wb")
        writer = csv.writer(csv_file)
        writer.writerow(HEADER)
        csv_file.flush()

        def build_row(elapsed_sec, cmd_x, cmd_z):
            now = rospy.Time.now()
            snap = state.snapshot()

            if yaw_source == "imu_corrected_orientation":
                rel_rad = snap["orient_unwrapped"] - snap["orient_yaw0"]
                yaw0_rad = snap["orient_yaw0"]
                yaw_abs_rad = snap["orient_unwrapped"]
            else:
                rel_rad = snap["gyro_yaw"]
                yaw0_rad = 0.0
                yaw_abs_rad = snap["gyro_yaw"]

            odom_rel_rad = snap["odom_unwrapped"] - snap["odom_yaw0"]
            odom_rel_x = snap["odom_x"] - snap["odom_x0"]
            odom_rel_y = snap["odom_y"] - snap["odom_y0"]
            orientation_rel = ""
            if snap["orientation_ever_valid"]:
                orientation_rel = "{:.4f}".format(
                    math.degrees(snap["orient_unwrapped"] - snap["orient_yaw0"])
                )

            row = [
                "{:.6f}".format(now.to_sec()),
                "{:.6f}".format(time.time()),
                "{:.3f}".format(elapsed_sec),
                yaw_source,
                "{:.6f}".format(yaw0_rad),
                "{:.6f}".format(yaw_abs_rad),
                "{:.4f}".format(math.degrees(rel_rad)),
                "1" if snap["orientation_ever_valid"] else "0",
                orientation_rel,
                "{:.4f}".format(math.degrees(snap["gyro_yaw"])),
                "{:.6f}".format(snap["gyro_z"]),
                "{:.6f}".format(snap["odom_x"]),
                "{:.6f}".format(snap["odom_y"]),
                "{:.6f}".format(odom_rel_x),
                "{:.6f}".format(odom_rel_y),
                "{:.4f}".format(math.degrees(odom_rel_rad)),
                "{:.3f}".format(cmd_x),
                "{:.3f}".format(cmd_z),
            ]
            return row, rel_rad, odom_rel_rad, odom_rel_x, odom_rel_y, snap

        def update_stats(rel_deg, odom_rel_deg, odom_rel_x, odom_rel_y, snap):
            if stats["samples"] == 0:
                stats["initial_rel_deg"] = rel_deg
            stats["samples"] += 1
            stats["last_rel_deg"] = rel_deg
            stats["max_abs_deg"] = max(stats["max_abs_deg"], abs(rel_deg))
            stats["max_rel_deg"] = max(stats["max_rel_deg"], rel_deg)
            stats["min_rel_deg"] = min(stats["min_rel_deg"], rel_deg)
            stats["last_odom_x"] = snap["odom_x"]
            stats["last_odom_y"] = snap["odom_y"]
            stats["last_odom_rel_x"] = odom_rel_x
            stats["last_odom_rel_y"] = odom_rel_y
            stats["last_odom_yaw_rel_deg"] = math.degrees(odom_rel_deg)

        rospy.loginfo(
            "START tag=%s topic=%s speed=%.3f duration=%.2fs yaw_source=%s log=%s",
            tag, args.topic, args.speed, args.duration, yaw_source, log_path
        )
        print("\n开始直行测试：保持车轮前方无人无障碍物。\n")
        sys.stdout.flush()

        start_ros = rospy.Time.now()
        rate = rospy.Rate(args.rate)

        row, rel_rad, odom_rel_rad, odom_rel_x, odom_rel_y, snap = build_row(0.0, 0.0, 0.0)
        writer.writerow(row)
        csv_file.flush()
        update_stats(math.degrees(rel_rad), odom_rel_rad, odom_rel_x, odom_rel_y, snap)

        twist = Twist()
        twist.linear.x = args.speed
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_ros).to_sec()
            if elapsed >= args.duration:
                break

            row, rel_rad, odom_rel_rad, odom_rel_x, odom_rel_y, snap = build_row(
                elapsed, args.speed, 0.0
            )
            writer.writerow(row)
            csv_file.flush()
            update_stats(math.degrees(rel_rad), odom_rel_rad, odom_rel_x, odom_rel_y, snap)

            cmd_pub.publish(twist)
            rate.sleep()

        final_elapsed = (rospy.Time.now() - start_ros).to_sec()
        row, rel_rad, odom_rel_rad, odom_rel_x, odom_rel_y, snap = build_row(
            final_elapsed, 0.0, 0.0
        )
        writer.writerow(row)
        csv_file.flush()
        update_stats(math.degrees(rel_rad), odom_rel_rad, odom_rel_x, odom_rel_y, snap)
        completed = True

    except KeyboardInterrupt:
        interrupted = True
        exit_code = 130
        error_message = "Interrupted by signal/Ctrl+C"
        try:
            rospy.logwarn("%s; emergency stop completed.", error_message)
        except Exception:
            print(error_message)
    except Exception as exc:
        exit_code = 1
        error_message = str(exc)
        try:
            rospy.logerr("straight_test failed before/during motion: %s", error_message)
        except Exception:
            print("ERROR: {}".format(error_message))
    finally:
        force_stop()
        if csv_file is not None:
            try:
                csv_file.flush()
                csv_file.close()
            except Exception:
                pass

    print("")
    print("================ 直线测试汇总 ================")
    print("标签 tag: {}".format(tag))
    print("速度话题: {}".format(args.topic))
    print("指令参数: {:.3f} m/s, {:.2f} s".format(args.speed, args.duration))
    print("偏航来源: {}".format(yaw_source))
    if yaw_source == "imu_corrected_gyro_integration_fallback":
        print("警告: /imu_corrected 姿态四元数为全零/无效，本次相对偏航由 corrected gyro.z 积分得到。")
    if stats["samples"] > 0:
        print("记录样本数: {}".format(stats["samples"]))
        print("初始偏航角 yaw0: {:.3f}° ({:.6f} rad)".format(
            math.degrees(primary_yaw0), primary_yaw0
        ))
        print("初始相对偏航误差: {:+.3f}°".format(stats["initial_rel_deg"]))
        print("最终偏航误差: {:+.3f}°".format(stats["last_rel_deg"]))
        print("全程最大绝对偏航误差: {:.3f}°".format(stats["max_abs_deg"]))
        print("正向最大 / 负向最小: {:+.3f}° / {:+.3f}°".format(
            stats["max_rel_deg"], stats["min_rel_deg"]
        ))
        print("最终 /odom 坐标: x={:.3f} m, y={:.3f} m".format(
            stats["last_odom_x"], stats["last_odom_y"]
        ))
        print("相对起点位移: dx={:.3f} m, dy={:.3f} m".format(
            stats["last_odom_rel_x"], stats["last_odom_rel_y"]
        ))
        print("最终 /odom 偏航误差: {:+.3f}°".format(
            stats["last_odom_yaw_rel_deg"]
        ))
    else:
        print("记录样本数: 0")
        if error_message:
            print("错误信息: {}".format(error_message))
    print("日志文件: {}".format(log_path))
    print("刹停策略: 已连续发布 5 次全零 Twist，并向底盘零速兜底话题补发。")
    if interrupted:
        print("状态: 已中断，日志为中断前部分数据。")
    elif not completed and exit_code != 0:
        print("状态: 未完成；预检失败时不会发布非零速度。")
    else:
        print("状态: 测试正常完成。")
    print("==============================================")
    sys.stdout.flush()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
