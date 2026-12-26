#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""ROSLander battery quick check (Python 2.7 compatible, read-only).

Subscribes to /ros_robot_controller/battery (std_msgs/UInt16, millivolts),
refreshes every 2 s in the terminal showing:
  - current voltage (V)
  - estimated percentage for a 3S Li-ion pack (10.5 V ~ 12.6 V, linear)
  - status hint
Exits on Ctrl+C or Enter.
"""
import os
import select
import sys
import time

# Make the script runnable by plain `python2` without sourcing setup.bash.
_ROS_PY = "/opt/ros/melodic/lib/python2.7/dist-packages"
if _ROS_PY not in sys.path:
    sys.path.insert(0, _ROS_PY)
os.environ.setdefault("ROS_MASTER_URI", "http://localhost:11311")

import rospy  # noqa: E402
from std_msgs.msg import UInt16  # noqa: E402

BATTERY_TOPIC = "/ros_robot_controller/battery"

# 3S Li-ion estimation range.
V_EMPTY = 10.5
V_FULL = 12.6
V_NORMAL = 11.4
V_WARN = 10.8

REFRESH_SEC = 2.0


class BatteryViewer(object):
    def __init__(self):
        self.raw_mv = None
        self.last_stamp = None

    def cb(self, msg):
        self.raw_mv = int(msg.data)
        self.last_stamp = time.time()

    def render(self):
        lines = []
        lines.append("=" * 52)
        lines.append("  ROSLander 电池电量查看 (3S 锂电池 10.5V ~ 12.6V)")
        lines.append("=" * 52)
        lines.append("  话题: %s (std_msgs/UInt16, mV)" % BATTERY_TOPIC)

        if self.raw_mv is None:
            lines.append("")
            lines.append("  等待电池电压数据 ...")
            lines.append("  (请确认 bringup / ros_robot_controller 已启动)")
        else:
            volts = self.raw_mv / 1000.0
            pct = (volts - V_EMPTY) / (V_FULL - V_EMPTY) * 100.0
            if pct < 0.0:
                pct = 0.0
            elif pct > 100.0:
                pct = 100.0

            if volts >= V_NORMAL:
                status = "[正常] >= 11.4 V，电量充足"
            elif volts >= V_WARN:
                status = "[电量偏低] 10.8 ~ 11.4 V，建议准备充电"
            else:
                status = "[危险低电] < 10.8 V，请立刻关机充电"

            lines.append("")
            lines.append("  原始读数 : %d mV" % self.raw_mv)
            lines.append("  当前电压 : %.3f V" % volts)
            lines.append("  估算电量 : %.0f %%" % pct)
            lines.append("  状态提示 : %s" % status)
            age = time.time() - self.last_stamp
            if age > 5.0:
                lines.append("  注意: %.1f s 未更新，数据可能已过期" % age)

        lines.append("")
        lines.append("  每 2 秒自动刷新，按 Ctrl+C 或 回车 退出")
        lines.append("=" * 52)
        sys.stdout.write("\033[2J\033[H" + "\n".join(lines) + "\n")
        sys.stdout.flush()


def _enter_pressed(timeout):
    """Non-blocking peek on stdin; returns True when a line/Enter arrives."""
    try:
        if not sys.stdin.isatty():
            time.sleep(timeout)
            return False
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            sys.stdin.readline()
            return True
        return False
    except Exception:  # noqa: BLE001
        time.sleep(timeout)
        return False


def main():
    rospy.init_node("show_battery", anonymous=True)
    viewer = BatteryViewer()
    rospy.Subscriber(BATTERY_TOPIC, UInt16, viewer.cb, queue_size=5)
    try:
        while not rospy.is_shutdown():
            viewer.render()
            if _enter_pressed(REFRESH_SEC):
                break
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        pass
    finally:
        sys.stdout.write("\n已退出电池查看。\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()