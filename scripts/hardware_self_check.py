#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ROSLander read-only one-click hardware self-check (Python 2.7 / 3.6+).

Strictly READ-ONLY: creates zero ROS publishers and zero service clients.
Never drives motors, wheels, servos, buzzer, or LEDs.

Checks within a short sampling window (default 4.0 s):
  1. Battery voltage   (/ros_robot_controller/battery, std_msgs/UInt16, mV)
  2. RPLIDAR S2L /scan (publish rate, range_min, +-pi front-sector min range)
  3. IMU /imu          (publish rate, gyro static bias & std, quaternion check)
  4. Orbbec RGB camera (/gemini_camera/rgb/image_raw, fps & resolution only)
  5. Jetson memory     (/proc/meminfo MemAvailable / MemTotal)
  6. Jetson disk       (root filesystem free GB & usage %)
  7. Local service ports (9090 rosbridge, 8080 web_video_server, 8889 cockpit)

Outputs a concise PASS / WARN / FAIL table and exits 0 if no FAIL, else 1.
"""
from __future__ import division, print_function

import argparse
import json
import math
import os
import socket
import sys
import threading
import time

# Allow plain `python2 hardware_self_check.py` without sourcing setup.bash.
_ROS_PY = "/opt/ros/melodic/lib/python2.7/dist-packages"
if os.path.isdir(_ROS_PY) and _ROS_PY not in sys.path:
    sys.path.insert(0, _ROS_PY)
os.environ.setdefault("ROS_MASTER_URI", "http://localhost:11311")

# Default topic names confirmed on ROSLander (ROS Melodic).
BATTERY_TOPIC = "/ros_robot_controller/battery"
SCAN_TOPIC = "/scan"
IMU_TOPIC = "/imu"
RGB_TOPIC = "/gemini_camera/rgb/image_raw"

# 3S Li-ion pack thresholds (aligned with show_battery.py).
BATTERY_NORMAL_V = 11.4
BATTERY_WARN_V = 10.8
BATTERY_EMPTY_V = 10.5
BATTERY_FULL_V = 12.6

# RPLIDAR S2L is mounted rotated 180 deg in URDF (rpy="0 0 pi").
# Therefore vehicle FRONT is +-pi rad (NOT 0 rad), with range_min ~= 0.15 m.
FRONT_HALF_ANGLE_DEG = 15.0
DEFAULT_RANGE_MIN_M = 0.15
FRONT_WARN_DIST_M = 0.35

# Expected healthy sensor rates and stability thresholds.
SCAN_PASS_HZ = 5.0
SCAN_WARN_HZ = 2.0
IMU_PASS_HZ = 20.0
IMU_WARN_HZ = 10.0
IMU_BIAS_PASS_RPS = 0.05
IMU_BIAS_WARN_RPS = 0.15
IMU_STD_PASS_RPS = 0.03
RGB_PASS_FPS = 10.0
RGB_WARN_FPS = 3.0

# Jetson Nano 4 GB RAM & eMMC/SD thresholds.
MEM_PASS_MB = 1024.0
MEM_WARN_MB = 512.0
DISK_PASS_FREE_GB = 5.0
DISK_WARN_FREE_GB = 2.0
DISK_PASS_USED_PCT = 90.0
DISK_WARN_USED_PCT = 95.0

# Service ports (read-only TCP loopback probe).
SERVICE_PORTS = (
    (9090, "rosbridge_websocket"),
    (8080, "web_video_server"),
    (8889, "fpv_cockpit"),
)


def normalize_angle(angle):
    """Wrap an angle in radians into [-pi, pi)."""
    while angle >= math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _is_finite(val):
    """Python 2.7 and 3.x safe finiteness check."""
    return val is not None and not math.isnan(val) and not math.isinf(val)


def extract_front_min_distance(
    ranges,
    angle_min,
    angle_increment,
    range_min=DEFAULT_RANGE_MIN_M,
    half_angle_deg=FRONT_HALF_ANGLE_DEG,
):
    """Return nearest valid range in the vehicle FRONT (+-pi rad) sector.

    On Hiwonder ROSLander, URDF ``lidar_joint`` has ``rpy="0 0 pi"``, so
    sensor angles around ``+pi`` / ``-pi`` point straight ahead of the robot.
    """
    if not ranges:
        return None
    half = math.radians(half_angle_deg)
    min_valid = (
        float(range_min)
        if (range_min is not None and float(range_min) > 0.0)
        else DEFAULT_RANGE_MIN_M
    )
    min_valid = max(min_valid, DEFAULT_RANGE_MIN_M)
    angle = float(angle_min)
    inc = float(angle_increment)
    best = None
    for raw in ranges:
        if abs(normalize_angle(angle)) >= math.pi - half:
            if _is_finite(raw):
                dist = float(raw)
                if dist > min_valid and (best is None or dist < best):
                    best = dist
        angle += inc
    return best


def compute_stats(values):
    """Return (mean, std) for a list of floats without NumPy."""
    n = len(values)
    if n == 0:
        return (None, None)
    mean = sum(values) / float(n)
    if n == 1:
        return (mean, 0.0)
    var = sum((v - mean) ** 2 for v in values) / float(n)
    return (mean, math.sqrt(max(0.0, var)))


def estimate_rate_hz(count, duration_sec):
    """Estimate message rate in Hz safely."""
    if count <= 0 or duration_sec <= 0.0:
        return 0.0
    return float(count) / float(duration_sec)


def read_meminfo(path="/proc/meminfo"):
    """Parse MemTotal and MemAvailable (in MB) from /proc/meminfo."""
    info = {}
    if not os.path.isfile(path):
        return (None, None)
    with open(path, "r") as fh:
        for line in fh:
            parts = line.split()
            if len(parts) >= 2 and parts[0].endswith(":"):
                key = parts[0][:-1]
                try:
                    info[key] = float(parts[1]) / 1024.0  # kB -> MB
                except ValueError:
                    continue
    total_mb = info.get("MemTotal")
    avail_mb = info.get("MemAvailable")
    if avail_mb is None and "MemFree" in info:
        avail_mb = info.get("MemFree", 0.0) + info.get("Buffers", 0.0) + info.get("Cached", 0.0)
    return (total_mb, avail_mb)


def read_disk_usage(mount_path="/"):
    """Return (total_gb, free_gb, used_pct) for a POSIX mount path."""
    if not hasattr(os, "statvfs"):
        return (None, None, None)
    st = os.statvfs(mount_path)
    total_bytes = float(st.f_blocks) * float(st.f_frsize)
    avail_bytes = float(st.f_bavail) * float(st.f_frsize)
    if total_bytes <= 0.0:
        return (None, None, None)
    used_bytes = max(0.0, total_bytes - float(st.f_bfree) * float(st.f_frsize))
    gb = 1024.0 ** 3
    return (total_bytes / gb, avail_bytes / gb, (used_bytes / total_bytes) * 100.0)


def check_tcp_port(port, host="127.0.0.1", timeout=0.35):
    """Read-only TCP connect probe to check whether a local service listens."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    try:
        sock.connect((host, int(port)))
        return True
    except (OSError, socket.error):
        return False
    finally:
        try:
            sock.close()
        except Exception:
            pass


def make_result(name, status, summary, detail=""):
    """Build a uniform check result dict."""
    return {
        "name": name,
        "status": status,  # "PASS", "WARN", or "FAIL"
        "summary": summary,
        "detail": detail,
    }


def evaluate_battery(raw_mv):
    """Evaluate 3S Li-ion battery reading in millivolts."""
    if raw_mv is None:
        return make_result(
            "Battery (3S)",
            "FAIL",
            "no data",
            "topic %s silent; verify bringup / ros_robot_controller" % BATTERY_TOPIC,
        )
    volts = float(raw_mv) / 1000.0
    pct = (volts - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V) * 100.0
    pct = max(0.0, min(100.0, pct))
    summary = "%.3f V (%d mV, ~%.0f%%)" % (volts, int(raw_mv), pct)
    if volts >= BATTERY_NORMAL_V:
        return make_result("Battery (3S)", "PASS", summary, ">= %.1f V healthy" % BATTERY_NORMAL_V)
    if volts >= BATTERY_WARN_V:
        return make_result(
            "Battery (3S)",
            "WARN",
            summary,
            "%.1f~%.1f V low; plan to recharge soon" % (BATTERY_WARN_V, BATTERY_NORMAL_V),
        )
    return make_result(
        "Battery (3S)",
        "FAIL",
        summary,
        "< %.1f V critical low; shut down and charge immediately" % BATTERY_WARN_V,
    )


def evaluate_scan(count, duration_sec, front_min_m, range_min_m=None):
    """Evaluate RPLIDAR S2L /scan rate and +-pi front-sector clearance."""
    hz = estimate_rate_hz(count, duration_sec)
    if count <= 0:
        return make_result(
            "RPLIDAR S2L /scan",
            "FAIL",
            "0.0 Hz (no frames)",
            "topic %s silent; check USB/power and bringup" % SCAN_TOPIC,
        )
    front_txt = "clear/no echo" if front_min_m is None else "%.2f m" % front_min_m
    rmin_txt = "n/a" if range_min_m is None else "%.2f m" % range_min_m
    summary = "%.1f Hz | front(+-pi)=%s | range_min=%s" % (hz, front_txt, rmin_txt)
    if hz < SCAN_WARN_HZ:
        return make_result("RPLIDAR S2L /scan", "FAIL", summary, "rate < %.1f Hz" % SCAN_WARN_HZ)
    if hz < SCAN_PASS_HZ:
        return make_result("RPLIDAR S2L /scan", "WARN", summary, "low rate (< %.1f Hz)" % SCAN_PASS_HZ)
    if front_min_m is not None and front_min_m < FRONT_WARN_DIST_M:
        return make_result(
            "RPLIDAR S2L /scan",
            "WARN",
            summary,
            "obstacle closer than %.2f m directly ahead" % FRONT_WARN_DIST_M,
        )
    if front_min_m is None:
        return make_result(
            "RPLIDAR S2L /scan",
            "WARN",
            summary,
            "no valid echo in +-%.0f deg front sector" % FRONT_HALF_ANGLE_DEG,
        )
    return make_result("RPLIDAR S2L /scan", "PASS", summary, "front sector mapped to +-pi rad")


def evaluate_imu(count, duration_sec, gyro_x, gyro_y, gyro_z, orient_valid_count=0):
    """Evaluate /imu publish rate, static gyro zero-bias, and quaternion status."""
    hz = estimate_rate_hz(count, duration_sec)
    if count <= 0:
        return make_result(
            "IMU /imu",
            "FAIL",
            "0.0 Hz (no frames)",
            "topic %s silent; check chassis controller" % IMU_TOPIC,
        )
    mx, sx = compute_stats(gyro_x)
    my, sy = compute_stats(gyro_y)
    mz, sz = compute_stats(gyro_z)
    max_abs_bias = max(abs(mx or 0.0), abs(my or 0.0), abs(mz or 0.0))
    max_std = max(sx or 0.0, sy or 0.0, sz or 0.0)
    quat_note = (
        "quat=OK"
        if orient_valid_count > 0
        else "quat=zero(gyro fallback expected on raw /imu)"
    )
    summary = "%.1f Hz | bias_z=%+.4f rad/s | std_z=%.4f | %s" % (
        hz,
        mz or 0.0,
        sz or 0.0,
        quat_note,
    )
    if hz < IMU_WARN_HZ:
        return make_result("IMU /imu", "FAIL", summary, "rate < %.1f Hz" % IMU_WARN_HZ)
    if max_abs_bias >= IMU_BIAS_WARN_RPS:
        return make_result(
            "IMU /imu",
            "FAIL",
            summary,
            "excessive gyro bias/motion (>= %.2f rad/s); keep robot still" % IMU_BIAS_WARN_RPS,
        )
    if hz < IMU_PASS_HZ or max_abs_bias >= IMU_BIAS_PASS_RPS or max_std >= IMU_STD_PASS_RPS:
        return make_result(
            "IMU /imu",
            "WARN",
            summary,
            "check robot stillness or IMU noise (bias_max=%.4f, std_max=%.4f)" % (max_abs_bias, max_std),
        )
    return make_result("IMU /imu", "PASS", summary, "rate & static bias nominal")


def evaluate_rgb(count, duration_sec, width=None, height=None, encoding=""):
    """Evaluate Orbbec RGB frame rate and resolution metadata."""
    fps = estimate_rate_hz(count, duration_sec)
    if count <= 0:
        return make_result(
            "Orbbec RGB",
            "FAIL",
            "0.0 fps (no frames)",
            "topic %s silent; check gemini_camera" % RGB_TOPIC,
        )
    res_txt = "%dx%d %s" % (width, height, encoding) if (width and height) else "unknown"
    summary = "%.1f fps | %s" % (fps, res_txt.strip())
    if fps < RGB_WARN_FPS:
        return make_result("Orbbec RGB", "FAIL", summary, "fps < %.1f" % RGB_WARN_FPS)
    if fps < RGB_PASS_FPS:
        return make_result("Orbbec RGB", "WARN", summary, "reduced fps (< %.1f)" % RGB_PASS_FPS)
    return make_result("Orbbec RGB", "PASS", summary, "streaming metadata only (zero-copy)")


def evaluate_memory(total_mb, avail_mb):
    """Evaluate Jetson RAM headroom against OOM risk."""
    if total_mb is None or avail_mb is None:
        return make_result("Jetson RAM", "WARN", "unavailable", "could not read /proc/meminfo")
    used_pct = max(0.0, (1.0 - avail_mb / max(1.0, total_mb)) * 100.0)
    summary = "avail %.0f / %.0f MB (used %.0f%%)" % (avail_mb, total_mb, used_pct)
    if avail_mb < MEM_WARN_MB:
        return make_result(
            "Jetson RAM",
            "FAIL",
            summary,
            "< %.0f MB free; high OOM risk on 4 GB Jetson Nano" % MEM_WARN_MB,
        )
    if avail_mb < MEM_PASS_MB:
        return make_result(
            "Jetson RAM",
            "WARN",
            summary,
            "close heavy TensorRT/browser apps before launching vision nodes",
        )
    return make_result("Jetson RAM", "PASS", summary, "headroom OK")


def evaluate_disk(total_gb, free_gb, used_pct):
    """Evaluate root partition disk space."""
    if total_gb is None or free_gb is None or used_pct is None:
        return make_result("Jetson Disk (/)", "WARN", "unavailable", "statvfs unsupported")
    summary = "free %.1f / %.1f GB (used %.0f%%)" % (free_gb, total_gb, used_pct)
    if free_gb < DISK_WARN_FREE_GB or used_pct >= DISK_WARN_USED_PCT:
        return make_result("Jetson Disk (/)", "FAIL", summary, "critically low disk space")
    if free_gb < DISK_PASS_FREE_GB or used_pct >= DISK_PASS_USED_PCT:
        return make_result("Jetson Disk (/)", "WARN", summary, "consider pruning old ROS logs/bags")
    return make_result("Jetson Disk (/)", "PASS", summary, "disk headroom OK")


def evaluate_ports(port_states):
    """Evaluate optional local web/bridge service ports (informational)."""
    up = [name for _port, name, ok in port_states if ok]
    down = ["%s:%d" % (name, port) for port, name, ok in port_states if not ok]
    summary = "%d/%d listening" % (len(up), len(port_states))
    if not down:
        return make_result("Web/ROS Ports", "PASS", summary, ", ".join("%d" % p for p, _, _ in port_states))
    return make_result("Web/ROS Ports", "WARN", summary, "down: " + ", ".join(down))


class ReadOnlyCollector(object):
    """Thread-safe read-only collector for ROS sensor topics."""

    def __init__(self):
        self.lock = threading.Lock()
        self.battery_mv = None
        self.scan_count = 0
        self.scan_front_samples = []
        self.scan_range_min = None
        self.imu_count = 0
        self.gyro_x = []
        self.gyro_y = []
        self.gyro_z = []
        self.imu_orient_valid = 0
        self.rgb_count = 0
        self.rgb_width = None
        self.rgb_height = None
        self.rgb_encoding = ""

    def battery_cb(self, msg):
        with self.lock:
            self.battery_mv = int(msg.data)

    def scan_cb(self, msg):
        front = extract_front_min_distance(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            range_min=msg.range_min,
        )
        with self.lock:
            self.scan_count += 1
            if msg.range_min and msg.range_min > 0.0:
                self.scan_range_min = float(msg.range_min)
            if front is not None:
                self.scan_front_samples.append(front)

    def imu_cb(self, msg):
        q = msg.orientation
        norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        av = msg.angular_velocity
        with self.lock:
            self.imu_count += 1
            self.gyro_x.append(float(av.x))
            self.gyro_y.append(float(av.y))
            self.gyro_z.append(float(av.z))
            if norm2 > 0.5:
                self.imu_orient_valid += 1

    def rgb_cb(self, msg):
        # Metadata only: never copies image bytes to protect 4 GB Jetson RAM.
        with self.lock:
            self.rgb_count += 1
            self.rgb_width = int(msg.width)
            self.rgb_height = int(msg.height)
            self.rgb_encoding = str(msg.encoding)

    def build_results(self, duration_sec):
        with self.lock:
            battery_mv = self.battery_mv
            scan_count = self.scan_count
            scan_range_min = self.scan_range_min
            front_samples = list(self.scan_front_samples)
            imu_count = self.imu_count
            gx = list(self.gyro_x)
            gy = list(self.gyro_y)
            gz = list(self.gyro_z)
            orient_valid = self.imu_orient_valid
            rgb_count = self.rgb_count
            rgb_w = self.rgb_width
            rgb_h = self.rgb_height
            rgb_enc = self.rgb_encoding

        front_min = min(front_samples) if front_samples else None
        total_mb, avail_mb = read_meminfo()
        total_gb, free_gb, used_pct = read_disk_usage("/")
        port_states = [
            (port, name, check_tcp_port(port)) for port, name in SERVICE_PORTS
        ]

        return [
            evaluate_battery(battery_mv),
            evaluate_scan(scan_count, duration_sec, front_min, scan_range_min),
            evaluate_imu(imu_count, duration_sec, gx, gy, gz, orient_valid),
            evaluate_rgb(rgb_count, duration_sec, rgb_w, rgb_h, rgb_enc),
            evaluate_memory(total_mb, avail_mb),
            evaluate_disk(total_gb, free_gb, used_pct),
            evaluate_ports(port_states),
        ]


def format_report(results, duration_sec, use_color=False):
    """Render a crisp PASS / WARN / FAIL table for terminal display."""
    colors = {
        "PASS": "\033[92m",
        "WARN": "\033[93m",
        "FAIL": "\033[91m",
    }
    reset = "\033[0m" if use_color else ""
    lines = []
    lines.append("=" * 78)
    lines.append("  ROSLander 一键硬件自检（纯只读模式，不发送任何控制指令）")
    lines.append("  采样窗口: %.1f s | 激光前向: +-pi rad (range_min=%.2f m)" % (duration_sec, DEFAULT_RANGE_MIN_M))
    lines.append("=" * 78)
    counts = {"PASS": 0, "WARN": 0, "FAIL": 0}
    for item in results:
        status = item["status"]
        counts[status] = counts.get(status, 0) + 1
        tag = "[%s]" % status
        if use_color and status in colors:
            tag = "%s%s%s" % (colors[status], tag, reset)
        lines.append("%-8s %-18s %s" % (tag, item["name"], item["summary"]))
        if item["detail"]:
            lines.append("         -> %s" % item["detail"])
    lines.append("-" * 78)
    overall = "FAIL" if counts["FAIL"] > 0 else ("WARN" if counts["WARN"] > 0 else "PASS")
    lines.append(
        "  汇总: %s  (PASS=%d, WARN=%d, FAIL=%d)"
        % (overall, counts["PASS"], counts["WARN"], counts["FAIL"])
    )
    lines.append("=" * 78)
    return "\n".join(lines), counts["FAIL"]


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Read-only hardware self-check for Hiwonder ROSLander."
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=4.0,
        help="Sampling window in seconds (1.0 ~ 15.0, default: 4.0)",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Output JSON report instead of formatted text table.",
    )
    parser.add_argument(
        "--no-color",
        action="store_true",
        help="Disable ANSI colors in terminal output.",
    )
    parser.add_argument(
        "--wait-key",
        action="store_true",
        help="Wait for Enter before exiting (useful for desktop double-click).",
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    duration = max(1.0, min(15.0, float(args.duration)))

    # Import ROS lazily so pure-logic unit tests run offline without rospy.
    import rospy
    from sensor_msgs.msg import Image, Imu, LaserScan
    from std_msgs.msg import UInt16

    rospy.init_node("hardware_self_check", anonymous=True, disable_signals=True)
    collector = ReadOnlyCollector()

    # Pure read-only subscribers ONLY (zero publishers, zero service proxies).
    subs = [
        rospy.Subscriber(BATTERY_TOPIC, UInt16, collector.battery_cb, queue_size=5),
        rospy.Subscriber(SCAN_TOPIC, LaserScan, collector.scan_cb, queue_size=10),
        rospy.Subscriber(IMU_TOPIC, Imu, collector.imu_cb, queue_size=50),
        rospy.Subscriber(RGB_TOPIC, Image, collector.rgb_cb, queue_size=2, buff_size=2 ** 21),
    ]

    t_start = time.time()
    try:
        while (time.time() - t_start) < duration and not rospy.is_shutdown():
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for sub in subs:
            try:
                sub.unregister()
            except Exception:
                pass

    elapsed = max(0.05, time.time() - t_start)
    results = collector.build_results(elapsed)

    if args.json:
        fail_count = sum(1 for item in results if item["status"] == "FAIL")
        payload = {
            "mode": "read_only",
            "duration_sec": round(elapsed, 3),
            "overall": "FAIL" if fail_count > 0 else "OK",
            "checks": results,
        }
        print(json.dumps(payload, indent=2, ensure_ascii=False))
    else:
        use_color = (not args.no_color) and sys.stdout.isatty()
        report, fail_count = format_report(results, elapsed, use_color=use_color)
        print(report)

    if args.wait_key and sys.stdin.isatty():
        try:
            sys.stdout.write("按回车键退出...\n")
            sys.stdout.flush()
            sys.stdin.readline()
        except Exception:
            pass

    return 1 if fail_count > 0 else 0


if __name__ == "__main__":
    sys.exit(main())
