# -*- coding: utf-8 -*-
"""Offline tests for +-pi inverted RPLIDAR S2L geometry and IMU PD heading hold."""
import math
import types

import pytest

from _loader import load_symbols


class _FakeTwist(object):
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


class _FakeLog(object):
    def __getattr__(self, _name):
        def _noop(*_a, **_kw):
            return None
        return _noop


class _FakeScan(object):
    def __init__(self, ranges, angle_min=-math.pi, angle_increment=None, range_min=0.15):
        self.ranges = list(ranges)
        self.angle_min = angle_min
        if angle_increment is None:
            self.angle_increment = (2.0 * math.pi) / max(1, len(ranges))
        else:
            self.angle_increment = angle_increment
        self.range_min = range_min


def _load_heading_ns():
    ns = {
        "math": math,
        "Twist": _FakeTwist,
        "rospy": _FakeLog(),
    }
    load_symbols(
        ("scripts", "heading_hold_node.py"),
        ("normalize_angle", "yaw_from_quaternion", "HeadingHoldNode"),
        ns,
    )
    return ns


def _make_heading_node(ns, **overrides):
    cls = ns["HeadingHoldNode"]
    node = object.__new__(cls)
    defaults = {
        "kp": 1.2,
        "kd": 0.15,
        "max_wz_corr": 0.4,
        "move_threshold": 0.02,
        "turn_release_threshold": 0.01,
        "cmd_timeout": 0.5,
        "enable_obstacle_stop": False,
        "stop_distance": 0.38,
        "resume_distance": 0.48,
        "front_angle_deg": 30.0,
        "scan_timeout": 0.5,
        "watchdog_zero_rounds": 3,
        "yaw": 0.0,
        "yaw_rate": 0.0,
        "locked": False,
        "lock_yaw": 0.0,
        "last_cmd_time": None,
        "zero_timeout_sent": False,
        "front_distance": None,
        "last_scan_time": 1.0,
        "obstacle_stopped": False,
        "no_scan_warned": False,
        "published": [],
    }
    defaults.update(overrides)
    for k, v in defaults.items():
        setattr(node, k, v)
    node.pub = types.SimpleNamespace(publish=lambda msg: node.published.append(msg))
    ns["rospy"].Time = types.SimpleNamespace(now=lambda: _FakeTime(1.0))
    return node


class _FakeTime(object):
    def __init__(self, sec):
        self._sec = float(sec)

    def __sub__(self, other):
        other_sec = other._sec if isinstance(other, _FakeTime) else float(other)
        return _FakeDuration(self._sec - other_sec)


class _FakeDuration(object):
    def __init__(self, sec):
        self._sec = float(sec)

    def to_sec(self):
        return self._sec


def _build_scan_with_hits(hits, n_beams=360, default_val=3.0, range_min=0.15):
    """Build a 360-beam [-pi, pi) LaserScan placing obstacles at given angles (deg)."""
    ranges = [default_val] * n_beams
    for deg, dist in hits:
        ang = math.radians(deg)
        while ang >= math.pi:
            ang -= 2.0 * math.pi
        while ang < -math.pi:
            ang += 2.0 * math.pi
        idx = int(round((ang + math.pi) / (2.0 * math.pi) * n_beams)) % n_beams
        ranges[idx] = dist
    return _FakeScan(ranges, angle_min=-math.pi, angle_increment=2.0 * math.pi / n_beams, range_min=range_min)


def test_normalize_angle_bounds():
    ns = _load_heading_ns()
    norm = ns["normalize_angle"]
    assert norm(0.0) == pytest.approx(0.0)
    assert norm(math.pi) == pytest.approx(-math.pi)
    assert norm(-3.0 * math.pi) == pytest.approx(-math.pi)
    assert norm(2.5 * math.pi) == pytest.approx(0.5 * math.pi)
    assert -math.pi <= norm(1.23456) < math.pi


def test_yaw_from_quaternion_cardinal():
    ns = _load_heading_ns()
    yaw_fn = ns["yaw_from_quaternion"]
    for deg in (0.0, 45.0, 90.0, -90.0, 170.0, -170.0):
        rad = math.radians(deg)
        qz = math.sin(rad / 2.0)
        qw = math.cos(rad / 2.0)
        assert yaw_fn(0.0, 0.0, qz, qw) == pytest.approx(rad, abs=1e-6)


def test_heading_node_front_uses_plus_minus_pi_not_zero():
    """RPLIDAR S2L is mounted 180 deg rotated: +-pi is FRONT, 0 is REAR."""
    ns = _load_heading_ns()
    node = _make_heading_node(ns, front_angle_deg=20.0)

    # Rear obstacle at 0 deg (0.20 m) must be IGNORED by front sector.
    scan_rear_only = _build_scan_with_hits([(0.0, 0.20)], default_val=2.5)
    assert node._front_distance(scan_rear_only) == pytest.approx(2.5, abs=1e-3)

    # Front obstacles wrapping across +pi/-pi must be detected.
    hits = [(179.0, 0.30), (178.0, 0.31), (-179.0, 0.32), (-178.0, 0.33), (177.0, 0.34)]
    scan_front = _build_scan_with_hits(hits, default_val=3.0)
    assert node._front_distance(scan_front) == pytest.approx(0.32, abs=1e-3)


def test_heading_node_filters_range_min_noise():
    ns = _load_heading_ns()
    node = _make_heading_node(ns, front_angle_deg=15.0)
    hits = [(180.0, 0.06), (179.0, 0.14), (178.0, 0.15), (177.0, 0.90)]
    scan = _build_scan_with_hits(hits, default_val=1.2, range_min=0.15)
    # 0.06, 0.14, 0.15 are <= range_min (strictly > range_min required).
    assert node._front_distance(scan) == pytest.approx(1.2, abs=1e-3)


def test_yolo_tracker_front_uses_plus_minus_pi():
    ns = {"math": math}
    load_symbols(("scripts", "yolo_depth_tracker_node.py"), ("_norm_angle", "YoloDepthTracker"), ns)
    tracker = object.__new__(ns["YoloDepthTracker"])
    tracker.front_angle_deg = 25.0

    # Rear close obstacle at 0 deg ignored; front hit at -176 deg detected.
    scan = _build_scan_with_hits([(0.0, 0.18), (-176.0, 0.42)], default_val=2.0, range_min=0.15)
    assert tracker._front_distance(scan) == pytest.approx(0.42, abs=1e-3)


def test_heading_hold_pd_correction_and_clamp():
    ns = _load_heading_ns()
    node = _make_heading_node(ns, kp=1.5, kd=0.2, max_wz_corr=0.4, yaw=0.0, yaw_rate=0.0)

    cmd = _FakeTwist()
    cmd.linear.x = 0.20
    # First tick locks heading at 0.0 rad -> zero correction.
    node.cmd_callback(cmd)
    assert node.locked is True
    assert node.published[-1].angular.z == pytest.approx(0.0)

    # Robot drifts left (+0.10 rad) with +0.05 rad/s yaw rate -> negative corr to steer right.
    node.yaw = 0.10
    node.yaw_rate = 0.05
    node.cmd_callback(cmd)
    expected = 1.5 * (-0.10) - 0.2 * 0.05
    assert node.published[-1].angular.z == pytest.approx(expected, abs=1e-6)

    # Large drift saturates at +/- max_wz_corr.
    node.yaw = -1.2
    node.yaw_rate = 0.0
    node.cmd_callback(cmd)
    assert node.published[-1].angular.z == pytest.approx(0.4)


def test_heading_hold_releases_lock_on_manual_turn():
    ns = _load_heading_ns()
    node = _make_heading_node(ns, yaw=0.2)
    cmd = _FakeTwist()
    cmd.linear.x = 0.20
    node.cmd_callback(cmd)
    assert node.locked is True

    cmd_turn = _FakeTwist()
    cmd_turn.linear.x = 0.20
    cmd_turn.angular.z = 0.35
    node.cmd_callback(cmd_turn)
    assert node.locked is False
    assert node.published[-1].angular.z == pytest.approx(0.35)


def test_heading_hold_obstacle_stop_hysteresis():
    ns = _load_heading_ns()
    node = _make_heading_node(
        ns,
        enable_obstacle_stop=True,
        stop_distance=0.38,
        resume_distance=0.48,
        yaw=0.0,
    )
    fwd = _FakeTwist()
    fwd.linear.x = 0.22

    # Below 0.38 m -> emergency zero Twist.
    node.front_distance = 0.30
    node.cmd_callback(fwd)
    assert node.obstacle_stopped is True
    assert node.published[-1].linear.x == pytest.approx(0.0)

    # Inside hysteresis band (0.42 m) -> stay stopped!
    node.front_distance = 0.42
    node.cmd_callback(fwd)
    assert node.obstacle_stopped is True
    assert node.published[-1].linear.x == pytest.approx(0.0)

    # Above resume_distance (0.55 m) -> resume motion cleanly.
    node.front_distance = 0.55
    node.last_scan_time = _FakeTime(1.0)
    node.cmd_callback(fwd)
    assert node.obstacle_stopped is False
    assert node.published[-1].linear.x == pytest.approx(0.22)


def test_heading_hold_scan_timeout_and_empty_fail_safe():
    """P0-02: missing / stale / all-NaN front /scan must fail-safe (zero Twist)."""
    ns = _load_heading_ns()
    node = _make_heading_node(
        ns,
        enable_obstacle_stop=True,
        stop_distance=0.38,
        resume_distance=0.48,
        scan_timeout=0.5,
        last_scan_time=None,
        front_distance=1.5,
    )
    fwd = _FakeTwist()
    fwd.linear.x = 0.22

    # Never received /scan -> block.
    node.cmd_callback(fwd)
    assert node.obstacle_stopped is True
    assert node.published[-1].linear.x == pytest.approx(0.0)

    # Stale /scan (> 0.5s old) -> block even with cached clear range.
    node.last_scan_time = _FakeTime(0.2)
    ns["rospy"].Time = types.SimpleNamespace(now=lambda: _FakeTime(1.0))
    node.front_distance = 2.0
    node.cmd_callback(fwd)
    assert node.obstacle_stopped is True
    assert node.published[-1].linear.x == pytest.approx(0.0)

    # Fresh /scan but front sector invalid (None / all NaN) -> block.
    node.last_scan_time = _FakeTime(0.9)
    node.front_distance = None
    node.cmd_callback(fwd)
    assert node.obstacle_stopped is True
    assert node.published[-1].linear.x == pytest.approx(0.0)


def test_heading_hold_watchdog_sends_multiple_zero_frames():
    """P0-02: command silence watchdog emits multiple consecutive zero Twist frames."""
    ns = _load_heading_ns()
    node = _make_heading_node(
        ns,
        cmd_timeout=0.5,
        watchdog_zero_rounds=3,
        last_cmd_time=_FakeTime(1.0),
        locked=True,
        obstacle_stopped=True,
    )
    ns["rospy"].Time = types.SimpleNamespace(now=lambda: _FakeTime(2.0))
    node.watchdog_callback(None)
    assert len(node.published) == 3
    assert all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in node.published)
    assert node.zero_timeout_sent is True
    assert node.locked is False
    # Obstacle latch remains safe until valid clear /scan clears it.
    assert node.obstacle_stopped is True


def test_yolo_tracker_scan_fail_safe_and_lost_stops_immediately():
    """P0-03: stale/empty/close /scan blocks forward motion, and lost target zeroes speed."""
    import time as _time
    from _loader import read_text

    ns = {"math": math, "time": _time}
    load_symbols(("scripts", "yolo_depth_tracker_node.py"), ("_norm_angle", "YoloDepthTracker"), ns)
    tracker = object.__new__(ns["YoloDepthTracker"])
    tracker.scan_timeout = 0.5
    tracker.scan_block_distance = 0.35
    tracker.scan_block_reason = ""

    # Never received /scan -> blocked.
    tracker.last_scan_time = None
    tracker.front_distance = 2.0
    assert tracker._is_scan_blocking(now=10.0) is True
    assert tracker.scan_block_reason == "SCAN STALE"

    # Stale /scan -> blocked.
    tracker.last_scan_time = 9.0
    tracker.front_distance = 2.0
    assert tracker._is_scan_blocking(now=10.0) is True
    assert tracker.scan_block_reason == "SCAN STALE"

    # Fresh /scan with no valid front points -> blocked.
    tracker.last_scan_time = 9.8
    tracker.front_distance = None
    assert tracker._is_scan_blocking(now=10.0) is True
    assert tracker.scan_block_reason == "SCAN EMPTY"

    # Fresh /scan with obstacle < 0.35 m -> blocked.
    tracker.front_distance = 0.28
    assert tracker._is_scan_blocking(now=10.0) is True
    assert tracker.scan_block_reason == "OBSTACLE"

    # Fresh /scan with clear path -> allowed.
    tracker.front_distance = 1.20
    assert tracker._is_scan_blocking(now=10.0) is False

    # Verify target-loss branch no longer coasts on self.last_twist.
    src = read_text("scripts", "yolo_depth_tracker_node.py")
    assert "twist = self.last_twist" not in src
