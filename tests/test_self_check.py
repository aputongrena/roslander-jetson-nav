# -*- coding: utf-8 -*-
"""Offline tests for the read-only hardware_self_check.py utility."""
import ast
import importlib.util
import math

from _loader import read_text, repo_path


def _load_self_check_module():
    path = repo_path("scripts", "hardware_self_check.py")
    spec = importlib.util.spec_from_file_location("hardware_self_check", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_self_check_ast_is_strictly_read_only():
    """Security invariant: zero ROS publishers, zero service proxies, zero cmd topics."""
    src = read_text("scripts", "hardware_self_check.py")
    tree = ast.parse(src)
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            assert node.attr not in ("Publisher", "ServiceProxy"), "forbidden attr: %s" % node.attr
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            for forbidden in ("/cmd_vel", "/bus_servo/set_state", "multi_id_pos_dur"):
                assert forbidden not in node.value, "forbidden topic literal: %s" % node.value


def test_front_min_extraction_uses_plus_minus_pi():
    mod = _load_self_check_module()
    n = 360
    ranges = [3.0] * n
    # Rear 0 deg obstacle (0.18 m) must be ignored.
    ranges[180] = 0.18
    # Front near -pi (0.55 m) and +pi noise (0.10 m < range_min=0.15 m).
    ranges[0] = 0.10
    ranges[2] = 0.55
    ranges[359] = 0.62
    d = mod.extract_front_min_distance(
        ranges, angle_min=-math.pi, angle_increment=2.0 * math.pi / n, range_min=0.15
    )
    assert abs(d - 0.55) < 1e-6


def test_battery_evaluator_thresholds():
    mod = _load_self_check_module()
    assert mod.evaluate_battery(12000)["status"] == "PASS"
    assert mod.evaluate_battery(11100)["status"] == "WARN"
    assert mod.evaluate_battery(10400)["status"] == "FAIL"
    assert mod.evaluate_battery(None)["status"] == "FAIL"


def test_scan_evaluator_thresholds():
    mod = _load_self_check_module()
    assert mod.evaluate_scan(40, 4.0, 0.80, 0.15)["status"] == "PASS"
    assert mod.evaluate_scan(40, 4.0, 0.25, 0.15)["status"] == "WARN"
    assert mod.evaluate_scan(40, 4.0, None, 0.15)["status"] == "WARN"
    assert mod.evaluate_scan(12, 4.0, 1.00, 0.15)["status"] == "WARN"
    assert mod.evaluate_scan(0, 4.0, None, 0.15)["status"] == "FAIL"


def test_imu_evaluator_thresholds_and_zero_quat_note():
    mod = _load_self_check_module()
    ok = mod.evaluate_imu(200, 4.0, [0.001] * 200, [-0.002] * 200, [0.003] * 200, orient_valid_count=0)
    assert ok["status"] == "PASS"
    assert "gyro fallback" in ok["summary"]

    noisy = mod.evaluate_imu(200, 4.0, [0.0] * 200, [0.0] * 200, [0.08] * 200, orient_valid_count=200)
    assert noisy["status"] == "WARN"

    bad = mod.evaluate_imu(20, 4.0, [0.25] * 20, [0.0] * 20, [0.0] * 20, orient_valid_count=0)
    assert bad["status"] == "FAIL"


def test_rgb_memory_disk_and_report_formatting():
    mod = _load_self_check_module()
    assert mod.evaluate_rgb(60, 4.0, 640, 480, "rgb8")["status"] == "PASS"
    assert mod.evaluate_rgb(20, 4.0, 640, 480, "rgb8")["status"] == "WARN"
    assert mod.evaluate_rgb(0, 4.0)["status"] == "FAIL"

    assert mod.evaluate_memory(4000, 1600)["status"] == "PASS"
    assert mod.evaluate_memory(4000, 800)["status"] == "WARN"
    assert mod.evaluate_memory(4000, 300)["status"] == "FAIL"

    assert mod.evaluate_disk(59.0, 9.2, 84.0)["status"] == "PASS"
    assert mod.evaluate_disk(59.0, 3.5, 92.0)["status"] == "WARN"
    assert mod.evaluate_disk(59.0, 1.0, 98.0)["status"] == "FAIL"

    text, fails = mod.format_report(
        [mod.evaluate_battery(12100), mod.evaluate_memory(4000, 1600)],
        4.0,
        use_color=False,
    )
    assert fails == 0
    assert "PASS" in text
