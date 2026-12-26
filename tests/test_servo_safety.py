# -*- coding: utf-8 -*-
"""Offline tests for bus-servo protocol hygiene, ID 6 blocking, and hard limits."""
import glob
import os
import xml.etree.ElementTree as ET

import pytest

from _loader import load_symbols, read_text, repo_path


class _FakeBusServoState(object):
    def __init__(self):
        self.present_id = None
        self.position = None


class _FakeSetBusServoState(object):
    def __init__(self):
        self.duration = None
        self.state = []


def _load_pixar_helpers():
    ns = {
        "DEG_PER_PULSE": 0.24,
        "SERVO_HARD_LIMITS": {
            1: (220.0, 780.0),
            2: (600.0, 820.0),
            3: (0.0, 250.0),
            4: (220.0, 590.0),
            5: (300.0, 700.0),
            10: (200.0, 700.0),
        },
        "BLOCKED_SERVO_IDS": frozenset((6,)),
        "BusServoState": _FakeBusServoState,
        "SetBusServoState": _FakeSetBusServoState,
    }
    load_symbols(
        ("scripts", "pixar_arm_tracker_node.py"),
        ("clamp", "pulse_to_deg", "build_servo_msg"),
        ns,
    )
    return ns


def test_build_servo_msg_uses_float_duration():
    ns = _load_pixar_helpers()
    msg = ns["build_servo_msg"](0.09, [(1, 500), (4, 440)])
    assert isinstance(msg.duration, float)
    assert msg.duration == pytest.approx(0.09)
    assert len(msg.state) == 2
    assert msg.state[0].present_id == [1, 1]
    assert msg.state[0].position == [1, 500]
    assert msg.state[1].present_id == [1, 4]
    assert msg.state[1].position == [1, 440]


def test_build_servo_msg_clamps_extreme_duration_and_per_id_limits():
    """P0-04: build_servo_msg enforces exact per-ID hard limits."""
    ns = _load_pixar_helpers()
    msg_lo = ns["build_servo_msg"](
        0.001,
        [(1, 50), (2, 100), (3, -50), (4, 150), (5, 100), (10, 50)],
    )
    assert msg_lo.duration == pytest.approx(0.02)
    got_lo = {s.present_id[1]: s.position[1] for s in msg_lo.state}
    assert got_lo == {1: 220, 2: 600, 3: 0, 4: 220, 5: 300, 10: 200}

    msg_hi = ns["build_servo_msg"](
        20.0,
        [(1, 999), (2, 999), (3, 999), (4, 999), (5, 999), (10, 999)],
    )
    assert msg_hi.duration == pytest.approx(5.0)
    got_hi = {s.present_id[1]: s.position[1] for s in msg_hi.state}
    assert got_hi == {1: 780, 2: 820, 3: 250, 4: 590, 5: 700, 10: 700}


def test_build_servo_msg_drops_id_6_and_unknown_ids():
    """P0-04: unmapped servo ID 6 and any unknown ID must be dropped at the lowest layer."""
    ns = _load_pixar_helpers()
    msg = ns["build_servo_msg"](0.5, [(6, 500), (99, 500), (1, 500), (4, 440)])
    ids = [s.present_id[1] for s in msg.state]
    assert 6 not in ids
    assert 99 not in ids
    assert ids == [1, 4]

    msg_only_blocked = ns["build_servo_msg"](0.5, [(6, 500)])
    assert msg_only_blocked.state == []


def test_pulse_to_deg_center_zero():
    ns = _load_pixar_helpers()
    assert ns["pulse_to_deg"](500) == pytest.approx(0.0)
    assert ns["pulse_to_deg"](750) == pytest.approx(60.0)
    assert ns["pulse_to_deg"](250) == pytest.approx(-60.0)


def test_pixar_launch_hard_limits_and_safe_topic():
    tree = ET.parse(repo_path("launch", "pixar_arm_tracker.launch"))
    root = tree.getroot()
    args = {el.attrib["name"]: el.attrib["default"] for el in root.findall("arg")}
    assert args["servo_topic"] == "/ros_robot_controller/bus_servo/set_state"
    assert int(args["pan_min"]) >= 220
    assert int(args["pan_max"]) <= 780
    assert int(args["tilt_min"]) >= 220
    assert int(args["tilt_max"]) <= 590
    assert int(args["pan_neutral"]) == 500
    assert int(args["tilt_neutral"]) == 440
    assert 600 <= int(args["shoulder_neutral"]) <= 820
    assert 0 <= int(args["elbow_neutral"]) <= 250
    assert 300 <= int(args["roll_neutral"]) <= 700
    assert 200 <= int(args["gripper_neutral"]) <= 700


def test_no_script_publishes_to_forbidden_multi_id_pos_dur():
    """No executable code may reference the truncating multi_id_pos_dur topic."""
    pattern = repo_path("scripts", "*.py")
    for path in glob.glob(pattern):
        src = open(path, "r", encoding="utf-8").read()
        code_lines = [
            ln for ln in src.splitlines()
            if not ln.lstrip().startswith("#")
        ]
        assert "multi_id_pos_dur" not in "\n".join(code_lines), os.path.basename(path)


def test_pixar_tracker_never_targets_servo_id_6():
    import ast
    src = read_text("scripts", "pixar_arm_tracker_node.py")
    assert "frozenset((6,))" in src
    assert "pan_id = 6" not in src
    assert "tilt_id = 6" not in src
    assert "/ros_robot_controller/bus_servo/set_state" in src
    # Verify no (6, <pulse>) pair literal exists anywhere outside BLOCKED_SERVO_IDS.
    tree = ast.parse(src)
    for node in ast.walk(tree):
        if isinstance(node, ast.Tuple) and len(node.elts) == 2:
            first = node.elts[0]
            if isinstance(first, ast.Constant) and first.value == 6:
                raise AssertionError("forbidden servo pair literal targeting ID 6 at line %d" % node.lineno)
