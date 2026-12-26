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


def test_build_servo_msg_clamps_extreme_duration_and_pulse():
    ns = _load_pixar_helpers()
    msg_lo = ns["build_servo_msg"](0.001, [(1, -120)])
    assert msg_lo.duration == pytest.approx(0.02)
    assert msg_lo.state[0].position == [1, 0]

    msg_hi = ns["build_servo_msg"](20.0, [(1, 1500)])
    assert msg_hi.duration == pytest.approx(5.0)
    assert msg_hi.state[0].position == [1, 1000]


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
    src = read_text("scripts", "pixar_arm_tracker_node.py")
    assert "(6," not in src
    assert "pan_id = 6" not in src
    assert "tilt_id = 6" not in src
    assert "/ros_robot_controller/bus_servo/set_state" in src
