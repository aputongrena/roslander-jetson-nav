# -*- coding: utf-8 -*-
"""Offline unit tests for Pixar Arm Greet-at-Person state machine and cockpit anti-conflict."""
import pytest

from _loader import load_symbols, read_text


class _FakeBusServoState(object):
    def __init__(self):
        self.present_id = None
        self.position = None


class _FakeSetBusServoState(object):
    def __init__(self):
        self.duration = None
        self.state = []


def _load_greet_symbols():
    ns = {
        "STATE_TRACKING": "TRACKING",
        "STATE_GREETING": "GREETING",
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
        ("clamp", "build_servo_msg", "build_greet_sequence", "GreetStateMachine"),
        ns,
    )
    return ns


def test_auto_greet_after_1500ms_lock_and_10s_cooldown():
    ns = _load_greet_symbols()
    sm = ns["GreetStateMachine"](auto_greet=True, lock_sec=1.5, cooldown_sec=10.0)

    # Not centered -> never triggers.
    assert sm.should_trigger(1.0, centered=False) is False
    assert sm.should_trigger(3.0, centered=False) is False

    # Centered for < 1.5s -> does not trigger.
    assert sm.should_trigger(10.0, centered=True) is False
    assert sm.should_trigger(11.4, centered=True) is False

    # Reached 1.5s stable lock -> trigger!
    assert sm.should_trigger(11.5, centered=True) is True
    seq = ns["build_greet_sequence"](630.0, 460.0)
    sm.start_greet(11.5, seq)
    assert sm.state == "GREETING"

    # Walk through all frames until GREETING completes (~2.6s).
    sent = 0
    finished = False
    t = 11.5
    while t <= 15.0 and not finished:
        frame, fin = sm.step_greet(t)
        if frame is not None:
            sent += 1
        if fin:
            finished = True
            finish_t = t
        t += 0.05
    assert finished is True
    assert sent == len(seq)
    assert sm.state == "TRACKING"

    # Within 10s cooldown -> must NOT auto-trigger even if centered >= 1.5s.
    assert sm.should_trigger(finish_t + 8.0, centered=True) is False
    assert sm.should_trigger(finish_t + 9.9, centered=True) is False

    # After 10s cooldown AND >= 1.5s centered -> allowed again.
    assert sm.should_trigger(finish_t + 10.0, centered=True) is True


def test_manual_greet_overrides_auto_flag_and_ignores_reentry():
    ns = _load_greet_symbols()
    sm = ns["GreetStateMachine"](auto_greet=False, lock_sec=1.5, cooldown_sec=10.0)

    # auto_greet=False never triggers automatically.
    assert sm.should_trigger(0.0, centered=True) is False
    assert sm.should_trigger(5.0, centered=True) is False

    # Manual /pixar_arm/greet trigger works immediately.
    assert sm.request_manual_greet() is True
    assert sm.should_trigger(5.1, centered=False) is True

    seq = ns["build_greet_sequence"](380.0, 420.0)
    sm.start_greet(5.1, seq)
    assert sm.state == "GREETING"

    # Re-entrant manual trigger while GREETING must be ignored.
    assert sm.request_manual_greet() is False
    assert sm.should_trigger(5.5, centered=True) is False


def test_build_greet_sequence_three_stage_and_hard_limits():
    ns = _load_greet_symbols()
    build_seq = ns["build_greet_sequence"]
    build_msg = ns["build_servo_msg"]
    limits = ns["SERVO_HARD_LIMITS"]

    # Case 1: Person on the left (pan=680, tilt=450).
    seq = build_seq(680.0, 450.0)
    assert len(seq) == 6
    total_dur = sum(d for d, _ in seq)
    assert total_dur == pytest.approx(2.60, abs=0.05)

    frames = []
    for dur, pairs in seq:
        msg = build_msg(dur, pairs)
        kv = {s.present_id[1]: s.position[1] for s in msg.state}
        assert 6 not in kv
        for sid, val in kv.items():
            lo, hi = limits[sid]
            assert lo <= val <= hi
        frames.append((dur, kv))

    # Stage 1: Raise arm (~0.60s) aimed at current pan.
    d1, f1 = frames[0]
    assert d1 == pytest.approx(0.60)
    assert f1 == {1: 680, 2: 610, 3: 220, 4: 420, 5: 500, 10: 280}

    # Stage 2: High wave (2 round trips = 4 x 0.35s) around pan=680 (+/-75).
    wave_frames = frames[1:5]
    assert all(d == pytest.approx(0.35) for d, _ in wave_frames)
    assert [kv[1] for _, kv in wave_frames] == [605, 755, 605, 755]
    assert [kv[5] for _, kv in wave_frames] == [360, 640, 360, 640]
    assert [kv[10] for _, kv in wave_frames] == [260, 460, 260, 460]
    assert all(kv[2] == 610 and kv[3] == 220 and kv[4] == 420 for _, kv in wave_frames)

    # Stage 3: Return smoothly to tracking pose (~0.60s).
    d6, f6 = frames[5]
    assert d6 == pytest.approx(0.60)
    assert f6 == {1: 680, 2: 765, 3: 15, 4: 450, 5: 500, 10: 280}

    # Case 2: Boundary pan/tilt near limits must clamp strictly inside hard limits.
    seq_hi = build_seq(760.0, 595.0)
    wave_hi = [{s.present_id[1]: s.position[1] for s in build_msg(d, p).state} for d, p in seq_hi]
    assert wave_hi[0][1] == 760
    assert [kv[1] for kv in wave_hi[1:5]] == [685, 780, 685, 780]
    assert wave_hi[5][4] == 590

    seq_lo = build_seq(240.0, 210.0)
    wave_lo = [{s.present_id[1]: s.position[1] for s in build_msg(d, p).state} for d, p in seq_lo]
    assert wave_lo[0][1] == 240
    assert [kv[1] for kv in wave_lo[1:5]] == [220, 315, 220, 315]
    assert wave_lo[5][4] == 220


def test_debug_image_and_topic_contract_in_source():
    src = read_text("scripts", "pixar_arm_tracker_node.py")
    assert '"/pixar_arm/greet"' in src
    assert "from std_msgs.msg import Empty" in src
    assert '"auto_greet"' not in src or "~auto_greet" in src
    assert "GREETING!" in src
    assert "TRACKING" in src


def test_cockpit_routes_wave_to_greet_and_locks_manual_when_pixar_running():
    html = read_text("web", "fpv_cockpit.html")
    assert 'var TOPIC_PIXAR_GREET = "/pixar_arm/greet";' in html
    assert '"std_msgs/Empty"' in html
    assert "syncArmControlOwnership" in html
    assert 'id="armLockNote"' in html
    assert "if (pixarRunning)" in html
    assert "wsSend({ op: \"publish\", topic: TOPIC_PIXAR_GREET, msg: {} });" in html
