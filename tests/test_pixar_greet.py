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


def test_auto_greet_after_1500ms_lock_and_15s_cooldown():
    ns = _load_greet_symbols()
    sm = ns["GreetStateMachine"](auto_greet=True, lock_sec=1.5, cooldown_sec=15.0)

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

    # Walk through all frames until GREETING completes (3.60s + 0.15s settle).
    sent = 0
    finished = False
    t = 11.5
    while t <= 16.5 and not finished:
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
    assert finish_t >= 11.5 + 3.60 + 0.15 - 1e-6

    # Within 15s cooldown -> must NOT auto-trigger even if centered >= 1.5s.
    assert sm.should_trigger(finish_t + 12.0, centered=True) is False
    assert sm.should_trigger(finish_t + 14.9, centered=True) is False

    # After 15s cooldown AND >= 1.5s centered -> allowed again.
    assert sm.should_trigger(finish_t + 15.0, centered=True) is True


def test_dynamic_greet_end_time_prevents_mid_return_truncation():
    """Delayed frames must still give the final return frame its full duration + 0.15s."""
    ns = _load_greet_symbols()
    sm = ns["GreetStateMachine"](auto_greet=True, lock_sec=1.5, cooldown_sec=15.0, settle_margin_sec=0.15)
    seq = ns["build_greet_sequence"](500.0, 440.0)
    sm.start_greet(0.0, seq)

    # Simulate 0.25s delay per step so the final frame launches later than ideal schedule.
    t = 0.0
    sent_times = []
    while len(sent_times) < len(seq):
        frame, fin = sm.step_greet(t)
        assert fin is False
        if frame is not None:
            sent_times.append((t, frame[0]))
            t += frame[0] + 0.25
        else:
            t += 0.05

    last_start, last_dur = sent_times[-1]
    # Immediately after launch, at +0.50s, and at +dur+0.10s, must still be in GREETING.
    assert sm.step_greet(last_start + 0.50) == (None, False)
    assert sm.step_greet(last_start + last_dur + 0.10) == (None, False)
    assert sm.state == "GREETING"

    # Only after last_start + last_dur + 0.15s may it finish and restore TRACKING.
    frame, fin = sm.step_greet(last_start + last_dur + 0.16)
    assert frame is None and fin is True
    assert sm.state == "TRACKING"


def test_manual_greet_overrides_auto_flag_and_ignores_reentry():
    ns = _load_greet_symbols()
    sm = ns["GreetStateMachine"](auto_greet=False, lock_sec=1.5, cooldown_sec=15.0)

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


def test_build_greet_sequence_matches_cockpit_preset_and_hard_limits():
    ns = _load_greet_symbols()
    build_seq = ns["build_greet_sequence"]
    build_msg = ns["build_servo_msg"]
    limits = ns["SERVO_HARD_LIMITS"]

    # Case 1: Person centered at pan=500, tilt=440 -> raised forward pose ID2=600, ID3=240,
    # ID1 wave +-130 / +-110, final frame smoothly returns to move_to_neutral() (ID2=750, ID3=15).
    seq_c = build_seq(500.0, 440.0)
    assert len(seq_c) == 6
    assert sum(d for d, _ in seq_c) == pytest.approx(3.60, abs=0.05)

    frames_c = []
    for dur, pairs in seq_c:
        msg = build_msg(dur, pairs)
        kv = {s.present_id[1]: s.position[1] for s in msg.state}
        assert 6 not in kv
        for sid, val in kv.items():
            lo, hi = limits[sid]
            assert lo <= val <= hi
        frames_c.append((dur, kv))

    assert frames_c[0][0] == pytest.approx(0.90)
    assert frames_c[0][1] == {1: 500, 2: 600, 3: 240, 4: 490, 5: 500, 10: 260}
    assert all(kv[2] == 600 and kv[3] == 240 for _, kv in frames_c[:5])
    assert [kv[1] for _, kv in frames_c[1:5]] == [630, 370, 610, 390]
    assert [kv[4] for _, kv in frames_c[1:5]] == [520, 470, 520, 470]
    assert [kv[10] for _, kv in frames_c[1:5]] == [420, 260, 420, 260]
    assert frames_c[5][0] == pytest.approx(0.90)
    assert frames_c[5][1] == {1: 500, 2: 750, 3: 15, 4: 440, 5: 500, 10: 500}

    # Case 2: Person on the left (pan=680, tilt=460) -> offset +-130 clamped to [220, 780].
    seq_l = build_seq(680.0, 460.0)
    f_l = [{s.present_id[1]: s.position[1] for s in build_msg(d, p).state} for d, p in seq_l]
    assert f_l[0][1] == 680
    assert all(kv[2] == 600 and kv[3] == 240 and 6 not in kv for kv in f_l[:5])
    assert [kv[1] for kv in f_l[1:5]] == [780, 550, 780, 570]
    assert f_l[5] == {1: 680, 2: 750, 3: 15, 4: 460, 5: 500, 10: 500}

    # Case 3: Person on the right (pan=260, tilt=210) -> clamps ID1>=220 and ID4>=220.
    seq_r = build_seq(260.0, 210.0)
    f_r = [{s.present_id[1]: s.position[1] for s in build_msg(d, p).state} for d, p in seq_r]
    assert f_r[0][1] == 260
    assert all(kv[2] == 600 and kv[3] == 240 and 6 not in kv for kv in f_r[:5])
    assert [kv[1] for kv in f_r[1:5]] == [390, 220, 370, 220]
    assert f_r[5][4] == 220

    # Case 4: Extreme neutral inputs & ID 6 injection check on build_servo_msg.
    seq_ext = build_seq(999.0, 999.0)
    f_ext = [{s.present_id[1]: s.position[1] for s in build_msg(d, p).state} for d, p in seq_ext]
    assert all(limits[1][0] <= kv[1] <= limits[1][1] and 6 not in kv for kv in f_ext)
    blocked_msg = build_msg(0.5, [(6, 500), (2, 600), (3, 240)])
    assert [s.present_id[1] for s in blocked_msg.state] == [2, 3]


def test_run_loop_skips_yolo_inference_during_greeting_and_defaults():
    import ast
    src = read_text("scripts", "pixar_arm_tracker_node.py")
    assert '"/pixar_arm/greet"' in src
    assert "from std_msgs.msg import Empty" in src
    assert "~auto_greet" in src
    assert '"~greet_cooldown_sec", 15.0' in src
    assert "GREETING!" in src
    assert "TRACKING" in src

    # Verify AST structure: detector.infer() must only sit inside the `else:` branch of `if in_greet:`.
    tree = ast.parse(src)
    run_fn = None
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "run":
            run_fn = node
            break
    assert run_fn is not None
    found_guard = False
    for node in ast.walk(run_fn):
        if (
            isinstance(node, ast.If)
            and isinstance(node.test, ast.Name)
            and node.test.id == "in_greet"
            and node.orelse
        ):
            in_if = ast.dump(ast.Module(body=node.body, type_ignores=[]))
            in_else = ast.dump(ast.Module(body=node.orelse, type_ignores=[]))
            if "infer" in in_else:
                assert "infer" not in in_if
                found_guard = True
    assert found_guard is True


def test_server_pixar_stop_grace_is_4500ms():
    src = read_text("scripts", "fpv_cockpit_server.py")
    assert '"stop_grace_sec": 4.5' in src


def test_cockpit_routes_wave_to_greet_and_locks_manual_when_pixar_running():
    html = read_text("web", "fpv_cockpit.html")
    assert 'var TOPIC_PIXAR_GREET = "/pixar_arm/greet";' in html
    assert '"std_msgs/Empty"' in html
    assert "syncArmControlOwnership" in html
    assert 'id="armLockNote"' in html
    assert "if (pixarRunning)" in html
    assert "wsSend({ op: \"publish\", topic: TOPIC_PIXAR_GREET, msg: {} });" in html
    # Manual wave preset must match build_greet_sequence() raised pose (ID2=600, ID3=240) and ID1 +-130.
    assert "[[1, 500], [2, 600], [3, 240], [4, 490], [5, 500], [10, 260]]" in html
    assert "[[1, 630], [2, 600], [3, 240], [4, 520], [5, 500], [10, 420]]" in html
    assert "[[1, 370], [2, 600], [3, 240], [4, 470], [5, 500], [10, 260]]" in html
    assert "[[1, 610], [2, 600], [3, 240], [4, 520], [5, 500], [10, 420]]" in html
    assert "[[1, 390], [2, 600], [3, 240], [4, 470], [5, 500], [10, 260]]" in html
