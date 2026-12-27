# -*- coding: utf-8 -*-
"""Static verification tests for the offline FPV web cockpit v2.1 HTML/CSS/JS."""
import re

from _loader import read_text


def _cockpit():
    return read_text("web", "fpv_cockpit.html")


def test_zero_external_cdn_or_hardcoded_remote_urls():
    html = _cockpit()
    assert not re.search(r"https://", html, re.IGNORECASE)
    assert not re.search(r"<script[^>]+src=", html, re.IGNORECASE)
    assert not re.search(r"<link[^>]+href=", html, re.IGNORECASE)
    # Only dynamic runtime `http://" + host + ":8080/...` concatenation is allowed.
    http_hits = re.findall(r"http://[^\s\"']*", html, re.IGNORECASE)
    assert http_hits and all(h == "http://" for h in http_hits), (
        "unexpected hardcoded http URL: %s" % http_hits
    )


def test_uses_safe_servo_protocol_and_blocks_id_6():
    html = _cockpit()
    assert "/ros_robot_controller/bus_servo/set_state" in html
    assert "multi_id_pos_dur" not in html
    assert "BLOCKED_SERVO_IDS = { 6: true }" in html
    assert "BLOCKED_SERVO_IDS[id]" in html

    # Verify exact hard limits for all 6 legal servo IDs.
    expected = {
        "1": "[220, 780]",
        "2": "[600, 820]",
        "3": "[0, 250]",
        "4": "[220, 590]",
        "5": "[300, 700]",
        "10": "[200, 700]",
    }
    for sid, rng in expected.items():
        assert ("%s: %s" % (sid, rng)) in html, "missing or wrong limit for ID %s" % sid

    # Ensure no preset or slider ever commands ID 4 below 220 or targets ID 6.
    assert "[4, 150]" not in html
    assert "[6," not in html


def test_v2_features_present():
    html = _cockpit()
    # 1. Polar radar canvas with +-pi FRONT and 0.35 / 0.60 rings.
    assert 'id="radarCanvas"' in html
    assert "FRONT_ANGLE_RAD = Math.PI" in html
    assert "DANGER_DIST_M = 0.35" in html
    assert "WARN_DIST_M = 0.60" in html
    assert "FRONT (±π)" in html
    # 2. IMU compass gauge.
    assert 'id="compassCanvas"' in html
    assert '"/imu"' in html
    # 3. One-click MJPEG snapshot download.
    assert 'id="btnSnapshot"' in html
    assert ":8080/snapshot" in html
    # 4. Arm fine-tune sliders & safe home.
    assert 'id="servoSliders"' in html
    assert 'id="btnServoSyncHome"' in html
    # 5. Disconnect / background auto zero-speed safety banner.
    assert 'id="safetyBanner"' in html
    assert "visibilitychange" in html
    assert "triggerSafetyStop" in html
    # 6. Dynamic host targeting 9090 (WS) and 8080 (MJPEG).
    assert '":9090"' in html
    assert '":8080/stream"' in html
    assert "encodeURIComponent" not in html


def test_v21_features_present():
    html = _cockpit()
    assert "COCKPIT 2.1" in html
    # 1. Quality toggle (92 default / 65 low-bandwidth).
    assert 'id="btnQualityHigh"' in html
    assert 'id="btnQualityLow"' in html
    assert 'data-quality="92"' in html
    assert 'data-quality="65"' in html
    assert "var videoQuality = 92;" in html
    assert "&type=mjpeg&quality=" in html
    # 2. Raw 16UC1 depth topic removed; replaced by viewable depth colormap topic.
    assert "/gemini_camera/depth/image_raw" not in html
    assert "/roslander_upgrade/depth_colormap" in html
    assert "· 原厂" in html
    assert "· 待开启" in html
    # 3. Remote AI mode control panel & safety confirmation for mode 5.
    assert 'id="aiModePanel"' in html
    assert 'id="btnModeDepth"' in html
    assert 'id="btnModePixar"' in html
    assert 'id="btnModeYolo"' in html
    assert 'id="btnModeStopAll"' in html
    assert '"/api/mode/status"' in html
    assert '"/api/mode/start"' in html
    assert '"/api/mode/stop"' in html
    assert "确认周围空旷？" in html


def test_power_mode_ui_and_api_hooks_present():
    html = _cockpit()
    assert 'id="powerPill"' in html
    assert 'id="powerText"' in html
    assert 'id="btnPowerEco"' in html
    assert 'id="btnPowerPerf"' in html
    assert 'id="powerNotice"' in html
    assert "5W 省电（停语音空转）" in html
    assert "10W 满血" in html
    assert '"/api/power/status"' in html
    assert '"/api/power/mode"' in html
    assert "sudo_required" in html


def test_javascript_block_balanced_braces_and_no_es2020_syntax():
    html = _cockpit()
    match = re.search(r"<script>(.*)</script>", html, re.DOTALL)
    assert match is not None
    js = match.group(1)
    assert js.count("{") == js.count("}")
    assert js.count("(") == js.count(")")
    # Keep ES5 compatibility for older Ubuntu 18.04 / Jetson Nano Chromium.
    assert "?." not in js
    assert "??" not in js
    assert "=>" not in js
    assert not re.search(r"\b(?:let|const)\s+", js)
